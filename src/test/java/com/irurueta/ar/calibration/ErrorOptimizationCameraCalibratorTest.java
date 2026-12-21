/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.ar.calibration;

import com.irurueta.algebra.Matrix;
import com.irurueta.ar.calibration.estimators.*;
import com.irurueta.geometry.*;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.estimators.*;
import com.irurueta.geometry.estimators.LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiVariateFitter;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.logging.Level;
import java.util.logging.Logger;

import static org.junit.jupiter.api.Assertions.*;

class ErrorOptimizationCameraCalibratorTest implements CameraCalibratorListener {

    private static final double MIN_FOCAL_LENGTH = 3.0;
    private static final double MAX_FOCAL_LENGTH = 10.0;

    private static final double MIN_ANGLE_DEGREES = -10.0;
    private static final double MAX_ANGLE_DEGREES = 10.0;

    private static final int INHOM_3D_COORDS = 3;

    private static final double MIN_RANDOM_VALUE = -50.0;
    private static final double MAX_RANDOM_VALUE = -10.0;

    /**
     * Seed of the robust estimators of the calibrations that must converge. With it, the simulations of these tests
     * converge in far fewer passes than the iteration limit.
     */
    private static final long ESTIMATOR_SEED = 4L;

    private static final double ABSOLUTE_ERROR = 5e-6;
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 5e-1;

    // The number of views is kept at 20-30 instead of 100-500 on purpose. The Levenberg-Marquardt solver fills a
    // dense normal matrix over all M = intrinsic + distortion + 6 * views parameters and solves it on every
    // pass, so a pass costs O(N * M^2) + O(M^3), N being the number of markers. Measured time per pass (benchmark,
    // circles pattern, 0.5 px noise): 15 ms with 20 views (M = 125, N = 880), 1.4 s with 100 views (M = 605,
    // N = 4400) and 513 s with 500 views (M = 3005, N = 22000), i.e. from about 10 hours to several days for a
    // full fit of 500 views, depending on the number of passes.
    // See the "Performance and convergence" section of camera-calibration.adoc. A sparse (Schur complement)
    // solver would be needed to make 100-500 views practical.
    private static final int MIN_NUM_SAMPLES = 20;
    private static final int MAX_NUM_SAMPLES = 30;

    private static final int TIMES = 10;

    // limits the iterations of the fit in the tests that calibrate many views, to keep their runtime low: with
    // the defaults (1000 iterations) a 20-view fit takes a median of about 180 passes (about 3.5 to 4 s), and
    // each testCalibrate case repeats it TIMES times
    private static final int FIT_MAX_ITERS = 100;

    private static final double STD_ERROR = 10.0;
    private static final int PERCENTAGE_OUTLIERS = 20;

    private static final double MIN_DISTORTION_PARAM_VALUE = -1e-3;
    private static final double MAX_DISTORTION_PARAM_VALUE = 1e-3;

    private static final double REAL_IAC_THRESHOLD = 1e-8;

    private int calibrateStart;
    private int calibrateEnd;
    private int calibrateProgressChange;
    private int intrinsicParametersEstimationStarts;
    private int intrinsicParametersEstimationEnds;
    private int radialDistortionEstimationStarts;
    private int radialDistortionEstimationEnds;

    @Test
    void testConstructor() {
        // test constructor without arguments
        var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default values
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS,
                calibrator.getLevenbergMarquardtMaxIters());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE,
                calibrator.getLevenbergMarquardtTolerance(), 0.0);
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionMethod());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionEstimator().getMethod());
        assertTrue(calibrator.getDistortionEstimatorThreshold() > 0);
        assertEquals(calibrator.getDistortionEstimator().getConfidence(), calibrator.getDistortionEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getDistortionEstimator().getMaxIterations(),
                calibrator.getDistortionEstimatorMaxIterations());
        assertEquals(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator.getMethod());
        assertNull(calibrator.getPattern());
        assertNull(calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertNull(calibrator.getHomographyQualityScores());
        assertNull(calibrator.getEstimatedImageOfAbsoluteConic());
        assertNull(calibrator.getEstimatedIntrinsicParameters());
        assertNull(calibrator.getDistortion());
        assertEquals(CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyMethod());
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(calibrator.getIACEstimator().isZeroSkewness(), calibrator.isZeroSkewness());
        assertEquals(calibrator.getIACEstimator().isPrincipalPointAtOrigin(), calibrator.isPrincipalPointAtOrigin());
        assertEquals(calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown(),
                calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(calibrator.getIACEstimator().getFocalDistanceAspectRatio(),
                calibrator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(calibrator.isLocked());
        assertEquals(CameraCalibrator.DEFAULT_PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
        assertFalse(calibrator.isReady());
        assertTrue(calibrator.getHomographyEstimatorThreshold() > 0);
        assertEquals(calibrator.getHomographyEstimator().getConfidence(), calibrator.getHomographyEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());
        assertTrue(calibrator.getIACEstimatorThreshold() > 0);
        assertEquals(calibrator.getIACEstimator().getConfidence(), calibrator.getIACEstimatorConfidence(), 0.0);
        assertEquals(calibrator.getIACEstimator().getMaxIterations(), calibrator.getIACEstimatorMaxIterations());
        assertNull(calibrator.getListener());

        // test constructor with pattern and samples
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());

        assertEquals(1, calibrator.getIACEstimator().getMinNumberOfRequiredHomographies());

        calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);

        // check default values
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS,
                calibrator.getLevenbergMarquardtMaxIters());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE,
                calibrator.getLevenbergMarquardtTolerance(), 0.0);
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionMethod());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionEstimator().getMethod());
        assertTrue(calibrator.getDistortionEstimatorThreshold() > 0);
        assertEquals(calibrator.getDistortionEstimator().getConfidence(), calibrator.getDistortionEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getDistortionEstimator().getMaxIterations(),
                calibrator.getDistortionEstimatorMaxIterations());
        assertEquals(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator.getMethod());
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertNull(calibrator.getHomographyQualityScores());
        assertNull(calibrator.getEstimatedImageOfAbsoluteConic());
        assertNull(calibrator.getEstimatedIntrinsicParameters());
        assertNull(calibrator.getDistortion());
        assertEquals(CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyMethod());
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(calibrator.getIACEstimator().isZeroSkewness(), calibrator.isZeroSkewness());
        assertEquals(calibrator.getIACEstimator().isPrincipalPointAtOrigin(), calibrator.isPrincipalPointAtOrigin());
        assertEquals(calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown(),
                calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(calibrator.getIACEstimator().getFocalDistanceAspectRatio(),
                calibrator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(calibrator.isLocked());
        assertEquals(CameraCalibrator.DEFAULT_PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
        assertTrue(calibrator.isReady());
        assertTrue(calibrator.getHomographyEstimatorThreshold() > 0);
        assertEquals(calibrator.getHomographyEstimator().getConfidence(), calibrator.getHomographyEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());
        assertTrue(calibrator.getIACEstimatorThreshold() > 0);
        assertEquals(calibrator.getIACEstimator().getConfidence(), calibrator.getIACEstimatorConfidence(), 0.0);
        assertEquals(calibrator.getIACEstimator().getMaxIterations(), calibrator.getIACEstimatorMaxIterations());
        assertNull(calibrator.getListener());

        // Force IllegalArgumentException
        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        assertThrows(IllegalArgumentException.class,
                () -> new ErrorOptimizationCameraCalibrator(pattern, emptySamples));

        // test constructor with pattern, samples and quality scores
        final var samplesQualityScores = new double[1];
        calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples, samplesQualityScores);

        // check default values
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS,
                calibrator.getLevenbergMarquardtMaxIters());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE,
                calibrator.getLevenbergMarquardtTolerance(), 0.0);
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionMethod());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionEstimator().getMethod());
        assertTrue(calibrator.getDistortionEstimatorThreshold() > 0);
        assertEquals(calibrator.getDistortionEstimator().getConfidence(), calibrator.getDistortionEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getDistortionEstimator().getMaxIterations(),
                calibrator.getDistortionEstimatorMaxIterations());
        assertEquals(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator.getMethod());
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertSame(samplesQualityScores, calibrator.getSamplesQualityScores());
        assertNull(calibrator.getHomographyQualityScores());
        assertNull(calibrator.getEstimatedImageOfAbsoluteConic());
        assertNull(calibrator.getEstimatedIntrinsicParameters());
        assertNull(calibrator.getDistortion());
        assertEquals(CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyMethod());
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(calibrator.getIACEstimator().isZeroSkewness(), calibrator.isZeroSkewness());
        assertEquals(calibrator.getIACEstimator().isPrincipalPointAtOrigin(), calibrator.isPrincipalPointAtOrigin());
        assertEquals(calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown(),
                calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(calibrator.getIACEstimator().getFocalDistanceAspectRatio(),
                calibrator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(calibrator.isLocked());
        assertEquals(CameraCalibrator.DEFAULT_PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
        assertTrue(calibrator.isReady());
        assertTrue(calibrator.getHomographyEstimatorThreshold() > 0);
        assertEquals(calibrator.getHomographyEstimator().getConfidence(), calibrator.getHomographyEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());
        assertTrue(calibrator.getIACEstimatorThreshold() > 0);
        assertEquals(calibrator.getIACEstimator().getConfidence(), calibrator.getIACEstimatorConfidence(), 0.0);
        assertEquals(calibrator.getIACEstimator().getMaxIterations(), calibrator.getIACEstimatorMaxIterations());
        assertNull(calibrator.getListener());

        // Force IllegalArgumentException
        final var shortSamplesQualityScores = new double[0];
        assertThrows(IllegalArgumentException.class, () -> new ErrorOptimizationCameraCalibrator(pattern, emptySamples,
                samplesQualityScores));
        assertThrows(IllegalArgumentException.class, () -> new ErrorOptimizationCameraCalibrator(pattern, samples,
                shortSamplesQualityScores));
    }

    @Test
    void testGetSetPattern() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertNull(calibrator.getPattern());

        // set new value
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        calibrator.setPattern(pattern);

        // check correctness
        assertSame(pattern, calibrator.getPattern());
    }

    @Test
    void testGetSetSamples() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertNull(calibrator.getSamples());

        // set new value
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());

        calibrator.setSamples(samples);

        // check correctness
        assertSame(samples, calibrator.getSamples());

        // Force IllegalArgumentException
        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        assertThrows(IllegalArgumentException.class, () -> calibrator.setSamples(emptySamples));
    }

    @Test
    void testGetSetSamplesQualityScores() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertNull(calibrator.getSamplesQualityScores());

        // set new value
        final var sampleQualityScores = new double[1];
        calibrator.setSamplesQualityScores(sampleQualityScores);

        // check correctness
        assertSame(sampleQualityScores, calibrator.getSamplesQualityScores());

        // Force IllegalArgumentException
        final var emptyQualityScores = new double[0];
        assertThrows(IllegalArgumentException.class, () -> calibrator.setSamplesQualityScores(emptyQualityScores));
    }

    @Test
    void testGetSetEstimateRadialDistortion() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());

        // set new value
        calibrator.setEstimateRadialDistortion(!CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION);

        // check correctness
        assertEquals(!CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
    }

    @Test
    void testGetSetHomographyMethod() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyMethod());
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyEstimator().getMethod());

        final var threshold = calibrator.getHomographyEstimatorThreshold();
        final var confidence = calibrator.getHomographyEstimatorConfidence();
        final var maxIterations = calibrator.getHomographyEstimatorMaxIterations();

        // set new value
        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);

        // check correctness
        assertEquals(RobustEstimatorMethod.RANSAC, calibrator.getHomographyMethod());
        assertEquals(RobustEstimatorMethod.RANSAC, calibrator.getHomographyEstimator().getMethod());

        assertEquals(threshold, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(confidence, calibrator.getHomographyEstimatorConfidence(), 0.0);
        assertEquals(maxIterations, calibrator.getHomographyEstimatorMaxIterations());
    }

    @Test
    void testGetSetImageOfAbsoluteConicMethod() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getIACEstimator().getMethod());

        final var threshold = calibrator.getIACEstimatorThreshold();
        final var confidence = calibrator.getIACEstimatorConfidence();
        final var maxIterations = calibrator.getIACEstimatorMaxIterations();
        final var zeroSkewness = calibrator.isZeroSkewness();
        final var principalPointAtOrigin = calibrator.isPrincipalPointAtOrigin();
        final var focalDistanceAspectRatioKnown = calibrator.isFocalDistanceAspectRatioKnown();
        final var focalDistanceAspectRatio = calibrator.getFocalDistanceAspectRatio();

        // set new value
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

        // check correctness
        assertEquals(RobustEstimatorMethod.RANSAC, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(RobustEstimatorMethod.RANSAC, calibrator.getIACEstimator().getMethod());

        assertEquals(threshold, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(confidence, calibrator.getIACEstimatorConfidence(), 0.0);
        assertEquals(maxIterations, calibrator.getIACEstimatorMaxIterations());
        assertEquals(zeroSkewness, calibrator.isZeroSkewness());
        assertEquals(principalPointAtOrigin, calibrator.isPrincipalPointAtOrigin());
        assertEquals(focalDistanceAspectRatioKnown, calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(focalDistanceAspectRatio, calibrator.getFocalDistanceAspectRatio(), 0.0);
    }

    @Test
    void testIsSetZeroSkewness() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        final var zeroSkewness = calibrator.isZeroSkewness();
        assertEquals(zeroSkewness, calibrator.getIACEstimator().isZeroSkewness());

        // set new value
        calibrator.setZeroSkewness(!zeroSkewness);

        // check correctness
        assertEquals(!zeroSkewness, calibrator.isZeroSkewness());
        assertEquals(!zeroSkewness, calibrator.getIACEstimator().isZeroSkewness());
    }

    @Test
    void testIsSetPrincipalPointAtOrigin() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        final var principalPointAtOrigin = calibrator.isPrincipalPointAtOrigin();
        assertEquals(principalPointAtOrigin, calibrator.getIACEstimator().isPrincipalPointAtOrigin());

        // set new value
        calibrator.setPrincipalPointAtOrigin(!principalPointAtOrigin);

        // check correctness
        assertEquals(!principalPointAtOrigin, calibrator.isPrincipalPointAtOrigin());
        assertEquals(!principalPointAtOrigin, calibrator.getIACEstimator().isPrincipalPointAtOrigin());
    }

    @Test
    void testIsSetFocalDistanceAspectRatioKnown() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        final var focalDistanceAspectRatioKnown = calibrator.isFocalDistanceAspectRatioKnown();
        assertEquals(focalDistanceAspectRatioKnown, calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown());

        // set new value
        calibrator.setFocalDistanceAspectRatioKnown(!focalDistanceAspectRatioKnown);

        // check correctness
        assertEquals(!focalDistanceAspectRatioKnown, calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(!focalDistanceAspectRatioKnown, calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown());
    }

    @Test
    void testGetSetFocalDistanceAspectRatio() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        final var focalDistanceAspectRatio = calibrator.getFocalDistanceAspectRatio();
        assertEquals(focalDistanceAspectRatio, calibrator.getIACEstimator().getFocalDistanceAspectRatio(), 0.0);

        // set new value
        calibrator.setFocalDistanceAspectRatio(0.5);

        // check correctness
        assertEquals(0.5, calibrator.getFocalDistanceAspectRatio(), 0.0);
        assertEquals(0.5, calibrator.getIACEstimator().getFocalDistanceAspectRatio(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setFocalDistanceAspectRatio(0.0));
    }

    @Test
    void testGetSetProgressDelta() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(CameraCalibrator.DEFAULT_PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);

        // set new value
        calibrator.setProgressDelta(0.5f);

        // check correctness
        assertEquals(0.5f, calibrator.getProgressDelta(), 0.0);
    }

    @Test
    void testGetSetHomographyEstimatorThreshold() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set RANSAC homography method
        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);

        // check default value
        final var threshold = calibrator.getHomographyEstimatorThreshold();
        assertEquals(threshold, ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set new value
        calibrator.setHomographyEstimatorThreshold(1.0);

        // check correctness
        assertEquals(1.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(1.0, ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set LMedS homography method
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);

        // check default value
        assertEquals(1.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(1.0, ((LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getStopThreshold(), 0.0);

        // set new value
        calibrator.setHomographyEstimatorThreshold(2.0);

        // check correctness
        assertEquals(2.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(2.0, ((LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getStopThreshold(), 0.0);

        // set MSAC homography method
        calibrator.setHomographyMethod(RobustEstimatorMethod.MSAC);

        // check default value
        assertEquals(2.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(2.0, ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set new value
        calibrator.setHomographyEstimatorThreshold(3.0);

        // check correctness
        assertEquals(3.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(3.0, ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set PROSAC homography method
        calibrator.setHomographyMethod(RobustEstimatorMethod.PROSAC);

        // check default value
        assertEquals(3.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(3.0, ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set new value
        calibrator.setHomographyEstimatorThreshold(4.0);

        // check correctness
        assertEquals(4.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(4.0, ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set PROMedS homography method
        calibrator.setHomographyMethod(RobustEstimatorMethod.PROMEDS);

        // check default value
        assertEquals(4.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(4.0, ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getStopThreshold(), 0.0);

        // set new value
        calibrator.setHomographyEstimatorThreshold(5.0);

        // check correctness
        assertEquals(5.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(5.0, ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getStopThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorThreshold(0.0));
    }

    @Test
    void testGetSetHomographyEstimatorConfidence() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(calibrator.getHomographyEstimatorConfidence(), calibrator.getHomographyEstimator().getConfidence(),
                0.0);

        // set new value
        calibrator.setHomographyEstimatorConfidence(0.5);

        // check correctness
        assertEquals(0.5, calibrator.getHomographyEstimatorConfidence(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorConfidence(2.0));
    }

    @Test
    void testGetSetHomographyEstimatorMaxIterations() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());

        // set new value
        calibrator.setHomographyEstimatorMaxIterations(10);

        // check correctness
        assertEquals(10, calibrator.getHomographyEstimatorMaxIterations());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorMaxIterations(0));
    }

    @Test
    void testGetSetIACEstimatorThreshold() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set RANSAC homography method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

        // check default value
        final var threshold = calibrator.getIACEstimatorThreshold();
        assertEquals(threshold, ((RANSACImageOfAbsoluteConicRobustEstimator)
                calibrator.getIACEstimator()).getThreshold(), 0.0);

        // set new value
        calibrator.setIACEstimatorThreshold(1.0);

        // check correctness
        assertEquals(1.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(1.0, ((RANSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set LMedS homography method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.LMEDS);

        // check default value
        assertEquals(1.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(1.0, ((LMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getStopThreshold(), 0.0);

        // set new value
        calibrator.setIACEstimatorThreshold(2.0);

        // check correctness
        assertEquals(2.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(2.0, ((LMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getStopThreshold(), 0.0);

        // set MSAC homography method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.MSAC);

        // check default value
        assertEquals(2.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(2.0, ((MSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set new value
        calibrator.setIACEstimatorThreshold(3.0);

        // check correctness
        assertEquals(3.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(3.0, ((MSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set PROSAC homography method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);

        // check default value
        assertEquals(3.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(3.0, ((PROSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set new value
        calibrator.setIACEstimatorThreshold(4.0);

        // check correctness
        assertEquals(4.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(4.0, ((PROSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set PROMedS homography method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

        // check default value
        assertEquals(4.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(4.0, ((PROMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getStopThreshold(), 0.0);

        // set new value
        calibrator.setIACEstimatorThreshold(5.0);

        // check correctness
        assertEquals(5.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(5.0, ((PROMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getStopThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorThreshold(0.0));
    }

    @Test
    void testGetSetIACEstimatorConfidence() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(calibrator.getIACEstimatorConfidence(), calibrator.getIACEstimator().getConfidence(), 0.0);

        // set new value
        calibrator.setIACEstimatorConfidence(0.5);

        // check correctness
        assertEquals(0.5, calibrator.getIACEstimatorConfidence(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorConfidence(2.0));
    }

    @Test
    void testGetSetIACEstimatorMaxIterations() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(calibrator.getIACEstimator().getMaxIterations(), calibrator.getIACEstimatorMaxIterations());

        // set new value
        calibrator.setIACEstimatorMaxIterations(10);

        // check correctness
        assertEquals(10, calibrator.getIACEstimatorMaxIterations());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorMaxIterations(0));
    }

    @Test
    void testGetSetListener() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertNull(calibrator.getListener());

        // set new value
        calibrator.setListener(this);

        // check correctness
        assertSame(this, calibrator.getListener());
    }

    @Test
    void testGetSetLevenbergMarquardtMaxIters() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS,
                calibrator.getLevenbergMarquardtMaxIters());

        // set new value
        calibrator.setLevenbergMarquardtMaxIters(1);

        // check correctness
        assertEquals(1, calibrator.getLevenbergMarquardtMaxIters());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setLevenbergMarquardtMaxIters(0));
    }

    @Test
    void testGetSetLevenbergMarquardtTolerance() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE,
                calibrator.getLevenbergMarquardtTolerance(), 0.0);

        // set new value
        calibrator.setLevenbergMarquardtTolerance(1.0);

        // check correctness
        assertEquals(1.0, calibrator.getLevenbergMarquardtTolerance(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setLevenbergMarquardtTolerance(0.0));
    }

    @Test
    void testGetSetDistortionMethod() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionMethod());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionEstimator().getMethod());

        final var threshold = calibrator.getDistortionEstimatorThreshold();
        final var confidence = calibrator.getDistortionEstimatorConfidence();
        final var maxIterations = calibrator.getDistortionEstimatorMaxIterations();

        // set new value
        calibrator.setDistortionMethod(RobustEstimatorMethod.LMEDS);

        // check correctness
        assertEquals(RobustEstimatorMethod.LMEDS, calibrator.getDistortionMethod());
        assertEquals(RobustEstimatorMethod.LMEDS, calibrator.getDistortionEstimator().getMethod());

        assertEquals(threshold, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(confidence, calibrator.getDistortionEstimatorConfidence(), 0.0);
        assertEquals(maxIterations, calibrator.getDistortionEstimatorMaxIterations());
    }

    @Test
    void testGetSetDistortionEstimatorThreshold() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set RANSAC method
        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);

        // check default value
        final var threshold = calibrator.getDistortionEstimatorThreshold();
        assertEquals(threshold, ((RANSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);

        // set new value
        calibrator.setDistortionEstimatorThreshold(1.0);

        // check correctness
        assertEquals(1.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(1.0, ((RANSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);

        // set LMedS method
        calibrator.setDistortionMethod(RobustEstimatorMethod.LMEDS);

        // check default value
        assertEquals(1.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(1.0, ((LMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getStopThreshold(), 0.0);

        // set new value
        calibrator.setDistortionEstimatorThreshold(2.0);

        // check correctness
        assertEquals(2.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(2.0, ((LMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getStopThreshold(), 0.0);

        // set MSAC method
        calibrator.setDistortionMethod(RobustEstimatorMethod.MSAC);

        // check default value
        assertEquals(2.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(2.0, ((MSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);

        // set new value
        calibrator.setDistortionEstimatorThreshold(3.0);

        // check correctness
        assertEquals(3.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(3.0, ((MSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);

        // set PROSAC method
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);

        // check default value
        assertEquals(3.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(3.0, ((PROSACRadialDistortionRobustEstimator) calibrator.
                getDistortionEstimator()).getThreshold(), 0.0);

        // set new value
        calibrator.setDistortionEstimatorThreshold(4.0);

        // check correctness
        assertEquals(4.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(4.0, ((PROSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);

        // set PROMedS method
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROMEDS);

        // check default value
        assertEquals(4.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(4.0, ((PROMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getStopThreshold(), 0.0);

        // set new value
        calibrator.setDistortionEstimatorThreshold(5.0);

        // check correctness
        assertEquals(5.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(5.0, ((PROMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getStopThreshold(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorThreshold(0.0));
    }

    @Test
    void testGetSetDistortionEstimatorConfidence() throws LockedException {

        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(calibrator.getDistortionEstimator().getConfidence(), calibrator.getDistortionEstimatorConfidence(),
                0.0);

        // set new value
        calibrator.setDistortionEstimatorConfidence(0.5);

        // check correctness
        assertEquals(0.5, calibrator.getDistortionEstimatorConfidence(), 0.0);

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorConfidence(2.0));
    }

    @Test
    void testGetSetDistortionEstimatorMaxIterations() throws LockedException {

        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertEquals(calibrator.getDistortionEstimator().getMaxIterations(),
                calibrator.getDistortionEstimatorMaxIterations());

        // set new value
        calibrator.setDistortionEstimatorMaxIterations(10);

        // check correctness
        assertEquals(10, calibrator.getDistortionEstimatorMaxIterations());

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorMaxIterations(0));
    }

    @Test
    void testGatherPointsAssignsEachPointToItsSample() throws Exception {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var idealMarkers = pattern.getIdealPoints();
        final var points3D = new ArrayList<Point3D>();
        for (final var marker : idealMarkers) {
            points3D.add(new HomogeneousPoint3D(marker.getInhomX(), marker.getInhomY(), 0.0, 1.0));
        }

        final var intrinsic = new PinholeCameraIntrinsicParameters(5.0, 5.0, 0.0, 0.0, 0.0);
        final var numSamples = 4;
        final var failedSample = 1;
        final var numMarkers = idealMarkers.size();

        for (final var method : RobustEstimatorMethod.values()) {
            final var samples = new ArrayList<CameraCalibratorSample>();
            for (var i = 0; i < numSamples; i++) {
                final var rotation = new MatrixRotation3D(Math.toRadians(2.0 * i + 1.0), Math.toRadians(3.0 - i),
                        Math.toRadians(i));
                final var center = new InhomogeneousPoint3D(-20.0 + i, -15.0 - i, -30.0);
                final var camera = new PinholeCamera(intrinsic, rotation, center);
                camera.normalize();
                samples.add(new CameraCalibratorSample(camera.project(points3D)));
            }

            // homography of one of the samples in the middle could not be estimated
            for (var i = 0; i < numSamples; i++) {
                final var sample = samples.get(i);
                sample.setHomography(i == failedSample ? null : sample.estimateHomography(
                        new LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator(), idealMarkers));
            }

            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
            calibrator.setDistortionMethod(method);
            calibrator.intrinsic = intrinsic;
            // there is one quality score for each estimated homography
            calibrator.homographyQualityScores = new double[]{0.1, 0.2, 0.3};

            final var distortedPoints = new ArrayList<Point2D>();
            final var undistortedPoints = new ArrayList<Point2D>();
            final var totalPoints = (numSamples - 1) * numMarkers;
            final var indexToView = new int[totalPoints];
            final var qualityScores = calibrator.gatherPoints(idealMarkers, distortedPoints, undistortedPoints,
                    totalPoints, indexToView);

            assertEquals(totalPoints, distortedPoints.size());
            assertEquals(totalPoints, undistortedPoints.size());

            // views are positions in the list of samples, including the failed one
            final var expectedViews = new int[]{0, 2, 3};
            for (var i = 0; i < totalPoints; i++) {
                final var view = expectedViews[i / numMarkers];
                assertEquals(view, indexToView[i], method.name());
                assertSame(samples.get(view).getSampledMarkers().get(i % numMarkers), distortedPoints.get(i));
            }

            if (method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS) {
                for (var i = 0; i < totalPoints; i++) {
                    assertEquals(calibrator.homographyQualityScores[i / numMarkers], qualityScores[i], 0.0);
                }
            } else {
                assertNull(qualityScores);
            }
        }
    }

    @Test
    void testGetSetSeed() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // check default value
        assertNull(calibrator.getSeed());
        assertNull(calibrator.getHomographyEstimator().getSeed());
        assertNull(calibrator.getIACEstimator().getSeed());
        assertNull(calibrator.getDistortionEstimator().getSeed());

        // set new value
        calibrator.setSeed(123L);

        // check correctness
        assertEquals(123L, calibrator.getSeed());
        assertEquals(123L, calibrator.getHomographyEstimator().getSeed());
        assertEquals(123L, calibrator.getIACEstimator().getSeed());
        assertEquals(123L, calibrator.getDistortionEstimator().getSeed());

        // clear value
        calibrator.setSeed(null);

        assertNull(calibrator.getSeed());
        assertNull(calibrator.getHomographyEstimator().getSeed());
        assertNull(calibrator.getIACEstimator().getSeed());
        assertNull(calibrator.getDistortionEstimator().getSeed());
    }

    @Test
    void testSeedIsKeptWhenEstimatorMethodsChange() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();
        calibrator.setSeed(456L);

        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);
        assertEquals(456L, calibrator.getHomographyEstimator().getSeed());
        calibrator.setHomographyMethod(RobustEstimatorMethod.MSAC);
        assertEquals(456L, calibrator.getHomographyEstimator().getSeed());

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);
        assertEquals(456L, calibrator.getIACEstimator().getSeed());
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.MSAC);
        assertEquals(456L, calibrator.getIACEstimator().getSeed());

        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);
        assertEquals(456L, calibrator.getDistortionEstimator().getSeed());
        calibrator.setDistortionMethod(RobustEstimatorMethod.MSAC);
        assertEquals(456L, calibrator.getDistortionEstimator().getSeed());

        assertEquals(456L, calibrator.getSeed());
    }

    @Test
    void testCalibrateWithSameSeedIsReproducible() throws Exception {
        final var simulation = new CalibrationSimulation(1, 12, 0.5);
        final var calibrator1 = simulation.createCalibrator();
        final var calibrator2 = simulation.createCalibrator();
        calibrator1.setSeed(789L);
        calibrator2.setSeed(789L);

        calibrator1.calibrate();
        calibrator2.calibrate();

        assertSameResult(calibrator1, calibrator2);

        // repeating the calibration on the same instance also gives the same result
        calibrator1.calibrate();

        assertSameResult(calibrator1, calibrator2);
    }

    @Test
    void testCalibrateCirclesPatternNoDistortion() throws LockedException, CalibrationException, NotReadyException {

        final var startTime = System.currentTimeMillis();

        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);

        final var patternPoints = pattern.getIdealPoints();

        // assume that pattern points are located on a 3D plane
        // (for instance Z = 0), but can be really any plane
        final var points3D = new ArrayList<Point3D>();
        for (final var patternPoint : patternPoints) {
            points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0, 1.0));
        }

        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final double focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final double skewness = 0.0;
            final double horizontalPrincipalPoint = 0.0;
            final double verticalPrincipalPoint = 0.0;

            final PinholeCameraIntrinsicParameters intrinsic =
                    new PinholeCameraIntrinsicParameters(focalLength,
                            focalLength, horizontalPrincipalPoint,
                            verticalPrincipalPoint, skewness);

            // create samples (each sample has one pinhole camera associated and
            // its corresponding sampled markers)
            final int numSamples = randomizer.nextInt(MIN_NUM_SAMPLES, MAX_NUM_SAMPLES);
            final var samples = new ArrayList<CameraCalibratorSample>();
            for (var i = 0; i < numSamples; i++) {
                // create random camera
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add random noise to projected points with a certain outlier
                // proportion

                samples.add(new CameraCalibratorSample(projectedPatternPoints));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
            calibrator.setListener(this);
            calibrator.setEstimateRadialDistortion(false);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            assertEquals(0, calibrateStart);
            assertEquals(0, calibrateEnd);
            assertEquals(0, calibrateProgressChange);
            assertEquals(0, intrinsicParametersEstimationStarts);
            assertEquals(0, intrinsicParametersEstimationEnds);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);

            // calibrate
            calibrator.calibrate();

            assertEquals(1, calibrateStart);
            assertEquals(1, calibrateEnd);
            assertTrue(calibrateProgressChange >= 0);
            assertTrue(intrinsicParametersEstimationStarts > 0);
            assertTrue(intrinsicParametersEstimationEnds > 0);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);
            reset();

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getHomographyQualityScores());
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                    VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                    VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

            horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                    - intrinsic2.getVerticalPrincipalPoint());

            avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
            avgVerticalFocalDistanceError += verticalFocalDistanceError;
            avgSkewnessError += skewnessError;
            avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
            avgVerticalPrincipalPointError += verticalPrincipalPointError;

            if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                minHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                minVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError < minSkewnessError) {
                minSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                minHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                minVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                maxVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError > maxSkewnessError) {
                maxSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                maxVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            // check radial distortion
            assertNull(calibrator.getDistortion());

            // check camera poses were not estimated (because distortion was not
            // estimated)
            var estimatedCams = 0;
            for (var i = 0; i < numSamples; i++) {
                if (samples.get(i).getHomography() != null) {
                    assertNull(samples.get(i).getCamera());
                    assertNull(samples.get(i).getCameraCenter());
                    assertNull(samples.get(i).getRotation());
                    if (samples.get(i).getCamera() != null) {
                        estimatedCams++;
                    }
                }
            }

            assertEquals(0, estimatedCams);
        }

        final var endTime = System.currentTimeMillis();

        avgHorizontalFocalDistanceError /= TIMES;
        avgVerticalFocalDistanceError /= TIMES;
        avgSkewnessError /= TIMES;
        avgHorizontalPrincipalPointError /= TIMES;
        avgVerticalPrincipalPointError /= TIMES;
        final var avgTimeSeconds = (double) (endTime - startTime) / (double) TIMES / (double) 1000;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgHorizontalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "Circles pattern - No distortion avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError
                + " time: " + avgTimeSeconds + " seconds";
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    @Test
    void testCalibrateQRPatternNoDistortion() throws LockedException, CalibrationException, NotReadyException {

        final var startTime = System.currentTimeMillis();

        final var pattern = Pattern2D.create(Pattern2DType.QR);

        final var patternPoints = pattern.getIdealPoints();

        // assume that pattern points are located on a 3D plane
        // (for instance Z = 0), but can be really any plane
        final var points3D = new ArrayList<Point3D>();
        for (final var patternPoint : patternPoints) {
            points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0, 1.0));
        }

        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create samples (each sample has one pinhole camera associated and
            // its corresponding sampled markers)
            final var numSamples = randomizer.nextInt(MIN_NUM_SAMPLES, MAX_NUM_SAMPLES);
            final var samples = new ArrayList<CameraCalibratorSample>();
            for (var i = 0; i < numSamples; i++) {
                // create random camera
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add random noise to projected points with a certain outlier
                // proportion

                samples.add(new CameraCalibratorSample(projectedPatternPoints));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
            calibrator.setListener(this);
            calibrator.setEstimateRadialDistortion(false);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            assertEquals(0, calibrateStart);
            assertEquals(0, calibrateEnd);
            assertEquals(0, calibrateProgressChange);
            assertEquals(0, intrinsicParametersEstimationStarts);
            assertEquals(0, intrinsicParametersEstimationEnds);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);

            // calibrate
            calibrator.calibrate();

            assertEquals(1, calibrateStart);
            assertEquals(1, calibrateEnd);
            assertTrue(calibrateProgressChange >= 0);
            assertTrue(intrinsicParametersEstimationStarts > 0);
            assertTrue(intrinsicParametersEstimationEnds > 0);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);
            reset();

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            assertEquals(0.0, intrinsic.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

            horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                    - intrinsic2.getVerticalPrincipalPoint());

            avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
            avgVerticalFocalDistanceError += verticalFocalDistanceError;
            avgSkewnessError += skewnessError;
            avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
            avgVerticalPrincipalPointError += verticalPrincipalPointError;

            if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                minHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                minVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError < minSkewnessError) {
                minSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                minHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                minVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                maxVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError > maxSkewnessError) {
                maxSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                maxVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            // check radial distortion
            assertNull(calibrator.getDistortion());

            // check camera poses were not estimated (because distortion was not
            // estimated)
            var estimatedCams = 0;
            for (var i = 0; i < numSamples; i++) {
                if (samples.get(i).getHomography() != null) {
                    assertNull(samples.get(i).getCamera());
                    assertNull(samples.get(i).getCameraCenter());
                    assertNull(samples.get(i).getRotation());
                    if (samples.get(i).getCamera() != null) {
                        estimatedCams++;
                    }
                }
            }

            assertEquals(0, estimatedCams);
        }

        final var endTime = System.currentTimeMillis();

        avgHorizontalFocalDistanceError /= TIMES;
        avgVerticalFocalDistanceError /= TIMES;
        avgSkewnessError /= TIMES;
        avgHorizontalPrincipalPointError /= TIMES;
        avgVerticalPrincipalPointError /= TIMES;
        final var avgTimeSeconds = (double) (endTime - startTime) / (double) TIMES / (double) 1000;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgHorizontalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "QR pattern - No distortion avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError
                + " time: " + avgTimeSeconds + " seconds";
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    @Test
    void testCalibrateCirclesPatternDistortion() throws LockedException, CalibrationException, NotReadyException,
            NotSupportedException, DistortionException {

        final var startTime = System.currentTimeMillis();

        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);

        final var patternPoints = pattern.getIdealPoints();

        // assume that pattern points are located on a 3D plane
        // (for instance Z = 0), but can be really any plane
        final var points3D = new ArrayList<Point3D>();
        for (final var patternPoint : patternPoints) {
            points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0, 1.0));
        }

        final var horizontalFocalDistanceErrors = new double[TIMES];
        final var verticalFocalDistanceErrors = new double[TIMES];
        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var avgK1Error = 0.0;
        var avgK2Error = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var minK1Error = Double.MAX_VALUE;
        var minK2Error = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        var maxK1Error = -Double.MAX_VALUE;
        var maxK2Error = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        double k1Error;
        double k2Error;
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create distortion
            final var k1 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            var k2 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            // square k2 so that we ensure it is smaller than k1 (typically k1
            // is the dominant term)
            final var signk2 = Math.signum(k2);
            k2 = signk2 * k2 * k2;

            final var distortion = new RadialDistortion(k1, k2);
            distortion.setIntrinsic(intrinsic);

            // create samples (each sample has one pinhole camera associated and
            // its corresponding sampled markers)
            final var numSamples = randomizer.nextInt(MIN_NUM_SAMPLES, MAX_NUM_SAMPLES);
            final var samples = new ArrayList<CameraCalibratorSample>();
            for (var i = 0; i < numSamples; i++) {
                // create random camera
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add random noise to projected points with a certain outlier
                // proportion

                samples.add(new CameraCalibratorSample(projectedPatternPoints));
            }

            // distort projected pattern points using created distortion
            // (we modify the samples)
            // To avoid optimization exceptions while computing distortions,
            // we need first to normalize samples and then denormalize them
            CameraCalibratorSample sample;
            for (var i = 0; i < numSamples; i++) {
                sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
            calibrator.setLevenbergMarquardtMaxIters(FIT_MAX_ITERS);
            calibrator.setListener(this);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(1e-6);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            assertEquals(0, calibrateStart);
            assertEquals(0, calibrateEnd);
            assertEquals(0, calibrateProgressChange);
            assertEquals(0, intrinsicParametersEstimationStarts);
            assertEquals(0, intrinsicParametersEstimationEnds);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);

            // calibrate
            calibrator.calibrate();

            assertEquals(1, calibrateStart);
            assertEquals(1, calibrateEnd);
            assertTrue(calibrateProgressChange >= 0);
            assertTrue(intrinsicParametersEstimationStarts > 0);
            assertTrue(intrinsicParametersEstimationEnds > 0);
            assertTrue(radialDistortionEstimationStarts > 0);
            assertTrue(radialDistortionEstimationEnds > 0);
            reset();

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getHomographyQualityScores());
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            assertEquals(0.0, intrinsic.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

            horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                    - intrinsic2.getVerticalPrincipalPoint());

            horizontalFocalDistanceErrors[j] = horizontalFocalDistanceError;
            verticalFocalDistanceErrors[j] = verticalFocalDistanceError;
            avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
            avgVerticalFocalDistanceError += verticalFocalDistanceError;
            avgSkewnessError += skewnessError;
            avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
            avgVerticalPrincipalPointError += verticalPrincipalPointError;

            if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                minHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                minVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError < minSkewnessError) {
                minSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                minHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                minVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                maxVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError > maxSkewnessError) {
                maxSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                maxVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            // check radial distortion
            final var distortion2 = calibrator.getDistortion();

            k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

            avgK1Error += k1Error;
            avgK2Error += k2Error;

            if (k1Error < minK1Error) {
                minK1Error = k1Error;
            }
            if (k2Error < minK2Error) {
                minK2Error = k2Error;
            }
            if (k1Error > maxK1Error) {
                maxK1Error = k1Error;
            }
            if (k2Error > maxK2Error) {
                maxK2Error = k2Error;
            }

            // check camera poses were not estimated (because distortion was not
            // estimated)
            var estimatedCams = 0;
            for (var i = 0; i < numSamples; i++) {
                if (samples.get(i).getHomography() != null) {
                    assertNotNull(samples.get(i).getCamera());
                    assertNotNull(samples.get(i).getCameraCenter());
                    assertNotNull(samples.get(i).getRotation());
                    if (samples.get(i).getCamera() != null) {
                        estimatedCams++;
                    }
                }
            }

            assertTrue(estimatedCams > 0);
        }

        final var endTime = System.currentTimeMillis();

        avgHorizontalFocalDistanceError /= TIMES;
        avgVerticalFocalDistanceError /= TIMES;
        avgSkewnessError /= TIMES;
        avgHorizontalPrincipalPointError /= TIMES;
        avgVerticalPrincipalPointError /= TIMES;

        avgK1Error /= TIMES;
        avgK2Error /= TIMES;

        final var avgTimeSeconds = (double) (endTime - startTime) / (double) TIMES / (double) 1000;

        // check that error of intrinsic parameters is small enough. Median is used for focal distances because the
        // initial robust estimation, which is not being refined yet, is very inaccurate in about 1 out of 1000
        // calibrations, and one of them is enough to spoil the average
        Arrays.sort(horizontalFocalDistanceErrors);
        Arrays.sort(verticalFocalDistanceErrors);
        assertEquals(0.0, horizontalFocalDistanceErrors[TIMES / 2], 2.0 * VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, verticalFocalDistanceErrors[TIMES / 2], 2.0 * VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "Circles pattern - With distortion avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg distortion K1 error: " + avgK1Error
                + " avg distortion K2 error: " + avgK2Error
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " min distortion K1 error: " + minK1Error
                + " min distortion K2 error: " + minK2Error
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError
                + " max distortion K1 error: " + maxK1Error
                + " max distortion K2 error: " + maxK2Error
                + " time: " + avgTimeSeconds + " seconds";
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    @Test
    void testCalibrateQRPatternDistortion() throws LockedException, CalibrationException, NotReadyException,
            NotSupportedException, DistortionException {

        final var pattern = Pattern2D.create(Pattern2DType.QR);

        final var patternPoints = pattern.getIdealPoints();

        // assume that pattern points are located on a 3D plane
        // (for instance Z = 0), but can be really any plane
        final var points3D = new ArrayList<Point3D>();
        for (final var patternPoint : patternPoints) {
            points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0, 1.0));
        }

        // create intrinsic parameters
        final var randomizer = new UniformRandomizer();
        final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var skewness = 0.0;
        final var horizontalPrincipalPoint = 0.0;
        final var verticalPrincipalPoint = 0.0;

        final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, horizontalPrincipalPoint,
                verticalPrincipalPoint, skewness);

        // create distortion
        final var k1 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
        var k2 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
        // square k2 so that we ensure it is smaller than k1 (typically k1
        // is the dominant term)
        final var signk2 = Math.signum(k2);
        k2 = signk2 * k2 * k2;

        final var distortion = new RadialDistortion(k1, k2);
        distortion.setIntrinsic(intrinsic);

        // create samples (each sample has one pinhole camera associated and
        // its corresponding sampled markers)
        final var numSamples = randomizer.nextInt(MIN_NUM_SAMPLES, MAX_NUM_SAMPLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        for (var i = 0; i < numSamples; i++) {
            // create random camera
            // rotation
            final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

            // camera center
            final var cameraCenterArray = new double[INHOM_3D_COORDS];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // create camera with intrinsic parameters, rotation and camera
            // center
            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
            camera.normalize();

            // project 3D pattern points
            final var projectedPatternPoints = camera.project(points3D);

            // add random noise to projected points with a certain outlier
            // proportion

            samples.add(new CameraCalibratorSample(projectedPatternPoints));
        }

        // distort projected pattern points using created distortion
        // (we modify the samples)
        // To avoid optimization exceptions while computing distortions,
        // we need first to normalize samples and then denormalize them
        CameraCalibratorSample sample;
        for (var i = 0; i < numSamples; i++) {
            sample = samples.get(i);

            sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
        }

        // create calibrator
        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
        calibrator.setListener(this);
        calibrator.setEstimateRadialDistortion(true);
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setIACEstimatorThreshold(1e-6);

        // check correctness
        assertTrue(calibrator.isReady());
        assertFalse(calibrator.isLocked());

        assertEquals(0, calibrateStart);
        assertEquals(0, calibrateEnd);
        assertEquals(0, calibrateProgressChange);
        assertEquals(0, intrinsicParametersEstimationStarts);
        assertEquals(0, intrinsicParametersEstimationEnds);
        assertEquals(0, radialDistortionEstimationStarts);
        assertEquals(0, radialDistortionEstimationEnds);

        // calibrate
        calibrator.calibrate();

        assertEquals(1, calibrateStart);
        assertEquals(1, calibrateEnd);
        assertTrue(calibrateProgressChange >= 0);
        assertTrue(intrinsicParametersEstimationStarts > 0);
        assertTrue(intrinsicParametersEstimationEnds > 0);
        assertTrue(radialDistortionEstimationStarts > 0);
        assertTrue(radialDistortionEstimationEnds > 0);
        reset();

        // check correctness
        assertFalse(calibrator.isLocked());

        // check intrinsic parameters
        assertNotNull(calibrator.getHomographyQualityScores());
        assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
        assertNotNull(calibrator.getEstimatedIntrinsicParameters());
        final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

        assertEquals(0.0, intrinsic.getSkewness(), 0.0);
        assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
        assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
        assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

        // check camera poses were not estimated (because distortion was not
        // estimated)
        var estimatedCams = 0;
        for (var i = 0; i < numSamples; i++) {
            if (samples.get(i).getHomography() != null) {
                assertNotNull(samples.get(i).getCamera());
                assertNotNull(samples.get(i).getCameraCenter());
                assertNotNull(samples.get(i).getRotation());
                if (samples.get(i).getCamera() != null) {
                    estimatedCams++;
                }
            }
        }

        assertTrue(estimatedCams > 0);
    }

    @Test
    void testCalibrateCirclesPatternDistortionAndOutliers() throws LockedException, NotSupportedException,
            DistortionException {

        final var startTime = System.currentTimeMillis();

        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);

        final var patternPoints = pattern.getIdealPoints();

        // assume that pattern points are located on a 3D plane
        // (for instance Z = 0), but can be really any plane
        final var points3D = new ArrayList<Point3D>();
        for (final var patternPoint : patternPoints) {
            points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0, 1.0));
        }

        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var avgK1Error = 0.0;
        var avgK2Error = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var minK1Error = Double.MAX_VALUE;
        var minK2Error = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        var maxK1Error = -Double.MAX_VALUE;
        var maxK2Error = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        double k1Error;
        double k2Error;
        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create distortion
            final var k1 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            var k2 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            // square k2 so that we ensure it is smaller than k1 (typically k1
            // is the dominant term)
            final var signk2 = Math.signum(k2);
            k2 = signk2 * k2 * k2;

            final var distortion = new RadialDistortion(k1, k2);
            distortion.setIntrinsic(intrinsic);

            // create samples (each sample has one pinhole camera associated and
            // its corresponding sampled markers)
            final var numSamples = randomizer.nextInt(MIN_NUM_SAMPLES, MAX_NUM_SAMPLES);
            final var samples = new ArrayList<CameraCalibratorSample>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            for (var i = 0; i < numSamples; i++) {
                // create random camera
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add outliers
                final var projectedPatternPointsWithError = new ArrayList<Point2D>();
                for (final var p : projectedPatternPoints) {
                    if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIERS) {
                        // outlier
                        final var errorX = errorRandomizer.nextDouble();
                        final var errorY = errorRandomizer.nextDouble();
                        projectedPatternPointsWithError.add(new HomogeneousPoint2D(p.getInhomX() + errorX,
                                p.getInhomY() + errorY, 1.0));
                    } else {
                        // inlier
                        projectedPatternPointsWithError.add(p);
                    }
                }

                // add random noise to projected points with a certain outlier
                // proportion

                samples.add(new CameraCalibratorSample(projectedPatternPointsWithError));
            }

            // distort projected pattern points using created distortion
            // (we modify the samples)
            // To avoid optimization exceptions while computing distortions,
            // we need first to normalize samples and then denormalize them
            CameraCalibratorSample sample;
            for (var i = 0; i < numSamples; i++) {
                sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
            calibrator.setListener(this);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(1e-6);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            assertEquals(0, calibrateStart);
            assertEquals(0, calibrateEnd);
            assertEquals(0, calibrateProgressChange);
            assertEquals(0, intrinsicParametersEstimationStarts);
            assertEquals(0, intrinsicParametersEstimationEnds);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);

            // calibrate
            try {
                calibrator.calibrate();
            } catch (final Exception e) {
                continue;
            }

            assertEquals(1, calibrateStart);
            assertEquals(1, calibrateEnd);
            assertTrue(calibrateProgressChange >= 0);
            assertTrue(intrinsicParametersEstimationStarts > 0);
            assertTrue(intrinsicParametersEstimationEnds > 0);
            assertTrue(radialDistortionEstimationStarts > 0);
            assertTrue(radialDistortionEstimationEnds > 0);
            reset();

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getHomographyQualityScores());
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            assertEquals(0.0, intrinsic.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

            horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                    - intrinsic2.getVerticalPrincipalPoint());

            avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
            avgVerticalFocalDistanceError += verticalFocalDistanceError;
            avgSkewnessError += skewnessError;
            avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
            avgVerticalPrincipalPointError += verticalPrincipalPointError;

            if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                minHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                minVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError < minSkewnessError) {
                minSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                minHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                minVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                maxVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError > maxSkewnessError) {
                maxSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                maxVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            // check radial distortion
            final var distortion2 = calibrator.getDistortion();

            k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

            avgK1Error += k1Error;
            avgK2Error += k2Error;

            if (k1Error < minK1Error) {
                minK1Error = k1Error;
            }
            if (k2Error < minK2Error) {
                minK2Error = k2Error;
            }
            if (k1Error > maxK1Error) {
                maxK1Error = k1Error;
            }
            if (k2Error > maxK2Error) {
                maxK2Error = k2Error;
            }

            // check camera poses were not estimated (because distortion was not
            // estimated)
            var estimatedCams = 0;
            for (var i = 0; i < numSamples; i++) {
                if (samples.get(i).getHomography() != null) {
                    assertNotNull(samples.get(i).getCamera());
                    assertNotNull(samples.get(i).getCameraCenter());
                    assertNotNull(samples.get(i).getRotation());
                    if (samples.get(i).getCamera() != null) {
                        estimatedCams++;
                    }
                }
            }

            assertTrue(estimatedCams > 0);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);

        final var endTime = System.currentTimeMillis();

        avgHorizontalFocalDistanceError /= TIMES;
        avgVerticalFocalDistanceError /= TIMES;
        avgSkewnessError /= TIMES;
        avgHorizontalPrincipalPointError /= TIMES;
        avgVerticalPrincipalPointError /= TIMES;

        avgK1Error /= TIMES;
        avgK2Error /= TIMES;

        final var avgTimeSeconds = (double) (endTime - startTime) / (double) TIMES / (double) 1000;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "Circles pattern - With distortion and outliers avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg distortion K1 error: " + avgK1Error
                + " avg distortion K2 error: " + avgK2Error
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " min distortion K1 error: " + minK1Error
                + " min distortion K2 error: " + minK2Error
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError
                + " max distortion K1 error: " + maxK1Error
                + " max distortion K2 error: " + maxK2Error
                + " time: " + avgTimeSeconds + " seconds";
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    @Test
    void testCalibrateQRPatternDistortionAndOutliers() throws LockedException, CalibrationException, NotReadyException,
            NotSupportedException, DistortionException {

        final var startTime = System.currentTimeMillis();

        final var pattern = Pattern2D.create(Pattern2DType.QR);

        final var patternPoints = pattern.getIdealPoints();

        // assume that pattern points are located on a 3D plane
        // (for instance Z = 0), but can be really any plane
        final var points3D = new ArrayList<Point3D>();
        for (final var patternPoint : patternPoints) {
            points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(),
                    patternPoint.getInhomY(), 0.0, 1.0));
        }

        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var avgK1Error = 0.0;
        var avgK2Error = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var minK1Error = Double.MAX_VALUE;
        var minK2Error = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        var maxK1Error = -Double.MAX_VALUE;
        var maxK2Error = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        double k1Error;
        double k2Error;
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create distortion
            final var k1 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            var k2 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            // square k2 so that we ensure it is smaller than k1 (typically k1
            // is the dominant term)
            final var signk2 = Math.signum(k2);
            k2 = signk2 * k2 * k2;

            final var distortion = new RadialDistortion(k1, k2);
            distortion.setIntrinsic(intrinsic);

            // create samples (each sample has one pinhole camera associated and
            // its corresponding sampled markers)
            final var numSamples = randomizer.nextInt(MIN_NUM_SAMPLES, MAX_NUM_SAMPLES);
            final var samples = new ArrayList<CameraCalibratorSample>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            for (var i = 0; i < numSamples; i++) {
                // create random camera
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add outliers
                final var projectedPatternPointsWithError = new ArrayList<Point2D>();
                for (final var p : projectedPatternPoints) {
                    if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIERS) {
                        // outlier
                        final var errorX = errorRandomizer.nextDouble();
                        final var errorY = errorRandomizer.nextDouble();
                        projectedPatternPointsWithError.add(new HomogeneousPoint2D(p.getInhomX() + errorX,
                                p.getInhomY() + errorY, 1.0));
                    } else {
                        // inlier
                        projectedPatternPointsWithError.add(p);
                    }
                }

                // add random noise to projected points with a certain outlier
                // proportion

                samples.add(new CameraCalibratorSample(projectedPatternPointsWithError));
            }

            // distort projected pattern points using created distortion
            // (we modify the samples)
            // To avoid optimization exceptions while computing distortions,
            // we need first to normalize samples and then denormalize them
            CameraCalibratorSample sample;
            for (var i = 0; i < numSamples; i++) {
                sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
            calibrator.setListener(this);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(1e-6);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            assertEquals(0, calibrateStart);
            assertEquals(0, calibrateEnd);
            assertEquals(0, calibrateProgressChange);
            assertEquals(0, intrinsicParametersEstimationStarts);
            assertEquals(0, intrinsicParametersEstimationEnds);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);

            // calibrate
            calibrator.calibrate();

            assertEquals(1, calibrateStart);
            assertEquals(1, calibrateEnd);
            assertTrue(calibrateProgressChange >= 0);
            assertTrue(intrinsicParametersEstimationStarts > 0);
            assertTrue(intrinsicParametersEstimationEnds > 0);
            assertTrue(radialDistortionEstimationStarts > 0);
            assertTrue(radialDistortionEstimationEnds > 0);
            reset();

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getHomographyQualityScores());
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            assertEquals(0.0, intrinsic.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

            horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                    - intrinsic2.getVerticalPrincipalPoint());

            avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
            avgVerticalFocalDistanceError += verticalFocalDistanceError;
            avgSkewnessError += skewnessError;
            avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
            avgVerticalPrincipalPointError += verticalPrincipalPointError;

            if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                minHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                minVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError < minSkewnessError) {
                minSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                minHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                minVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                maxVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError > maxSkewnessError) {
                maxSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                maxVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            // check radial distortion
            final var distortion2 = calibrator.getDistortion();

            k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

            avgK1Error += k1Error;
            avgK2Error += k2Error;

            if (k1Error < minK1Error) {
                minK1Error = k1Error;
            }
            if (k2Error < minK2Error) {
                minK2Error = k2Error;
            }
            if (k1Error > maxK1Error) {
                maxK1Error = k1Error;
            }
            if (k2Error > maxK2Error) {
                maxK2Error = k2Error;
            }

            // check camera poses were not estimated (because distortion was not
            // estimated)
            var estimatedCams = 0;
            for (var i = 0; i < numSamples; i++) {
                if (samples.get(i).getHomography() != null) {
                    assertNotNull(samples.get(i).getCamera());
                    assertNotNull(samples.get(i).getCameraCenter());
                    assertNotNull(samples.get(i).getRotation());
                    if (samples.get(i).getCamera() != null) {
                        estimatedCams++;
                    }
                }
            }

            assertTrue(estimatedCams > 0);
        }

        final var endTime = System.currentTimeMillis();

        avgHorizontalFocalDistanceError /= TIMES;
        avgVerticalFocalDistanceError /= TIMES;
        avgSkewnessError /= TIMES;
        avgHorizontalPrincipalPointError /= TIMES;
        avgVerticalPrincipalPointError /= TIMES;

        avgK1Error /= TIMES;
        avgK2Error /= TIMES;

        final var avgTimeSeconds = (double) (endTime - startTime) / (double) TIMES / (double) 1000;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final String msg = "QR pattern - With distortion and outliers avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg distortion K1 error: " + avgK1Error
                + " avg distortion K2 error: " + avgK2Error
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " min distortion K1 error: " + minK1Error
                + " min distortion K2 error: " + minK2Error
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError
                + " max distortion K1 error: " + maxK1Error
                + " max distortion K2 error: " + maxK2Error
                + " time: " + avgTimeSeconds + " seconds";
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    @Test
    void testCalibrateMixedPatternDistortionAndOutliers() throws LockedException, CalibrationException,
            NotReadyException, NotSupportedException, DistortionException {

        final var startTime = System.currentTimeMillis();

        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var avgK1Error = 0.0;
        var avgK2Error = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var minK1Error = Double.MAX_VALUE;
        var minK2Error = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        var maxK1Error = -Double.MAX_VALUE;
        var maxK2Error = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        double k1Error;
        double k2Error;
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            // create distortion
            final var k1 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            var k2 = randomizer.nextDouble(MIN_DISTORTION_PARAM_VALUE, MAX_DISTORTION_PARAM_VALUE);
            // square k2 so that we ensure it is smaller than k1 (typically k1
            // is the dominant term)
            final var signk2 = Math.signum(k2);
            k2 = signk2 * k2 * k2;

            final var distortion = new RadialDistortion(k1, k2);
            distortion.setIntrinsic(intrinsic);

            // create samples (each sample has one pinhole camera associated and
            // its corresponding sampled markers)
            final var numSamples = randomizer.nextInt(MIN_NUM_SAMPLES, MAX_NUM_SAMPLES);
            final var samples = new ArrayList<CameraCalibratorSample>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            for (var i = 0; i < numSamples; i++) {
                // create random camera
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // chose random pattern
                final var patternPos = randomizer.nextInt(0, Pattern2DType.values().length);
                final var samplePattern = Pattern2D.create(Pattern2DType.values()[patternPos]);

                // build 3D points corresponding to sample pattern (assuming they
                // are in plane Z = 0)
                final var samplePatternPoints = samplePattern.getIdealPoints();
                final var points3D = new ArrayList<Point3D>();
                for (final var patternPoint : samplePatternPoints) {
                    points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                            1.0));
                }

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add outliers
                final var projectedPatternPointsWithError = new ArrayList<Point2D>();
                for (final var p : projectedPatternPoints) {
                    if (randomizer.nextInt(0, 100) < PERCENTAGE_OUTLIERS) {
                        // outlier
                        final var errorX = errorRandomizer.nextDouble();
                        final var errorY = errorRandomizer.nextDouble();
                        projectedPatternPointsWithError.add(new HomogeneousPoint2D(p.getInhomX() + errorX,
                                p.getInhomY() + errorY, 1.0));
                    } else {
                        // inlier
                        projectedPatternPointsWithError.add(p);
                    }
                }

                // add random noise to projected points with a certain outlier
                // proportion

                samples.add(new CameraCalibratorSample(samplePattern, projectedPatternPointsWithError));
            }

            // distort projected pattern points using created distortion
            // (we modify the samples)
            // To avoid optimization exceptions while computing distortions,
            // we need first to normalize samples and then denormalize them
            CameraCalibratorSample sample;
            for (var i = 0; i < numSamples; i++) {
                sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            final var pattern = Pattern2D.create(Pattern2DType.QR);

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
            calibrator.setLevenbergMarquardtMaxIters(FIT_MAX_ITERS);
            calibrator.setListener(this);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(1e-6);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            assertEquals(0, calibrateStart);
            assertEquals(0, calibrateEnd);
            assertEquals(0, calibrateProgressChange);
            assertEquals(0, intrinsicParametersEstimationStarts);
            assertEquals(0, intrinsicParametersEstimationEnds);
            assertEquals(0, radialDistortionEstimationStarts);
            assertEquals(0, radialDistortionEstimationEnds);

            // calibrate
            calibrator.calibrate();

            assertEquals(1, calibrateStart);
            assertEquals(1, calibrateEnd);
            assertTrue(calibrateProgressChange >= 0);
            assertTrue(intrinsicParametersEstimationStarts > 0);
            assertTrue(intrinsicParametersEstimationEnds > 0);
            assertTrue(radialDistortionEstimationStarts > 0);
            assertTrue(radialDistortionEstimationEnds > 0);
            reset();

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getHomographyQualityScores());
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            assertEquals(0.0, intrinsic.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

            horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                    - intrinsic2.getVerticalPrincipalPoint());

            avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
            avgVerticalFocalDistanceError += verticalFocalDistanceError;
            avgSkewnessError += skewnessError;
            avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
            avgVerticalPrincipalPointError += verticalPrincipalPointError;

            if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                minHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                minVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError < minSkewnessError) {
                minSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                minHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                minVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
            }
            if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                maxVerticalFocalDistanceError = verticalFocalDistanceError;
            }
            if (skewnessError > maxSkewnessError) {
                maxSkewnessError = skewnessError;
            }
            if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
            }
            if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                maxVerticalPrincipalPointError = verticalPrincipalPointError;
            }

            // check radial distortion
            final var distortion2 = calibrator.getDistortion();

            k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

            avgK1Error += k1Error;
            avgK2Error += k2Error;

            if (k1Error < minK1Error) {
                minK1Error = k1Error;
            }
            if (k2Error < minK2Error) {
                minK2Error = k2Error;
            }
            if (k1Error > maxK1Error) {
                maxK1Error = k1Error;
            }
            if (k2Error > maxK2Error) {
                maxK2Error = k2Error;
            }

            // check camera poses were not estimated (because distortion was not
            // estimated)
            var estimatedCams = 0;
            for (var i = 0; i < numSamples; i++) {
                if (samples.get(i).getHomography() != null) {
                    assertNotNull(samples.get(i).getCamera());
                    assertNotNull(samples.get(i).getCameraCenter());
                    assertNotNull(samples.get(i).getRotation());
                    if (samples.get(i).getCamera() != null) {
                        estimatedCams++;
                    }
                }
            }

            assertTrue(estimatedCams > 0);
        }

        final var endTime = System.currentTimeMillis();

        avgHorizontalFocalDistanceError /= TIMES;
        avgVerticalFocalDistanceError /= TIMES;
        avgSkewnessError /= TIMES;
        avgHorizontalPrincipalPointError /= TIMES;
        avgVerticalPrincipalPointError /= TIMES;

        avgK1Error /= TIMES;
        avgK2Error /= TIMES;

        final var avgTimeSeconds = (double) (endTime - startTime) / (double) TIMES / (double) 1000;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "Mixed pattern - With distortion and outliers avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg distortion K1 error: " + avgK1Error
                + " avg distortion K2 error: " + avgK2Error
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " min distortion K1 error: " + minK1Error
                + " min distortion K2 error: " + minK2Error
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError
                + " max distortion K1 error: " + maxK1Error
                + " max distortion K2 error: " + maxK2Error
                + " time: " + avgTimeSeconds + " seconds";
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    @Test
    void testCalibrateRealData() throws LockedException, CalibrationException, NotReadyException {
        // For a QR pattern, assuming zero skewness, equal focal lengths and
        // principal point at origin on a nexus 5 device
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        
        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 774.5, 1084.5 | 6.5, -60.5
        Point[1] = 791.5, 840.0 | 23.5, 184.0
        Point[2] = 1037.5, 854.0 | 269.5, 170.0
        Point[3] = 999.0, 1074.0 | 231.0, -50.0        
        */
        final var sampledPoints1 = new ArrayList<Point2D>();
        sampledPoints1.add(new InhomogeneousPoint2D(6.5, -60.5));
        sampledPoints1.add(new InhomogeneousPoint2D(23.5, 184.0));
        sampledPoints1.add(new InhomogeneousPoint2D(269.5, 170.0));
        sampledPoints1.add(new InhomogeneousPoint2D(231.0, -50.0));
        
        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 382.5, 701.5 | -385.5, 322.5
        Point[1] = 351.0, 473.5 | -417.0, 550.5
        Point[2] = 585.0, 451.5 | -183.0, 572.5
        Point[3] = 592.0, 653.5 | -176.0, 370.5
        */
        final var sampledPoints2 = new ArrayList<Point2D>();
        sampledPoints2.add(new InhomogeneousPoint2D(-385.5, 322.5));
        sampledPoints2.add(new InhomogeneousPoint2D(-417.0, 550.5));
        sampledPoints2.add(new InhomogeneousPoint2D(-183.0, 572.5));
        sampledPoints2.add(new InhomogeneousPoint2D(-176.0, 370.5));

        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 988.0, 486.5 | 220.0, 537.5
        Point[1] = 1028.5, 278.5 | 260.5, 745.5
        Point[2] = 1241.0, 316.5 | 473.0, 707.5
        Point[3] = 1185.5, 498.5 | 417.5, 525.5
        */
        final var sampledPoints3 = new ArrayList<Point2D>();
        sampledPoints3.add(new InhomogeneousPoint2D(220.0, 537.5));
        sampledPoints3.add(new InhomogeneousPoint2D(260.5, 745.5));
        sampledPoints3.add(new InhomogeneousPoint2D(473.0, 707.5));
        sampledPoints3.add(new InhomogeneousPoint2D(417.5, 525.5));
        
        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 576.0, 1404.4166 | -192.0, -380.4166259765625
        Point[1] = 544.5, 1151.5 | -223.5, -127.5
        Point[2] = 792.0, 1117.5 | 24.0, -93.5
        Point[3] = 798.5, 1347.0 | 30.5, -323.0
        */
        final var sampledPoints4 = new ArrayList<Point2D>();
        sampledPoints4.add(new InhomogeneousPoint2D(-192.0, -380.4166259765625));
        sampledPoints4.add(new InhomogeneousPoint2D(-223.5, -127.5));
        sampledPoints4.add(new InhomogeneousPoint2D(24.0, -93.5));
        sampledPoints4.add(new InhomogeneousPoint2D(30.5, -323.0));

        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 913.5, 1596.0 | 145.5, -572.0
        Point[1] = 939.5, 1360.7 | 171.5, -336.699951171875
        Point[2] = 1170.5, 1391.0 | 402.5, -367.0
        Point[3] = 1126.5, 1600.5 | 358.5, -576.5 
        */
        final var sampledPoints5 = new ArrayList<Point2D>();
        sampledPoints5.add(new InhomogeneousPoint2D(145.5, -572.0));
        sampledPoints5.add(new InhomogeneousPoint2D(171.5, -336.699951171875));
        sampledPoints5.add(new InhomogeneousPoint2D(402.5, -367.0));
        sampledPoints5.add(new InhomogeneousPoint2D(358.5, -576.5));

        // create samples for each set of sampled QR points
        final var samples = new ArrayList<CameraCalibratorSample>();
        final CameraCalibratorSample sample1 = new CameraCalibratorSample(pattern, sampledPoints1);
        final CameraCalibratorSample sample2 = new CameraCalibratorSample(pattern, sampledPoints2);
        final CameraCalibratorSample sample3 = new CameraCalibratorSample(pattern, sampledPoints3);
        final CameraCalibratorSample sample4 = new CameraCalibratorSample(pattern, sampledPoints4);
        final CameraCalibratorSample sample5 = new CameraCalibratorSample(pattern, sampledPoints5);

        samples.add(sample1);
        samples.add(sample2);
        samples.add(sample3);
        samples.add(sample4);
        samples.add(sample5);

        // create calibrator
        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
        calibrator.setListener(this);
        calibrator.setEstimateRadialDistortion(true);
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setIACEstimatorThreshold(REAL_IAC_THRESHOLD);
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);

        // check correctness
        assertTrue(calibrator.isReady());
        assertFalse(calibrator.isLocked());

        assertEquals(0, calibrateStart);
        assertEquals(0, calibrateEnd);
        assertEquals(0, calibrateProgressChange);
        assertEquals(0, intrinsicParametersEstimationStarts);
        assertEquals(0, intrinsicParametersEstimationEnds);
        assertEquals(0, radialDistortionEstimationStarts);
        assertEquals(0, radialDistortionEstimationEnds);

        // calibrate
        calibrator.calibrate();

        assertEquals(1, calibrateStart);
        assertEquals(1, calibrateEnd);
        assertTrue(calibrateProgressChange >= 0);
        assertTrue(intrinsicParametersEstimationStarts > 0);
        assertTrue(intrinsicParametersEstimationEnds > 0);
        assertTrue(radialDistortionEstimationStarts > 0);
        assertTrue(radialDistortionEstimationEnds > 0);
        reset();

        // check correctness
        assertFalse(calibrator.isLocked());

        // check intrinsic parameters
        assertNotNull(calibrator.getHomographyQualityScores());
        assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
        assertNotNull(calibrator.getEstimatedIntrinsicParameters());
        final var intrinsic = calibrator.getEstimatedIntrinsicParameters();

        final var horizontalFocalLength = intrinsic.getHorizontalFocalLength();
        final var verticalFocalLength = intrinsic.getVerticalFocalLength();
        final var skewness = intrinsic.getSkewness();
        final var horizontalPrincipalPoint = intrinsic.getHorizontalPrincipalPoint();
        final var verticalPrincipalPoint = intrinsic.getVerticalPrincipalPoint();
        assertTrue(horizontalFocalLength > 0);
        assertTrue(verticalFocalLength > 0);
        assertEquals(horizontalFocalLength, verticalFocalLength, ABSOLUTE_ERROR);
        assertEquals(0.0, skewness, 0.0);
        assertEquals(0.0, horizontalPrincipalPoint, 0.0);
        assertEquals(0.0, verticalPrincipalPoint, 0.0);

        // check distortion
        final var distortion = calibrator.getDistortion();

        final var k1 = distortion.getK1();
        final var k2 = distortion.getK2();

        final String msg = "Real data - focal length: " + horizontalFocalLength + "Distortion K1: " + k1 + " K2: " + k2;
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    @Test
    void testEstimateRadialDistortionWhenSomeMarkersAreTransformedToInfinity() throws Exception {
        // homography of a camera rotated around the y axis. Markers having x = 4 are transformed to infinity
        final var t = new Matrix(3, 3);
        t.setSubmatrix(0, 0, 2, 2, new double[]{
                0.8 / 0.6, 0.0, -1.0,
                0.0, 1.0 / 0.6, 0.0,
                -1.0, 0.0, 4.0}, false);
        final var homography = new ProjectiveTransformation2D(t);
        final var expectedDistortion = new RadialDistortion(1e-3, 1e-6);

        final var idealMarkers = new ArrayList<Point2D>();
        final var sampledMarkers = new ArrayList<Point2D>();
        var numInfinite = 0;
        for (var x = 0; x <= 4; x++) {
            for (var y = 0; y <= 4; y++) {
                final var idealMarker = new InhomogeneousPoint2D(x, y);
                final var undistorted = homography.transformAndReturnNew(idealMarker);
                final var sampled = Point2D.create();
                if (Double.isFinite(undistorted.getInhomX())) {
                    expectedDistortion.distort(undistorted, sampled);
                } else {
                    numInfinite++;
                }
                idealMarkers.add(idealMarker);
                sampledMarkers.add(sampled);
            }
        }
        assertEquals(5, numInfinite);

        // camera equivalent to the homography for markers in the plane z = 0
        final var cameraMatrix = new Matrix(3, 4);
        cameraMatrix.setSubmatrix(0, 0, 2, 3, new double[]{
                0.8 / 0.6, 0.0, 1.0, -1.0,
                0.0, 1.0 / 0.6, 0.0, 0.0,
                -1.0, 0.0, 0.8 / 0.6, 4.0}, false);
        final var exactCamera = new PinholeCamera(cameraMatrix);

        final var sample = new CameraCalibratorSample(sampledMarkers) {
            @Override
            public PinholeCamera getCamera() {
                // rounding errors of the estimated camera would move markers away from infinity. A copy is returned
                // so that updating the camera from the parameters does not alter the exact one
                return new PinholeCamera(exactCamera);
            }
        };
        sample.setHomography(homography);

        final var calibrator = new ErrorOptimizationCameraCalibrator();
        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);
        calibrator.samples = List.of(sample);
        calibrator.intrinsic = new PinholeCameraIntrinsicParameters(1.0, 1.0, 0.0, 0.0, 0.0);

        // markers at infinity are ignored
        final var error = calibrator.estimateRadialDistortion(idealMarkers);

        assertEquals(0.0, error, ABSOLUTE_ERROR);
        assertEquals(expectedDistortion.getK1(), calibrator.getDistortion().getK1(), ABSOLUTE_ERROR);
        assertEquals(expectedDistortion.getK2(), calibrator.getDistortion().getK2(), ABSOLUTE_ERROR);

        // evaluator of the function to be fitted also ignores markers at infinity
        final var numMarkers = idealMarkers.size();
        final var y = new Matrix(numMarkers, 2);
        for (var i = 0; i < numMarkers; i++) {
            y.setElementAt(i, 0, sampledMarkers.get(i).getInhomX());
            y.setElementAt(i, 1, sampledMarkers.get(i).getInhomY());
        }
        final var evaluator = calibrator.createEvaluator(1, y);
        final var params = evaluator.createInitialParametersArray();
        for (var i = 0; i < numMarkers; i++) {
            final var idealMarker = idealMarkers.get(i);
            final var result = new double[2];
            final var jacobian = new Matrix(2, params.length);
            jacobian.initialize(1.0);
            evaluator.evaluate(i, new double[]{idealMarker.getInhomX(), idealMarker.getInhomY()}, result, params,
                    jacobian);

            assertEquals(y.getElementAt(i, 0), result[0], ABSOLUTE_ERROR);
            assertEquals(y.getElementAt(i, 1), result[1], ABSOLUTE_ERROR);
            final var isInfinite = idealMarker.getInhomX() == 4.0;
            assertEquals(isInfinite, Arrays.stream(jacobian.getBuffer()).allMatch(value -> value == 0.0));
        }
    }

    @Test
    void testParamsRoundTrip() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();

        final var evaluator = calibrator.createEvaluator(numViews, new Matrix(1, 2));
        final var params = evaluator.createInitialParametersArray();
        // 5 intrinsic parameters, 2 radial distortion parameters and 6 parameters per view
        assertEquals(5 + 2 + 6 * numViews, params.length);

        // makes one of the views have an identity rotation
        calibrator.samples.get(0).setRotation(new Quaternion());
        calibrator.paramsFromData(params);
        assertArrayEquals(new double[]{0.0, 0.0, 0.0}, Arrays.copyOfRange(params, 7, 10), 0.0);

        // keeps expected values
        final var expectedIntrinsic = new PinholeCameraIntrinsicParameters(calibrator.intrinsic);
        final var expectedKParams = calibrator.distortion.getKParams().clone();
        final var expectedRotations = new ArrayList<Matrix>();
        final var expectedCenters = new ArrayList<Point3D>();
        for (final var sample : calibrator.samples) {
            expectedRotations.add(sample.getRotation().asInhomogeneousMatrix());
            expectedCenters.add(new InhomogeneousPoint3D(sample.getCameraCenter()));
        }

        // corrupts data
        calibrator.intrinsic.setHorizontalFocalLength(1.0);
        calibrator.intrinsic.setVerticalFocalLength(2.0);
        calibrator.intrinsic.setSkewness(3.0);
        calibrator.intrinsic.setHorizontalPrincipalPoint(4.0);
        calibrator.intrinsic.setVerticalPrincipalPoint(5.0);
        Arrays.fill(calibrator.distortion.getKParams(), 0.0);
        for (final var sample : calibrator.samples) {
            sample.setRotation(new AxisRotation3D(0.3, 0.2, 0.1, 1.0));
            sample.getCameraCenter().setInhomogeneousCoordinates(7.0, 8.0, 9.0);
        }

        calibrator.dataFromParams(params);

        assertEquals(expectedIntrinsic.getHorizontalFocalLength(), calibrator.intrinsic.getHorizontalFocalLength(),
                ABSOLUTE_ERROR);
        assertEquals(expectedIntrinsic.getVerticalFocalLength(), calibrator.intrinsic.getVerticalFocalLength(),
                ABSOLUTE_ERROR);
        assertEquals(expectedIntrinsic.getSkewness(), calibrator.intrinsic.getSkewness(), ABSOLUTE_ERROR);
        assertEquals(expectedIntrinsic.getHorizontalPrincipalPoint(),
                calibrator.intrinsic.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
        assertEquals(expectedIntrinsic.getVerticalPrincipalPoint(), calibrator.intrinsic.getVerticalPrincipalPoint(),
                ABSOLUTE_ERROR);
        assertArrayEquals(expectedKParams, calibrator.distortion.getKParams(), ABSOLUTE_ERROR);

        // distortion remains consistent with the intrinsic parameters
        assertEquals(expectedIntrinsic.getHorizontalFocalLength(), calibrator.distortion.getHorizontalFocalLength(),
                ABSOLUTE_ERROR);
        assertEquals(expectedIntrinsic.getVerticalFocalLength(), calibrator.distortion.getVerticalFocalLength(),
                ABSOLUTE_ERROR);
        assertEquals(expectedIntrinsic.getSkewness(), calibrator.distortion.getSkew(), ABSOLUTE_ERROR);

        for (var i = 0; i < numViews; i++) {
            final var sample = calibrator.samples.get(i);
            assertTrue(sample.getRotation().asInhomogeneousMatrix().equals(expectedRotations.get(i), ABSOLUTE_ERROR));
            assertTrue(sample.getCameraCenter().equals(expectedCenters.get(i), ABSOLUTE_ERROR));
            assertTrue(sample.getCamera().getInternalMatrix().getBuffer().length > 0);
        }

        // identity rotation does not produce NaN values
        final var identity = (Quaternion) calibrator.samples.get(0).getRotation();
        assertEquals(1.0, identity.getA(), ABSOLUTE_ERROR);
        assertEquals(0.0, identity.getB(), ABSOLUTE_ERROR);
        assertEquals(0.0, identity.getC(), ABSOLUTE_ERROR);
        assertEquals(0.0, identity.getD(), ABSOLUTE_ERROR);
    }

    @Test
    void testJacobianMatchesFullFiniteDifferences() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();
        final var idealMarkers = createIdealMarkers();
        final var markersPerView = idealMarkers.size();

        final var indexToView = new int[numViews * markersPerView];
        for (var i = 0; i < indexToView.length; i++) {
            indexToView[i] = i / markersPerView;
        }
        calibrator.setIndexToView(indexToView);

        final var evaluator = calibrator.createEvaluator(numViews, new Matrix(indexToView.length, 2));
        final var params = evaluator.createInitialParametersArray();
        final var numParams = params.length;
        final var commonParams = 5 + 2;

        for (final var i : new int[]{0, 3, markersPerView + 5, 2 * markersPerView + 7}) {
            final var marker = idealMarkers.get(i % markersPerView);
            final var point = new double[]{marker.getInhomX(), marker.getInhomY()};

            final var result = new double[2];
            final var jacobian = new Matrix(2, numParams);
            jacobian.initialize(1.0);
            evaluator.evaluate(i, point, result, params.clone(), jacobian);

            final var view = indexToView[i];
            final var viewStart = commonParams + 6 * view;
            for (var j = 0; j < numParams; j++) {
                // central differences over all parameters
                final var h = 1e-5 * Math.max(1.0, Math.abs(params[j]));
                final var plus = params.clone();
                plus[j] += h;
                final var minus = params.clone();
                minus[j] -= h;
                final var resultPlus = new double[2];
                final var resultMinus = new double[2];
                final var tmp = new Matrix(2, numParams);
                evaluator.evaluate(i, point, resultPlus, plus, tmp);
                evaluator.evaluate(i, point, resultMinus, minus, tmp);

                final var dependsOnParam = j < commonParams || j >= viewStart && j < viewStart + 6;
                for (var row = 0; row < 2; row++) {
                    final var expected = dependsOnParam ? (resultPlus[row] - resultMinus[row]) / (2.0 * h) : 0.0;
                    final var actual = jacobian.getElementAt(row, j);
                    if (!dependsOnParam) {
                        assertEquals(0.0, actual, 0.0);
                        assertEquals(0.0, (resultPlus[row] - resultMinus[row]), 1e-9);
                    }
                    // forward differences with a relative step have limited precision for parameters close to zero
                    assertEquals(expected, actual, 1e-2 * Math.max(1.0, Math.abs(expected)));
                }
            }
        }
    }

    @Test
    void testFitIsRunAndImprovesReprojectionError() throws Exception {
        // the seed of the robust estimators is fixed so that the initial estimate, and thus the whole calibration, is
        // reproducible; it is one for which the fit converges well before the iteration limit
        // (about 100 to 150 passes of the 1000 allowed in the first two tests), so that small floating-point
        // differences between platforms do not change the outcome
        final var simulation = new CalibrationSimulation(1, 12, 0.5);
        final var calibrator = simulation.createCalibrator();
        calibrator.setSeed(ESTIMATOR_SEED);
        calibrator.calibrate();
        assertTrue(calibrator.getFittedReprojectionError() <= calibrator.getInitialReprojectionError());

        final var initialError = calibrator.getInitialReprojectionError();
        final var fittedError = calibrator.getFittedReprojectionError();
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO,
                "Fit: initial error {0} fitted error {1} converged {2} passes {3}",
                new Object[]{initialError, fittedError, calibrator.isFitConverged(), calibrator.getFitPasses()});

        assertTrue(calibrator.isFitConverged());
        assertTrue(fittedError < initialError);
        // noise has a standard deviation of 0.5 pixels, so the error cannot be much smaller than that
        assertTrue(fittedError < 1.0);

        final var intrinsic = calibrator.getEstimatedIntrinsicParameters();
        final var distortion = calibrator.getDistortion();
        assertNotNull(simulation.initialIntrinsic);
        // fitted parameters are close to the truth (initial estimates are random because they come from robust
        // estimators, so they are only logged)
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO,
                "Initial focal length {0} k1 {1}; fitted focal length {2} k1 {3}",
                new Object[]{simulation.initialIntrinsic.getHorizontalFocalLength(), simulation.initialK1,
                        intrinsic.getHorizontalFocalLength(), distortion.getK1()});
        assertEquals(CalibrationSimulation.FOCAL_LENGTH, intrinsic.getHorizontalFocalLength(), 0.05 * CalibrationSimulation.FOCAL_LENGTH);
        assertEquals(CalibrationSimulation.PRINCIPAL_POINT_X, intrinsic.getHorizontalPrincipalPoint(), 20.0);
        assertEquals(CalibrationSimulation.PRINCIPAL_POINT_Y, intrinsic.getVerticalPrincipalPoint(), 20.0);
        assertEquals(CalibrationSimulation.K1, distortion.getK1(), 0.05);

        // distortion is consistent with the fitted intrinsic parameters
        assertEquals(intrinsic.getHorizontalFocalLength(), distortion.getHorizontalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalFocalLength(), distortion.getVerticalFocalLength(), ABSOLUTE_ERROR);
    }

    @Test
    void testFitConvergesFromPerturbedGroundTruth() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();
        final var idealMarkers = createIdealMarkers();
        final var markersPerView = idealMarkers.size();
        final var numPoints = numViews * markersPerView;

        final var indexToView = new int[numPoints];
        final var x = new Matrix(numPoints, 2);
        final var y = new Matrix(numPoints, 2);
        for (var i = 0; i < numPoints; i++) {
            indexToView[i] = i / markersPerView;
            final var marker = idealMarkers.get(i % markersPerView);
            x.setElementAt(i, 0, marker.getInhomX());
            x.setElementAt(i, 1, marker.getInhomY());
            final var sampled = calibrator.samples.get(indexToView[i]).getSampledMarkers().get(i % markersPerView);
            y.setElementAt(i, 0, sampled.getInhomX());
            y.setElementAt(i, 1, sampled.getInhomY());
        }
        calibrator.setIndexToView(indexToView);

        final var evaluator = calibrator.createEvaluator(numViews, y);
        final var params = evaluator.createInitialParametersArray();
        final var truth = params.clone();

        // perturbs ground truth: intrinsic parameters, distortion, rotation vectors and centers
        params[0] *= 1.01;
        params[1] *= 0.99;
        params[2] += 0.1;
        params[3] += 2.0;
        params[4] -= 2.0;
        params[5] += 1e-3;
        params[6] -= 1e-3;
        for (var v = 0; v < numViews; v++) {
            final var pos = 7 + 6 * v;
            for (var k = 0; k < 3; k++) {
                params[pos + k] += 0.01;
                params[pos + 3 + k] += 0.01;
            }
        }
        final var perturbed = params.clone();

        final var fitter = new LevenbergMarquardtMultiVariateFitter(evaluator, x, y, 1.0);
        fitter.setItmax(1000);
        fitter.setTol(1e-12);
        fitter.fit();

        final var fitted = fitter.getA();
        // fitted parameters are closer to the truth than the perturbed ones
        var perturbedDistance = 0.0;
        var fittedDistance = 0.0;
        for (var j = 0; j < truth.length; j++) {
            perturbedDistance += Math.abs(perturbed[j] - truth[j]);
            fittedDistance += Math.abs(fitted[j] - truth[j]);
        }
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO,
                "Perturbed distance {0} fitted distance {1}", new Object[]{perturbedDistance, fittedDistance});
        assertTrue(fittedDistance < perturbedDistance);

        // the model is recovered, which means that fitted function reproduces the sampled markers
        calibrator.dataFromParams(fitted);
        assertEquals(truth[0], fitted[0], 1e-2 * truth[0]);
        assertEquals(truth[1], fitted[1], 1e-2 * truth[1]);
        assertEquals(truth[3], fitted[3], 1.0);
        assertEquals(truth[4], fitted[4], 1.0);
        final var point = new double[2];
        final var result = new double[2];
        final var jacobian = new Matrix(2, truth.length);
        for (var i = 0; i < numPoints; i++) {
            point[0] = x.getElementAt(i, 0);
            point[1] = x.getElementAt(i, 1);
            evaluator.evaluate(i, point, result, fitted, jacobian);
            assertEquals(y.getElementAt(i, 0), result[0], 1e-2);
            assertEquals(y.getElementAt(i, 1), result[1], 1e-2);
        }
    }

    @Test
    void testFitNotConvergedKeepsBestEstimate() throws Exception {
        final var simulation = new CalibrationSimulation(2, 12, 0.5);
        final var calibrator = simulation.createCalibrator();
        calibrator.setLevenbergMarquardtMaxIters(1);
        calibrator.setLevenbergMarquardtTolerance(1e-30);

        // does not throw
        calibrator.calibrate();

        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO,
                "Not converged: initial error {0} kept error {1} converged {2}",
                new Object[]{calibrator.getInitialReprojectionError(), calibrator.getFittedReprojectionError(),
                        calibrator.isFitConverged()});
        assertFalse(calibrator.isFitConverged());
        assertTrue(calibrator.getFittedReprojectionError() <= calibrator.getInitialReprojectionError());
        assertNotNull(calibrator.getDistortion());
        assertNotNull(calibrator.getEstimatedIntrinsicParameters());
        for (final var sample : calibrator.getSamples()) {
            assertNotNull(sample.getCamera());
        }

        // a fresh calibration with default settings also keeps the best estimate. Convergence is not asserted
        // because it depends on the randomized initial estimate
        calibrator.setLevenbergMarquardtMaxIters(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS);
        calibrator.setLevenbergMarquardtTolerance(ErrorOptimizationCameraCalibrator
                .DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE);
        calibrator.calibrate();
        assertTrue(calibrator.getFittedReprojectionError() <= calibrator.getInitialReprojectionError());
    }

    @Test
    void testFitIgnoresNonFiniteSampledMarkers() throws Exception {
        final var simulation = new CalibrationSimulation(4, 12, 0.5);
        // a marker that could not be detected
        simulation.samples.get(0).getSampledMarkers().set(3, new InhomogeneousPoint2D(Double.NaN, Double.NaN));
        final var calibrator = simulation.createCalibrator();

        calibrator.calibrate();

        final var initialError = calibrator.getInitialReprojectionError();
        final var fittedError = calibrator.getFittedReprojectionError();
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO,
                "Non-finite marker: initial error {0} fitted error {1} converged {2}",
                new Object[]{initialError, fittedError, calibrator.isFitConverged()});
        // the fit is not disabled by the marker: errors are finite and the fit improves the initial estimate
        assertTrue(Double.isFinite(initialError));
        assertTrue(Double.isFinite(fittedError));
        assertTrue(fittedError < initialError);
    }

    @Test
    void testFitIgnoresOutliers() throws Exception {
        // the seed of the robust estimators is fixed so that the initial estimate, and thus the whole calibration, is
        // reproducible; it is one for which the fit converges well before the iteration limit
        // (about 100 to 150 passes of the 1000 allowed in the first two tests), so that small floating-point
        // differences between platforms do not change the outcome
        final var simulation = new CalibrationSimulation(5, 12, 0.5);
        // displaces a couple of markers of each view by 100 pixels
        for (final var sample : simulation.samples) {
            final var markers = sample.getSampledMarkers();
            for (final var pos : new int[]{1, 7}) {
                final var marker = markers.get(pos);
                markers.set(pos, new InhomogeneousPoint2D(marker.getInhomX() + 100.0,
                        marker.getInhomY() - 100.0));
            }
        }
        final var calibrator = simulation.createCalibrator();
        calibrator.setSeed(ESTIMATOR_SEED);
        calibrator.calibrate();

        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO,
                "Outliers: initial error {0} fitted error {1} converged {2} focal length {3} passes {4}",
                new Object[]{calibrator.getInitialReprojectionError(), calibrator.getFittedReprojectionError(),
                        calibrator.isFitConverged(),
                        calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength(),
                        calibrator.getFitPasses()});
        assertTrue(calibrator.isFitConverged());
        // outliers are left out of the final fit, so its error is the one of the noise (0.5 pixels)
        assertTrue(calibrator.getFittedReprojectionError() < 1.0);
        assertEquals(CalibrationSimulation.FOCAL_LENGTH, calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength(),
                0.05 * CalibrationSimulation.FOCAL_LENGTH);
    }

    @Test
    void testFallbackComparesSumOfSquaredDistances() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();
        final var idealMarkers = createIdealMarkers();
        final var markersPerView = idealMarkers.size();
        final var numPoints = numViews * markersPerView;

        final var indexToView = new int[numPoints];
        final var x = new Matrix(numPoints, 2);
        final var y = new Matrix(numPoints, 2);
        for (var i = 0; i < numPoints; i++) {
            indexToView[i] = i / markersPerView;
            final var marker = idealMarkers.get(i % markersPerView);
            x.setElementAt(i, 0, marker.getInhomX());
            x.setElementAt(i, 1, marker.getInhomY());
            final var sampled = calibrator.samples.get(indexToView[i]).getSampledMarkers().get(i % markersPerView);
            y.setElementAt(i, 0, sampled.getInhomX());
            y.setElementAt(i, 1, sampled.getInhomY());
        }
        calibrator.setIndexToView(indexToView);

        // perturbs ground truth
        final var params = calibrator.createEvaluator(numViews, y).createInitialParametersArray().clone();
        params[0] *= 1.01;
        params[1] *= 0.99;
        params[3] += 2.0;
        params[4] -= 2.0;
        for (var v = 0; v < numViews; v++) {
            final var pos = 7 + 6 * v;
            for (var k = 0; k < 3; k++) {
                params[pos + k] += 0.01;
                params[pos + 3 + k] += 0.01;
            }
        }
        calibrator.dataFromParams(params);
        final var perturbedCost = calibrator.computeSquaredReprojectionError(idealMarkers);
        assertTrue(perturbedCost > 0.0);

        // a converged fit lowers the sum of squares and its result is kept
        final var converging = calibrator.createEvaluator(numViews, y);
        assertTrue(calibrator.fit(converging, x, y, idealMarkers));
        final var fittedCost = calibrator.computeSquaredReprojectionError(idealMarkers);
        assertTrue(fittedCost < perturbedCost);

        // a fit that does not converge keeps the state having the lowest sum of squares, which is never worse than
        // the initial one
        calibrator.dataFromParams(params);
        calibrator.setLevenbergMarquardtMaxIters(2);
        final var limited = calibrator.createEvaluator(numViews, y);
        assertFalse(calibrator.fit(limited, x, y, idealMarkers));
        assertTrue(calibrator.computeSquaredReprojectionError(idealMarkers) <= perturbedCost);
    }

    @Test
    void testFallbackKeepsFitWithHigherMeanDistanceAndLowerSumOfSquares() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();
        final var idealMarkers = createIdealMarkers();
        final var markersPerView = idealMarkers.size();
        final var numPoints = numViews * markersPerView;

        // a single marker far from its true position: the initial (true) parameters have a zero error for every
        // other marker, which is the lowest possible mean distance, but not the lowest sum of squares
        final var displaced = calibrator.samples.get(0).getSampledMarkers().get(0);
        displaced.setInhomogeneousCoordinates(displaced.getInhomX() + 30.0, displaced.getInhomY() + 30.0);

        final var indexToView = new int[numPoints];
        final var x = new Matrix(numPoints, 2);
        final var y = new Matrix(numPoints, 2);
        for (var i = 0; i < numPoints; i++) {
            indexToView[i] = i / markersPerView;
            final var marker = idealMarkers.get(i % markersPerView);
            x.setElementAt(i, 0, marker.getInhomX());
            x.setElementAt(i, 1, marker.getInhomY());
            final var sampled = calibrator.samples.get(indexToView[i]).getSampledMarkers().get(i % markersPerView);
            y.setElementAt(i, 0, sampled.getInhomX());
            y.setElementAt(i, 1, sampled.getInhomY());
        }
        calibrator.setIndexToView(indexToView);

        final var evaluator = calibrator.createEvaluator(numViews, y);
        final var startParams = evaluator.createInitialParametersArray().clone();
        final var startMean = calibrator.computeReprojectionError(idealMarkers);
        final var startCost = calibrator.computeSquaredReprojectionError(idealMarkers);

        assertTrue(calibrator.fit(evaluator, x, y, idealMarkers));

        // least squares spread the error of the displaced marker over the other ones: the sum of squares (what
        // the solver minimizes) is lower, but the mean distance is higher. The fit must be kept anyway; comparing
        // mean distances would have discarded it and restored the initial parameters
        final var fittedMean = calibrator.computeReprojectionError(idealMarkers);
        final var fittedCost = calibrator.computeSquaredReprojectionError(idealMarkers);
        assertTrue(fittedCost < startCost);
        assertTrue(fittedMean > startMean);

        final var fittedParams = new double[startParams.length];
        calibrator.paramsFromData(fittedParams);
        assertFalse(Arrays.equals(startParams, fittedParams));
    }

    @Test
    void testFittingProgressAdvancesBeforeConvergence() throws Exception {
        // the seed of the robust estimators is fixed so that the initial estimate, and thus the whole calibration, is
        // reproducible; it is one for which the fit converges well before the iteration limit
        // (about 100 to 150 passes of the 1000 allowed in the first two tests), so that small floating-point
        // differences between platforms do not change the outcome
        final var simulation = new CalibrationSimulation(5, 12, 0.5);
        final var calibrator = simulation.createCalibrator();
        calibrator.setSeed(ESTIMATOR_SEED);
        calibrator.setProgressDelta(0.001f);

        final var progresses = new ArrayList<Float>();
        final var intrinsicStageEnded = new boolean[1];
        calibrator.setListener(new CameraCalibratorListener() {
            @Override
            public void onCalibrateStart(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onCalibrateEnd(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onCalibrateProgressChange(final CameraCalibrator calibrator, final float progress) {
                if (intrinsicStageEnded[0]) {
                    progresses.add(progress);
                }
            }

            @Override
            public void onIntrinsicParametersEstimationStarts(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onIntrinsicParametersEstimationEnds(final CameraCalibrator calibrator,
                                                            final PinholeCameraIntrinsicParameters intrinsic) {
                intrinsicStageEnded[0] = true;
            }

            @Override
            public void onRadialDistortionEstimationStarts(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onRadialDistortionEstimationEnds(final CameraCalibrator calibrator,
                                                         final RadialDistortion distortion) {
                // no action needed
            }
        });

        calibrator.calibrate();
        final var fitProgresses = progresses;
        // a fit that stops early (not converged) cannot show steady progress
        assertTrue(calibrator.isFitConverged());

        final var lower = 2.0f / 3.0f;
        final var distinct = new java.util.TreeSet<Float>();
        var lastBeforeEnd = Float.NaN;
        for (final var progress : fitProgresses) {
            if (progress > lower && progress < 1.0f) {
                distinct.add(progress);
                lastBeforeEnd = progress;
            }
        }
        assertTrue(distinct.size() >= 5);
        // the closing jump to 1.0 is at most half of the fitting stage
        assertTrue(lastBeforeEnd >= lower + 0.5f * (1.0f / 3.0f));
        // progress is only notified when it grows more than the progress delta (0.001 here), so the closing 1.0 is
        // not notified when the last notification of the fit is already that close to it
        assertTrue(Collections.max(fitProgresses) >= 1.0f - 2.0f * 0.001f);
    }

    @Test
    void testFittingProgressIsNotified() throws Exception {
        final var simulation = new CalibrationSimulation(3, 12, 0.5);
        final var calibrator = simulation.createCalibrator();
        calibrator.setProgressDelta(0.01f);
        calibrator.setLevenbergMarquardtMaxIters(50);

        final var progresses = new ArrayList<Float>();
        final var intrinsicStageEnded = new boolean[1];
        final var progressDuringFit = new ArrayList<Float>();
        calibrator.setListener(new CameraCalibratorListener() {
            @Override
            public void onCalibrateStart(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onCalibrateEnd(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onCalibrateProgressChange(final CameraCalibrator calibrator, final float progress) {
                progresses.add(progress);
                if (intrinsicStageEnded[0]) {
                    progressDuringFit.add(progress);
                }
            }

            @Override
            public void onIntrinsicParametersEstimationStarts(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onIntrinsicParametersEstimationEnds(final CameraCalibrator calibrator,
                                                            final PinholeCameraIntrinsicParameters intrinsic) {
                intrinsicStageEnded[0] = true;
            }

            @Override
            public void onRadialDistortionEstimationStarts(final CameraCalibrator calibrator) {
                // no action needed
            }

            @Override
            public void onRadialDistortionEstimationEnds(final CameraCalibrator calibrator,
                                                         final RadialDistortion distortion) {
                // no action needed
            }
        });

        calibrator.calibrate();

        assertFalse(progresses.isEmpty());
        for (var i = 1; i < progresses.size(); i++) {
            assertTrue(progresses.get(i) >= progresses.get(i - 1));
        }
        // intrinsic and distortion stages contribute at most 2/3 of the progress, so anything above it was reported by
        // the fitting stage
        assertFalse(progressDuringFit.isEmpty());
        assertTrue(Collections.max(progresses) > 2.0f / 3.0f);
        assertTrue(Collections.max(progresses) <= 1.0f);
    }

    private static List<Point2D> createIdealMarkers() {
        final var markers = new ArrayList<Point2D>();
        for (var x = 0; x < 5; x++) {
            for (var y = 0; y < 5; y++) {
                markers.add(new InhomogeneousPoint2D(x * 0.1, y * 0.1));
            }
        }
        return markers;
    }

    private static ErrorOptimizationCameraCalibrator createCalibratorWithViews() throws Exception {
        final var calibrator = new ErrorOptimizationCameraCalibrator();
        calibrator.setZeroSkewness(false);
        calibrator.setPrincipalPointAtOrigin(false);

        final var intrinsic = new PinholeCameraIntrinsicParameters(800.0, 790.0, 320.0, 240.0, 0.5);
        calibrator.intrinsic = intrinsic;
        final var distortion = new RadialDistortion(1e-2, -1e-3);
        distortion.setIntrinsic(intrinsic);
        calibrator.distortion = distortion;

        final var idealMarkers = createIdealMarkers();
        final var angles = new double[][]{{0.1, -0.2, 0.05}, {-0.15, 0.1, 0.2}, {0.05, 0.25, -0.1}};
        final var centers = new double[][]{{0.2, 0.1, -5.0}, {0.3, -0.2, -4.5}, {0.1, 0.3, -5.5}};

        final var samples = new ArrayList<CameraCalibratorSample>();
        for (var v = 0; v < angles.length; v++) {
            final var rotation = new Quaternion(angles[v][0], angles[v][1], angles[v][2]);
            final var center = new InhomogeneousPoint3D(centers[v][0], centers[v][1], centers[v][2]);
            final var camera = new PinholeCamera(intrinsic, rotation, center);
            camera.normalize();
            final var p = camera.getInternalMatrix();

            final var sampled = new ArrayList<Point2D>();
            final var marker3D = new HomogeneousPoint3D();
            for (final var marker : idealMarkers) {
                marker3D.setInhomogeneousCoordinates(marker.getInhomX(), marker.getInhomY(), 0.0);
                final var undistorted = camera.project(marker3D);
                final var distorted = Point2D.create();
                distortion.distort(undistorted, distorted);
                sampled.add(distorted);
            }

            final var h = new Matrix(3, 3);
            for (var row = 0; row < 3; row++) {
                h.setElementAt(row, 0, p.getElementAt(row, 0));
                h.setElementAt(row, 1, p.getElementAt(row, 1));
                h.setElementAt(row, 2, p.getElementAt(row, 3));
            }

            final var sample = new CameraCalibratorSample(sampled);
            sample.setHomography(new ProjectiveTransformation2D(h));
            sample.computeCameraPose(intrinsic);
            samples.add(sample);
        }
        calibrator.samples = samples;

        return calibrator;
    }

    @Override
    public void onCalibrateStart(final CameraCalibrator calibrator) {
        calibrateStart++;
        testLocked((ErrorOptimizationCameraCalibrator) calibrator);
    }

    @Override
    public void onCalibrateEnd(final CameraCalibrator calibrator) {
        calibrateEnd++;
        testLocked((ErrorOptimizationCameraCalibrator) calibrator);
    }

    @Override
    public void onCalibrateProgressChange(final CameraCalibrator calibrator, final float progress) {
        calibrateProgressChange++;
        testLocked((ErrorOptimizationCameraCalibrator) calibrator);
    }

    @Override
    public void onIntrinsicParametersEstimationStarts(final CameraCalibrator calibrator) {
        intrinsicParametersEstimationStarts++;
        testLocked((ErrorOptimizationCameraCalibrator) calibrator);
    }

    @Override
    public void onIntrinsicParametersEstimationEnds(
            final CameraCalibrator calibrator, final PinholeCameraIntrinsicParameters intrinsicParameters) {
        intrinsicParametersEstimationEnds++;
        testLocked((ErrorOptimizationCameraCalibrator) calibrator);
    }

    @Override
    public void onRadialDistortionEstimationStarts(final CameraCalibrator calibrator) {
        radialDistortionEstimationStarts++;
        testLocked((ErrorOptimizationCameraCalibrator) calibrator);
    }

    @Override
    public void onRadialDistortionEstimationEnds(final CameraCalibrator calibrator, final RadialDistortion distortion) {
        radialDistortionEstimationEnds++;
        testLocked((ErrorOptimizationCameraCalibrator) calibrator);
    }

    private void reset() {
        calibrateStart = calibrateEnd = calibrateProgressChange = intrinsicParametersEstimationStarts =
                intrinsicParametersEstimationEnds = radialDistortionEstimationStarts = radialDistortionEstimationEnds
                        = 0;
    }

    public void testLocked(final ErrorOptimizationCameraCalibrator calibrator) {
        assertThrows(LockedException.class, () -> calibrator.setLevenbergMarquardtMaxIters(1));
        assertThrows(LockedException.class, () -> calibrator.setLevenbergMarquardtTolerance(1.0));
        assertThrows(LockedException.class, () -> calibrator.setDistortionMethod(RobustEstimatorMethod.LMEDS));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorThreshold(1.0));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorConfidence(0.5));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorMaxIterations(10));
        assertThrows(LockedException.class, () -> calibrator.setPattern(null));
        assertThrows(LockedException.class, () -> calibrator.setSamples(null));
        assertThrows(LockedException.class, () -> calibrator.setSamplesQualityScores(null));
        assertThrows(LockedException.class, () -> calibrator.setEstimateRadialDistortion(true));
        assertThrows(LockedException.class, () -> calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS));
        assertThrows(LockedException.class, () -> calibrator.setImageOfAbsoluteConicMethod(
                RobustEstimatorMethod.PROSAC));
        assertThrows(LockedException.class, () -> calibrator.setZeroSkewness(true));
        assertThrows(LockedException.class, () -> calibrator.setPrincipalPointAtOrigin(true));
        assertThrows(LockedException.class, () -> calibrator.setFocalDistanceAspectRatioKnown(true));
        assertThrows(LockedException.class, () -> calibrator.setFocalDistanceAspectRatio(0.5));
        assertThrows(LockedException.class, () -> calibrator.setProgressDelta(0.5f));
        assertThrows(LockedException.class, () -> calibrator.setSeed(1L));
        assertThrows(LockedException.class, () -> calibrator.setHomographyEstimatorThreshold(0.5));
        assertThrows(LockedException.class, () -> calibrator.setHomographyEstimatorConfidence(0.5));
        assertThrows(LockedException.class, () -> calibrator.setHomographyEstimatorMaxIterations(10));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorThreshold(0.5));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorConfidence(0.5));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorMaxIterations(10));
        assertThrows(LockedException.class, () -> calibrator.setListener(this));
        assertThrows(LockedException.class, calibrator::calibrate);
        assertTrue(calibrator.isLocked());
    }

    private static void assertSameResult(final ErrorOptimizationCameraCalibrator calibrator1, final ErrorOptimizationCameraCalibrator calibrator2) {
        final var intrinsic1 = calibrator1.getEstimatedIntrinsicParameters();
        final var intrinsic2 = calibrator2.getEstimatedIntrinsicParameters();
        assertEquals(intrinsic1.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(), 0.0);
        assertEquals(intrinsic1.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(), 0.0);
        assertEquals(intrinsic1.getHorizontalPrincipalPoint(), intrinsic2.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(intrinsic1.getVerticalPrincipalPoint(), intrinsic2.getVerticalPrincipalPoint(), 0.0);
        assertEquals(intrinsic1.getSkewness(), intrinsic2.getSkewness(), 0.0);
        assertEquals(calibrator1.getDistortion().getK1(), calibrator2.getDistortion().getK1(), 0.0);
        assertEquals(calibrator1.getDistortion().getK2(), calibrator2.getDistortion().getK2(), 0.0);
        assertEquals(calibrator1.getFitPasses(), calibrator2.getFitPasses());
    }
}
