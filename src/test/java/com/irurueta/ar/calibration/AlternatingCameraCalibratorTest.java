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
import com.irurueta.geometry.estimators.PointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.ArgumentCaptor;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;
import org.mockito.stubbing.Answer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import java.util.logging.Level;
import java.util.logging.Logger;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link AlternatingCameraCalibrator}.
 */
@ExtendWith(MockitoExtension.class)
class AlternatingCameraCalibratorTest {

    /** Minimum random focal length. */
    private static final double MIN_FOCAL_LENGTH = 3.0;
    /** Maximum random focal length. */
    private static final double MAX_FOCAL_LENGTH = 10.0;

    /** Minimum random rotation angle in degrees. */
    private static final double MIN_ANGLE_DEGREES = -10.0;
    /** Maximum random rotation angle in degrees. */
    private static final double MAX_ANGLE_DEGREES = 10.0;

    /** Number of inhomogeneous coordinates of a 3D point. */
    private static final int INHOM_3D_COORDS = 3;

    /** Minimum random camera center coordinate. */
    private static final double MIN_RANDOM_VALUE = -50.0;
    /** Maximum random camera center coordinate. */
    private static final double MAX_RANDOM_VALUE = -10.0;

    /** Tolerance for accurate results. */
    private static final double ABSOLUTE_ERROR = 5e-6;
    /** Tolerance for results affected by noise. */
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 5e-1;
    /** Tolerance unit for the focal length of hard cases. */
    private static final double ULTRA_LARGE_ABSOLUTE_ERROR = 3.0;

    /** Minimum random number of samples. */
    private static final int MIN_NUM_SAMPLES = 100;
    /** Maximum random number of samples. */
    private static final int MAX_NUM_SAMPLES = 500;

    /** Number of repetitions of randomized calibrations. */
    private static final int TIMES = 10;

    /** Standard deviation of the error of outliers. */
    private static final double STD_ERROR = 10.0;
    /** Percentage of outlier markers. */
    private static final int PERCENTAGE_OUTLIERS = 20;
    /** Upper bound of the random percentage used to choose outliers. */
    private static final int HUNDRED_PERCENT = 100;

    /** Minimum random distortion parameter. */
    private static final double MIN_DISTORTION_PARAM_VALUE = -1e-3;
    /** Maximum random distortion parameter. */
    private static final double MAX_DISTORTION_PARAM_VALUE = 1e-3;

    /** IAC estimator threshold for real data. */
    private static final double REAL_IAC_THRESHOLD = 1e-8;
    /** IAC estimator threshold for synthetic data. */
    private static final double IAC_THRESHOLD = 1e-6;

    /** Focal distance aspect ratio set on tests. */
    private static final double ASPECT_RATIO = 0.5;
    /** Estimator confidence set on tests. */
    private static final double CONFIDENCE = 0.5;
    /** Progress delta set on tests. */
    private static final float PROGRESS_DELTA = 0.5f;
    /** Convergence threshold set while locked. */
    private static final double CONVERGENCE_THRESHOLD = 0.5;
    /** Estimator threshold set while locked. */
    private static final double LOCKED_THRESHOLD = 0.5;
    /** Threshold set when using MSAC. */
    private static final double MSAC_THRESHOLD_VALUE = 3.0;
    /** Threshold set when using PROSAC. */
    private static final double PROSAC_THRESHOLD_VALUE = 4.0;
    /** Stop threshold set when using PROMedS. */
    private static final double PROMEDS_THRESHOLD_VALUE = 5.0;
    /** Maximum iterations set on the internal estimators. */
    private static final int ESTIMATOR_MAX_ITERATIONS = 10;
    /** Maximum iterations set on the calibrator. */
    private static final int NEW_MAX_ITERATIONS = 5;

    /** Seed set on tests. */
    private static final long SEED = 123L;
    /** Seed that must survive changes of robust method. */
    private static final long KEPT_SEED = 456L;
    /** Seed of the reproducibility test. */
    private static final long REPRODUCIBLE_SEED = 789L;

    /** Maximum coordinate of the marker grid transformed to infinity. */
    private static final int MAX_GRID_COORDINATE = 4;
    /** Number of markers transformed to infinity. */
    private static final int NUM_INFINITE_MARKERS = 5;
    /** Minimum coordinate of the centered marker grid. */
    private static final int MIN_CENTERED_GRID_COORDINATE = -2;
    /** Tolerance for undistorted markers. */
    private static final double MARKER_ABSOLUTE_ERROR = 1e-3;

    /** Number of views of the simulation of the acceptance tests. */
    private static final int ACCEPTANCE_VIEWS = 10;

    /** Noise of the markers of the simulation of the acceptance tests, in pixels. */
    private static final double ACCEPTANCE_NOISE = 0.5;

    /** Number of calibrations used to measure the spread of the estimated parameters. */
    private static final int REPETITIONS = 50;

    /** Seed of the robust estimators in the tests of the polishing and the covariance. */
    private static final long ESTIMATOR_SEED = 1L;

    /** Minimum ratio between predicted and observed standard deviations. */
    private static final double MIN_DEVIATION_RATIO = 0.7;

    /** Maximum ratio between predicted and observed standard deviations. */
    private static final double MAX_DEVIATION_RATIO = 1.4;

    /** Number of intrinsic parameters. */
    private static final int INTRINSIC_PARAMETERS = 5;

    /** Number of distortion parameters. */
    private static final int DISTORTION_PARAMETERS = 2;

    /** Position of the horizontal principal point in the covariance. */
    private static final int HORIZONTAL_PRINCIPAL_POINT_INDEX = 2;

    /** Position of the vertical principal point in the covariance. */
    private static final int VERTICAL_PRINCIPAL_POINT_INDEX = 3;

    /** Position of the skewness in the covariance. */
    private static final int SKEWNESS_INDEX = 4;

    /** Known aspect ratio of the focal lengths. */
    private static final double KNOWN_ASPECT_RATIO = 1.1;

    /** Relative error of the tied elements of the covariance. */
    private static final double RELATIVE_ERROR = 1e-9;

    /** Maximum error of the focal length of a polished calibration, in pixels. */
    private static final double POLISHED_FOCAL_LENGTH_ERROR = 5.0;

    /** Maximum error of the first distortion coefficient of a polished calibration. */
    private static final double POLISHED_K1_ERROR = 0.02;

    /** Maximum root mean square reprojection error of a polished calibration, in pixels. */
    private static final double POLISHED_REPROJECTION_ERROR = 0.8;

    /**
     * Threshold of the homography estimator, in pixels, when the accuracy of a polished calibration is checked. It is
     * 10 times the noise of the markers, which has no outliers.
     */
    private static final double POLISHED_HOMOGRAPHY_THRESHOLD = 5.0;

    /** Seed of the scene and of the calibrator of the test where polishing is skipped. */
    private static final long SKIPPED_POLISHING_SEED = 3L;

    /** Number of views of the test where polishing is skipped. */
    private static final int SKIPPED_POLISHING_VIEWS = 6;

    /** Minimum tilt of the views of the test where polishing is skipped, in degrees. */
    private static final double SKIPPED_POLISHING_MIN_TILT = 20.0;

    /** Distance from the camera to the pattern of the test where polishing is skipped. */
    private static final double SKIPPED_POLISHING_DISTANCE = 0.5;

    /** One half. */
    private static final double HALF = 0.5;

    /**
     * Maximum difference allowed between view results and the ones obtained from the final parameters.
     */
    private static final double FINAL_PARAMETERS_ERROR = 1e-6;

    /**
     * Number of iterations of the least squares fit of the homography of a view.
     */
    private static final int REFIT_ITERATIONS = 10;

    /**
     * Maximum number of iterations to undo the distortion of a marker before fitting a homography.
     */
    private static final int REFIT_UNDISTORT_ITERATIONS = 200;

    /**
     * Tolerance to undo the distortion of a marker before fitting a homography.
     */
    private static final double REFIT_UNDISTORT_TOLERANCE = 1e-14;

    /** Listener notified by the calibrators under test. */
    @Mock
    private CameraCalibratorListener listener;

    /**
     * Checks the values of a calibrator built without arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertDefaultSettings(calibrator);
        assertNull(calibrator.getPattern());
        assertNull(calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertFalse(calibrator.isReady());
        assertEquals(1, calibrator.getIACEstimator().getMinNumberOfRequiredHomographies());
    }

    /**
     * Checks the values of a calibrator built with a pattern and samples.
     */
    @Test
    void constructor_whenPatternAndSamples_setsValues() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());

        final var calibrator = new AlternatingCameraCalibrator(pattern, samples);

        assertDefaultSettings(calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks that a calibrator cannot be built with empty samples.
     */
    @Test
    void constructor_whenEmptySamples_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();

        assertThrows(IllegalArgumentException.class, () -> new AlternatingCameraCalibrator(pattern, emptySamples));
    }

    /**
     * Checks the values of a calibrator built with a pattern, samples and quality scores.
     */
    @Test
    void constructor_whenPatternSamplesAndQualityScores_setsValues() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());
        final var samplesQualityScores = new double[1];

        final var calibrator = new AlternatingCameraCalibrator(pattern, samples, samplesQualityScores);

        assertDefaultSettings(calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertSame(samplesQualityScores, calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks that empty samples are rejected when quality scores are provided.
     */
    @Test
    void constructor_whenEmptySamplesWithQualityScores_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        final var samplesQualityScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new AlternatingCameraCalibrator(pattern, emptySamples, samplesQualityScores));
    }

    /**
     * Checks that too few quality scores are rejected.
     */
    @Test
    void constructor_whenTooFewQualityScores_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());
        final var shortSamplesQualityScores = new double[0];

        assertThrows(IllegalArgumentException.class,
                () -> new AlternatingCameraCalibrator(pattern, samples, shortSamplesQualityScores));
    }

    /**
     * Checks the default pattern.
     */
    @Test
    void getPattern_whenDefault_returnsNull() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertNull(calibrator.getPattern());
    }

    /**
     * Checks that the pattern can be set.
     */
    @Test
    void setPattern_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var pattern = Pattern2D.create(Pattern2DType.QR);
        calibrator.setPattern(pattern);

        assertSame(pattern, calibrator.getPattern());
    }

    /**
     * Checks the default samples.
     */
    @Test
    void getSamples_whenDefault_returnsNull() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertNull(calibrator.getSamples());
    }

    /**
     * Checks that samples can be set.
     */
    @Test
    void setSamples_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());

        calibrator.setSamples(samples);

        assertSame(samples, calibrator.getSamples());
    }

    /**
     * Checks that empty samples are rejected.
     */
    @Test
    void setSamples_whenEmpty_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        final var emptySamples = new ArrayList<CameraCalibratorSample>();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setSamples(emptySamples));
    }

    /**
     * Checks the default samples quality scores.
     */
    @Test
    void getSamplesQualityScores_whenDefault_returnsNull() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertNull(calibrator.getSamplesQualityScores());
    }

    /**
     * Checks that samples quality scores can be set.
     */
    @Test
    void setSamplesQualityScores_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var sampleQualityScores = new double[1];
        calibrator.setSamplesQualityScores(sampleQualityScores);

        assertSame(sampleQualityScores, calibrator.getSamplesQualityScores());
    }

    /**
     * Checks that empty quality scores are rejected.
     */
    @Test
    void setSamplesQualityScores_whenEmpty_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        final var emptyQualityScores = new double[0];

        assertThrows(IllegalArgumentException.class, () -> calibrator.setSamplesQualityScores(emptyQualityScores));
    }

    /**
     * Checks the default radial distortion estimation flag.
     */
    @Test
    void getEstimateRadialDistortion_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
    }

    /**
     * Checks that radial distortion estimation can be changed.
     */
    @Test
    void setEstimateRadialDistortion_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setEstimateRadialDistortion(!CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION);

        assertEquals(!CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
    }

    /**
     * Checks the default homography method.
     */
    @Test
    void getHomographyMethod_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyMethod());
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyEstimator().getMethod());
    }

    /**
     * Checks that changing the homography method keeps the estimator settings.
     */
    @Test
    void setHomographyMethod_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var threshold = calibrator.getHomographyEstimatorThreshold();
        final var confidence = calibrator.getHomographyEstimatorConfidence();
        final var maxIterations = calibrator.getHomographyEstimatorMaxIterations();

        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);

        assertEquals(RobustEstimatorMethod.RANSAC, calibrator.getHomographyMethod());
        assertEquals(RobustEstimatorMethod.RANSAC, calibrator.getHomographyEstimator().getMethod());

        assertEquals(threshold, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(confidence, calibrator.getHomographyEstimatorConfidence(), 0.0);
        assertEquals(maxIterations, calibrator.getHomographyEstimatorMaxIterations());
    }

    /**
     * Checks the default image of absolute conic method.
     */
    @Test
    void getImageOfAbsoluteConicMethod_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getIACEstimator().getMethod());
    }

    /**
     * Checks that changing the image of absolute conic method keeps the estimator settings.
     */
    @Test
    void setImageOfAbsoluteConicMethod_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var threshold = calibrator.getIACEstimatorThreshold();
        final var confidence = calibrator.getIACEstimatorConfidence();
        final var maxIterations = calibrator.getIACEstimatorMaxIterations();
        final var zeroSkewness = calibrator.isZeroSkewness();
        final var principalPointAtOrigin = calibrator.isPrincipalPointAtOrigin();
        final var focalDistanceAspectRatioKnown = calibrator.isFocalDistanceAspectRatioKnown();
        final var focalDistanceAspectRatio = calibrator.getFocalDistanceAspectRatio();

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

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

    /**
     * Checks that the default value of zeroSkewness matches the one of the estimator.
     */
    @Test
    void isZeroSkewness_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        final var zeroSkewness = calibrator.isZeroSkewness();

        assertEquals(zeroSkewness, calibrator.getIACEstimator().isZeroSkewness());
    }

    /**
     * Checks that zeroSkewness can be changed.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var zeroSkewness = calibrator.isZeroSkewness();

        calibrator.setZeroSkewness(!zeroSkewness);

        assertEquals(!zeroSkewness, calibrator.isZeroSkewness());
        assertEquals(!zeroSkewness, calibrator.getIACEstimator().isZeroSkewness());
    }

    /**
     * Checks that the default value of principalPointAtOrigin matches the one of the estimator.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        final var principalPointAtOrigin = calibrator.isPrincipalPointAtOrigin();

        assertEquals(principalPointAtOrigin, calibrator.getIACEstimator().isPrincipalPointAtOrigin());
    }

    /**
     * Checks that principalPointAtOrigin can be changed.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var principalPointAtOrigin = calibrator.isPrincipalPointAtOrigin();

        calibrator.setPrincipalPointAtOrigin(!principalPointAtOrigin);

        assertEquals(!principalPointAtOrigin, calibrator.isPrincipalPointAtOrigin());
        assertEquals(!principalPointAtOrigin, calibrator.getIACEstimator().isPrincipalPointAtOrigin());
    }

    /**
     * Checks that the default value of focalDistanceAspectRatioKnown matches the one of the estimator.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        final var focalDistanceAspectRatioKnown = calibrator.isFocalDistanceAspectRatioKnown();

        assertEquals(focalDistanceAspectRatioKnown, calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks that focalDistanceAspectRatioKnown can be changed.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var focalDistanceAspectRatioKnown = calibrator.isFocalDistanceAspectRatioKnown();

        calibrator.setFocalDistanceAspectRatioKnown(!focalDistanceAspectRatioKnown);

        assertEquals(!focalDistanceAspectRatioKnown, calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(!focalDistanceAspectRatioKnown, calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks the default focal distance aspect ratio.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        final var focalDistanceAspectRatio = calibrator.getFocalDistanceAspectRatio();

        assertEquals(calibrator.getIACEstimator().getFocalDistanceAspectRatio(), focalDistanceAspectRatio, 0.0);
    }

    /**
     * Checks that the focal distance aspect ratio can be set.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setFocalDistanceAspectRatio(ASPECT_RATIO);

        assertEquals(ASPECT_RATIO, calibrator.getFocalDistanceAspectRatio(), 0.0);
        assertEquals(ASPECT_RATIO, calibrator.getIACEstimator().getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that a zero focal distance aspect ratio is rejected.
     */
    @Test
    void setFocalDistanceAspectRatio_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setFocalDistanceAspectRatio(0.0));
    }

    /**
     * Checks the default progress delta.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that the progress delta can be set.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setProgressDelta(PROGRESS_DELTA);

        assertEquals(PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that the default homography estimator threshold matches the one of the estimator.
     */
    @Test
    void getHomographyEstimatorThreshold_whenDefault_matchesEstimatorValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);

        final var threshold = calibrator.getHomographyEstimatorThreshold();

        assertEquals(threshold, ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);
    }

    /**
     * Checks that the homography estimator threshold is set and kept when the method changes.
     */
    @Test
    void setHomographyEstimatorThreshold_whenMethodChanges_updatesAndKeepsValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);

        calibrator.setHomographyEstimatorThreshold(1.0);

        assertEquals(1.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(1.0,
                ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getThreshold(), 0.0);

        // LMedS method keeps the previous value
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);

        assertEquals(1.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(1.0,
                ((LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getStopThreshold(), 0.0);

        calibrator.setHomographyEstimatorThreshold(2.0);

        assertEquals(2.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(2.0,
                ((LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getStopThreshold(), 0.0);

        // MSAC method keeps the previous value
        calibrator.setHomographyMethod(RobustEstimatorMethod.MSAC);

        assertEquals(2.0, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(2.0,
                ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getThreshold(), 0.0);

        calibrator.setHomographyEstimatorThreshold(MSAC_THRESHOLD_VALUE);

        assertEquals(MSAC_THRESHOLD_VALUE, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD_VALUE,
                ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getThreshold(), 0.0);

        // PROSAC method keeps the previous value
        calibrator.setHomographyMethod(RobustEstimatorMethod.PROSAC);

        assertEquals(MSAC_THRESHOLD_VALUE, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD_VALUE,
                ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getThreshold(), 0.0);

        calibrator.setHomographyEstimatorThreshold(PROSAC_THRESHOLD_VALUE);

        assertEquals(PROSAC_THRESHOLD_VALUE, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD_VALUE,
                ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getThreshold(), 0.0);

        // PROMedS method keeps the previous value
        calibrator.setHomographyMethod(RobustEstimatorMethod.PROMEDS);

        assertEquals(PROSAC_THRESHOLD_VALUE, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD_VALUE,
                ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getStopThreshold(), 0.0);

        calibrator.setHomographyEstimatorThreshold(PROMEDS_THRESHOLD_VALUE);

        assertEquals(PROMEDS_THRESHOLD_VALUE, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(PROMEDS_THRESHOLD_VALUE,
                ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator)
                        calibrator.getHomographyEstimator()).getStopThreshold(), 0.0);
    }

    /**
     * Checks that a zero homography estimator threshold is rejected.
     */
    @Test
    void setHomographyEstimatorThreshold_whenZero_throwsIllegalArgumentException() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setHomographyMethod(RobustEstimatorMethod.PROMEDS);

        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorThreshold(0.0));
    }

    /**
     * Checks that the default homography estimator confidence matches the one of the estimator.
     */
    @Test
    void getHomographyEstimatorConfidence_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(calibrator.getHomographyEstimatorConfidence(), calibrator.getHomographyEstimator().getConfidence(),
                0.0);
    }

    /**
     * Checks that the homography estimator confidence can be set.
     */
    @Test
    void setHomographyEstimatorConfidence_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setHomographyEstimatorConfidence(CONFIDENCE);

        assertEquals(CONFIDENCE, calibrator.getHomographyEstimatorConfidence(), 0.0);
    }

    /**
     * Checks that a homography estimator confidence out of range is rejected.
     */
    @Test
    void setHomographyEstimatorConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorConfidence(2.0));
    }

    /**
     * Checks that the default homography estimator maximum iterations match the ones of the estimator.
     */
    @Test
    void getHomographyEstimatorMaxIterations_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());
    }

    /**
     * Checks that the homography estimator maximum iterations can be set.
     */
    @Test
    void setHomographyEstimatorMaxIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setHomographyEstimatorMaxIterations(ESTIMATOR_MAX_ITERATIONS);

        assertEquals(ESTIMATOR_MAX_ITERATIONS, calibrator.getHomographyEstimatorMaxIterations());
    }

    /**
     * Checks that zero homography estimator maximum iterations are rejected.
     */
    @Test
    void setHomographyEstimatorMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorMaxIterations(0));
    }

    /**
     * Checks that the default IAC estimator threshold matches the one of the estimator.
     */
    @Test
    void getIACEstimatorThreshold_whenDefault_matchesEstimatorValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

        final var threshold = calibrator.getIACEstimatorThreshold();

        assertEquals(threshold, ((RANSACImageOfAbsoluteConicRobustEstimator) calibrator
                .getIACEstimator()).getThreshold(), 0.0);
    }

    /**
     * Checks that the IAC estimator threshold is set and kept when the method changes.
     */
    @Test
    void setIACEstimatorThreshold_whenMethodChanges_updatesAndKeepsValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

        calibrator.setIACEstimatorThreshold(1.0);

        assertEquals(1.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(1.0,
                ((RANSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getThreshold(), 0.0);

        // LMedS method keeps the previous value
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.LMEDS);

        assertEquals(1.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(1.0,
                ((LMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getStopThreshold(), 0.0);

        calibrator.setIACEstimatorThreshold(2.0);

        assertEquals(2.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(2.0,
                ((LMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getStopThreshold(), 0.0);

        // MSAC method keeps the previous value
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.MSAC);

        assertEquals(2.0, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(2.0,
                ((MSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getThreshold(), 0.0);

        calibrator.setIACEstimatorThreshold(MSAC_THRESHOLD_VALUE);

        assertEquals(MSAC_THRESHOLD_VALUE, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD_VALUE,
                ((MSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getThreshold(), 0.0);

        // PROSAC method keeps the previous value
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);

        assertEquals(MSAC_THRESHOLD_VALUE, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD_VALUE,
                ((PROSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getThreshold(), 0.0);

        calibrator.setIACEstimatorThreshold(PROSAC_THRESHOLD_VALUE);

        assertEquals(PROSAC_THRESHOLD_VALUE, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD_VALUE,
                ((PROSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getThreshold(), 0.0);

        // PROMedS method keeps the previous value
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

        assertEquals(PROSAC_THRESHOLD_VALUE, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD_VALUE,
                ((PROMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getStopThreshold(), 0.0);

        calibrator.setIACEstimatorThreshold(PROMEDS_THRESHOLD_VALUE);

        assertEquals(PROMEDS_THRESHOLD_VALUE, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(PROMEDS_THRESHOLD_VALUE,
                ((PROMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator()).getStopThreshold(), 0.0);
    }

    /**
     * Checks that a zero IAC estimator threshold is rejected.
     */
    @Test
    void setIACEstimatorThreshold_whenZero_throwsIllegalArgumentException() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorThreshold(0.0));
    }

    /**
     * Checks that the default IAC estimator confidence matches the one of the estimator.
     */
    @Test
    void getIACEstimatorConfidence_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(calibrator.getIACEstimatorConfidence(), calibrator.getIACEstimator().getConfidence(),
                0.0);
    }

    /**
     * Checks that the IAC estimator confidence can be set.
     */
    @Test
    void setIACEstimatorConfidence_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setIACEstimatorConfidence(CONFIDENCE);

        assertEquals(CONFIDENCE, calibrator.getIACEstimatorConfidence(), 0.0);
    }

    /**
     * Checks that a IAC estimator confidence out of range is rejected.
     */
    @Test
    void setIACEstimatorConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorConfidence(2.0));
    }

    /**
     * Checks that the default IAC estimator maximum iterations match the ones of the estimator.
     */
    @Test
    void getIACEstimatorMaxIterations_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(calibrator.getIACEstimator().getMaxIterations(),
                calibrator.getIACEstimatorMaxIterations());
    }

    /**
     * Checks that the IAC estimator maximum iterations can be set.
     */
    @Test
    void setIACEstimatorMaxIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setIACEstimatorMaxIterations(ESTIMATOR_MAX_ITERATIONS);

        assertEquals(ESTIMATOR_MAX_ITERATIONS, calibrator.getIACEstimatorMaxIterations());
    }

    /**
     * Checks that zero IAC estimator maximum iterations are rejected.
     */
    @Test
    void setIACEstimatorMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorMaxIterations(0));
    }

    /**
     * Checks the default listener.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertNull(calibrator.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setListener(listener);

        assertSame(listener, calibrator.getListener());
    }

    /**
     * Checks the default maximum iterations.
     */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(AlternatingCameraCalibrator.DEFAULT_MAX_ITERATIONS, calibrator.getMaxIterations());
    }

    /**
     * Checks that the maximum iterations can be set.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setMaxIterations(NEW_MAX_ITERATIONS);

        assertEquals(NEW_MAX_ITERATIONS, calibrator.getMaxIterations());
    }

    /**
     * Checks that zero maximum iterations are rejected.
     */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setMaxIterations(0));
    }

    /**
     * Checks the default convergence threshold.
     */
    @Test
    void getConvergenceThreshold_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(AlternatingCameraCalibrator.DEFAULT_CONVERGENCE_THRESHOLD, calibrator.getConvergenceThreshold(),
                0.0);
    }

    /**
     * Checks that the convergence threshold can be set.
     */
    @Test
    void setConvergenceThreshold_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setConvergenceThreshold(1.0);

        assertEquals(1.0, calibrator.getConvergenceThreshold(), 0.0);
    }

    /**
     * Checks the default radial distortion method.
     */
    @Test
    void getDistortionMethod_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(AlternatingCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD, calibrator.getDistortionMethod());
        assertEquals(AlternatingCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionEstimator().getMethod());
    }

    /**
     * Checks that changing the radial distortion method keeps the estimator settings.
     */
    @Test
    void setDistortionMethod_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        final var threshold = calibrator.getDistortionEstimatorThreshold();
        final var confidence = calibrator.getDistortionEstimatorConfidence();
        final var maxIterations = calibrator.getDistortionEstimatorMaxIterations();

        calibrator.setDistortionMethod(RobustEstimatorMethod.LMEDS);

        assertEquals(RobustEstimatorMethod.LMEDS, calibrator.getDistortionMethod());
        assertEquals(RobustEstimatorMethod.LMEDS, calibrator.getDistortionEstimator().getMethod());

        assertEquals(threshold, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(confidence, calibrator.getDistortionEstimatorConfidence(), 0.0);
        assertEquals(maxIterations, calibrator.getDistortionEstimatorMaxIterations());
    }

    /**
     * Checks that the default distortion estimator threshold matches the one of the estimator.
     */
    @Test
    void getDistortionEstimatorThreshold_whenDefault_matchesEstimatorValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);

        final var threshold = calibrator.getDistortionEstimatorThreshold();

        assertEquals(threshold, ((RANSACRadialDistortionRobustEstimator) calibrator
                .getDistortionEstimator()).getThreshold(), 0.0);
    }

    /**
     * Checks that the distortion estimator threshold is set and kept when the method changes.
     */
    @Test
    void setDistortionEstimatorThreshold_whenMethodChanges_updatesAndKeepsValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);

        calibrator.setDistortionEstimatorThreshold(1.0);

        assertEquals(1.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(1.0,
                ((RANSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getThreshold(), 0.0);

        // LMedS method keeps the previous value
        calibrator.setDistortionMethod(RobustEstimatorMethod.LMEDS);

        assertEquals(1.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(1.0,
                ((LMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getStopThreshold(), 0.0);

        calibrator.setDistortionEstimatorThreshold(2.0);

        assertEquals(2.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(2.0,
                ((LMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getStopThreshold(), 0.0);

        // MSAC method keeps the previous value
        calibrator.setDistortionMethod(RobustEstimatorMethod.MSAC);

        assertEquals(2.0, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(2.0,
                ((MSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getThreshold(), 0.0);

        calibrator.setDistortionEstimatorThreshold(MSAC_THRESHOLD_VALUE);

        assertEquals(MSAC_THRESHOLD_VALUE, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD_VALUE,
                ((MSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getThreshold(), 0.0);

        // PROSAC method keeps the previous value
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);

        assertEquals(MSAC_THRESHOLD_VALUE, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD_VALUE,
                ((PROSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getThreshold(), 0.0);

        calibrator.setDistortionEstimatorThreshold(PROSAC_THRESHOLD_VALUE);

        assertEquals(PROSAC_THRESHOLD_VALUE, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD_VALUE,
                ((PROSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getThreshold(), 0.0);

        // PROMedS method keeps the previous value
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROMEDS);

        assertEquals(PROSAC_THRESHOLD_VALUE, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD_VALUE,
                ((PROMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getStopThreshold(), 0.0);

        calibrator.setDistortionEstimatorThreshold(PROMEDS_THRESHOLD_VALUE);

        assertEquals(PROMEDS_THRESHOLD_VALUE, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(PROMEDS_THRESHOLD_VALUE,
                ((PROMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator()).getStopThreshold(), 0.0);
    }

    /**
     * Checks that a zero distortion estimator threshold is rejected.
     */
    @Test
    void setDistortionEstimatorThreshold_whenZero_throwsIllegalArgumentException() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setDistortionMethod(RobustEstimatorMethod.PROMEDS);

        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorThreshold(0.0));
    }

    /**
     * Checks that the default distortion estimator confidence matches the one of the estimator.
     */
    @Test
    void getDistortionEstimatorConfidence_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(calibrator.getDistortionEstimatorConfidence(), calibrator.getDistortionEstimator().getConfidence(),
                0.0);
    }

    /**
     * Checks that the distortion estimator confidence can be set.
     */
    @Test
    void setDistortionEstimatorConfidence_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setDistortionEstimatorConfidence(CONFIDENCE);

        assertEquals(CONFIDENCE, calibrator.getDistortionEstimatorConfidence(), 0.0);
    }

    /**
     * Checks that a distortion estimator confidence out of range is rejected.
     */
    @Test
    void setDistortionEstimatorConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorConfidence(2.0));
    }

    /**
     * Checks that the default distortion estimator maximum iterations match the ones of the estimator.
     */
    @Test
    void getDistortionEstimatorMaxIterations_whenDefault_matchesEstimatorValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(calibrator.getDistortionEstimator().getMaxIterations(),
                calibrator.getDistortionEstimatorMaxIterations());
    }

    /**
     * Checks that the distortion estimator maximum iterations can be set.
     */
    @Test
    void setDistortionEstimatorMaxIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setDistortionEstimatorMaxIterations(ESTIMATOR_MAX_ITERATIONS);

        assertEquals(ESTIMATOR_MAX_ITERATIONS, calibrator.getDistortionEstimatorMaxIterations());
    }

    /**
     * Checks that zero distortion estimator maximum iterations are rejected.
     */
    @Test
    void setDistortionEstimatorMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorMaxIterations(0));
    }

    /**
     * Checks that no seed is set by default.
     */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertNull(calibrator.getSeed());
        assertNull(calibrator.getHomographyEstimator().getSeed());
        assertNull(calibrator.getIACEstimator().getSeed());
        assertNull(calibrator.getDistortionEstimator().getSeed());
    }

    /**
     * Checks that the seed is propagated to all estimators.
     */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setSeed(SEED);

        assertEquals(SEED, calibrator.getSeed());
        assertEquals(SEED, calibrator.getHomographyEstimator().getSeed());
        assertEquals(SEED, calibrator.getIACEstimator().getSeed());
        assertEquals(SEED, calibrator.getDistortionEstimator().getSeed());
    }

    /**
     * Checks that the seed can be cleared.
     */
    @Test
    void setSeed_whenNull_clearsValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setSeed(SEED);

        calibrator.setSeed(null);

        assertNull(calibrator.getSeed());
        assertNull(calibrator.getHomographyEstimator().getSeed());
        assertNull(calibrator.getIACEstimator().getSeed());
        assertNull(calibrator.getDistortionEstimator().getSeed());
    }

    /**
     * Checks that new estimators keep the seed when the robust methods change.
     */
    @Test
    void setRobustMethods_whenSeedWasSet_keepsSeed() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setSeed(KEPT_SEED);

        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);
        assertEquals(KEPT_SEED, calibrator.getHomographyEstimator().getSeed());
        calibrator.setHomographyMethod(RobustEstimatorMethod.MSAC);
        assertEquals(KEPT_SEED, calibrator.getHomographyEstimator().getSeed());

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);
        assertEquals(KEPT_SEED, calibrator.getIACEstimator().getSeed());
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.MSAC);
        assertEquals(KEPT_SEED, calibrator.getIACEstimator().getSeed());

        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);
        assertEquals(KEPT_SEED, calibrator.getDistortionEstimator().getSeed());
        calibrator.setDistortionMethod(RobustEstimatorMethod.MSAC);
        assertEquals(KEPT_SEED, calibrator.getDistortionEstimator().getSeed());

        assertEquals(KEPT_SEED, calibrator.getSeed());
    }

    /**
     * Checks that two calibrations using the same seed give the same result.
     */
    @Test
    void calibrate_whenSameSeed_givesSameResult() throws Exception {
        final var simulation = new CalibrationSimulation(1, 12, 0.5);
        final var calibrator1 = createCalibrator(simulation);
        final var calibrator2 = createCalibrator(simulation);
        calibrator1.setSeed(REPRODUCIBLE_SEED);
        calibrator2.setSeed(REPRODUCIBLE_SEED);

        calibrator1.calibrate();
        calibrator2.calibrate();

        assertSameResult(calibrator1, calibrator2);

        // repeating the calibration on the same instance also gives the same result
        calibrator1.calibrate();

        assertSameResult(calibrator1, calibrator2);
    }

    /**
     * Calibrates using a circles pattern without distortion.
     */
    @Test
    void calibrate_whenCirclesPatternWithoutDistortion_estimatesIntrinsicParameters()
            throws LockedException, CalibrationException, NotReadyException {
        stubListenerLockChecks();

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
            final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
            calibrator.setListener(listener);
            calibrator.setEstimateRadialDistortion(false);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            verifyNoInteractions(listener);

            // calibrate
            calibrator.calibrate();

            verifyCalibrationWithoutDistortionNotified(calibrator);
            clearInvocations(listener);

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

            // check camera poses were estimated, although distortion was not
            // estimated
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
        final var avgTimeSeconds = (double) (endTime - startTime) / (double) TIMES / (double) 1000;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgHorizontalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "Circles pattern - No distortion avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError +
                " avg vertical focal distance error: " + avgVerticalFocalDistanceError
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
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    /**
     * Calibrates using a QR pattern without distortion.
     */
    @Test
    void calibrate_whenQrPatternWithoutDistortion_estimatesIntrinsicParameters()
            throws LockedException, CalibrationException, NotReadyException {
        stubListenerLockChecks();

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
            final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
            calibrator.setListener(listener);
            calibrator.setEstimateRadialDistortion(false);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            verifyNoInteractions(listener);

            // calibrate
            calibrator.calibrate();

            verifyCalibrationWithoutDistortionNotified(calibrator);
            clearInvocations(listener);

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getHomographyQualityScores());
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            if (Math.abs(intrinsic.getHorizontalFocalLength() - intrinsic2.getHorizontalFocalLength())
                    > 3.0 * ULTRA_LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                    3.0 * ULTRA_LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic.getVerticalFocalLength() - intrinsic2.getVerticalFocalLength())
                    > 3.0 * ULTRA_LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                    3.0 * ULTRA_LARGE_ABSOLUTE_ERROR);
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

            // check camera poses were estimated, although distortion was not
            // estimated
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
        }

        assertTrue(numValid > 0);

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
                + avgHorizontalFocalDistanceError +
                " avg vertical focal distance error: " + avgVerticalFocalDistanceError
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
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    /**
     * Calibrates using a circles pattern with distortion.
     */
    @Test
    void calibrate_whenCirclesPatternWithDistortion_estimatesDistortion()
            throws LockedException, NotReadyException, NotSupportedException,
            DistortionException {
        stubListenerLockChecks();
        stubRadialDistortionLockChecks();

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
            final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
            calibrator.setListener(listener);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(IAC_THRESHOLD);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            verifyNoInteractions(listener);

            // calibrate
            try {
                calibrator.calibrate();
            } catch (final CalibrationException e) {
                continue;
            }

            verifyCalibrationWithDistortionNotified(calibrator);
            clearInvocations(listener);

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
        assertEquals(0.0, avgSkewnessError, ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, ABSOLUTE_ERROR);

        // check that average distortion parameters error is small enough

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
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    /**
     * Checks that the progress goes beyond the part taken by the robust iterations when the polishing is skipped,
     * which always happens with the 4 markers of a QR pattern.
     */
    @Test
    void calibrate_whenPolishingSkipped_notifiesProgressBeyondRobustIterations() throws Exception {
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        final var random = new Random(SKIPPED_POLISHING_SEED);
        final var intrinsic = new PinholeCameraIntrinsicParameters(CalibrationSimulation.FOCAL_LENGTH,
                CalibrationSimulation.FOCAL_LENGTH, CalibrationSimulation.PRINCIPAL_POINT_X,
                CalibrationSimulation.PRINCIPAL_POINT_Y, 0.0);
        final var samples = new ArrayList<CameraCalibratorSample>();
        for (var v = 0; v < SKIPPED_POLISHING_VIEWS; v++) {
            final var axis = new double[]{random.nextDouble() - HALF, random.nextDouble() - HALF, 0.0};
            final var norm = Math.hypot(axis[0], axis[1]);
            axis[0] /= norm;
            axis[1] /= norm;
            final var rotation = new MatrixRotation3D(axis,
                    Math.toRadians(SKIPPED_POLISHING_MIN_TILT + SKIPPED_POLISHING_MIN_TILT * random.nextDouble()));
            final var camera = new PinholeCamera(intrinsic, rotation,
                    new InhomogeneousPoint3D(0.0, 0.0, -SKIPPED_POLISHING_DISTANCE));
            final var markers = new ArrayList<Point2D>();
            for (final var point : pattern.getIdealPoints()) {
                markers.add(camera.project(new InhomogeneousPoint3D(point.getInhomX(), point.getInhomY(), 0.0)));
            }
            samples.add(new CameraCalibratorSample(markers));
        }
        final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
        calibrator.setSeed(SKIPPED_POLISHING_SEED);
        calibrator.setListener(listener);

        calibrator.calibrate();

        assertFalse(calibrator.isPolishingConverged());
        final var progress = ArgumentCaptor.forClass(Float.class);
        verify(listener, atLeastOnce()).onCalibrateProgressChange(eq(calibrator), progress.capture());
        assertTrue(progress.getAllValues().getLast() > HALF);
    }

    /**
     * Calibrates using a QR pattern with distortion.
     */
    @Test
    void calibrate_whenQrPatternWithDistortion_estimatesDistortion()
            throws LockedException, CalibrationException, NotReadyException,
            NotSupportedException, DistortionException {
        stubListenerLockChecks();
        stubRadialDistortionLockChecks();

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
                final var gammaEuler = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);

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
            final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
            calibrator.setListener(listener);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(IAC_THRESHOLD);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            verifyNoInteractions(listener);

            // calibrate
            calibrator.calibrate();

            verifyCalibrationWithDistortionNotified(calibrator);
            clearInvocations(listener);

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

        // check that average distortion parameters error is small enough

        final var msg = "QR pattern - With distortion avg horizontal focal distance error: "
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

    /**
     * Calibrates using a circles pattern with distortion and outliers.
     */
    @Test
    void calibrate_whenCirclesPatternWithDistortionAndOutliers_estimatesDistortion()
            throws LockedException, NotReadyException,
            NotSupportedException, DistortionException {
        stubListenerLockChecks();
        stubRadialDistortionLockChecks();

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
                    if (randomizer.nextInt(0, HUNDRED_PERCENT) < PERCENTAGE_OUTLIERS) {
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
            final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
            calibrator.setListener(listener);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(IAC_THRESHOLD);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            verifyNoInteractions(listener);

            // calibrate
            try {
                calibrator.calibrate();
            } catch (final CalibrationException e) {
                clearInvocations(listener);
                continue;
            }

            verifyCalibrationWithDistortionNotified(calibrator);
            clearInvocations(listener);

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

        // check that average distortion parameters error is small enough

        final var msg = "Circles pattern - With distortion and outliers avg horizontal focal distance error: " +
                avgHorizontalFocalDistanceError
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

    /**
     * Calibrates using a QR pattern with distortion and outliers.
     */
    @Test
    void calibrate_whenQrPatternWithDistortionAndOutliers_estimatesDistortion()
            throws LockedException, CalibrationException, NotReadyException,
            NotSupportedException, DistortionException {
        stubListenerLockChecks();
        stubRadialDistortionLockChecks();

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
            k2 = k2 * k2;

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
                    if (randomizer.nextInt(0, HUNDRED_PERCENT) < PERCENTAGE_OUTLIERS) {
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
            final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
            calibrator.setListener(listener);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(IAC_THRESHOLD);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            verifyNoInteractions(listener);

            // calibrate
            calibrator.calibrate();

            verifyCalibrationWithDistortionNotified(calibrator);
            clearInvocations(listener);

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

        // check that average distortion parameters error is small enough

        final var msg = "QR pattern - With distortion and outliers avg horizontal focal distance error: " +
                avgHorizontalFocalDistanceError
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

    /**
     * Calibrates using random patterns with distortion and outliers.
     */
    @Test
    void calibrate_whenMixedPatternsWithDistortionAndOutliers_estimatesDistortion()
            throws LockedException, NotReadyException,
            NotSupportedException, DistortionException {
        stubListenerLockChecks();
        stubRadialDistortionLockChecks();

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
                    if (randomizer.nextInt(0, HUNDRED_PERCENT) < PERCENTAGE_OUTLIERS) {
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
                // proportion and a random pattern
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
            final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
            calibrator.setListener(listener);
            calibrator.setEstimateRadialDistortion(true);
            calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
            calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
            calibrator.setIACEstimatorThreshold(IAC_THRESHOLD);

            // check correctness
            assertTrue(calibrator.isReady());
            assertFalse(calibrator.isLocked());

            verifyNoInteractions(listener);

            // calibrate
            try {
                calibrator.calibrate();
            } catch (final CalibrationException e) {
                clearInvocations(listener);
                continue;
            }

            verifyCalibrationWithDistortionNotified(calibrator);
            clearInvocations(listener);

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

            numValid++;

            assertTrue(estimatedCams > 0);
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

        // check that average distortion parameters error is small enough
        final var msg = "Mixed pattern - With distortion and outliers avg horizontal focal distance error: " +
                avgHorizontalFocalDistanceError +
                " avg vertical focal distance error: " + avgVerticalFocalDistanceError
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

    /**
     * Calibrates using markers sampled on a real device.
     */
    @Test
    void calibrate_whenRealData_estimatesParameters() throws LockedException, CalibrationException, NotReadyException {
        stubListenerLockChecks();
        stubRadialDistortionLockChecks();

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
        final var sample1 = new CameraCalibratorSample(pattern, sampledPoints1);
        final var sample2 = new CameraCalibratorSample(pattern, sampledPoints2);
        final var sample3 = new CameraCalibratorSample(pattern, sampledPoints3);
        final var sample4 = new CameraCalibratorSample(pattern, sampledPoints4);
        final var sample5 = new CameraCalibratorSample(pattern, sampledPoints5);

        samples.add(sample1);
        samples.add(sample2);
        samples.add(sample3);
        samples.add(sample4);
        samples.add(sample5);

        // create calibrator
        final var calibrator = new AlternatingCameraCalibrator(pattern, samples);
        calibrator.setListener(listener);
        calibrator.setEstimateRadialDistortion(true);
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setIACEstimatorThreshold(REAL_IAC_THRESHOLD);
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);

        // check correctness
        assertTrue(calibrator.isReady());
        assertFalse(calibrator.isLocked());

        verifyNoInteractions(listener);

        // calibrate
        calibrator.calibrate();

        verifyCalibrationWithDistortionNotified(calibrator);
        clearInvocations(listener);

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

        final var msg = "Real data - focal length: " + horizontalFocalLength + "Distortion K1: " + k1 + " K2: " + k2;
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, msg);
    }

    /**
     * Checks that markers transformed to infinity are ignored.
     */
    @Test
    void estimateRadialDistortion_whenSomeMarkersAreAtInfinity_ignoresThem() throws Exception {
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
        for (var x = 0; x <= MAX_GRID_COORDINATE; x++) {
            for (var y = 0; y <= MAX_GRID_COORDINATE; y++) {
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
        assertEquals(NUM_INFINITE_MARKERS, numInfinite);

        final var sample = new CameraCalibratorSample(sampledMarkers);
        sample.setHomography(homography);

        final var calibrator = new AlternatingCameraCalibrator();
        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);
        calibrator.samples = List.of(sample);
        calibrator.intrinsic = new PinholeCameraIntrinsicParameters(1.0, 1.0, 0.0, 0.0, 0.0);

        // markers at infinity are ignored
        final var error = calibrator.estimateRadialDistortion(idealMarkers);

        assertEquals(0.0, error, ABSOLUTE_ERROR);
        assertEquals(expectedDistortion.getK1(), calibrator.getDistortion().getK1(), ABSOLUTE_ERROR);
        assertEquals(expectedDistortion.getK2(), calibrator.getDistortion().getK2(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that sampled markers that are not finite are ignored.
     */
    @Test
    void estimateRadialDistortion_whenSampledMarkerIsNotFinite_ignoresMarker() throws Exception {
        for (final var value : new double[]{Double.NaN, Double.POSITIVE_INFINITY}) {
            final var expectedDistortion = new RadialDistortion(1e-2, 1e-3);

            final var idealMarkers = new ArrayList<Point2D>();
            final var sampledMarkers = new ArrayList<Point2D>();
            for (var x = MIN_CENTERED_GRID_COORDINATE; x <= 2; x++) {
                for (var y = MIN_CENTERED_GRID_COORDINATE; y <= 2; y++) {
                    final var idealMarker = new InhomogeneousPoint2D(x, y);
                    idealMarkers.add(idealMarker);
                    sampledMarkers.add(expectedDistortion.distort(idealMarker));
                }
            }
            final var notFiniteMarker = new InhomogeneousPoint2D(value, value);
            sampledMarkers.set(0, notFiniteMarker);

            final var sample = new CameraCalibratorSample(sampledMarkers);
            sample.setHomography(new ProjectiveTransformation2D());

            final var calibrator = new AlternatingCameraCalibrator();
            calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);
            calibrator.samples = List.of(sample);
            calibrator.intrinsic = new PinholeCameraIntrinsicParameters(1.0, 1.0, 0.0, 0.0, 0.0);

            final var error = calibrator.estimateRadialDistortion(idealMarkers);

            assertEquals(0.0, error, ABSOLUTE_ERROR);
            assertEquals(expectedDistortion.getK1(), calibrator.getDistortion().getK1(), ABSOLUTE_ERROR);
            assertEquals(expectedDistortion.getK2(), calibrator.getDistortion().getK2(), ABSOLUTE_ERROR);

            // marker that is not finite is kept, and the remaining ones are undistorted
            final var undistortedMarkers = sample.getUndistortedMarkers();
            assertEquals(idealMarkers.size(), undistortedMarkers.size());
            assertSame(notFiniteMarker, undistortedMarkers.getFirst());
            for (var i = 1; i < idealMarkers.size(); i++) {
                assertEquals(0.0, idealMarkers.get(i).distanceTo(undistortedMarkers.get(i)), MARKER_ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * Checks the default maximum number of polishing iterations.
     */
    @Test
    void getMaxPolishingIterations_whenDefault_returnsDefaultValue() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertEquals(AlternatingCameraCalibrator.DEFAULT_MAX_POLISHING_ITERATIONS,
                calibrator.getMaxPolishingIterations());
    }

    /**
     * Checks that the maximum number of polishing iterations is updated.
     */
    @Test
    void setMaxPolishingIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator();

        calibrator.setMaxPolishingIterations(NEW_MAX_ITERATIONS);

        assertEquals(NEW_MAX_ITERATIONS, calibrator.getMaxPolishingIterations());
    }

    /**
     * Checks that a maximum of zero polishing iterations is rejected.
     */
    @Test
    void setMaxPolishingIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setMaxPolishingIterations(0));
    }

    /**
     * Checks that there is no covariance nor converged polishing before calibrating.
     */
    @Test
    void getCovariance_whenNotCalibrated_returnsNull() {
        final var calibrator = new AlternatingCameraCalibrator();

        assertNull(calibrator.getCovariance());
        assertFalse(calibrator.isPolishingConverged());
    }

    /**
     * Checks that the polishing converges, giving accurate parameters that reproject the markers better than the
     * robust iterations alone. The default homography estimator discards valid markers of this scene, and which ones
     * depends on rounding errors that change between platforms, so another one that always selects the same is used.
     */
    @Test
    void calibrate_whenDistortionEstimated_polishingConvergesAndLowersReprojectionError() throws Exception {
        final var simulation = createAcceptanceSimulation(0, 1.0, CalibrationSimulation.K1,
                CalibrationSimulation.K2);
        final var robust = createAcceptanceCalibrator(simulation);
        robust.setHomographyMethod(RobustEstimatorMethod.RANSAC);
        robust.setHomographyEstimatorThreshold(POLISHED_HOMOGRAPHY_THRESHOLD);
        robust.setMaxPolishingIterations(1);
        robust.calibrate();
        final var robustError = reprojectionError(robust, simulation);

        final var calibrator = createAcceptanceCalibrator(createAcceptanceSimulation(
                0, 1.0, CalibrationSimulation.K1, CalibrationSimulation.K2));
        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);
        calibrator.setHomographyEstimatorThreshold(POLISHED_HOMOGRAPHY_THRESHOLD);
        calibrator.calibrate();
        final var error = reprojectionError(calibrator, simulation);

        assertTrue(calibrator.isPolishingConverged());
        assertTrue(error < robustError, () -> error + " >= " + robustError);
        assertTrue(error < POLISHED_REPROJECTION_ERROR, () -> "error " + error);
        assertEquals(CalibrationSimulation.FOCAL_LENGTH,
                calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength(), POLISHED_FOCAL_LENGTH_ERROR);
        assertEquals(CalibrationSimulation.K1, calibrator.getDistortion().getK1(), POLISHED_K1_ERROR);
        assertEquals(calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength(),
                calibrator.getEstimatedImageOfAbsoluteConic().getIntrinsicParameters().getHorizontalFocalLength(),
                0.0);
    }

    /**
     * Checks that a calibration that does not converge within the allowed polishing iterations has no covariance.
     */
    @Test
    void calibrate_whenPolishingDoesNotConverge_returnsNullCovariance() throws Exception {
        final var calibrator = createAcceptanceCalibrator(createAcceptanceSimulation(
                0, 1.0, CalibrationSimulation.K1, CalibrationSimulation.K2));
        calibrator.setMaxPolishingIterations(1);

        calibrator.calibrate();

        assertFalse(calibrator.isPolishingConverged());
        assertNull(calibrator.getCovariance());
        assertNotNull(calibrator.getEstimatedIntrinsicParameters());
        assertNotNull(calibrator.getDistortion());
    }

    /**
     * Checks that the result is polished but has no covariance when it is not kept.
     */
    @Test
    void calibrate_whenCovarianceNotKeptAndDistortionEstimated_returnsNullCovariance() throws Exception {
        final var calibrator = createAcceptanceCalibrator(createAcceptanceSimulation(
                0, 1.0, CalibrationSimulation.K1, CalibrationSimulation.K2));
        calibrator.setCovarianceKept(false);

        calibrator.calibrate();

        assertTrue(calibrator.isPolishingConverged());
        assertNull(calibrator.getCovariance());
    }

    /**
     * Checks that nothing is polished when the noise cannot be estimated because patterns only have 4 markers.
     */
    @Test
    void calibrate_whenFourMarkersAndDistortionEstimated_doesNotPolish() throws Exception {
        final var simulation = new CalibrationSimulation(SEED, ACCEPTANCE_VIEWS, 0.0,
                Pattern2D.create(Pattern2DType.QR));
        final var calibrator = new AlternatingCameraCalibrator(simulation.pattern, simulation.samples);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setSeed(ESTIMATOR_SEED);

        calibrator.calibrate();

        assertFalse(calibrator.isPolishingConverged());
        assertNull(calibrator.getCovariance());
    }

    /**
     * Checks that the view results and the conic match the final parameters when the polishing does not converge.
     */
    @Test
    void calibrate_whenPolishingDoesNotConverge_matchesViewResultsToFinalParameters() throws Exception {
        final var simulation = createAcceptanceSimulation(0, 1.0, CalibrationSimulation.K1,
                CalibrationSimulation.K2);
        final var calibrator = createAcceptanceCalibrator(simulation);
        calibrator.setMaxPolishingIterations(AlternatingCameraCalibrator.MIN_MAX_POLISHING_ITERATIONS);

        calibrator.calibrate();

        assertFalse(calibrator.isPolishingConverged());
        assertViewResultsMatchFinalParameters(calibrator, simulation);
    }

    /**
     * Checks that the view results and the conic match the final parameters when the polishing is not run because
     * patterns only have 4 markers.
     */
    @Test
    void calibrate_whenPolishingNotRun_matchesViewResultsToFinalParameters() throws Exception {
        final var simulation = new CalibrationSimulation(SEED, ACCEPTANCE_VIEWS, 0.0,
                Pattern2D.create(Pattern2DType.QR));
        final var calibrator = new AlternatingCameraCalibrator(simulation.pattern, simulation.samples);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setSeed(ESTIMATOR_SEED);

        calibrator.calibrate();

        assertFalse(calibrator.isPolishingConverged());
        assertViewResultsMatchFinalParameters(calibrator, simulation);
    }

    /**
     * Checks that a view whose pose cannot be computed after the polishing does not converge is left without
     * homography and cameras, while the calibration succeeds and the remaining views keep theirs.
     */
    @Test
    void calibrate_whenPoseFailsAfterPolishingDoesNotConverge_leavesViewWithoutResults() throws Exception {
        final var simulation = createAcceptanceSimulation(0, 1.0, CalibrationSimulation.K1,
                CalibrationSimulation.K2);
        final var failing = new CameraCalibratorSample(simulation.samples.getFirst().getSampledMarkers()) {
            /**
             * Indicates whether the pose has already been computed.
             */
            private boolean computed;

            /**
             * Computes the pose the first time it is called, and fails afterwards.
             */
            @Override
            protected void computeCameraPose(final PinholeCameraIntrinsicParameters intrinsic)
                    throws CalibrationException {
                if (computed) {
                    throw new CalibrationException();
                }
                computed = true;
                super.computeCameraPose(intrinsic);
            }
        };
        simulation.samples.set(0, failing);
        final var calibrator = createAcceptanceCalibrator(simulation);
        calibrator.setMaxIterations(AlternatingCameraCalibrator.MIN_MAX_ITERATIONS);
        calibrator.setMaxPolishingIterations(AlternatingCameraCalibrator.MIN_MAX_POLISHING_ITERATIONS);

        calibrator.calibrate();

        assertFalse(calibrator.isPolishingConverged());
        assertNull(failing.getHomography());
        assertNull(failing.getRotation());
        assertNull(failing.getCameraCenter());
        assertNull(failing.getCamera());
        assertNull(failing.getDistortedCamera());
        for (var i = 1; i < ACCEPTANCE_VIEWS; i++) {
            final var sample = simulation.samples.get(i);
            assertNotNull(sample.getCamera());
            assertNotNull(sample.getDistortedCamera());
        }
    }

    /**
     * Checks that a view whose homography is estimated in the first robust iteration but not in the following ones has
     * no distorted camera, although it keeps the pose of that first iteration.
     */
    @Test
    void calibrate_whenHomographyFailsAfterFirstIteration_leavesViewWithoutDistortedCamera() throws Exception {
        final var simulation = createAcceptanceSimulation(0, 1.0, CalibrationSimulation.K1,
                CalibrationSimulation.K2);
        final var failing = new CameraCalibratorSample(simulation.samples.getFirst().getSampledMarkers()) {
            /**
             * Indicates whether the homography has already been estimated.
             */
            private boolean estimated;

            /**
             * Estimates the homography the first time it is called, and fails afterwards.
             */
            @Override
            protected Transformation2D estimateHomography(
                    final PointCorrespondenceProjectiveTransformation2DRobustEstimator estimator,
                    final List<Point2D> idealPatternMarkers) throws LockedException, NotReadyException,
                    RobustEstimatorException, CoincidentPointsException {
                if (estimated) {
                    throw new NotReadyException();
                }
                estimated = true;
                return super.estimateHomography(estimator, idealPatternMarkers);
            }
        };
        simulation.samples.set(0, failing);
        final var calibrator = createAcceptanceCalibrator(simulation);

        calibrator.calibrate();

        assertNull(failing.getHomography());
        assertNotNull(failing.getCamera());
        assertNull(failing.getDistortedCamera());
        assertNotNull(calibrator.getEstimatedDistortedCamera());
        for (var i = 1; i < ACCEPTANCE_VIEWS; i++) {
            assertNotNull(simulation.samples.get(i).getDistortedCamera());
        }
    }

    /**
     * Checks that seeded calibrations of the same data give the same polished result and covariance.
     */
    @Test
    void calibrate_whenSameSeedAndDistortionEstimated_givesSameCovariance() throws Exception {
        final var calibrator1 = createAcceptanceCalibrator(createAcceptanceSimulation(
                0, 1.0, CalibrationSimulation.K1, CalibrationSimulation.K2));
        final var calibrator2 = createAcceptanceCalibrator(createAcceptanceSimulation(
                0, 1.0, CalibrationSimulation.K1, CalibrationSimulation.K2));

        calibrator1.calibrate();
        calibrator2.calibrate();

        assertSameResult(calibrator1, calibrator2);
        assertEquals(calibrator1.getCovariance(), calibrator2.getCovariance());
    }

    /**
     * Checks that with a principal point at the origin and an unknown aspect ratio, the covariance of the principal
     * point and of the skewness is zero.
     */
    @Test
    void calibrate_whenPrincipalPointAtOrigin_returnsZeroCovarianceOfFixedParameters() throws Exception {
        final var simulation = createAcceptanceSimulation(0, 1.0, CalibrationSimulation.K1,
                CalibrationSimulation.K2);
        for (final var sample : simulation.samples) {
            final var centered = new ArrayList<Point2D>();
            for (final var marker : sample.getSampledMarkers()) {
                centered.add(new InhomogeneousPoint2D(
                        marker.getInhomX() - CalibrationSimulation.PRINCIPAL_POINT_X,
                        marker.getInhomY() - CalibrationSimulation.PRINCIPAL_POINT_Y));
            }
            sample.setSampledMarkers(centered);
        }
        final var calibrator = createAcceptanceCalibrator(simulation);
        calibrator.setZeroSkewness(true);
        calibrator.setPrincipalPointAtOrigin(true);
        calibrator.setFocalDistanceAspectRatioKnown(false);

        calibrator.calibrate();

        assertTrue(calibrator.isPolishingConverged());
        final var covariance = calibrator.getCovariance();
        assertTrue(covariance.getElementAt(0, 0) > 0.0);
        assertTrue(covariance.getElementAt(1, 1) > 0.0);
        for (final var fixed : new int[]{
                HORIZONTAL_PRINCIPAL_POINT_INDEX, VERTICAL_PRINCIPAL_POINT_INDEX, SKEWNESS_INDEX}) {
            for (var i = 0; i < covariance.getRows(); i++) {
                assertEquals(0.0, covariance.getElementAt(fixed, i), 0.0);
                assertEquals(0.0, covariance.getElementAt(i, fixed), 0.0);
            }
        }
    }

    /**
     * Checks that the predicted standard deviation of every parameter matches the spread observed over several
     * calibrations, with and without distortion.
     */
    @Test
    void calibrate_whenNoisySamples_returnsCovarianceMatchingSpread() throws Exception {
        assertCovarianceMatchesSpread(false, 0.0, 0.0);
        assertCovarianceMatchesSpread(true, CalibrationSimulation.K1, CalibrationSimulation.K2);
    }

    /**
     * Checks that a known aspect ratio ties the covariance of the vertical focal length to the one of the horizontal
     * focal length.
     */
    @Test
    void calibrate_whenKnownAspectRatio_tiesFocalLengthCovariance() throws Exception {
        for (final var estimateDistortion : new boolean[]{false, true}) {
            final var calibrator = createAcceptanceCalibrator(createAcceptanceSimulation(0, KNOWN_ASPECT_RATIO,
                    estimateDistortion ? CalibrationSimulation.K1 : 0.0,
                    estimateDistortion ? CalibrationSimulation.K2 : 0.0));
            calibrator.setEstimateRadialDistortion(estimateDistortion);
            calibrator.setZeroSkewness(true);
            calibrator.setFocalDistanceAspectRatioKnown(true);
            calibrator.setFocalDistanceAspectRatio(KNOWN_ASPECT_RATIO);

            calibrator.calibrate();

            final var covariance = calibrator.getCovariance();
            final var variance = covariance.getElementAt(0, 0);
            assertTrue(variance > 0.0);
            final var tied = KNOWN_ASPECT_RATIO * KNOWN_ASPECT_RATIO * variance;
            assertEquals(tied, covariance.getElementAt(1, 1), RELATIVE_ERROR * tied);
            assertEquals(KNOWN_ASPECT_RATIO * variance, covariance.getElementAt(0, 1), RELATIVE_ERROR * tied);
            assertEquals(KNOWN_ASPECT_RATIO * variance, covariance.getElementAt(1, 0), RELATIVE_ERROR * tied);
            for (var i = 0; i < covariance.getRows(); i++) {
                assertEquals(0.0, covariance.getElementAt(SKEWNESS_INDEX, i), 0.0);
                assertEquals(0.0, covariance.getElementAt(i, SKEWNESS_INDEX), 0.0);
            }
        }
    }

    /**
     * Calibrates several noisy repetitions of the simulation of the acceptance tests and checks that the predicted
     * standard deviation of every parameter is close to the observed one.
     *
     * @param estimateDistortion true to estimate radial distortion.
     * @param k1                 first distortion coefficient of the simulation.
     * @param k2                 second distortion coefficient of the simulation.
     * @throws Exception if a calibration fails.
     */
    private static void assertCovarianceMatchesSpread(
            final boolean estimateDistortion, final double k1, final double k2) throws Exception {
        final var size = INTRINSIC_PARAMETERS + (estimateDistortion ? DISTORTION_PARAMETERS : 0);
        // every calibration is independent and seeded, hence they are run in parallel
        final var results = IntStream.range(0, REPETITIONS).parallel()
                .mapToObj(seed -> calibrateRepetition(seed, estimateDistortion, k1, k2, size))
                .toList();

        final var sums = new double[size];
        final var squares = new double[size];
        final var predicted = new double[size];
        for (final var result : results) {
            for (var i = 0; i < size; i++) {
                sums[i] += result[0][i];
                squares[i] += result[0][i] * result[0][i];
                predicted[i] += result[1][i];
            }
        }

        final var ratios = new double[size];
        final var observed = new double[size];
        for (var i = 0; i < size; i++) {
            final var mean = sums[i] / REPETITIONS;
            observed[i] = Math.sqrt((squares[i] - REPETITIONS * mean * mean) / (REPETITIONS - 1));
            ratios[i] = predicted[i] / REPETITIONS / observed[i];
        }
        final var message = "distortion " + estimateDistortion + ", ratios " + Arrays.toString(ratios)
                + ", observed " + Arrays.toString(observed);
        Logger.getLogger(AlternatingCameraCalibratorTest.class.getName()).log(Level.INFO, message);
        for (final var ratio : ratios) {
            assertTrue(ratio >= MIN_DEVIATION_RATIO && ratio <= MAX_DEVIATION_RATIO, message);
        }
    }

    /**
     * Calibrates one noisy repetition of the simulation of the acceptance tests.
     *
     * @param seed               seed of the noise.
     * @param estimateDistortion true to estimate radial distortion.
     * @param k1                 first distortion coefficient of the simulation.
     * @param k2                 second distortion coefficient of the simulation.
     * @param size               number of estimated parameters.
     * @return the estimated parameters and their predicted standard deviations.
     */
    private static double[][] calibrateRepetition(
            final int seed, final boolean estimateDistortion, final double k1, final double k2, final int size) {
        try {
            final var calibrator = createAcceptanceCalibrator(createAcceptanceSimulation(seed, 1.0, k1, k2));
            calibrator.setEstimateRadialDistortion(estimateDistortion);

            calibrator.calibrate();

            final var intrinsic = calibrator.getEstimatedIntrinsicParameters();
            final var values = new double[size];
            values[0] = intrinsic.getHorizontalFocalLength();
            values[1] = intrinsic.getVerticalFocalLength();
            values[HORIZONTAL_PRINCIPAL_POINT_INDEX] = intrinsic.getHorizontalPrincipalPoint();
            values[VERTICAL_PRINCIPAL_POINT_INDEX] = intrinsic.getVerticalPrincipalPoint();
            values[SKEWNESS_INDEX] = intrinsic.getSkewness();
            if (estimateDistortion) {
                values[INTRINSIC_PARAMETERS] = calibrator.getDistortion().getK1();
                values[INTRINSIC_PARAMETERS + 1] = calibrator.getDistortion().getK2();
            }

            final var covariance = calibrator.getCovariance();
            assertNotNull(covariance, "seed " + seed);
            assertEquals(size, covariance.getRows());
            assertEquals(size, covariance.getColumns());
            final var deviations = new double[size];
            for (var i = 0; i < size; i++) {
                deviations[i] = Math.sqrt(covariance.getElementAt(i, i));
            }
            return new double[][]{values, deviations};
        } catch (final Exception e) {
            throw new AssertionError("calibration of seed " + seed + " failed", e);
        }
    }

    /**
     * Creates the simulation of the acceptance tests.
     *
     * @param seed        seed of the noise.
     * @param aspectRatio ratio between the vertical and horizontal focal lengths.
     * @param k1          first distortion coefficient.
     * @param k2          second distortion coefficient.
     * @return the simulation.
     * @throws Exception if the simulation cannot be built.
     */
    private static CalibrationSimulation createAcceptanceSimulation(
            final long seed, final double aspectRatio, final double k1, final double k2) throws Exception {
        return new CalibrationSimulation(seed, ACCEPTANCE_VIEWS, ACCEPTANCE_NOISE, aspectRatio, k1, k2);
    }

    /**
     * Creates a seeded calibrator of a simulation that estimates skewness and principal point.
     *
     * @param simulation simulation to be calibrated.
     * @return the calibrator.
     * @throws LockedException never, the calibrator is not running.
     */
    private static AlternatingCameraCalibrator createAcceptanceCalibrator(final CalibrationSimulation simulation)
            throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator(simulation.pattern, simulation.samples);
        calibrator.setZeroSkewness(false);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setSeed(ESTIMATOR_SEED);
        return calibrator;
    }

    /**
     * Asserts that the conic, and the homography and camera of every view, correspond to the estimated intrinsic
     * parameters and radial distortion.
     *
     * @param calibrator calibrator that has been run.
     * @param simulation data that has been calibrated.
     * @throws Exception if the expected results cannot be computed.
     */
    private static void assertViewResultsMatchFinalParameters(
            final AlternatingCameraCalibrator calibrator, final CalibrationSimulation simulation) throws Exception {
        final var intrinsic = calibrator.getEstimatedIntrinsicParameters();
        assertSameIntrinsicParameters(intrinsic,
                calibrator.getEstimatedImageOfAbsoluteConic().getIntrinsicParameters());

        final var distortion = calibrator.getDistortion();
        final var ideal = simulation.pattern.getIdealPoints();
        final var samples = calibrator.getSamples();
        for (var s = 0; s < samples.size(); s++) {
            final var sample = samples.get(s);
            assertNotNull(sample.getCamera());
            assertSameIntrinsicParameters(intrinsic, sample.getCamera().getIntrinsicParameters());

            final var poseEstimator = new CameraPoseEstimator();
            poseEstimator.estimate(intrinsic, sample.getHomography());
            assertSameUpToScale(poseEstimator.getCamera().getInternalMatrix(), sample.getCamera().getInternalMatrix());

            final var undistorted = new ArrayList<Point2D>();
            for (final var marker : sample.getSampledMarkers()) {
                final var point = new InhomogeneousPoint2D();
                distortion.undistort(marker, point, REFIT_UNDISTORT_ITERATIONS, REFIT_UNDISTORT_TOLERANCE);
                undistorted.add(point);
            }
            final var fit = HomographyFit.fit(sample.getHomography(), ideal, undistorted,
                    calibrator.getHomographyInliers().get(s), REFIT_ITERATIONS);
            assertNotNull(fit);

            final var expected = fit.getHomography().transformPointsAndReturnNew(ideal);
            final var actual = sample.getHomography().transformPointsAndReturnNew(ideal);
            for (var i = 0; i < ideal.size(); i++) {
                assertEquals(0.0, expected.get(i).distanceTo(actual.get(i)), FINAL_PARAMETERS_ERROR);
            }
        }
    }

    /**
     * Asserts that two sets of intrinsic parameters are equal up to the error allowed for view results.
     *
     * @param expected expected intrinsic parameters.
     * @param actual   actual intrinsic parameters.
     */
    private static void assertSameIntrinsicParameters(
            final PinholeCameraIntrinsicParameters expected, final PinholeCameraIntrinsicParameters actual) {
        assertEquals(expected.getHorizontalFocalLength(), actual.getHorizontalFocalLength(), FINAL_PARAMETERS_ERROR);
        assertEquals(expected.getVerticalFocalLength(), actual.getVerticalFocalLength(), FINAL_PARAMETERS_ERROR);
        assertEquals(expected.getSkewness(), actual.getSkewness(), FINAL_PARAMETERS_ERROR);
        assertEquals(expected.getHorizontalPrincipalPoint(), actual.getHorizontalPrincipalPoint(),
                FINAL_PARAMETERS_ERROR);
        assertEquals(expected.getVerticalPrincipalPoint(), actual.getVerticalPrincipalPoint(),
                FINAL_PARAMETERS_ERROR);
    }

    /**
     * Asserts that two camera matrices are equal up to scale.
     *
     * @param expected expected matrix.
     * @param actual   actual matrix.
     */
    private static void assertSameUpToScale(final Matrix expected, final Matrix actual) {
        final var expectedValues = expected.getBuffer();
        final var actualValues = actual.getBuffer();
        var product = 0.0;
        var expectedNorm = 0.0;
        var actualNorm = 0.0;
        for (var i = 0; i < expectedValues.length; i++) {
            product += expectedValues[i] * actualValues[i];
            expectedNorm += expectedValues[i] * expectedValues[i];
            actualNorm += actualValues[i] * actualValues[i];
        }
        final var expectedScale = Math.sqrt(expectedNorm);
        // the sign of the matrix of a camera is arbitrary
        final var actualScale = Math.copySign(Math.sqrt(actualNorm), product);
        for (var i = 0; i < expectedValues.length; i++) {
            assertEquals(expectedValues[i] / expectedScale, actualValues[i] / actualScale, FINAL_PARAMETERS_ERROR);
        }
    }

    /**
     * Computes the root mean square distance between the sampled markers and the ones predicted by a calibration.
     *
     * @param calibrator calibrator that has been run.
     * @param simulation data that has been calibrated.
     * @return root mean square reprojection error.
     * @throws Exception if a marker cannot be predicted.
     */
    private static double reprojectionError(
            final AlternatingCameraCalibrator calibrator, final CalibrationSimulation simulation) throws Exception {
        final var distortion = calibrator.getDistortion();
        final var ideal = simulation.pattern.getIdealPoints();
        var sum = 0.0;
        var count = 0;
        for (final var sample : calibrator.getSamples()) {
            final var predicted = sample.getHomography().transformPointsAndReturnNew(ideal);
            for (var i = 0; i < ideal.size(); i++) {
                final var distance = distortion.distort(predicted.get(i))
                        .distanceTo(sample.getSampledMarkers().get(i));
                sum += distance * distance;
                count++;
            }
        }
        return Math.sqrt(sum / count);
    }

    /**
     * Asserts the settings that do not depend on the constructor arguments of a new calibrator.
     *
     * @param calibrator calibrator just created.
     */
    private static void assertDefaultSettings(final AlternatingCameraCalibrator calibrator) {
        assertEquals(AlternatingCameraCalibrator.DEFAULT_MAX_ITERATIONS, calibrator.getMaxIterations());
        assertEquals(AlternatingCameraCalibrator.DEFAULT_CONVERGENCE_THRESHOLD, calibrator.getConvergenceThreshold(),
                0.0);
        assertEquals(AlternatingCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD, calibrator.getDistortionMethod());
        assertEquals(AlternatingCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionEstimator().getMethod());
        assertTrue(calibrator.getDistortionEstimatorThreshold() > 0);
        assertEquals(calibrator.getDistortionEstimator().getConfidence(), calibrator.getDistortionEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getDistortionEstimator().getMaxIterations(),
                calibrator.getDistortionEstimatorMaxIterations());
        assertEquals(CameraCalibratorMethod.ALTERNATING_CALIBRATOR, calibrator.getMethod());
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
        assertTrue(calibrator.getHomographyEstimatorThreshold() > 0);
        assertEquals(calibrator.getHomographyEstimator().getConfidence(), calibrator.getHomographyEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());
        assertTrue(calibrator.getIACEstimatorThreshold() > 0);
        assertEquals(calibrator.getIACEstimator().getConfidence(), calibrator.getIACEstimatorConfidence(), 0.0);
        assertEquals(calibrator.getIACEstimator().getMaxIterations(), calibrator.getIACEstimatorMaxIterations());
        assertNull(calibrator.getListener());
    }

    /**
     * Makes the listener check that the calibrator is locked on every notification common to all calibrations.
     */
    private void stubListenerLockChecks() {
        doAnswer(lockCheck()).when(listener).onCalibrateStart(any());
        doAnswer(lockCheck()).when(listener).onCalibrateEnd(any());
        // progress might not be notified at all
        lenient().doAnswer(lockCheck()).when(listener).onCalibrateProgressChange(any(), anyFloat());
        doAnswer(lockCheck()).when(listener).onIntrinsicParametersEstimationStarts(any());
        doAnswer(lockCheck()).when(listener).onIntrinsicParametersEstimationEnds(any(), any());
    }

    /**
     * Makes the listener check that the calibrator is locked while radial distortion is estimated.
     */
    private void stubRadialDistortionLockChecks() {
        doAnswer(lockCheck()).when(listener).onRadialDistortionEstimationStarts(any());
        doAnswer(lockCheck()).when(listener).onRadialDistortionEstimationEnds(any(), any());
    }

    /**
     * Creates an answer checking that the notifying calibrator is locked.
     *
     * @return the answer.
     */
    private Answer<Void> lockCheck() {
        return invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        };
    }

    /**
     * Verifies the notifications of the calibration and of the intrinsic parameters estimation.
     *
     * @param calibrator calibrator that has been run.
     */
    private void verifyIntrinsicCalibrationNotified(final AlternatingCameraCalibrator calibrator) {
        verify(listener).onCalibrateStart(calibrator);
        verify(listener).onCalibrateEnd(calibrator);
        verify(listener, atLeast(0)).onCalibrateProgressChange(eq(calibrator), anyFloat());
        verify(listener, atLeastOnce()).onIntrinsicParametersEstimationStarts(calibrator);
        verify(listener, atLeastOnce()).onIntrinsicParametersEstimationEnds(eq(calibrator), any());
    }

    /**
     * Verifies the notifications of a calibration that does not estimate radial distortion.
     *
     * @param calibrator calibrator that has been run.
     */
    private void verifyCalibrationWithoutDistortionNotified(final AlternatingCameraCalibrator calibrator) {
        verifyIntrinsicCalibrationNotified(calibrator);
        verify(listener, never()).onRadialDistortionEstimationStarts(any());
        verify(listener, never()).onRadialDistortionEstimationEnds(any(), any());
    }

    /**
     * Verifies the notifications of a calibration that estimates radial distortion.
     *
     * @param calibrator calibrator that has been run.
     */
    private void verifyCalibrationWithDistortionNotified(final AlternatingCameraCalibrator calibrator) {
        verifyIntrinsicCalibrationNotified(calibrator);
        verify(listener, atLeastOnce()).onRadialDistortionEstimationStarts(calibrator);
        verify(listener, atLeastOnce()).onRadialDistortionEstimationEnds(eq(calibrator), any());
    }

    /**
     * Creates a calibrator for a simulation.
     *
     * @param simulation simulated calibration data.
     * @return the calibrator.
     * @throws LockedException never, the calibrator is not running.
     */
    private static AlternatingCameraCalibrator createCalibrator(final CalibrationSimulation simulation)
            throws LockedException {
        final var calibrator = new AlternatingCameraCalibrator(simulation.pattern, simulation.samples);
        calibrator.setZeroSkewness(true);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setFocalDistanceAspectRatioKnown(true);
        calibrator.setFocalDistanceAspectRatio(1.0);
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setIACEstimatorThreshold(IAC_THRESHOLD);
        return calibrator;
    }

    /**
     * Asserts that two calibrators estimated exactly the same parameters.
     *
     * @param calibrator1 first calibrator.
     * @param calibrator2 second calibrator.
     */
    private static void assertSameResult(
            final AlternatingCameraCalibrator calibrator1, final AlternatingCameraCalibrator calibrator2) {
        final var intrinsic1 = calibrator1.getEstimatedIntrinsicParameters();
        final var intrinsic2 = calibrator2.getEstimatedIntrinsicParameters();
        assertEquals(intrinsic1.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(), 0.0);
        assertEquals(intrinsic1.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(), 0.0);
        assertEquals(intrinsic1.getHorizontalPrincipalPoint(), intrinsic2.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(intrinsic1.getVerticalPrincipalPoint(), intrinsic2.getVerticalPrincipalPoint(), 0.0);
        assertEquals(intrinsic1.getSkewness(), intrinsic2.getSkewness(), 0.0);
        assertEquals(calibrator1.getDistortion().getK1(), calibrator2.getDistortion().getK1(), 0.0);
        assertEquals(calibrator1.getDistortion().getK2(), calibrator2.getDistortion().getK2(), 0.0);
    }

    /**
     * Asserts that a running calibrator is locked and rejects changes.
     *
     * @param calibrator calibrator being run.
     */
    private void assertLocked(final AlternatingCameraCalibrator calibrator) {
        assertThrows(LockedException.class, () -> calibrator.setMaxIterations(1));
        assertThrows(LockedException.class, () -> calibrator.setMaxPolishingIterations(1));
        assertThrows(LockedException.class, () -> calibrator.setConvergenceThreshold(CONVERGENCE_THRESHOLD));
        assertThrows(LockedException.class, () -> calibrator.setDistortionMethod(RobustEstimatorMethod.LMEDS));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorThreshold(1.0));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorConfidence(CONFIDENCE));
        assertThrows(LockedException.class,
                () -> calibrator.setDistortionEstimatorMaxIterations(ESTIMATOR_MAX_ITERATIONS));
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
        assertThrows(LockedException.class, () -> calibrator.setFocalDistanceAspectRatio(ASPECT_RATIO));
        assertThrows(LockedException.class, () -> calibrator.setProgressDelta(PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> calibrator.setSeed(1L));
        assertThrows(LockedException.class, () -> calibrator.setHomographyEstimatorThreshold(LOCKED_THRESHOLD));
        assertThrows(LockedException.class, () -> calibrator.setHomographyEstimatorConfidence(CONFIDENCE));
        assertThrows(LockedException.class,
                () -> calibrator.setHomographyEstimatorMaxIterations(ESTIMATOR_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorThreshold(LOCKED_THRESHOLD));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorConfidence(CONFIDENCE));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorMaxIterations(ESTIMATOR_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> calibrator.setListener(listener));
        assertThrows(LockedException.class, calibrator::calibrate);
        assertTrue(calibrator.isLocked());
    }
}
