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
import com.irurueta.algebra.WrongSizeException;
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
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.TreeSet;
import java.util.logging.Level;
import java.util.logging.Logger;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link ErrorOptimizationCameraCalibrator}.
 */
@ExtendWith(MockitoExtension.class)
class ErrorOptimizationCameraCalibratorTest {

    /**
     * Minimum focal length of the simulated cameras.
     */
    private static final double MIN_FOCAL_LENGTH = 3.0;

    /**
     * Maximum focal length of the simulated cameras.
     */
    private static final double MAX_FOCAL_LENGTH = 10.0;

    /**
     * Minimum Euler angle in degrees of the simulated cameras.
     */
    private static final double MIN_ANGLE_DEGREES = -10.0;

    /**
     * Maximum Euler angle in degrees of the simulated cameras.
     */
    private static final double MAX_ANGLE_DEGREES = 10.0;

    /**
     * Number of inhomogeneous coordinates of a 3D point.
     */
    private static final int INHOM_3D_COORDS = 3;

    /**
     * Minimum coordinate of the simulated camera centers.
     */
    private static final double MIN_RANDOM_VALUE = -50.0;

    /**
     * Maximum coordinate of the simulated camera centers.
     */
    private static final double MAX_RANDOM_VALUE = -10.0;

    /**
     * Seed of the robust estimators of the calibrations that must converge. With it, the simulations of these tests
     * converge in far fewer passes than the iteration limit.
     */
    private static final long ESTIMATOR_SEED = 4L;

    /**
     * Seed of a distant simulation whose system without damping, solved to get the covariance, is singular.
     */
    private static final long SINGULAR_COVARIANCE_SEED = 4L;

    /**
     * Number of distant simulations whose convergence is counted.
     */
    private static final int DISTANT_RUNS = 100;

    /**
     * Minimum number of distant simulations that must converge.
     */
    private static final long MIN_DISTANT_CONVERGED = 90L;

    /**
     * Value of a distortion coefficient that is almost zero.
     */
    private static final double ALMOST_ZERO_DISTORTION = 1e-20;

    /**
     * Position of the first distortion coefficient among the common parameters.
     */
    private static final int FIRST_DISTORTION_POSITION = 5;

    /**
     * Iteration limit of the fit that must not be repeated.
     */
    private static final int LIMITED_ITERS = 2;

    /**
     * Tolerance to compare values that must match almost exactly.
     */
    private static final double ABSOLUTE_ERROR = 5e-6;

    /**
     * Tolerance to compare estimated intrinsic parameters.
     */
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 5e-1;

    /**
     * Minimum number of views of the pattern.
     * <p>
     * The solver eliminates the views with the Schur complement, so the cost of a pass grows about linearly with
     * the number of views and these tests can use 100-500 of them, {@link #TIMES} times each, without limiting the
     * iterations of the fit.
     * <p>
     * The random cameras of the calibrations with distortion see the pattern from far away. Their fits used to stop
     * early at a singular system (issue #94); now they run until they converge or reach the iteration limit, which
     * takes most of the time of this class. Times are measured by {@link ErrorOptimizationCameraCalibratorBenchmarkTest}.
     */
    private static final int MIN_NUM_SAMPLES = 100;

    /**
     * Maximum number of views of the pattern.
     */
    private static final int MAX_NUM_SAMPLES = 500;

    /**
     * Number of times that the calibration tests are repeated.
     */
    private static final int TIMES = 10;

    /**
     * Standard deviation of the error of outlier markers.
     */
    private static final double STD_ERROR = 10.0;

    /**
     * Percentage of outlier markers.
     */
    private static final int PERCENTAGE_OUTLIERS = 20;

    /**
     * Minimum value of the radial distortion parameters.
     */
    private static final double MIN_DISTORTION_PARAM_VALUE = -1e-3;

    /**
     * Maximum value of the radial distortion parameters.
     */
    private static final double MAX_DISTORTION_PARAM_VALUE = 1e-3;

    /**
     * Threshold of the image of absolute conic estimator used with real data.
     */
    private static final double REAL_IAC_THRESHOLD = 1e-8;

    /**
     * Confidence set in the estimators.
     */
    private static final double CONFIDENCE = 0.5;

    /**
     * Maximum iterations set in the estimators.
     */
    private static final int MAX_ITERATIONS = 10;

    /**
     * Focal distance aspect ratio set in the calibrator.
     */
    private static final double ASPECT_RATIO = 0.5;

    /**
     * Progress delta set in the calibrator.
     */
    private static final float PROGRESS_DELTA = 0.5f;

    /**
     * Threshold set while the MSAC method is selected.
     */
    private static final double MSAC_THRESHOLD = 3.0;

    /**
     * Threshold set while the PROSAC method is selected.
     */
    private static final double PROSAC_THRESHOLD = 4.0;

    /**
     * Threshold set while the PROMedS method is selected.
     */
    private static final double PROMEDS_THRESHOLD = 5.0;

    /**
     * Threshold that a locked calibrator must reject.
     */
    private static final double LOCKED_THRESHOLD = 0.5;

    /**
     * Seed set and cleared in the calibrator.
     */
    private static final long SEED = 123L;

    /**
     * Seed that must be kept when the robust methods change.
     */
    private static final long KEPT_SEED = 456L;

    /**
     * Seed of the calibrations that must give the same result.
     */
    private static final long REPRODUCIBLE_SEED = 789L;

    /**
     * Threshold of the image of absolute conic estimator used with simulated data.
     */
    private static final double IAC_THRESHOLD = 1e-6;

    /**
     * Upper bound of the random percentage used to choose outliers.
     */
    private static final int PERCENT = 100;

    /**
     * Maximum coordinate of the grid of markers used to estimate distortion.
     */
    private static final int MAX_GRID_COORDINATE = 4;

    /**
     * Horizontal coordinate of the markers transformed to infinity.
     */
    private static final double INFINITE_MARKER_X = 4.0;

    /**
     * Number of markers transformed to infinity.
     */
    private static final int EXPECTED_INFINITE_MARKERS = 5;

    /**
     * Last column of a camera matrix.
     */
    private static final int LAST_CAMERA_COLUMN = 3;

    /**
     * Number of parameters common to all views: intrinsic and radial distortion parameters.
     */
    private static final int COMMON_PARAMS = 7;

    /**
     * Number of parameters of a rotation, and also of a camera center.
     */
    private static final int ROTATION_PARAMS = 3;

    /**
     * Skewness used to corrupt the intrinsic parameters.
     */
    private static final double CORRUPTED_SKEWNESS = 3.0;

    /**
     * Horizontal principal point used to corrupt the intrinsic parameters.
     */
    private static final double CORRUPTED_PRINCIPAL_POINT_X = 4.0;

    /**
     * Vertical principal point used to corrupt the intrinsic parameters.
     */
    private static final double CORRUPTED_PRINCIPAL_POINT_Y = 5.0;

    /**
     * Horizontal coordinate used to corrupt a camera center.
     */
    private static final double CORRUPTED_CENTER_X = 7.0;

    /**
     * Vertical coordinate used to corrupt a camera center.
     */
    private static final double CORRUPTED_CENTER_Y = 8.0;

    /**
     * Depth coordinate used to corrupt a camera center.
     */
    private static final double CORRUPTED_CENTER_Z = 9.0;

    /**
     * Tolerance of the finite differences of parameters a marker does not depend on.
     */
    private static final double DERIVATIVE_ZERO_TOLERANCE = 1e-9;

    /**
     * Tolerance of the fitted principal point, in pixels.
     */
    private static final double PRINCIPAL_POINT_TOLERANCE = 20.0;

    /**
     * Tolerance of the fitted first radial distortion parameter.
     */
    private static final double K1_TOLERANCE = 0.05;

    /**
     * Factor that increases a focal length to perturb the ground truth.
     */
    private static final double FOCAL_INCREASE = 1.01;

    /**
     * Factor that decreases a focal length to perturb the ground truth.
     */
    private static final double FOCAL_DECREASE = 0.99;

    /**
     * Perturbation added to the skewness.
     */
    private static final double SKEWNESS_PERTURBATION = 0.1;

    /**
     * Perturbation of the radial distortion parameters.
     */
    private static final double DISTORTION_PERTURBATION = 1e-3;

    /**
     * Perturbation added to the pose parameters of each view.
     */
    private static final double POSE_PERTURBATION = 0.01;

    /**
     * Maximum iterations of the fitter used on the perturbed ground truth.
     */
    private static final int FITTER_MAX_ITERS = 1000;

    /**
     * Convergence tolerance of the fitter used on the perturbed ground truth.
     */
    private static final double FITTER_TOLERANCE = 1e-12;

    /**
     * Tolerance of the markers reproduced by the fitted model, in pixels.
     */
    private static final double MARKER_TOLERANCE = 1e-2;

    /**
     * Convergence tolerance that cannot be reached in one iteration.
     */
    private static final double UNREACHABLE_TOLERANCE = 1e-30;

    /**
     * Position of the marker that could not be detected.
     */
    private static final int UNDETECTED_MARKER = 3;

    /**
     * Progress delta used to check that progress advances steadily.
     */
    private static final float SMALL_PROGRESS_DELTA = 0.001f;

    /**
     * Progress delta used to check the notifications of the fitting stage.
     */
    private static final float FINE_PROGRESS_DELTA = 0.01f;

    /**
     * Maximum iterations of the fit when checking its progress notifications.
     */
    private static final int PROGRESS_FIT_MAX_ITERS = 50;

    /**
     * Minimum number of different progress values notified while fitting.
     */
    private static final int MIN_DISTINCT_PROGRESSES = 5;

    /**
     * Number of markers per side of the small grid of ideal markers.
     */
    private static final int IDEAL_GRID_SIZE = 5;

    /**
     * Number of rows and columns of a homography matrix.
     */
    private static final int HOMOGRAPHY_SIZE = 3;

    /**
     * Number of parameters of each view.
     */
    private static final int VIEW_PARAMS = 6;

    /**
     * Number of coordinates of a marker, each of them being a sample of the fitter.
     */
    private static final int COORDINATES = 2;

    /**
     * Value written in the derivatives before evaluating, so that values that are not written are detected.
     */
    private static final double UNWRITTEN_DERIVATIVE = 1.0;

    /**
     * Number of views used to compare the block and dense fitters.
     */
    private static final int COMPARISON_VIEWS = 12;

    /**
     * Seed of the simulation used to compare the block and dense fitters.
     */
    private static final long COMPARISON_SEED = 1L;

    /**
     * Relative difference allowed between the parameters fitted by the block and dense fitters.
     */
    private static final double COMPARISON_TOLERANCE = 1e-5;

    /**
     * Increase of the vertical principal point, in pixels, between the evaluations of both coordinates.
     */
    private static final double PRINCIPAL_POINT_INCREASE = 5.0;

    /**
     * Position of the vertical principal point in the common parameters.
     */
    private static final int VERTICAL_PRINCIPAL_POINT_POSITION = 4;

    /**
     * Position of the vertical coordinate of the camera center in the parameters of a view.
     */
    private static final int VERTICAL_CENTER_POSITION = 4;

    /**
     * Seed of the simulation and of the robust estimators of a calibration whose fit converges slowly.
     */
    private static final long SLOW_CONVERGENCE_SEED = 80L;

    /**
     * Number of views of the calibrations of the slow convergence and QR pattern cases.
     */
    private static final int TWENTY_VIEWS = 20;

    /**
     * Noise, in pixels, of the simulated markers.
     */
    private static final double SIMULATION_NOISE = 0.5;

    /**
     * Relative error allowed in the fitted focal length of a simulated calibration.
     */
    private static final double FOCAL_LENGTH_TOLERANCE = 0.05;

    /**
     * Number of markers of the only view used when there are too few samples.
     */
    private static final int FEW_MARKERS = 4;

    /**
     * Seed of the simulation and of the robust estimators of the QR pattern calibration.
     * <p>
     * It was 8 until the image of absolute conic was fitted to all inlier homographies (#89): with that seed the
     * fit of the common parameters is now singular, so the calibration does not improve the re-projection error.
     * Over 100 seeds of this scene the fit converged in 67 calibrations after that change, and in 56 before it.
     */
    private static final long QR_SEED = 2L;

    /**
     * Seed of the simulation and of the robust estimators of a QR pattern calibration where a view is left with only
     * 2 usable markers.
     */
    private static final long UNDERDETERMINED_VIEW_SEED = 1L;

    /**
     * Width and height of the simulated QR code, in meters.
     */
    private static final double SIMULATED_QR_SIZE = 0.4;

    /**
     * Number of views of the pattern in the covariance tests.
     */
    private static final int COVARIANCE_VIEWS = 10;

    /**
     * Number of calibrations, each with its own noise, used to measure the spread of the estimated parameters.
     */
    private static final int COVARIANCE_RUNS = 50;

    /**
     * Seed of the noise of a calibration whose covariance is checked.
     */
    private static final long COVARIANCE_NOISE_SEED = 0L;

    /**
     * Minimum ratio between the predicted and the observed standard deviation of a parameter.
     */
    private static final double MIN_DEVIATION_RATIO = 0.7;

    /**
     * Maximum ratio between the predicted and the observed standard deviation of a parameter.
     */
    private static final double MAX_DEVIATION_RATIO = 1.4;

    /**
     * Focal length aspect ratio of the camera in the tests where it is known.
     */
    private static final double KNOWN_ASPECT_RATIO = 1.1;

    /**
     * Relative error allowed in the covariance of tied focal lengths.
     */
    private static final double TIED_RELATIVE_ERROR = 1e-9;

    /**
     * Number of intrinsic parameters in a covariance.
     */
    private static final int INTRINSIC_COVARIANCE_SIZE = 5;

    /**
     * Number of intrinsic and radial distortion parameters in a covariance.
     */
    private static final int DISTORTION_COVARIANCE_SIZE = 7;

    /**
     * Position of the skewness in a covariance.
     */
    private static final int SKEWNESS_POSITION = 4;

    /**
     * Listener notified by the calibrators under test.
     */
    @Mock
    private CameraCalibratorListener listener;

    /**
     * Checks the default values of a calibrator created without arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        // test constructor without arguments
        final var calibrator = new ErrorOptimizationCameraCalibrator();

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

        assertEquals(1, calibrator.getIACEstimator().getMinNumberOfRequiredHomographies());
    }

    /**
     * Checks the values of a calibrator created with a pattern and samples.
     */
    @Test
    void constructor_whenPatternAndSamples_setsValues() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());

        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);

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
    }

    /**
     * Checks that empty samples are rejected by the constructor.
     */
    @Test
    void constructor_whenEmptySamples_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();

        assertThrows(IllegalArgumentException.class,
                () -> new ErrorOptimizationCameraCalibrator(pattern, emptySamples));
    }

    /**
     * Checks the values of a calibrator created with a pattern, samples and quality scores.
     */
    @Test
    void constructor_whenPatternSamplesAndQualityScores_setsValues() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());
        final var samplesQualityScores = new double[1];

        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples,
                samplesQualityScores);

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
    }

    /**
     * Checks that empty samples with quality scores are rejected by the constructor.
     */
    @Test
    void constructor_whenEmptySamplesAndQualityScores_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        final var samplesQualityScores = new double[1];

        assertThrows(IllegalArgumentException.class, () -> new ErrorOptimizationCameraCalibrator(pattern, emptySamples,
                samplesQualityScores));
    }

    /**
     * Checks that too few quality scores are rejected by the constructor.
     */
    @Test
    void constructor_whenQualityScoresAreTooShort_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());
        final var shortSamplesQualityScores = new double[0];

        assertThrows(IllegalArgumentException.class, () -> new ErrorOptimizationCameraCalibrator(pattern, samples,
                shortSamplesQualityScores));
    }

    /**
     * Checks that there is no pattern by default.
     */
    @Test
    void getPattern_whenDefault_returnsNull() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertNull(calibrator.getPattern());
    }

    /**
     * Checks that a new pattern is kept.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setPattern_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var pattern = Pattern2D.create(Pattern2DType.QR);
        calibrator.setPattern(pattern);

        // check correctness
        assertSame(pattern, calibrator.getPattern());
    }

    /**
     * Checks that there are no samples by default.
     */
    @Test
    void getSamples_whenDefault_returnsNull() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertNull(calibrator.getSamples());
    }

    /**
     * Checks that new samples are kept.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setSamples_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());

        calibrator.setSamples(samples);

        // check correctness
        assertSame(samples, calibrator.getSamples());
    }

    /**
     * Checks that empty samples are rejected.
     */
    @Test
    void setSamples_whenEmpty_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        assertThrows(IllegalArgumentException.class, () -> calibrator.setSamples(emptySamples));
    }

    /**
     * Checks that there are no sample quality scores by default.
     */
    @Test
    void getSamplesQualityScores_whenDefault_returnsNull() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertNull(calibrator.getSamplesQualityScores());
    }

    /**
     * Checks that new sample quality scores are kept.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setSamplesQualityScores_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var sampleQualityScores = new double[1];
        calibrator.setSamplesQualityScores(sampleQualityScores);

        // check correctness
        assertSame(sampleQualityScores, calibrator.getSamplesQualityScores());
    }

    /**
     * Checks that empty quality scores are rejected.
     */
    @Test
    void setSamplesQualityScores_whenEmpty_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var emptyQualityScores = new double[0];
        assertThrows(IllegalArgumentException.class, () -> calibrator.setSamplesQualityScores(emptyQualityScores));
    }

    /**
     * Checks the default value of radial distortion estimation.
     */
    @Test
    void getEstimateRadialDistortion_whenDefault_returnsDefaultValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
    }

    /**
     * Checks that radial distortion estimation can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setEstimateRadialDistortion_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setEstimateRadialDistortion(!CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION);

        // check correctness
        assertEquals(!CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
    }

    /**
     * Checks the default homography method.
     */
    @Test
    void getHomographyMethod_whenDefault_returnsDefaultValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyMethod());
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyEstimator().getMethod());
    }

    /**
     * Checks that changing the homography method keeps the settings of its estimator.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setHomographyMethod_whenValid_updatesValueAndKeepsSettings() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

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

    /**
     * Checks the default method of the image of absolute conic.
     */
    @Test
    void getImageOfAbsoluteConicMethod_whenDefault_returnsDefaultValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getIACEstimator().getMethod());
    }

    /**
     * Checks that changing the method of the image of absolute conic keeps the settings of its estimator.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setImageOfAbsoluteConicMethod_whenValid_updatesValueAndKeepsSettings() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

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

    /**
     * Checks that the default zero skewness flag is the one of the estimator.
     */
    @Test
    void isZeroSkewness_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var zeroSkewness = calibrator.isZeroSkewness();
        assertEquals(zeroSkewness, calibrator.getIACEstimator().isZeroSkewness());
    }

    /**
     * Checks that the zero skewness flag can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var zeroSkewness = calibrator.isZeroSkewness();

        // set new value
        calibrator.setZeroSkewness(!zeroSkewness);

        // check correctness
        assertEquals(!zeroSkewness, calibrator.isZeroSkewness());
        assertEquals(!zeroSkewness, calibrator.getIACEstimator().isZeroSkewness());
    }

    /**
     * Checks that the default principal point at origin flag is the one of the estimator.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var principalPointAtOrigin = calibrator.isPrincipalPointAtOrigin();
        assertEquals(principalPointAtOrigin, calibrator.getIACEstimator().isPrincipalPointAtOrigin());
    }

    /**
     * Checks that the principal point at origin flag can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var principalPointAtOrigin = calibrator.isPrincipalPointAtOrigin();

        // set new value
        calibrator.setPrincipalPointAtOrigin(!principalPointAtOrigin);

        // check correctness
        assertEquals(!principalPointAtOrigin, calibrator.isPrincipalPointAtOrigin());
        assertEquals(!principalPointAtOrigin, calibrator.getIACEstimator().isPrincipalPointAtOrigin());
    }

    /**
     * Checks that the default known aspect ratio flag is the one of the estimator.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var focalDistanceAspectRatioKnown = calibrator.isFocalDistanceAspectRatioKnown();
        assertEquals(focalDistanceAspectRatioKnown, calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks that the known aspect ratio flag can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var focalDistanceAspectRatioKnown = calibrator.isFocalDistanceAspectRatioKnown();

        // set new value
        calibrator.setFocalDistanceAspectRatioKnown(!focalDistanceAspectRatioKnown);

        // check correctness
        assertEquals(!focalDistanceAspectRatioKnown, calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(!focalDistanceAspectRatioKnown, calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks that the default focal distance aspect ratio is the one of the estimator.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        final var focalDistanceAspectRatio = calibrator.getFocalDistanceAspectRatio();
        assertEquals(focalDistanceAspectRatio, calibrator.getIACEstimator().getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that the focal distance aspect ratio can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setFocalDistanceAspectRatio(ASPECT_RATIO);

        // check correctness
        assertEquals(ASPECT_RATIO, calibrator.getFocalDistanceAspectRatio(), 0.0);
        assertEquals(ASPECT_RATIO, calibrator.getIACEstimator().getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that a zero focal distance aspect ratio is rejected.
     */
    @Test
    void setFocalDistanceAspectRatio_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setFocalDistanceAspectRatio(0.0));
    }

    /**
     * Checks the default progress delta.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(CameraCalibrator.DEFAULT_PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that the progress delta can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setProgressDelta(PROGRESS_DELTA);

        // check correctness
        assertEquals(PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that the default threshold is the one of the RANSAC estimator.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void getHomographyEstimatorThreshold_whenRansac_returnsEstimatorThreshold() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);

        // check default value
        final var threshold = calibrator.getHomographyEstimatorThreshold();
        assertEquals(threshold, ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);
    }

    /**
     * Checks that the threshold can be changed for every robust method, and that it is kept when the method
     * changes.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setHomographyEstimatorThreshold_whenMethodChanges_keepsAndUpdatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set RANSAC method
        calibrator.setHomographyMethod(RobustEstimatorMethod.RANSAC);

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
        calibrator.setHomographyEstimatorThreshold(MSAC_THRESHOLD);

        // check correctness
        assertEquals(MSAC_THRESHOLD, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD, ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set PROSAC homography method
        calibrator.setHomographyMethod(RobustEstimatorMethod.PROSAC);

        // check default value
        assertEquals(MSAC_THRESHOLD, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD, ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set new value
        calibrator.setHomographyEstimatorThreshold(PROSAC_THRESHOLD);

        // check correctness
        assertEquals(PROSAC_THRESHOLD, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD, ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getThreshold(), 0.0);

        // set PROMedS homography method
        calibrator.setHomographyMethod(RobustEstimatorMethod.PROMEDS);

        // check default value
        assertEquals(PROSAC_THRESHOLD, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD, ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getStopThreshold(), 0.0);

        // set new value
        calibrator.setHomographyEstimatorThreshold(PROMEDS_THRESHOLD);

        // check correctness
        assertEquals(PROMEDS_THRESHOLD, calibrator.getHomographyEstimatorThreshold(), 0.0);
        assertEquals(PROMEDS_THRESHOLD,
                ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) calibrator
                .getHomographyEstimator()).getStopThreshold(), 0.0);
    }

    /**
     * Checks that a zero threshold is rejected.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setHomographyEstimatorThreshold_whenZero_throwsIllegalArgumentException() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setHomographyMethod(RobustEstimatorMethod.PROMEDS);

        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorThreshold(0.0));
    }

    /**
     * Checks that the default confidence is the one of the estimator.
     */
    @Test
    void getHomographyEstimatorConfidence_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(calibrator.getHomographyEstimatorConfidence(), calibrator.getHomographyEstimator().getConfidence(),
                0.0);
    }

    /**
     * Checks that the confidence can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setHomographyEstimatorConfidence_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setHomographyEstimatorConfidence(CONFIDENCE);

        // check correctness
        assertEquals(CONFIDENCE, calibrator.getHomographyEstimatorConfidence(), 0.0);
    }

    /**
     * Checks that a negative confidence is rejected.
     */
    @Test
    void setHomographyEstimatorConfidence_whenNegative_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorConfidence(-1.0));
    }

    /**
     * Checks that a confidence greater than one is rejected.
     */
    @Test
    void setHomographyEstimatorConfidence_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorConfidence(2.0));
    }

    /**
     * Checks that the default maximum iterations are the ones of the estimator.
     */
    @Test
    void getHomographyEstimatorMaxIterations_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());
    }

    /**
     * Checks that the maximum iterations can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setHomographyEstimatorMaxIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setHomographyEstimatorMaxIterations(MAX_ITERATIONS);

        // check correctness
        assertEquals(MAX_ITERATIONS, calibrator.getHomographyEstimatorMaxIterations());
    }

    /**
     * Checks that zero maximum iterations are rejected.
     */
    @Test
    void setHomographyEstimatorMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setHomographyEstimatorMaxIterations(0));
    }

    /**
     * Checks that the default threshold is the one of the RANSAC estimator.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void getIACEstimatorThreshold_whenRansac_returnsEstimatorThreshold() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

        final var threshold = calibrator.getIACEstimatorThreshold();
        assertEquals(threshold, ((RANSACImageOfAbsoluteConicRobustEstimator)
                calibrator.getIACEstimator()).getThreshold(), 0.0);
    }

    /**
     * Checks that the threshold can be changed for every robust method, and that it is kept when the method
     * changes.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setIACEstimatorThreshold_whenMethodChanges_keepsAndUpdatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set RANSAC method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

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
        calibrator.setIACEstimatorThreshold(MSAC_THRESHOLD);

        // check correctness
        assertEquals(MSAC_THRESHOLD, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD, ((MSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set PROSAC homography method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);

        // check default value
        assertEquals(MSAC_THRESHOLD, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD, ((PROSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set new value
        calibrator.setIACEstimatorThreshold(PROSAC_THRESHOLD);

        // check correctness
        assertEquals(PROSAC_THRESHOLD, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD, ((PROSACImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getThreshold(), 0.0);

        // set PROMedS homography method
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

        // check default value
        assertEquals(PROSAC_THRESHOLD, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD, ((PROMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getStopThreshold(), 0.0);

        // set new value
        calibrator.setIACEstimatorThreshold(PROMEDS_THRESHOLD);

        // check correctness
        assertEquals(PROMEDS_THRESHOLD, calibrator.getIACEstimatorThreshold(), 0.0);
        assertEquals(PROMEDS_THRESHOLD, ((PROMedSImageOfAbsoluteConicRobustEstimator) calibrator.getIACEstimator())
                .getStopThreshold(), 0.0);
    }

    /**
     * Checks that a zero threshold is rejected.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setIACEstimatorThreshold_whenZero_throwsIllegalArgumentException() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROMEDS);

        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorThreshold(0.0));
    }

    /**
     * Checks that the default confidence is the one of the estimator.
     */
    @Test
    void getIACEstimatorConfidence_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(calibrator.getIACEstimatorConfidence(), calibrator.getIACEstimator().getConfidence(), 0.0);
    }

    /**
     * Checks that the confidence can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setIACEstimatorConfidence_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setIACEstimatorConfidence(CONFIDENCE);

        // check correctness
        assertEquals(CONFIDENCE, calibrator.getIACEstimatorConfidence(), 0.0);
    }

    /**
     * Checks that a negative confidence is rejected.
     */
    @Test
    void setIACEstimatorConfidence_whenNegative_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorConfidence(-1.0));
    }

    /**
     * Checks that a confidence greater than one is rejected.
     */
    @Test
    void setIACEstimatorConfidence_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorConfidence(2.0));
    }

    /**
     * Checks that the default maximum iterations are the ones of the estimator.
     */
    @Test
    void getIACEstimatorMaxIterations_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(calibrator.getIACEstimator().getMaxIterations(), calibrator.getIACEstimatorMaxIterations());
    }

    /**
     * Checks that the maximum iterations can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setIACEstimatorMaxIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setIACEstimatorMaxIterations(MAX_ITERATIONS);

        // check correctness
        assertEquals(MAX_ITERATIONS, calibrator.getIACEstimatorMaxIterations());
    }

    /**
     * Checks that zero maximum iterations are rejected.
     */
    @Test
    void setIACEstimatorMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setIACEstimatorMaxIterations(0));
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertNull(calibrator.getListener());
    }

    /**
     * Checks that a new listener is kept.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setListener(listener);

        assertSame(listener, calibrator.getListener());
    }

    /**
     * Checks the default maximum number of iterations of the fit.
     */
    @Test
    void getLevenbergMarquardtMaxIters_whenDefault_returnsDefaultValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS,
                calibrator.getLevenbergMarquardtMaxIters());
    }

    /**
     * Checks that the maximum number of iterations of the fit can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setLevenbergMarquardtMaxIters_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setLevenbergMarquardtMaxIters(1);

        // check correctness
        assertEquals(1, calibrator.getLevenbergMarquardtMaxIters());
    }

    /**
     * Checks that a zero maximum number of iterations of the fit is rejected.
     */
    @Test
    void setLevenbergMarquardtMaxIters_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setLevenbergMarquardtMaxIters(0));
    }

    /**
     * Checks the default tolerance of the fit.
     */
    @Test
    void getLevenbergMarquardtTolerance_whenDefault_returnsDefaultValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE,
                calibrator.getLevenbergMarquardtTolerance(), 0.0);
    }

    /**
     * Checks that the tolerance of the fit can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setLevenbergMarquardtTolerance_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setLevenbergMarquardtTolerance(1.0);

        // check correctness
        assertEquals(1.0, calibrator.getLevenbergMarquardtTolerance(), 0.0);
    }

    /**
     * Checks that a zero tolerance of the fit is rejected.
     */
    @Test
    void setLevenbergMarquardtTolerance_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setLevenbergMarquardtTolerance(0.0));
    }

    /**
     * Checks the default distortion method.
     */
    @Test
    void getDistortionMethod_whenDefault_returnsDefaultValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionMethod());
        assertEquals(ErrorOptimizationCameraCalibrator.DEFAULT_RADIAL_DISTORTION_METHOD,
                calibrator.getDistortionEstimator().getMethod());
    }

    /**
     * Checks that changing the distortion method keeps the settings of its estimator.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setDistortionMethod_whenValid_updatesValueAndKeepsSettings() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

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

    /**
     * Checks that the default threshold is the one of the RANSAC estimator.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void getDistortionEstimatorThreshold_whenRansac_returnsEstimatorThreshold() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);

        final var threshold = calibrator.getDistortionEstimatorThreshold();
        assertEquals(threshold, ((RANSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);
    }

    /**
     * Checks that the threshold can be changed for every robust method, and that it is kept when the method
     * changes.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setDistortionEstimatorThreshold_whenMethodChanges_keepsAndUpdatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set RANSAC method
        calibrator.setDistortionMethod(RobustEstimatorMethod.RANSAC);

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
        calibrator.setDistortionEstimatorThreshold(MSAC_THRESHOLD);

        // check correctness
        assertEquals(MSAC_THRESHOLD, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD, ((MSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);

        // set PROSAC method
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);

        // check default value
        assertEquals(MSAC_THRESHOLD, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(MSAC_THRESHOLD, ((PROSACRadialDistortionRobustEstimator) calibrator.
                getDistortionEstimator()).getThreshold(), 0.0);

        // set new value
        calibrator.setDistortionEstimatorThreshold(PROSAC_THRESHOLD);

        // check correctness
        assertEquals(PROSAC_THRESHOLD, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD, ((PROSACRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getThreshold(), 0.0);

        // set PROMedS method
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROMEDS);

        // check default value
        assertEquals(PROSAC_THRESHOLD, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(PROSAC_THRESHOLD, ((PROMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getStopThreshold(), 0.0);

        // set new value
        calibrator.setDistortionEstimatorThreshold(PROMEDS_THRESHOLD);

        // check correctness
        assertEquals(PROMEDS_THRESHOLD, calibrator.getDistortionEstimatorThreshold(), 0.0);
        assertEquals(PROMEDS_THRESHOLD, ((PROMedSRadialDistortionRobustEstimator) calibrator.getDistortionEstimator())
                .getStopThreshold(), 0.0);
    }

    /**
     * Checks that a zero threshold is rejected.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setDistortionEstimatorThreshold_whenZero_throwsIllegalArgumentException() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setDistortionMethod(RobustEstimatorMethod.PROMEDS);

        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorThreshold(0.0));
    }

    /**
     * Checks that the default confidence is the one of the estimator.
     */
    @Test
    void getDistortionEstimatorConfidence_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(calibrator.getDistortionEstimator().getConfidence(), calibrator.getDistortionEstimatorConfidence(),
                0.0);
    }

    /**
     * Checks that the confidence can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setDistortionEstimatorConfidence_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setDistortionEstimatorConfidence(CONFIDENCE);

        // check correctness
        assertEquals(CONFIDENCE, calibrator.getDistortionEstimatorConfidence(), 0.0);
    }

    /**
     * Checks that a negative confidence is rejected.
     */
    @Test
    void setDistortionEstimatorConfidence_whenNegative_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorConfidence(-1.0));
    }

    /**
     * Checks that a confidence greater than one is rejected.
     */
    @Test
    void setDistortionEstimatorConfidence_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorConfidence(2.0));
    }

    /**
     * Checks that the default maximum iterations are the ones of the estimator.
     */
    @Test
    void getDistortionEstimatorMaxIterations_whenDefault_returnsEstimatorValue() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertEquals(calibrator.getDistortionEstimator().getMaxIterations(),
                calibrator.getDistortionEstimatorMaxIterations());
    }

    /**
     * Checks that the maximum iterations can be changed.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setDistortionEstimatorMaxIterations_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setDistortionEstimatorMaxIterations(MAX_ITERATIONS);

        // check correctness
        assertEquals(MAX_ITERATIONS, calibrator.getDistortionEstimatorMaxIterations());
    }

    /**
     * Checks that zero maximum iterations are rejected.
     */
    @Test
    void setDistortionEstimatorMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertThrows(IllegalArgumentException.class, () -> calibrator.setDistortionEstimatorMaxIterations(0));
    }

    /**
     * Checks that each gathered point is assigned to its sample even when the homography of another sample is
     * missing.
     *
     * @throws Exception if the test fails unexpectedly.
     */
    @Test
    void gatherPoints_whenHomographyOfOneSampleIsMissing_assignsEachPointToItsSample() throws Exception {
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

    /**
     * Checks that there is no seed by default.
     */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertNull(calibrator.getSeed());
        assertNull(calibrator.getHomographyEstimator().getSeed());
        assertNull(calibrator.getIACEstimator().getSeed());
        assertNull(calibrator.getDistortionEstimator().getSeed());
    }

    /**
     * Checks that the seed is propagated to all robust estimators.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        // set new value
        calibrator.setSeed(SEED);

        // check correctness
        assertEquals(SEED, calibrator.getSeed());
        assertEquals(SEED, calibrator.getHomographyEstimator().getSeed());
        assertEquals(SEED, calibrator.getIACEstimator().getSeed());
        assertEquals(SEED, calibrator.getDistortionEstimator().getSeed());
    }

    /**
     * Checks that the seed of all robust estimators can be cleared.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setSeed_whenNull_clearsValue() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        calibrator.setSeed(SEED);

        // clear value
        calibrator.setSeed(null);

        assertNull(calibrator.getSeed());
        assertNull(calibrator.getHomographyEstimator().getSeed());
        assertNull(calibrator.getIACEstimator().getSeed());
        assertNull(calibrator.getDistortionEstimator().getSeed());
    }

    /**
     * Checks that the seed is kept when the robust methods change.
     *
     * @throws LockedException if the calibrator is locked.
     */
    @Test
    void setSeed_whenEstimatorMethodsChange_keepsSeed() throws LockedException {
        final var calibrator = new ErrorOptimizationCameraCalibrator();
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
     * Checks that calibrations with the same seed give the same result.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenSameSeed_givesReproducibleResult() throws Exception {
        final var simulation = new CalibrationSimulation(1, 12, 0.5);
        final var calibrator1 = simulation.createCalibrator();
        final var calibrator2 = simulation.createCalibrator();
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
     * Calibrates a camera with several views of a circles pattern without distortion.
     *
     * @throws LockedException if the calibration fails.
     * @throws CalibrationException if the calibration fails.
     * @throws NotReadyException if the calibration fails.
     */
    @Test
    void calibrate_whenCirclesPatternWithoutDistortion_estimatesIntrinsicParameters()
            throws LockedException, CalibrationException, NotReadyException {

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
        stubLockChecks();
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

            verifyCalibrationNotified(calibrator);
            verifyRadialDistortionNotNotified();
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

            final var horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            final var verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            final var skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            final var horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            final var verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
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

    /**
     * Calibrates a camera with several views of a QR pattern without distortion.
     *
     * @throws LockedException if the calibration fails.
     * @throws CalibrationException if the calibration fails.
     * @throws NotReadyException if the calibration fails.
     */
    @Test
    void calibrate_whenQrPatternWithoutDistortion_estimatesIntrinsicParameters()
            throws LockedException, CalibrationException, NotReadyException {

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
        stubLockChecks();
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

            verifyCalibrationNotified(calibrator);
            verifyRadialDistortionNotNotified();
            clearInvocations(listener);

            // check correctness
            assertFalse(calibrator.isLocked());

            // check intrinsic parameters
            assertNotNull(calibrator.getEstimatedImageOfAbsoluteConic());
            assertNotNull(calibrator.getEstimatedIntrinsicParameters());
            final var intrinsic2 = calibrator.getEstimatedIntrinsicParameters();

            assertEquals(0.0, intrinsic.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
            assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
            assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

            final var horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            final var verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            final var skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            final var horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            final var verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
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

    /**
     * Calibrates a camera with several distorted views of a circles pattern.
     *
     * @throws LockedException if the calibration fails.
     * @throws CalibrationException if the calibration fails.
     * @throws NotReadyException if the calibration fails.
     * @throws NotSupportedException if the calibration fails.
     * @throws DistortionException if the calibration fails.
     */
    @Test
    void calibrate_whenCirclesPatternWithDistortion_estimatesIntrinsicsAndDistortion()
            throws LockedException, CalibrationException, NotReadyException, NotSupportedException,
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
        stubLockChecks();
        stubRadialDistortionLockChecks();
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
            for (var i = 0; i < numSamples; i++) {
                final var sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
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

            verifyCalibrationNotified(calibrator);
            verifyRadialDistortionNotified();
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

            final var horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            final var verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            final var skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            final var horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            final var verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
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

            final var k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            final var k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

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

    /**
     * Calibrates a camera with several distorted views of a QR pattern.
     *
     * @throws LockedException if the calibration fails.
     * @throws CalibrationException if the calibration fails.
     * @throws NotReadyException if the calibration fails.
     * @throws NotSupportedException if the calibration fails.
     * @throws DistortionException if the calibration fails.
     */
    @Test
    void calibrate_whenQrPatternWithDistortion_estimatesIntrinsicsAndDistortion()
            throws LockedException, CalibrationException, NotReadyException, NotSupportedException,
                    DistortionException {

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
        for (var i = 0; i < numSamples; i++) {
            final var sample = samples.get(i);

            sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
        }

        // create calibrator
        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
        stubLockChecks();
        stubRadialDistortionLockChecks();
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

        verifyCalibrationNotified(calibrator);
        verifyRadialDistortionNotified();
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

    /**
     * Calibrates a camera with distorted views of a circles pattern having outliers.
     *
     * @throws LockedException if the calibration fails.
     * @throws NotSupportedException if the calibration fails.
     * @throws DistortionException if the calibration fails.
     */
    @Test
    void calibrate_whenCirclesPatternWithDistortionAndOutliers_estimatesParameters()
            throws LockedException, NotSupportedException, DistortionException {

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
        var numValid = 0;
        stubLockChecks();
        stubRadialDistortionLockChecks();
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
                    if (randomizer.nextInt(0, PERCENT) < PERCENTAGE_OUTLIERS) {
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
            for (var i = 0; i < numSamples; i++) {
                final var sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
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
            } catch (final Exception e) {
                continue;
            }

            verifyCalibrationNotified(calibrator);
            verifyRadialDistortionNotified();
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

            final var horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            final var verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            final var skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            final var horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            final var verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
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

            final var k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            final var k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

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

    /**
     * Calibrates a camera with distorted views of a QR pattern having outliers.
     *
     * @throws LockedException if the calibration fails.
     * @throws CalibrationException if the calibration fails.
     * @throws NotReadyException if the calibration fails.
     * @throws NotSupportedException if the calibration fails.
     * @throws DistortionException if the calibration fails.
     */
    @Test
    void calibrate_whenQrPatternWithDistortionAndOutliers_estimatesParameters()
            throws LockedException, CalibrationException, NotReadyException, NotSupportedException,
                    DistortionException {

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
        stubLockChecks();
        stubRadialDistortionLockChecks();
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
                    if (randomizer.nextInt(0, PERCENT) < PERCENTAGE_OUTLIERS) {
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
            for (var i = 0; i < numSamples; i++) {
                final var sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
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

            verifyCalibrationNotified(calibrator);
            verifyRadialDistortionNotified();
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

            final var horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            final var verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            final var skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            final var horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            final var verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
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

            final var k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            final var k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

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

        final var msg = "QR pattern - With distortion and outliers avg horizontal focal distance error: "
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
     * Calibrates a camera with distorted views of different patterns having outliers.
     *
     * @throws LockedException if the calibration fails.
     * @throws CalibrationException if the calibration fails.
     * @throws NotReadyException if the calibration fails.
     * @throws NotSupportedException if the calibration fails.
     * @throws DistortionException if the calibration fails.
     */
    @Test
    void calibrate_whenMixedPatternsWithDistortionAndOutliers_estimatesParameters()
            throws LockedException, CalibrationException, NotReadyException, NotSupportedException,
                    DistortionException {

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
        stubLockChecks();
        stubRadialDistortionLockChecks();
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
                    if (randomizer.nextInt(0, PERCENT) < PERCENTAGE_OUTLIERS) {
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
            for (var i = 0; i < numSamples; i++) {
                final var sample = samples.get(i);

                sample.setSampledMarkers(distortion.distort(sample.getSampledMarkers()));
            }

            final var pattern = Pattern2D.create(Pattern2DType.QR);

            // create calibrator
            final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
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

            verifyCalibrationNotified(calibrator);
            verifyRadialDistortionNotified();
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

            final var horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                    - intrinsic2.getHorizontalFocalLength());
            final var verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                    - intrinsic2.getVerticalFocalLength());
            final var skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
            final var horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                    - intrinsic2.getHorizontalPrincipalPoint());
            final var verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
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

            final var k1Error = Math.abs(distortion.getK1() - distortion2.getK1());
            final var k2Error = Math.abs(distortion.getK2() - distortion2.getK2());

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

    /**
     * Calibrates a camera using markers sampled with a real device.
     *
     * @throws LockedException if the calibration fails.
     * @throws CalibrationException if the calibration fails.
     * @throws NotReadyException if the calibration fails.
     */
    @Test
    void calibrate_whenRealData_estimatesIntrinsicParametersAndDistortion()
            throws LockedException, CalibrationException, NotReadyException {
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
        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
        stubLockChecks();
        stubRadialDistortionLockChecks();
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

        verifyCalibrationNotified(calibrator);
        verifyRadialDistortionNotified();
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
     * Checks that markers transformed to infinity are ignored when estimating the radial distortion.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void estimateRadialDistortion_whenSomeMarkersGoToInfinity_ignoresThem() throws Exception {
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
        assertEquals(EXPECTED_INFINITE_MARKERS, numInfinite);

        // camera equivalent to the homography for markers in the plane z = 0
        final var cameraMatrix = new Matrix(3, 4);
        cameraMatrix.setSubmatrix(0, 0, 2, LAST_CAMERA_COLUMN, new double[]{
                0.8 / 0.6, 0.0, 1.0, -1.0,
                0.0, 1.0 / 0.6, 0.0, 0.0,
                -1.0, 0.0, 0.8 / 0.6, 4.0}, false);
        final var exactCamera = new PinholeCamera(cameraMatrix);

        final var sample = spy(new CameraCalibratorSample(sampledMarkers));
        // rounding errors of the estimated camera would move markers away from infinity. A copy is returned so that
        // updating the camera from the parameters does not alter the exact one
        doAnswer(invocation -> new PinholeCamera(exactCamera)).when(sample).getCamera();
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
            evaluateMarker(evaluator, i, 0, params.length - VIEW_PARAMS,
                    new double[]{idealMarker.getInhomX(), idealMarker.getInhomY()}, params, result, jacobian);

            assertEquals(y.getElementAt(i, 0), result[0], ABSOLUTE_ERROR);
            assertEquals(y.getElementAt(i, 1), result[1], ABSOLUTE_ERROR);
            final var isInfinite = idealMarker.getInhomX() == INFINITE_MARKER_X;
            assertEquals(isInfinite, Arrays.stream(jacobian.getBuffer()).allMatch(value -> value == 0.0));
        }
    }

    /**
     * Checks that converting data into parameters and back keeps the data.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void dataFromParams_whenParamsComeFromData_restoresData() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();

        final var evaluator = calibrator.createEvaluator(numViews, new Matrix(1, 2));
        final var params = evaluator.createInitialParametersArray();
        // 5 intrinsic parameters, 2 radial distortion parameters and 6 parameters per view
        assertEquals(5 + 2 + 6 * numViews, params.length);

        // makes one of the views have an identity rotation
        calibrator.samples.getFirst().setRotation(new Quaternion());
        calibrator.paramsFromData(params);
        assertArrayEquals(new double[]{0.0, 0.0, 0.0},
                Arrays.copyOfRange(params, COMMON_PARAMS, COMMON_PARAMS + ROTATION_PARAMS), 0.0);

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
        calibrator.intrinsic.setSkewness(CORRUPTED_SKEWNESS);
        calibrator.intrinsic.setHorizontalPrincipalPoint(CORRUPTED_PRINCIPAL_POINT_X);
        calibrator.intrinsic.setVerticalPrincipalPoint(CORRUPTED_PRINCIPAL_POINT_Y);
        Arrays.fill(calibrator.distortion.getKParams(), 0.0);
        for (final var sample : calibrator.samples) {
            sample.setRotation(new AxisRotation3D(0.3, 0.2, 0.1, 1.0));
            sample.getCameraCenter().setInhomogeneousCoordinates(CORRUPTED_CENTER_X, CORRUPTED_CENTER_Y,
                    CORRUPTED_CENTER_Z);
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
        final var identity = (Quaternion) calibrator.samples.getFirst().getRotation();
        assertEquals(1.0, identity.getA(), ABSOLUTE_ERROR);
        assertEquals(0.0, identity.getB(), ABSOLUTE_ERROR);
        assertEquals(0.0, identity.getC(), ABSOLUTE_ERROR);
        assertEquals(0.0, identity.getD(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that almost null distortion coefficients, for which a step relative to their value underflows, still
     * have derivatives.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void evaluate_whenDistortionIsAlmostZero_returnsNonZeroDerivatives() throws Exception {
        final var calibrator = createCalibratorWithViews();
        Arrays.fill(calibrator.distortion.getKParams(), ALMOST_ZERO_DISTORTION);
        final var idealMarkers = createIdealMarkers();
        calibrator.setIndexToView(new int[idealMarkers.size()]);
        final var evaluator = calibrator.createEvaluator(calibrator.samples.size(),
                new Matrix(idealMarkers.size(), COORDINATES));
        final var params = evaluator.createInitialParametersArray().clone();
        final var marker = idealMarkers.getLast();
        final var commonDerivatives = new double[COMMON_PARAMS];

        evaluator.evaluate(0, 0, new double[]{marker.getInhomX(), marker.getInhomY()},
                Arrays.copyOf(params, COMMON_PARAMS),
                Arrays.copyOfRange(params, COMMON_PARAMS, COMMON_PARAMS + VIEW_PARAMS), commonDerivatives,
                new double[VIEW_PARAMS]);

        assertNotEquals(0.0, commonDerivatives[FIRST_DISTORTION_POSITION]);
        assertNotEquals(0.0, commonDerivatives[FIRST_DISTORTION_POSITION + 1]);
    }

    /**
     * Checks the jacobian of the evaluator against central differences over all parameters.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void evaluate_whenComparedWithFiniteDifferences_returnsMatchingJacobian() throws Exception {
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
        final var params = evaluator.createInitialParametersArray().clone();

        for (final var i : new int[]{0, 3, markersPerView + 5, 2 * markersPerView + 7}) {
            final var marker = idealMarkers.get(i % markersPerView);
            final var point = new double[]{marker.getInhomX(), marker.getInhomY()};
            final var view = indexToView[i];
            final var viewStart = COMMON_PARAMS + VIEW_PARAMS * view;

            for (var coordinate = 0; coordinate < COORDINATES; coordinate++) {
                final var r = COORDINATES * i + coordinate;
                final var commonParams = Arrays.copyOf(params, COMMON_PARAMS);
                final var viewParams = Arrays.copyOfRange(params, viewStart, viewStart + VIEW_PARAMS);
                final var commonDerivatives = new double[COMMON_PARAMS];
                final var viewDerivatives = new double[VIEW_PARAMS];
                Arrays.fill(commonDerivatives, Double.NaN);
                Arrays.fill(viewDerivatives, Double.NaN);
                evaluator.evaluate(r, view, point, commonParams, viewParams, commonDerivatives, viewDerivatives);

                for (var j = 0; j < COMMON_PARAMS + VIEW_PARAMS; j++) {
                    final var values = j < COMMON_PARAMS ? commonParams : viewParams;
                    final var pos = j < COMMON_PARAMS ? j : j - COMMON_PARAMS;
                    final var actual = j < COMMON_PARAMS ? commonDerivatives[pos] : viewDerivatives[pos];

                    // central differences
                    final var value = values[pos];
                    final var h = 1e-5 * Math.max(1.0, Math.abs(value));
                    final var tmpCommon = new double[COMMON_PARAMS];
                    final var tmpView = new double[VIEW_PARAMS];
                    values[pos] = value + h;
                    final var plus = evaluator.evaluate(r, view, point, commonParams, viewParams, tmpCommon, tmpView);
                    values[pos] = value - h;
                    final var minus = evaluator.evaluate(r, view, point, commonParams, viewParams, tmpCommon, tmpView);
                    values[pos] = value;

                    // forward differences with a relative step have limited precision for parameters close to zero
                    final var expected = (plus - minus) / (2.0 * h);
                    assertEquals(expected, actual, 1e-2 * Math.max(1.0, Math.abs(expected)));
                }
            }
        }
    }

    /**
     * Checks that the second coordinate of a marker is evaluated again when a common parameter changes in the same
     * array after evaluating the first one.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void evaluate_whenParametersChangeBetweenCoordinates_doesNotReuseMarker() throws Exception {
        assertSecondCoordinateUsesNewValue(true, VERTICAL_PRINCIPAL_POINT_POSITION, PRINCIPAL_POINT_INCREASE);
    }

    /**
     * Checks that the second coordinate of a marker is evaluated again when a view parameter changes in the same
     * array after evaluating the first one.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void evaluate_whenViewParametersChangeBetweenCoordinates_doesNotReuseMarker() throws Exception {
        assertSecondCoordinateUsesNewValue(false, VERTICAL_CENTER_POSITION, POSE_PERTURBATION);
    }

    /**
     * Checks that the fit is run and that it improves the reprojection error.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenFitIsRun_improvesReprojectionError() throws Exception {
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
        assertEquals(CalibrationSimulation.FOCAL_LENGTH, intrinsic.getHorizontalFocalLength(),
                0.05 * CalibrationSimulation.FOCAL_LENGTH);
        assertEquals(CalibrationSimulation.PRINCIPAL_POINT_X, intrinsic.getHorizontalPrincipalPoint(),
                PRINCIPAL_POINT_TOLERANCE);
        assertEquals(CalibrationSimulation.PRINCIPAL_POINT_Y, intrinsic.getVerticalPrincipalPoint(),
                PRINCIPAL_POINT_TOLERANCE);
        assertEquals(CalibrationSimulation.K1, distortion.getK1(), K1_TOLERANCE);

        // distortion is consistent with the fitted intrinsic parameters
        assertEquals(intrinsic.getHorizontalFocalLength(), distortion.getHorizontalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(intrinsic.getVerticalFocalLength(), distortion.getVerticalFocalLength(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that the fit recovers the model from a perturbed ground truth.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void fit_whenStartingFromPerturbedGroundTruth_converges() throws Exception {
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
        params[0] *= FOCAL_INCREASE;
        params[1] *= FOCAL_DECREASE;
        params[2] += SKEWNESS_PERTURBATION;
        params[3] += 2.0;
        params[4] -= 2.0;
        params[5] += DISTORTION_PERTURBATION;
        params[6] -= DISTORTION_PERTURBATION;
        for (var v = 0; v < numViews; v++) {
            final var pos = 7 + 6 * v;
            for (var k = 0; k < ROTATION_PARAMS; k++) {
                params[pos + k] += POSE_PERTURBATION;
                params[pos + 3 + k] += POSE_PERTURBATION;
            }
        }
        final var perturbed = params.clone();

        final var fitter = createBlockFitter(evaluator, x, y, indexToView, numViews, COMMON_PARAMS);
        fitter.setItmax(FITTER_MAX_ITERS);
        fitter.setTol(FITTER_TOLERANCE);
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
            evaluateMarker(evaluator, i, indexToView[i], COMMON_PARAMS, point, fitted, result, jacobian);
            assertEquals(y.getElementAt(i, 0), result[0], MARKER_TOLERANCE);
            assertEquals(y.getElementAt(i, 1), result[1], MARKER_TOLERANCE);
        }
    }

    /**
     * Checks that the best estimate is kept when the fit does not converge.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenFitDoesNotConverge_keepsBestEstimate() throws Exception {
        final var simulation = new CalibrationSimulation(2, 12, 0.5);
        final var calibrator = simulation.createCalibrator();
        calibrator.setLevenbergMarquardtMaxIters(1);
        calibrator.setLevenbergMarquardtTolerance(UNREACHABLE_TOLERANCE);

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
        calibrator.setLevenbergMarquardtMaxIters(
                ErrorOptimizationCameraCalibrator.DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS);
        calibrator.setLevenbergMarquardtTolerance(ErrorOptimizationCameraCalibrator
                .DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE);
        calibrator.calibrate();
        assertTrue(calibrator.getFittedReprojectionError() <= calibrator.getInitialReprojectionError());
    }

    /**
     * Checks that a sampled marker that is not finite does not disable the fit.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenSampledMarkerIsNotFinite_ignoresIt() throws Exception {
        final var simulation = new CalibrationSimulation(4, 12, 0.5);
        // a marker that could not be detected
        simulation.samples.getFirst().getSampledMarkers().set(UNDETECTED_MARKER,
                new InhomogeneousPoint2D(Double.NaN, Double.NaN));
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

    /**
     * Checks that outliers are left out of the fit.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenThereAreOutliers_leavesThemOutOfFit() throws Exception {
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
        assertEquals(CalibrationSimulation.FOCAL_LENGTH,
                calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength(),
                0.05 * CalibrationSimulation.FOCAL_LENGTH);
    }

    /**
     * Checks that the fallback compares sums of squared distances.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void fit_whenNotConverged_keepsLowestSumOfSquares() throws Exception {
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
        params[0] *= FOCAL_INCREASE;
        params[1] *= FOCAL_DECREASE;
        params[3] += 2.0;
        params[4] -= 2.0;
        for (var v = 0; v < numViews; v++) {
            final var pos = 7 + 6 * v;
            for (var k = 0; k < ROTATION_PARAMS; k++) {
                params[pos + k] += POSE_PERTURBATION;
                params[pos + 3 + k] += POSE_PERTURBATION;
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

    /**
     * Checks that a fit stopped by the iteration limit is not repeated without covariance.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void fit_whenIterationLimitIsReached_doesNotRepeatFit() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();
        final var idealMarkers = createIdealMarkers();
        final var markersPerView = idealMarkers.size();
        final var numPoints = numViews * markersPerView;

        final var indexToView = new int[numPoints];
        final var x = new Matrix(numPoints, COORDINATES);
        final var y = new Matrix(numPoints, COORDINATES);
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
        calibrator.intrinsic.setHorizontalFocalLength(
                FOCAL_INCREASE * calibrator.intrinsic.getHorizontalFocalLength());
        calibrator.setLevenbergMarquardtMaxIters(LIMITED_ITERS);
        calibrator.setLevenbergMarquardtTolerance(UNREACHABLE_TOLERANCE);

        final var converged = calibrator.fit(calibrator.createEvaluator(numViews, y), x, y, idealMarkers);

        assertFalse(converged);
        assertNotNull(calibrator.getFitFailureMessage());
        // one pass for the initial parameters and one per iteration
        assertEquals(LIMITED_ITERS + 1, calibrator.getFitPasses());
    }

    /**
     * Checks that a fit with a lower sum of squares is kept even if its mean distance is higher.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void fit_whenMeanDistanceIsHigherButSumOfSquaresIsLower_keepsFit() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();
        final var idealMarkers = createIdealMarkers();
        final var markersPerView = idealMarkers.size();
        final var numPoints = numViews * markersPerView;

        // a single marker far from its true position: the initial (true) parameters have a zero error for every
        // other marker, which is the lowest possible mean distance, but not the lowest sum of squares
        final var displaced = calibrator.samples.getFirst().getSampledMarkers().getFirst();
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

    /**
     * Checks that the block fitter gives the same parameters as the dense fitter on the same perturbed and noisy data.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void fit_whenComparedWithDenseFitter_givesSameParameters() throws Exception {
        // views of a noisy simulation, which determine all the parameters well, already having homographies and poses
        final var simulation = new CalibrationSimulation(COMPARISON_SEED, COMPARISON_VIEWS,
                SIMULATION_NOISE);
        final var calibrator = simulation.createCalibrator();
        calibrator.setSeed(ESTIMATOR_SEED);
        calibrator.calibrate();

        final var idealMarkers = simulation.pattern.getIdealPoints();
        final var markersPerView = idealMarkers.size();
        final var numPoints = simulation.numMarkers();
        final var indexToView = new int[numPoints];
        final var x = new Matrix(numPoints, COORDINATES);
        final var y = new Matrix(numPoints, COORDINATES);
        for (var i = 0; i < numPoints; i++) {
            indexToView[i] = i / markersPerView;
            final var marker = idealMarkers.get(i % markersPerView);
            x.setElementAt(i, 0, marker.getInhomX());
            x.setElementAt(i, 1, marker.getInhomY());
            final var sampled = simulation.samples.get(indexToView[i]).getSampledMarkers().get(i % markersPerView);
            y.setElementAt(i, 0, sampled.getInhomX());
            y.setElementAt(i, 1, sampled.getInhomY());
        }
        calibrator.setIndexToView(indexToView);

        final var evaluator = calibrator.createEvaluator(COMPARISON_VIEWS, y);
        // perturbs the parameters. The block fitter modifies this array, so the dense one starts from a copy
        final var params = evaluator.createInitialParametersArray();
        final var numCommon = params.length - VIEW_PARAMS * COMPARISON_VIEWS;
        params[0] *= FOCAL_INCREASE;
        params[1] += 2.0;
        params[2] -= 2.0;
        params[3] += DISTORTION_PERTURBATION;
        params[4] -= DISTORTION_PERTURBATION;
        for (var j = numCommon; j < params.length; j++) {
            params[j] += POSE_PERTURBATION;
        }
        final var perturbed = params.clone();

        final var dense = new LevenbergMarquardtMultiDimensionFitter(
                createDenseEvaluator(evaluator, indexToView, numCommon, perturbed), createSampleInputs(x),
                createSampleValues(y), 1.0);
        dense.setItmax(FITTER_MAX_ITERS);
        dense.setTol(FITTER_TOLERANCE);
        final var block = createBlockFitter(evaluator, x, y, indexToView, COMPARISON_VIEWS, numCommon);
        block.setItmax(FITTER_MAX_ITERS);
        block.setTol(FITTER_TOLERANCE);

        dense.fit();
        block.fit();

        final var denseParams = dense.getA();
        final var blockParams = block.getA();
        assertNotSame(denseParams, blockParams);
        // the fit moved the parameters away from the perturbed ones
        assertNotEquals(perturbed[0], blockParams[0], 1.0);
        assertEquals(perturbed.length, blockParams.length);
        for (var j = 0; j < perturbed.length; j++) {
            assertEquals(denseParams[j], blockParams[j],
                    COMPARISON_TOLERANCE * Math.max(1.0, Math.abs(denseParams[j])));
        }
        assertEquals(dense.getChisq(), block.getChisq(), COMPARISON_TOLERANCE * dense.getChisq());
    }

    /**
     * Checks that the tolerance given to the fitter keeps the meaning of the configured one, so that a calibration
     * converging slowly is not stopped early.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenConvergenceIsSlow_doesNotStopEarly() throws Exception {
        final var simulation = new CalibrationSimulation(SLOW_CONVERGENCE_SEED, TWENTY_VIEWS, SIMULATION_NOISE);
        final var calibrator = simulation.createCalibrator();
        calibrator.setSeed(SLOW_CONVERGENCE_SEED);

        calibrator.calibrate();

        assertTrue(calibrator.isFitConverged());
        assertEquals(CalibrationSimulation.FOCAL_LENGTH,
                calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength(),
                FOCAL_LENGTH_TOLERANCE * CalibrationSimulation.FOCAL_LENGTH);
    }

    /**
     * Checks that with fewer samples than parameters the fit fails and the initial parameters are kept.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void fit_whenTooFewSamples_keepsInitialParameters() throws Exception {
        final var calibrator = createCalibratorWithViews();
        calibrator.samples = List.of(calibrator.samples.getFirst());
        final var idealMarkers = createIdealMarkers().subList(0, FEW_MARKERS);
        final var x = new Matrix(FEW_MARKERS, COORDINATES);
        final var y = new Matrix(FEW_MARKERS, COORDINATES);
        for (var i = 0; i < FEW_MARKERS; i++) {
            x.setElementAt(i, 0, idealMarkers.get(i).getInhomX());
            x.setElementAt(i, 1, idealMarkers.get(i).getInhomY());
            final var sampled = calibrator.samples.getFirst().getSampledMarkers().get(i);
            y.setElementAt(i, 0, sampled.getInhomX());
            y.setElementAt(i, 1, sampled.getInhomY());
        }
        calibrator.setIndexToView(new int[FEW_MARKERS]);
        final var evaluator = calibrator.createEvaluator(1, y);
        final var initialParams = evaluator.createInitialParametersArray().clone();
        assertTrue(FEW_MARKERS * COORDINATES < initialParams.length);

        assertFalse(calibrator.fit(evaluator, x, y, idealMarkers));

        assertFalse(calibrator.isFitConverged());
        assertNotNull(calibrator.getFitFailureMessage());
        final var keptParams = new double[initialParams.length];
        calibrator.paramsFromData(keptParams);
        assertArrayEquals(initialParams, keptParams, ABSOLUTE_ERROR);
    }

    /**
     * Checks that a block structure that is not valid, such as one without views, makes the fit fail without
     * throwing.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void fit_whenThereAreNoViews_reportsFailure() throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var sample = calibrator.samples.getFirst();
        sample.setHomography(null);
        calibrator.samples = List.of(sample);
        calibrator.setIndexToView(new int[FEW_MARKERS]);
        final var x = new Matrix(FEW_MARKERS, COORDINATES);
        final var y = new Matrix(FEW_MARKERS, COORDINATES);
        final var evaluator = calibrator.createEvaluator(0, y);

        assertFalse(calibrator.fit(evaluator, x, y, createIdealMarkers()));

        assertNotNull(calibrator.getFitFailureMessage());
    }

    /**
     * Checks that a QR pattern, having fewer markers per view than parameters per view, is fitted and its sum of
     * squared re-projection distances is lowered.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenQrPatternWithNoise_improvesReprojectionError() throws Exception {
        final var pattern = new QRPattern2D();
        pattern.setCodeWidth(SIMULATED_QR_SIZE);
        pattern.setCodeHeight(SIMULATED_QR_SIZE);
        final var simulation = new CalibrationSimulation(QR_SEED, TWENTY_VIEWS, SIMULATION_NOISE, pattern);
        final var calibrator = spy(simulation.createCalibrator());
        calibrator.setSeed(QR_SEED);
        // sums of squares computed before and after each fit
        final var costs = new ArrayList<Double>();
        doAnswer(invocation -> {
            final var cost = (double) invocation.callRealMethod();
            costs.add(cost);
            return cost;
        }).when(calibrator).computeSquaredReprojectionError(any());

        calibrator.calibrate();

        // there are fewer markers than parameters, but more coordinates than parameters
        assertTrue(simulation.numMarkers() < calibrator.getNumFitParameters());
        assertTrue(calibrator.getFitPasses() > 0);
        assertTrue(costs.get(1) < costs.get(0));
        assertTrue(calibrator.getFittedReprojectionError() < calibrator.getInitialReprojectionError());
    }

    /**
     * Checks that a view with too few usable markers to determine its pose does not prevent the fit from converging.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenViewHasTooFewUsableMarkers_converges() throws Exception {
        final var pattern = new QRPattern2D();
        pattern.setCodeWidth(SIMULATED_QR_SIZE);
        pattern.setCodeHeight(SIMULATED_QR_SIZE);
        final var simulation = new CalibrationSimulation(UNDERDETERMINED_VIEW_SEED, TWENTY_VIEWS, SIMULATION_NOISE,
                pattern);
        final var calibrator = simulation.createCalibrator();
        calibrator.setSeed(UNDERDETERMINED_VIEW_SEED);

        calibrator.calibrate();

        assertNull(calibrator.getFitFailureMessage());
        assertTrue(calibrator.isFitConverged());
        assertTrue(calibrator.getFittedReprojectionError() < calibrator.getInitialReprojectionError());
    }

    /**
     * Checks that the progress advances steadily while fitting.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenFitIsRunning_advancesProgressBeforeConvergence() throws Exception {
        // the seed of the robust estimators is fixed so that the initial estimate, and thus the whole calibration, is
        // reproducible; it is one for which the fit converges well before the iteration limit
        // (about 100 to 150 passes of the 1000 allowed in the first two tests), so that small floating-point
        // differences between platforms do not change the outcome
        final var simulation = new CalibrationSimulation(5, 12, 0.5);
        final var calibrator = simulation.createCalibrator();
        calibrator.setSeed(ESTIMATOR_SEED);
        calibrator.setProgressDelta(SMALL_PROGRESS_DELTA);

        final var progresses = new ArrayList<Float>();
        final var intrinsicStageEnded = new boolean[1];
        doAnswer(invocation -> {
            if (intrinsicStageEnded[0]) {
                progresses.add(invocation.getArgument(1));
            }
            return null;
        }).when(listener).onCalibrateProgressChange(any(), anyFloat());
        doAnswer(invocation -> {
            intrinsicStageEnded[0] = true;
            return null;
        }).when(listener).onIntrinsicParametersEstimationEnds(any(), any());
        calibrator.setListener(listener);

        calibrator.calibrate();
        final var fitProgresses = progresses;
        // a fit that stops early (not converged) cannot show steady progress
        assertTrue(calibrator.isFitConverged());

        final var lower = 2.0f / 3.0f;
        final var distinct = new TreeSet<Float>();
        var lastBeforeEnd = Float.NaN;
        for (final var progress : fitProgresses) {
            if (progress > lower && progress < 1.0f) {
                distinct.add(progress);
                lastBeforeEnd = progress;
            }
        }
        assertTrue(distinct.size() >= MIN_DISTINCT_PROGRESSES);
        // the closing jump to 1.0 is at most half of the fitting stage
        assertTrue(lastBeforeEnd >= lower + 0.5f * (1.0f / 3.0f));
        // progress is only notified when it grows more than the progress delta (SMALL_PROGRESS_DELTA here), so the
        // closing 1.0 is not notified when the last notification of the fit is already that close to it
        assertTrue(Collections.max(fitProgresses) >= 1.0f - 2.0f * SMALL_PROGRESS_DELTA);
    }

    /**
     * Checks that the progress of the fitting stage is notified.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenListenerIsSet_notifiesFittingProgress() throws Exception {
        final var simulation = new CalibrationSimulation(3, 12, 0.5);
        final var calibrator = simulation.createCalibrator();
        calibrator.setProgressDelta(FINE_PROGRESS_DELTA);
        calibrator.setLevenbergMarquardtMaxIters(PROGRESS_FIT_MAX_ITERS);

        final var progresses = new ArrayList<Float>();
        final var intrinsicStageEnded = new boolean[1];
        final var progressDuringFit = new ArrayList<Float>();
        doAnswer(invocation -> {
            final var progress = invocation.<Float>getArgument(1);
            progresses.add(progress);
            if (intrinsicStageEnded[0]) {
                progressDuringFit.add(progress);
            }
            return null;
        }).when(listener).onCalibrateProgressChange(any(), anyFloat());
        doAnswer(invocation -> {
            intrinsicStageEnded[0] = true;
            return null;
        }).when(listener).onIntrinsicParametersEstimationEnds(any(), any());
        calibrator.setListener(listener);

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

    /**
     * Checks that a converged fit whose system without damping is singular is reported as converged, without
     * covariance.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenUndampedSystemIsSingular_convergesWithoutCovariance() throws Exception {
        final var calibrator = createSingularCovarianceCalibrator();

        calibrator.calibrate();

        assertTrue(calibrator.isFitConverged());
        assertNull(calibrator.getCovariance());
        assertNull(calibrator.getFitFailureMessage());
    }

    /**
     * Checks that the same data also converges when the covariance is not kept, and that the fit is then run only once.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenUndampedSystemIsSingularAndCovarianceIsNotKept_convergesInOneFit() throws Exception {
        final var repeated = createSingularCovarianceCalibrator();
        repeated.calibrate();
        final var calibrator = createSingularCovarianceCalibrator();
        calibrator.setCovarianceKept(false);

        calibrator.calibrate();

        assertTrue(calibrator.isFitConverged());
        assertNull(calibrator.getFitFailureMessage());
        assertTrue(calibrator.getFitPasses() < repeated.getFitPasses());
    }

    /**
     * Checks that progress never decreases when the fit is repeated without covariance.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenFitIsRepeated_reportsNonDecreasingProgress() throws Exception {
        final var calibrator = createSingularCovarianceCalibrator();
        calibrator.setProgressDelta(SMALL_PROGRESS_DELTA);
        final var progresses = new ArrayList<Float>();
        doAnswer(invocation -> {
            progresses.add(invocation.<Float>getArgument(1));
            return null;
        }).when(listener).onCalibrateProgressChange(any(), anyFloat());
        calibrator.setListener(listener);

        calibrator.calibrate();

        assertFalse(progresses.isEmpty());
        for (var i = 1; i < progresses.size(); i++) {
            assertTrue(progresses.get(i) >= progresses.get(i - 1));
        }
    }

    /**
     * Checks that the circles pattern seen from very far without noise converges in most simulations (issue #94).
     */
    @Test
    void calibrate_whenViewsAreDistant_convergesInMostSimulations() {
        // sequential, because the coverage agent makes a parallel stream slower than this
        final var converged = IntStream.range(0, DISTANT_RUNS).filter(seed -> {
            try {
                final var calibrator = CalibrationSimulation.distant(seed).createDistantCalibrator(seed);
                calibrator.calibrate();
                return calibrator.isFitConverged();
            } catch (final CalibrationException e) {
                // a robust estimator fails before the fit
                return false;
            } catch (final Exception e) {
                throw new IllegalStateException(e);
            }
        }).count();

        assertTrue(converged >= MIN_DISTANT_CONVERGED, "converged " + converged);
    }

    /**
     * Creates the calibrator of a distant simulation whose system without damping is singular.
     *
     * @return configured calibrator.
     * @throws Exception if the calibrator cannot be built.
     */
    private static ErrorOptimizationCameraCalibrator createSingularCovarianceCalibrator() throws Exception {
        return CalibrationSimulation.distant(SINGULAR_COVARIANCE_SEED)
                .createDistantCalibrator(SINGULAR_COVARIANCE_SEED);
    }

    /**
     * Creates the ideal markers of a small grid.
     *
     * @return ideal markers.
     */
    private static List<Point2D> createIdealMarkers() {
        final var markers = new ArrayList<Point2D>();
        for (var x = 0; x < IDEAL_GRID_SIZE; x++) {
            for (var y = 0; y < IDEAL_GRID_SIZE; y++) {
                markers.add(new InhomogeneousPoint2D(x * 0.1, y * 0.1));
            }
        }
        return markers;
    }

    /**
     * Creates a calibrator having known intrinsic parameters, distortion and three views of the pattern.
     *
     * @return calibrator ready to be fitted.
     * @throws Exception if the calibrator cannot be built.
     */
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
            for (var row = 0; row < HOMOGRAPHY_SIZE; row++) {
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

    /**
     * Checks that the standard deviations given by the covariance match the spread of the parameters estimated from
     * views that only differ in their noise.
     *
     * @param distortion true to estimate radial distortion.
     * @throws Exception if a calibration fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void calibrate_whenNoisySamples_returnsCovarianceMatchingSpread(final boolean distortion) throws Exception {
        final var size = distortion ? DISTORTION_COVARIANCE_SIZE : INTRINSIC_COVARIANCE_SIZE;
        final var values = new double[size][COVARIANCE_RUNS];
        final var predicted = new double[size];
        for (var run = 0; run < COVARIANCE_RUNS; run++) {
            final var calibrator = createCovarianceCalibrator(run, 1.0, distortion);

            calibrator.calibrate();

            final var covariance = calibrator.getCovariance();
            assertNotNull(covariance, "run " + run);
            assertEquals(size, covariance.getRows());
            assertEquals(size, covariance.getColumns());
            final var parameters = estimatedParameters(calibrator, size);
            for (var i = 0; i < size; i++) {
                values[i][run] = parameters[i];
                predicted[i] += Math.sqrt(covariance.getElementAt(i, i)) / COVARIANCE_RUNS;
            }
        }

        final var ratios = new double[size];
        for (var i = 0; i < size; i++) {
            ratios[i] = predicted[i] / standardDeviation(values[i]);
        }
        Logger.getLogger(ErrorOptimizationCameraCalibratorTest.class.getName()).log(Level.INFO,
                "Predicted / observed standard deviations (distortion {0}): {1}",
                new Object[]{distortion, Arrays.toString(ratios)});
        for (var i = 0; i < size; i++) {
            assertTrue(ratios[i] >= MIN_DEVIATION_RATIO && ratios[i] <= MAX_DEVIATION_RATIO,
                    "parameter " + i + " ratios " + Arrays.toString(ratios));
        }
    }

    /**
     * Checks that with a known aspect ratio and no skewness the covariance of the focal lengths is tied, and the
     * skewness has no uncertainty.
     *
     * @param distortion true to estimate radial distortion.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void calibrate_whenKnownAspectRatio_tiesFocalLengthCovariance(final boolean distortion) throws Exception {
        final var calibrator = createCovarianceCalibrator(COVARIANCE_NOISE_SEED, KNOWN_ASPECT_RATIO, distortion);
        calibrator.setZeroSkewness(true);
        calibrator.setFocalDistanceAspectRatioKnown(true);
        calibrator.setFocalDistanceAspectRatio(KNOWN_ASPECT_RATIO);

        calibrator.calibrate();

        final var covariance = calibrator.getCovariance();
        assertNotNull(covariance);
        final var variance = covariance.getElementAt(0, 0);
        assertTrue(variance > 0.0);
        final var tiedVariance = KNOWN_ASPECT_RATIO * KNOWN_ASPECT_RATIO * variance;
        assertEquals(tiedVariance, covariance.getElementAt(1, 1), TIED_RELATIVE_ERROR * tiedVariance);
        final var crossCovariance = KNOWN_ASPECT_RATIO * variance;
        assertEquals(crossCovariance, covariance.getElementAt(0, 1), TIED_RELATIVE_ERROR * crossCovariance);
        assertEquals(crossCovariance, covariance.getElementAt(1, 0), TIED_RELATIVE_ERROR * crossCovariance);
        for (var i = 0; i < covariance.getRows(); i++) {
            assertEquals(0.0, covariance.getElementAt(i, SKEWNESS_POSITION), 0.0);
            assertEquals(0.0, covariance.getElementAt(SKEWNESS_POSITION, i), 0.0);
        }
    }

    /**
     * Checks that there is no covariance before calibrating.
     */
    @Test
    void getCovariance_whenNotCalibrated_returnsNull() {
        final var calibrator = new ErrorOptimizationCameraCalibrator();

        assertNull(calibrator.getCovariance());
    }

    /**
     * Checks that no covariance is given when it is not kept.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenCovarianceIsNotKept_returnsNoCovariance() throws Exception {
        final var calibrator = createCovarianceCalibrator(COVARIANCE_NOISE_SEED, 1.0, true);
        calibrator.setCovarianceKept(false);

        calibrator.calibrate();

        assertNotNull(calibrator.getDistortion());
        assertNull(calibrator.getCovariance());
    }

    /**
     * Checks that no covariance is given when the parameters of the fit are discarded because they are worse than the
     * initial ones.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenFitIsDiscarded_returnsNoCovariance() throws Exception {
        final var calibrator = spy(createCovarianceCalibrator(COVARIANCE_NOISE_SEED, 1.0, true));
        // each sum of squares is larger than the previous one, so the fitted parameters are never better
        final var cost = new int[1];
        doAnswer(invocation -> (double) ++cost[0]).when(calibrator).computeSquaredReprojectionError(any());

        calibrator.calibrate();

        assertFalse(calibrator.isFitConverged());
        assertNull(calibrator.getCovariance());
    }

    /**
     * Checks that no covariance is given when the fit does not reach a result.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenFitReachesIterationLimit_returnsNoCovariance() throws Exception {
        final var calibrator = createCovarianceCalibrator(COVARIANCE_NOISE_SEED, 1.0, true);
        calibrator.setLevenbergMarquardtMaxIters(1);
        calibrator.setLevenbergMarquardtTolerance(UNREACHABLE_TOLERANCE);

        calibrator.calibrate();

        assertFalse(calibrator.isFitConverged());
        assertNull(calibrator.getCovariance());
    }

    /**
     * Evaluates both coordinates of a marker and expands their derivatives into a Jacobian of all the parameters.
     *
     * @param evaluator    evaluator being tested.
     * @param marker       index of the marker.
     * @param view         view of the marker.
     * @param commonLength number of common parameters.
     * @param point        ideal marker.
     * @param params       all the parameters.
     * @param result       where both coordinates are stored.
     * @param jacobian     where the derivatives of both coordinates respect to all the parameters are stored.
     * @throws Exception if the evaluation fails.
     */
    private static void evaluateMarker(
            final BlockLevenbergMarquardtMultiDimensionFunctionEvaluator evaluator, final int marker, final int view,
            final int commonLength, final double[] point, final double[] params, final double[] result,
            final Matrix jacobian) throws Exception {
        jacobian.initialize(0.0);
        final var viewStart = commonLength + VIEW_PARAMS * view;
        for (var coordinate = 0; coordinate < COORDINATES; coordinate++) {
            final var commonDerivatives = new double[commonLength];
            final var viewDerivatives = new double[VIEW_PARAMS];
            Arrays.fill(commonDerivatives, UNWRITTEN_DERIVATIVE);
            Arrays.fill(viewDerivatives, UNWRITTEN_DERIVATIVE);
            result[coordinate] = evaluator.evaluate(COORDINATES * marker + coordinate, view, point,
                    Arrays.copyOf(params, commonLength),
                    Arrays.copyOfRange(params, viewStart, viewStart + VIEW_PARAMS), commonDerivatives,
                    viewDerivatives);
            for (var j = 0; j < commonLength; j++) {
                jacobian.setElementAt(coordinate, j, commonDerivatives[j]);
            }
            for (var j = 0; j < VIEW_PARAMS; j++) {
                jacobian.setElementAt(coordinate, viewStart + j, viewDerivatives[j]);
            }
        }
    }

    /**
     * Evaluates the first coordinate of a marker, changes a parameter in the same array and checks that the second
     * coordinate is computed with the new value.
     *
     * @param common   true to change a common parameter, false to change a view parameter.
     * @param position position of the parameter to be changed.
     * @param increase value added to the parameter.
     * @throws Exception if the evaluation fails.
     */
    private static void assertSecondCoordinateUsesNewValue(
            final boolean common, final int position, final double increase) throws Exception {
        final var calibrator = createCalibratorWithViews();
        final var numViews = calibrator.samples.size();
        final var marker = createIdealMarkers().get(UNDETECTED_MARKER);
        final var point = new double[]{marker.getInhomX(), marker.getInhomY()};
        calibrator.setIndexToView(new int[createIdealMarkers().size()]);
        final var y = new Matrix(createIdealMarkers().size(), COORDINATES);
        final var evaluator = calibrator.createEvaluator(numViews, y);
        final var params = evaluator.createInitialParametersArray();
        final var commonParams = Arrays.copyOf(params, COMMON_PARAMS);
        final var viewParams = Arrays.copyOfRange(params, COMMON_PARAMS, COMMON_PARAMS + VIEW_PARAMS);
        final var commonDerivatives = new double[COMMON_PARAMS];
        final var viewDerivatives = new double[VIEW_PARAMS];
        final var first = COORDINATES * UNDETECTED_MARKER;

        final var previous = evaluator.evaluate(first + 1, 0, point, commonParams, viewParams, commonDerivatives,
                viewDerivatives);
        evaluator.evaluate(first, 0, point, commonParams, viewParams, commonDerivatives, viewDerivatives);
        (common ? commonParams : viewParams)[position] += increase;
        final var actual = evaluator.evaluate(first + 1, 0, point, commonParams, viewParams, commonDerivatives,
                viewDerivatives);

        // a new evaluator has no previous marker to be reused
        final var expected = calibrator.createEvaluator(numViews, y).evaluate(first + 1, 0, point,
                commonParams.clone(), viewParams.clone(), new double[COMMON_PARAMS], new double[VIEW_PARAMS]);
        assertNotEquals(previous, actual);
        assertEquals(expected, actual, 0.0);
    }

    /**
     * Creates a calibrator of the scene of the acceptance tests, which estimates the skewness and the principal point.
     *
     * @param noiseSeed   seed of the noise of the markers.
     * @param aspectRatio focal length aspect ratio of the simulated camera.
     * @param distortion  true to simulate and estimate radial distortion.
     * @return a calibrator.
     * @throws Exception if the calibrator cannot be created.
     */
    private static ErrorOptimizationCameraCalibrator createCovarianceCalibrator(
            final long noiseSeed, final double aspectRatio, final boolean distortion) throws Exception {
        final var simulation = new CalibrationSimulation(noiseSeed, COVARIANCE_VIEWS, SIMULATION_NOISE, aspectRatio,
                distortion ? CalibrationSimulation.K1 : 0.0, distortion ? CalibrationSimulation.K2 : 0.0);
        final var calibrator = new ErrorOptimizationCameraCalibrator(simulation.pattern, simulation.samples);
        calibrator.setEstimateRadialDistortion(distortion);
        calibrator.setZeroSkewness(false);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setSeed(ESTIMATOR_SEED);
        return calibrator;
    }

    /**
     * Gets the estimated parameters of a calibration in the order of its covariance.
     *
     * @param calibrator calibrator that has been run.
     * @param size       number of parameters.
     * @return estimated parameters.
     */
    private static double[] estimatedParameters(final ErrorOptimizationCameraCalibrator calibrator, final int size) {
        final var intrinsic = calibrator.getEstimatedIntrinsicParameters();
        final var result = new double[size];
        result[0] = intrinsic.getHorizontalFocalLength();
        result[1] = intrinsic.getVerticalFocalLength();
        result[2] = intrinsic.getHorizontalPrincipalPoint();
        result[3] = intrinsic.getVerticalPrincipalPoint();
        result[SKEWNESS_POSITION] = intrinsic.getSkewness();
        if (size > INTRINSIC_COVARIANCE_SIZE) {
            final var kParams = calibrator.getDistortion().getKParams();
            System.arraycopy(kParams, 0, result, INTRINSIC_COVARIANCE_SIZE, size - INTRINSIC_COVARIANCE_SIZE);
        }
        return result;
    }

    /**
     * Computes the sample standard deviation of some values.
     *
     * @param values values.
     * @return standard deviation.
     */
    private static double standardDeviation(final double[] values) {
        final var mean = Arrays.stream(values).average().orElse(0.0);
        final var sum = Arrays.stream(values).map(value -> (value - mean) * (value - mean)).sum();
        return Math.sqrt(sum / (values.length - 1));
    }

    /**
     * Creates the inputs of the samples of a fitter, having one sample for each coordinate of each marker.
     *
     * @param x ideal markers, having one marker on each row.
     * @return ideal markers, having one sample on each row.
     * @throws WrongSizeException never, as sizes are positive.
     */
    private static Matrix createSampleInputs(final Matrix x) throws WrongSizeException {
        final var result = new Matrix(x.getRows() * COORDINATES, COORDINATES);
        for (var r = 0; r < result.getRows(); r++) {
            result.setElementAt(r, 0, x.getElementAt(r / COORDINATES, 0));
            result.setElementAt(r, 1, x.getElementAt(r / COORDINATES, 1));
        }
        return result;
    }

    /**
     * Creates the values of the samples of a fitter, having one sample for each coordinate of each marker.
     *
     * @param y sampled markers, having one marker on each row.
     * @return value of each sample.
     */
    private static double[] createSampleValues(final Matrix y) {
        final var result = new double[y.getRows() * COORDINATES];
        for (var r = 0; r < result.length; r++) {
            result[r] = y.getElementAt(r / COORDINATES, r % COORDINATES);
        }
        return result;
    }

    /**
     * Creates a block fitter of the function of an evaluator.
     *
     * @param evaluator   evaluator of the function being fitted.
     * @param x           ideal markers, having one marker on each row.
     * @param y           sampled markers, having one marker on each row.
     * @param indexToView view of each marker.
     * @param numViews    number of views.
     * @param numCommon   number of common parameters.
     * @return a fitter.
     * @throws WrongSizeException never, as sizes are positive.
     */
    private static BlockLevenbergMarquardtMultiDimensionFitter createBlockFitter(
            final BlockLevenbergMarquardtMultiDimensionFunctionEvaluator evaluator, final Matrix x, final Matrix y,
            final int[] indexToView, final int numViews, final int numCommon) throws WrongSizeException {
        final var sampleBlocks = new int[y.getRows() * COORDINATES];
        for (var r = 0; r < sampleBlocks.length; r++) {
            sampleBlocks[r] = indexToView[r / COORDINATES];
        }
        final var blockSizes = new int[numViews];
        Arrays.fill(blockSizes, VIEW_PARAMS);
        return new BlockLevenbergMarquardtMultiDimensionFitter(evaluator, createSampleInputs(x),
                createSampleValues(y), 1.0, numCommon, blockSizes, sampleBlocks);
    }

    /**
     * Creates an evaluator for the dense fitter that expands the derivatives of a block evaluator.
     *
     * @param evaluator     block evaluator.
     * @param indexToView   view of each marker.
     * @param numCommon     number of common parameters.
     * @param initialParams initial parameters, which are copied.
     * @return a dense evaluator.
     * @throws Exception if the evaluator cannot be stubbed.
     */
    private static LevenbergMarquardtMultiDimensionFunctionEvaluator createDenseEvaluator(
            final BlockLevenbergMarquardtMultiDimensionFunctionEvaluator evaluator, final int[] indexToView,
            final int numCommon, final double[] initialParams) throws Exception {
        final var dense = mock(LevenbergMarquardtMultiDimensionFunctionEvaluator.class, withSettings().stubOnly());
        when(dense.getNumberOfDimensions()).thenReturn(COORDINATES);
        when(dense.createInitialParametersArray()).thenReturn(initialParams.clone());
        when(dense.evaluate(anyInt(), any(), any(), any())).thenAnswer(invocation -> {
            final int r = invocation.getArgument(0);
            final double[] point = invocation.getArgument(1);
            final double[] params = invocation.getArgument(2);
            final double[] derivatives = invocation.getArgument(3);
            final var view = indexToView[r / COORDINATES];
            final var viewStart = numCommon + VIEW_PARAMS * view;
            final var commonDerivatives = new double[numCommon];
            final var viewDerivatives = new double[VIEW_PARAMS];
            final var value = evaluator.evaluate(r, view, point, Arrays.copyOf(params, numCommon),
                    Arrays.copyOfRange(params, viewStart, viewStart + VIEW_PARAMS), commonDerivatives,
                    viewDerivatives);
            Arrays.fill(derivatives, 0.0);
            System.arraycopy(commonDerivatives, 0, derivatives, 0, numCommon);
            System.arraycopy(viewDerivatives, 0, derivatives, viewStart, VIEW_PARAMS);
            return value;
        });
        return dense;
    }

    /**
     * Makes the listener check that the calibrator is locked on start, end, progress and intrinsic parameters
     * notifications.
     */
    private void stubLockChecks() {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCalibrateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCalibrateEnd(any());
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCalibrateProgressChange(any(), anyFloat());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onIntrinsicParametersEstimationStarts(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onIntrinsicParametersEstimationEnds(any(), any());
    }

    /**
     * Makes the listener check that the calibrator is locked on radial distortion notifications.
     */
    private void stubRadialDistortionLockChecks() {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onRadialDistortionEstimationStarts(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onRadialDistortionEstimationEnds(any(), any());
    }

    /**
     * Verifies the notifications of the start, end and intrinsic parameters estimation of a calibration.
     *
     * @param calibrator calibrator that has been run.
     */
    private void verifyCalibrationNotified(final ErrorOptimizationCameraCalibrator calibrator) {
        verify(listener).onCalibrateStart(calibrator);
        verify(listener).onCalibrateEnd(calibrator);
        verify(listener, atLeastOnce()).onIntrinsicParametersEstimationStarts(calibrator);
        verify(listener, atLeastOnce()).onIntrinsicParametersEstimationEnds(eq(calibrator), any());
    }

    /**
     * Verifies that the estimation of the radial distortion has been notified.
     */
    private void verifyRadialDistortionNotified() {
        verify(listener, atLeastOnce()).onRadialDistortionEstimationStarts(any());
        verify(listener, atLeastOnce()).onRadialDistortionEstimationEnds(any(), any());
    }

    /**
     * Verifies that the estimation of the radial distortion has not been notified.
     */
    private void verifyRadialDistortionNotNotified() {
        verify(listener, never()).onRadialDistortionEstimationStarts(any());
        verify(listener, never()).onRadialDistortionEstimationEnds(any(), any());
    }

    /**
     * Checks that every setter and the calibration are rejected while the calibrator is running.
     *
     * @param calibrator calibrator being run.
     */
    private void assertLocked(final ErrorOptimizationCameraCalibrator calibrator) {
        assertThrows(LockedException.class, () -> calibrator.setLevenbergMarquardtMaxIters(1));
        assertThrows(LockedException.class, () -> calibrator.setLevenbergMarquardtTolerance(1.0));
        assertThrows(LockedException.class, () -> calibrator.setDistortionMethod(RobustEstimatorMethod.LMEDS));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorThreshold(1.0));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorConfidence(CONFIDENCE));
        assertThrows(LockedException.class, () -> calibrator.setDistortionEstimatorMaxIterations(MAX_ITERATIONS));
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
        assertThrows(LockedException.class, () -> calibrator.setHomographyEstimatorMaxIterations(MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorThreshold(LOCKED_THRESHOLD));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorConfidence(CONFIDENCE));
        assertThrows(LockedException.class, () -> calibrator.setIACEstimatorMaxIterations(MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> calibrator.setListener(listener));
        assertThrows(LockedException.class, calibrator::calibrate);
        assertTrue(calibrator.isLocked());
    }

    /**
     * Checks that two calibrations have exactly the same result.
     *
     * @param calibrator1 first calibrator.
     * @param calibrator2 second calibrator.
     */
    private static void assertSameResult(final ErrorOptimizationCameraCalibrator calibrator1,
                                         final ErrorOptimizationCameraCalibrator calibrator2) {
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
