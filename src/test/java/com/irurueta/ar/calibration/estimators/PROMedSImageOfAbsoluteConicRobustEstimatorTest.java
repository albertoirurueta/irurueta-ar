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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.ar.calibration.ImageOfAbsoluteConic;
import com.irurueta.ar.calibration.Pattern2D;
import com.irurueta.ar.calibration.Pattern2DType;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import java.util.logging.Level;
import java.util.logging.Logger;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link PROMedSImageOfAbsoluteConicRobustEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class PROMedSImageOfAbsoluteConicRobustEstimatorTest {

    /**
     * Minimum simulated focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 3.0;

    /**
     * Maximum simulated focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 10.0;

    /**
     * Minimum simulated Euler angle, in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -10.0;

    /**
     * Maximum simulated Euler angle, in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 10.0;

    /**
     * Number of inhomogeneous coordinates of a 3D point.
     */
    private static final int INHOM_3D_COORDS = 3;

    /**
     * Minimum coordinate of a simulated camera center.
     */
    private static final double MIN_RANDOM_VALUE = -50.0;

    /**
     * Maximum coordinate of a simulated camera center.
     */
    private static final double MAX_RANDOM_VALUE = -10.0;

    /**
     * Tolerance used to compare the focal lengths of real data.
     */
    private static final double ABSOLUTE_ERROR = 5e-6;

    /**
     * Tolerance used to compare estimated values on noisy data.
     */
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 5e-1;

    /**
     * Largest tolerance, used for the QR pattern.
     */
    private static final double ULTRA_LARGE_ABSOLUTE_ERROR = 3.0;

    /**
     * Minimum number of simulated homographies.
     */
    private static final int MIN_NUM_HOMOGRAPHIES = 100;

    /**
     * Maximum number of simulated homographies.
     */
    private static final int MAX_NUM_HOMOGRAPHIES = 500;

    /**
     * Stop threshold of the estimations.
     */
    private static final double STOP_THRESHOLD = 1e-9;

    /**
     * Number of times that simulated estimations are repeated.
     */
    private static final int TIMES = 50;

    /**
     * Percentage of outlier points.
     */
    private static final int PERCENTAGE_OUTLIERS = 20;

    /**
     * Upper bound of the random draw used to decide whether a sample is an outlier.
     */
    private static final int PERCENTAGE_SCALE = 100;

    /**
     * Standard deviation of the error added to outlier points.
     */
    private static final double STD_ERROR = 1.0;

    /**
     * Seed used to simulate data.
     */
    private static final long SIMULATION_SEED = 123456789L;

    /**
     * Seed used by the estimator.
     */
    private static final long ESTIMATION_SEED = 987654321L;

    /**
     * Number of homographies of the seeded estimation.
     */
    private static final int NUM_SEEDED_HOMOGRAPHIES = 100;

    /**
     * Standard deviation of the noise added to seeded homographies.
     */
    private static final double HOMOGRAPHY_NOISE = 1e-3;

    /**
     * Percentage of outlier homographies of the seeded estimation.
     */
    private static final int SEEDED_PERCENTAGE_OUTLIERS = 30;

    /**
     * Minimum factor applied to the horizontal focal length of outliers.
     */
    private static final double MIN_OUTLIER_FOCAL_FACTOR = 1.5;

    /**
     * Maximum factor applied to the horizontal focal length of outliers.
     */
    private static final double MAX_OUTLIER_FOCAL_FACTOR = 2.0;

    /**
     * Number of rows and columns of a homography matrix.
     */
    private static final int HOMOGRAPHY_SIZE = 3;

    /**
     * Column of the camera matrix containing the translation.
     */
    private static final int LAST_CAMERA_COLUMN = 3;

    /**
     * Threshold set by the setter test.
     */
    private static final double NEW_THRESHOLD = 1.0;

    /**
     * Focal distance aspect ratio set by tests.
     */
    private static final double NEW_ASPECT_RATIO = 0.5;

    /**
     * Progress delta set by tests.
     */
    private static final float NEW_PROGRESS_DELTA = 0.5f;

    /**
     * Progress delta below the valid range.
     */
    private static final float TOO_SMALL_PROGRESS_DELTA = -1.0f;

    /**
     * Progress delta above the valid range.
     */
    private static final float TOO_LARGE_PROGRESS_DELTA = 2.0f;

    /**
     * Confidence set by tests.
     */
    private static final double NEW_CONFIDENCE = 0.5;

    /**
     * Confidence below the valid range.
     */
    private static final double TOO_SMALL_CONFIDENCE = -1.0;

    /**
     * Confidence above the valid range.
     */
    private static final double TOO_LARGE_CONFIDENCE = 2.0;

    /**
     * Maximum number of iterations set by tests.
     */
    private static final int NEW_MAX_ITERATIONS = 100;

    /**
     * Seed set by the setter tests.
     */
    private static final long NEW_SEED = 1234L;

    /**
     * Threshold set while the estimator is locked.
     */
    private static final double LOCKED_THRESHOLD = 1e-6;

    /**
     * Factor applied to the tolerance to accept focal lengths.
     */
    private static final double VALID_ERROR_FACTOR = 3.0;

    /**
     * Failed ratio of the QR pattern must be below this value.
     */
    private static final double MAX_QR_FAILED_RATIO = 0.8;

    /**
     * Succeeded ratio of the QR pattern must reach this value.
     */
    private static final double MIN_QR_SUCCEEDED_RATIO = 0.2;

    /**
     * Failed ratio of the circles pattern must be below this value.
     */
    private static final double MAX_CIRCLES_FAILED_RATIO = 0.6;

    /**
     * Succeeded ratio of the circles pattern must reach this value.
     */
    private static final double MIN_CIRCLES_SUCCEEDED_RATIO = 0.4;

    /**
     * Factor used to express a ratio as a percentage.
     */
    private static final double PERCENT = 100.0;

    /** Number of views used to check covariances. */
    private static final int NUM_COVARIANCE_VIEWS = 6;

    /** Seed of the estimator used to check covariances. */
    private static final long COVARIANCE_ESTIMATION_SEED = 1L;

    /**
     * Point reused when computing homography residuals.
     */
    private final Point2D testPoint = Point2D.create(CoordinatesType.HOMOGENEOUS_COORDINATES);

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private ImageOfAbsoluteConicRobustEstimatorListener listener;

    /**
     * Checks the default values of an estimator built without parameters.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks the default values of an estimator built with listener.
     */
    @Test
    void constructor_whenListener_setsDefaultValues() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(listener);

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks the default values of an estimator built with homographies.
     */
    @Test
    void constructor_whenHomographies_setsDefaultValues() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());

        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies);

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(homographies, estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks that invalid arguments are rejected by the constructor with homographies.
     */
    @Test
    void constructor_whenInvalidHomographies_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator((List<Transformation2D>) null));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator(emptyHomographies));
    }

    /**
     * Checks the default values of an estimator built with homographies and listener.
     */
    @Test
    void constructor_whenHomographiesAndListener_setsDefaultValues() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());

        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, listener);

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(homographies, estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks that invalid arguments are rejected by the constructor with homographies and listener.
     */
    @Test
    void constructor_whenInvalidHomographiesAndListener_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator((List<Transformation2D>) null, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator(emptyHomographies, listener));
    }

    /**
     * Checks the default values of an estimator built with quality scores.
     */
    @Test
    void constructor_whenQualityScores_setsDefaultValues() {
        final var qualityScores = new double[1];

        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(qualityScores);

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks that invalid arguments are rejected by the constructor with quality scores.
     */
    @Test
    void constructor_whenInvalidQualityScores_throwsIllegalArgumentException() {
        final var emptyScores = new double[0];

        assertThrows(IllegalArgumentException.class, () -> new PROMedSImageOfAbsoluteConicRobustEstimator(emptyScores));
    }

    /**
     * Checks the default values of an estimator built with quality scores and listener.
     */
    @Test
    void constructor_whenQualityScoresAndListener_setsDefaultValues() {
        final var qualityScores = new double[1];

        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(qualityScores, listener);

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks that invalid arguments are rejected by the constructor with quality scores and listener.
     */
    @Test
    void constructor_whenInvalidQualityScoresAndListener_throwsIllegalArgumentException() {
        final var emptyScores = new double[0];

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator(emptyScores, listener));
    }

    /**
     * Checks the default values of an estimator built with homographies and quality scores.
     */
    @Test
    void constructor_whenHomographiesAndQualityScores_setsDefaultValues() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());
        final var qualityScores = new double[1];

        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, qualityScores);

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(homographies, estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks that invalid arguments are rejected by the constructor with homographies and quality scores.
     */
    @Test
    void constructor_whenInvalidHomographiesAndQualityScores_throwsIllegalArgumentException() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());
        final var qualityScores = new double[1];
        final var emptyHomographies = new ArrayList<Transformation2D>();
        final var emptyScores = new double[0];

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator(null, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator(emptyHomographies, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, emptyScores));
    }

    /**
     * Checks the default values of an estimator built with homographies, quality scores and listener.
     */
    @Test
    void constructor_whenHomographiesQualityScoresAndListener_setsDefaultValues() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());
        final var qualityScores = new double[1];

        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, qualityScores, listener);

        // check default values
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(homographies, estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks that invalid arguments are rejected by the constructor with homographies, quality scores and
     * listener.
     */
    @Test
    void constructor_whenInvalidHomographiesQualityScoresAndListener_throwsIllegalArgumentException() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());
        final var qualityScores = new double[1];
        final var emptyHomographies = new ArrayList<Transformation2D>();
        final var emptyScores = new double[0];

        assertThrows(IllegalArgumentException.class, () -> new PROMedSImageOfAbsoluteConicRobustEstimator(
                null, qualityScores, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSImageOfAbsoluteConicRobustEstimator(
                emptyHomographies, qualityScores, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSImageOfAbsoluteConicRobustEstimator(
                homographies, emptyScores, listener));
    }

    /**
     * Checks the default threshold.
     */
    @Test
    void getStopThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(PROMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD,
                estimator.getStopThreshold(), 0.0);
    }

    /**
     * Checks that a valid threshold is stored.
     */
    @Test
    void setStopThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setStopThreshold(NEW_THRESHOLD);
        
        assertEquals(NEW_THRESHOLD, estimator.getStopThreshold(), 0.0);
    }

    /**
     * Checks that a threshold that is not positive is rejected.
     */
    @Test
    void setStopThreshold_whenNotPositive_throwsIllegalArgumentException() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setStopThreshold(0.0));
    }

    /**
     * Checks the default zero skewness flag.
     */
    @Test
    void isZeroSkewness_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
    }

    /**
     * Checks that the zero skewness flag is stored.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setZeroSkewness(!ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS);
        
        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
    }

    /**
     * Checks the default principal point at origin flag.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks that the principal point at origin flag is stored.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setPrincipalPointAtOrigin(!ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN);
        
        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks the default known aspect ratio flag.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks that the known aspect ratio flag is stored.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setFocalDistanceAspectRatioKnown(
                !ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN);
        
        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks the default focal distance aspect ratio.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that a valid focal distance aspect ratio is stored.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setFocalDistanceAspectRatio(NEW_ASPECT_RATIO);
        
        assertEquals(NEW_ASPECT_RATIO, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that a zero focal distance aspect ratio is rejected.
     */
    @Test
    void setFocalDistanceAspectRatio_whenZero_throwsIllegalArgumentException() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setFocalDistanceAspectRatio(0.0));
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Checks that no listener is available by default.
     */
    @Test
    void isListenerAvailable_whenDefault_returnsFalse() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertFalse(estimator.isListenerAvailable());
    }

    /**
     * Checks that the listener is stored and reported as available.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setListener(listener);
        
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks the default progress delta.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that a valid progress delta is stored.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setProgressDelta(NEW_PROGRESS_DELTA);
        
        assertEquals(NEW_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that an invalid progress delta is rejected.
     */
    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(TOO_SMALL_PROGRESS_DELTA));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(TOO_LARGE_PROGRESS_DELTA));
    }

    /**
     * Checks the default confidence.
     */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that a valid confidence is stored.
     */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setConfidence(NEW_CONFIDENCE);
        
        assertEquals(NEW_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that an invalid confidence is rejected.
     */
    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(TOO_SMALL_CONFIDENCE));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(TOO_LARGE_CONFIDENCE));
    }

    /**
     * Checks the default maximum number of iterations.
     */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that a valid maximum number of iterations is stored.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setMaxIterations(NEW_MAX_ITERATIONS);
        
        assertEquals(NEW_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that an invalid maximum number of iterations is rejected.
     */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks that there is no seed by default.
     */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getSeed());
    }

    /**
     * Checks that the seed is stored.
     */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setSeed(NEW_SEED);
        
        assertEquals(NEW_SEED, estimator.getSeed());
    }

    /**
     * Checks that a null seed removes a previously set one.
     */
    @Test
    void setSeed_whenNull_clearsValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setSeed(NEW_SEED);
        estimator.setSeed(null);
        
        assertNull(estimator.getSeed());
    }

    /**
     * Checks that there are no homographies by default.
     */
    @Test
    void getHomographies_whenDefault_returnsNull() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getHomographies());
    }

    /**
     * Checks that the estimator is not ready by default.
     */
    @Test
    void isReady_whenDefault_returnsFalse() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertFalse(estimator.isReady());
    }

    /**
     * Checks the minimum number of required homographies.
     */
    @Test
    void getMinNumberOfRequiredHomographies_whenDefault_returnsOne() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
    }

    /**
     * Checks that homographies are stored, which alone does not make the estimator ready.
     */
    @Test
    void setHomographies_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        final var randomizer = new UniformRandomizer();
        final var numHomographies = randomizer.nextInt(MIN_NUM_HOMOGRAPHIES, MAX_NUM_HOMOGRAPHIES);
        final var homographies = new ArrayList<Transformation2D>();
        for (var i = 0; i < numHomographies; i++) {
            homographies.add(new ProjectiveTransformation2D());
        }
        
        estimator.setHomographies(homographies);
        
        assertSame(homographies, estimator.getHomographies());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that the estimator is ready once homographies and quality scores are set.
     */
    @Test
    void setQualityScores_whenHomographiesAreSet_makesEstimatorReady() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        final var randomizer = new UniformRandomizer();
        final var numHomographies = randomizer.nextInt(MIN_NUM_HOMOGRAPHIES, MAX_NUM_HOMOGRAPHIES);
        final var qualityScores = new double[numHomographies];
        final var homographies = new ArrayList<Transformation2D>();
        for (var i = 0; i < numHomographies; i++) {
            homographies.add(new ProjectiveTransformation2D());
        }
        
        estimator.setHomographies(homographies);
        estimator.setQualityScores(qualityScores);
        
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that null or empty homographies are rejected.
     */
    @Test
    void setHomographies_whenNullOrEmpty_throwsIllegalArgumentException() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(null));
        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(emptyHomographies));
    }

    /**
     * Checks that there are no quality scores by default.
     */
    @Test
    void getQualityScores_whenDefault_returnsNull() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getQualityScores());
    }

    /**
     * Checks that the quality scores are stored.
     */
    @Test
    void setQualityScores_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        final var qualityScores = new double[1];
        estimator.setQualityScores(qualityScores);
        
        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks that empty quality scores are rejected.
     */
    @Test
    void setQualityScores_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();

        final var emptyScores = new double[0];
        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(emptyScores));
    }

    /**
     * Estimates the image of absolute conic from simulated circles patterns.
     */
    @Test
    void estimate_whenCirclesPattern_returnsAccurateConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException,
            NotReadyException, RobustEstimatorException {
        assertLockedOnCallbacks();

        var succeededAtLeastOnce = false;
        var failed = 0;
        var succeeded = 0;
        var total = 0;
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

            final var iac = new ImageOfAbsoluteConic(intrinsic);

            // create pattern to estimate homography
            final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
            final var patternPoints = pattern.getIdealPoints();

            // assume that pattern points are located on a 3D plane
            // (for instance Z = 0), but can be really any plane
            final var points3D = new ArrayList<Point3D>();
            for (final var patternPoint : patternPoints) {
                points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                        1.0));
            }

            // create homographies.
            // Create one random camera for each homography having a random
            // rotation and translation but all having the same intrinsic
            // parameters
            final var nHomographies = randomizer.nextInt(MIN_NUM_HOMOGRAPHIES, MAX_NUM_HOMOGRAPHIES);
            final var homographies = new ArrayList<Transformation2D>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var qualityScores = new double[nHomographies];
            for (var i = 0; i < nHomographies; i++) {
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
                final var projectedPatternPointsWithError = new ArrayList<Point2D>();
                for (final var projectedPatternPoint : projectedPatternPoints) {
                    if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
                        // outlier sample
                        final var errorX = errorRandomizer.nextDouble();
                        final var errorY = errorRandomizer.nextDouble();
                        projectedPatternPointsWithError.add(new HomogeneousPoint2D(
                                projectedPatternPoint.getInhomX() + errorX,
                                projectedPatternPoint.getInhomY() + errorY,
                                1.0));
                    } else {
                        // inlier
                        projectedPatternPointsWithError.add(projectedPatternPoint);
                    }
                }

                // estimate homography. Because a robust estimator is used,
                // probably the effect of outliers will already be removed by
                // the time the homography is obtained
                final var homographyEstimator = new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                        patternPoints, projectedPatternPointsWithError);
                // enforce a strict threshold to estimate homographies
                homographyEstimator.setThreshold(STOP_THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);

                // in real situations projectedPatternPoints is unknown, and
                // hence quality scores must be computed in a different way
                // (for instance using projectedPatternPointsWithError, or
                // distance from center of image, where supposedly center of
                // radial distortion is expected to be, and hence the farther
                // measures are from the center more distorted will be) or
                // quality of the features used to detect calibration markers
                final var avgHomographyResidual = avgHomographyResidual(homography, patternPoints,
                        projectedPatternPoints);
                qualityScores[i] = 1.0 / (1.0 + avgHomographyResidual);
            }

            // Estimate IAC
            final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, qualityScores,
                    listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setStopThreshold(STOP_THRESHOLD);

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verifyNoInteractions(listener);

            // estimate
            final var iac2 = estimator.estimate();

            assertFalse(estimator.isLocked());
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
            clearInvocations(listener);

            // check that estimated iac corresponds to the initial one (up to
            // scale)
            iac.normalize();
            iac2.normalize();

            assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getB(), 0.0);
            assertEquals(0.0, iac2.getB(), 0.0);
            assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getD(), 0.0);
            assertEquals(0.0, iac2.getD(), 0.0);
            assertEquals(0.0, iac.getE(), 0.0);
            assertEquals(0.0, iac2.getE(), 0.0);
            assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), VERY_LARGE_ABSOLUTE_ERROR);

            try {
                // check intrinsic parameters
                final var intrinsic2 = iac2.getIntrinsicParameters();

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
                succeededAtLeastOnce = true;
                succeeded++;
            } catch (final InvalidPinholeCameraIntrinsicParametersException e) {
                failed++;
            }
            total++;
        }

        final var failedRatio = (double) failed / (double) total;
        final var succeededRatio = (double) succeeded / (double) total;

        avgHorizontalFocalDistanceError /= succeeded;
        avgVerticalFocalDistanceError /= succeeded;
        avgSkewnessError /= succeeded;
        avgHorizontalPrincipalPointError /= succeeded;
        avgVerticalPrincipalPointError /= succeeded;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgHorizontalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "Circles pattern - failed: " + failedRatio * PERCENT
                + "% succeeded: " + succeededRatio * PERCENT
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg min horizontal focal distance error: " + minHorizontalFocalDistanceError +
                " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError +
                " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(PROMedSImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_CIRCLES_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_CIRCLES_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /**
     * Estimates the image of absolute conic from simulated QR patterns.
     */
    @Test
    void estimate_whenQRPattern_returnsAccurateConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException,
            NotReadyException, RobustEstimatorException {
        assertLockedOnCallbacks();

        var succeededAtLeastOnce = false;
        var failed = 0;
        var succeeded = 0;
        var total = 0;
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

            final var iac = new ImageOfAbsoluteConic(intrinsic);

            // create pattern to estimate homography
            final var pattern = Pattern2D.create(Pattern2DType.QR);
            final var patternPoints = pattern.getIdealPoints();

            // assume that pattern points are located on a 3D plane
            // (for instance Z = 0), but can be really any plane
            final var points3D = new ArrayList<Point3D>();
            for (final var patternPoint : patternPoints) {
                points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                        1.0));
            }

            // create homographies.
            // Create one random camera for each homography having a random
            // rotation and translation but all having the same intrinsic
            // parameters
            final var nHomographies = randomizer.nextInt(MIN_NUM_HOMOGRAPHIES, MAX_NUM_HOMOGRAPHIES);
            final var homographies = new ArrayList<Transformation2D>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var tmpQualityScores = new double[nHomographies];
            var validHomographiesCounter = 0;
            for (var i = 0; i < nHomographies; i++) {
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
                final var projectedPatternPointsWithError = new ArrayList<Point2D>();
                // we use average error of samples to determine quality scores
                // of homographies, this could be equivalent to the measure of
                // the quality of the features used to detect calibration
                // markers
                var avgError = 0.0;
                for (final var projectedPatternPoint : projectedPatternPoints) {
                    if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
                        // outlier sample
                        final var errorX = errorRandomizer.nextDouble();
                        final var errorY = errorRandomizer.nextDouble();

                        projectedPatternPointsWithError.add(new HomogeneousPoint2D(
                                projectedPatternPoint.getInhomX() + errorX,
                                projectedPatternPoint.getInhomY() + errorY,
                                1.0));

                        avgError += Math.sqrt(errorX * errorX + errorY * errorY);
                    } else {
                        // inlier
                        projectedPatternPointsWithError.add(projectedPatternPoint);
                    }
                }

                avgError /= projectedPatternPointsWithError.size();

                // estimate projective homography using 4 points of qr pattern.
                // Affine homography is not robustly estimated but effect of
                // errors will be removed during robust IAC estimation
                try {
                    final var homography = new ProjectiveTransformation2D(patternPoints.get(0), patternPoints.get(1),
                            patternPoints.get(2), patternPoints.get(3), projectedPatternPointsWithError.get(0),
                            projectedPatternPointsWithError.get(1), projectedPatternPointsWithError.get(2),
                            projectedPatternPointsWithError.get(3));
                    homographies.add(homography);

                    tmpQualityScores[validHomographiesCounter] = 1.0 / (1.0 + avgError);
                    validHomographiesCounter++;
                } catch (final CoincidentPointsException ignore) {
                    // no action needed
                }
            }

            final var qualityScores = Arrays.copyOf(tmpQualityScores, validHomographiesCounter);

            // Estimate IAC
            final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, qualityScores,
                    listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setStopThreshold(STOP_THRESHOLD);

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verifyNoInteractions(listener);

            // estimate
            final var iac2 = estimator.estimate();

            assertFalse(estimator.isLocked());
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
            clearInvocations(listener);

            // check that estimated iac corresponds to the initial one (up to
            // scale)
            iac.normalize();
            iac2.normalize();

            assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), ULTRA_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getB(), 0.0);
            assertEquals(0.0, iac2.getB(), 0.0);
            assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), ULTRA_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getD(), 0.0);
            assertEquals(0.0, iac2.getD(), 0.0);
            assertEquals(0.0, iac.getE(), 0.0);
            assertEquals(0.0, iac2.getE(), 0.0);
            assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), ULTRA_LARGE_ABSOLUTE_ERROR);

            try {
                // check intrinsic parameters
                final var intrinsic2 = iac2.getIntrinsicParameters();

                final var validHorizontalFocalLength = Math.abs(intrinsic.getHorizontalFocalLength()
                        - intrinsic2.getHorizontalFocalLength()) < VALID_ERROR_FACTOR * ULTRA_LARGE_ABSOLUTE_ERROR;
                final var validVerticalFocalLength = Math.abs(intrinsic.getVerticalFocalLength()
                        - intrinsic2.getVerticalFocalLength()) < VALID_ERROR_FACTOR * ULTRA_LARGE_ABSOLUTE_ERROR;
                if (validHorizontalFocalLength && validVerticalFocalLength) {
                    assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                            VALID_ERROR_FACTOR * ULTRA_LARGE_ABSOLUTE_ERROR);
                    assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                            VALID_ERROR_FACTOR * ULTRA_LARGE_ABSOLUTE_ERROR);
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
                    succeededAtLeastOnce = true;
                    succeeded++;
                } else {
                    failed++;
                }
            } catch (final InvalidPinholeCameraIntrinsicParametersException e) {
                failed++;
            }
            total++;
        }

        final var failedRatio = (double) failed / (double) total;
        final var succeededRatio = (double) succeeded / (double) total;

        avgHorizontalFocalDistanceError /= total;
        avgVerticalFocalDistanceError /= total;
        avgSkewnessError /= total;
        avgHorizontalPrincipalPointError /= total;
        avgVerticalPrincipalPointError /= total;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "QR pattern - failed: " + failedRatio * PERCENT
                + "% succeeded: " + succeededRatio * PERCENT
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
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
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(PROMedSImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_QR_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_QR_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /**
     * Estimates the intrinsic parameters from data sampled on a real device.
     */
    @Test
    void estimate_whenRealData_returnsValidIntrinsicParameters()
            throws CoincidentPointsException, LockedException, NotReadyException,
            RobustEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        assertLockedOnCallbacks();
        // For a QR pattern, assuming zero skewness, equal focal lengths and
        // principal point at origin on a nexus 5 device
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        final var patternPoints = pattern.getIdealPoints();
        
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

        // obtain homographies
        final var homography1 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints1.get(0), sampledPoints1.get(1),
                sampledPoints1.get(2), sampledPoints1.get(3));

        final var homography2 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints2.get(0), sampledPoints2.get(1),
                sampledPoints2.get(2), sampledPoints2.get(3));

        final var homography3 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints3.get(0), sampledPoints3.get(1),
                sampledPoints3.get(2), sampledPoints3.get(3));

        final var homography4 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints4.get(0), sampledPoints4.get(1),
                sampledPoints4.get(2), sampledPoints4.get(3));

        final var homography5 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints5.get(0), sampledPoints5.get(1),
                sampledPoints5.get(2), sampledPoints5.get(3));

        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(homography1);
        homographies.add(homography2);
        homographies.add(homography3);
        homographies.add(homography4);
        homographies.add(homography5);

        final var qualityScores = new double[]{0.001, 1.0, 0.1, 0.003, 0.002};

        // estimate IAC
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, qualityScores, listener);
        estimator.setZeroSkewness(true);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(true);
        estimator.setFocalDistanceAspectRatio(1.0);
        estimator.setStopThreshold(STOP_THRESHOLD);

        // check initial state
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        verifyNoInteractions(listener);

        // estimate
        final var iac = estimator.estimate();

        assertFalse(estimator.isLocked());
        verify(listener).onEstimateStart(estimator);
        verify(listener).onEstimateEnd(estimator);
        verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());

        // obtain intrinsic parameters
        final var intrinsic = iac.getIntrinsicParameters();

        assertNotNull(intrinsic);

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

        final var msg = "Real data focal length: " + horizontalFocalLength;
        Logger.getLogger(PROSACImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);
    }

    /**
     * Checks that two estimations using the same seed are exactly the same.
     */
    @Test
    void estimate_whenSameSeed_returnsSameResult()
            throws AlgebraException, InvalidPinholeCameraIntrinsicParametersException,
            LockedException, NotReadyException, RobustEstimatorException {
        assertLockedOnCallbacks();
        final var qualityScores = new double[NUM_SEEDED_HOMOGRAPHIES];
        final var homographies = createSeededHomographies(new Random(SIMULATION_SEED), qualityScores);

        // without a seed estimations might differ, with the same seed they must be exactly the same
        final var iac1 = estimateWithSeed(homographies, qualityScores);
        final var iterations1 = countNextIterations();
        clearInvocations(listener);

        final var iac2 = estimateWithSeed(homographies, qualityScores);
        final var iterations2 = countNextIterations();

        assertTrue(iterations1 > 0);
        assertEquals(iterations1, iterations2);
        assertEquals(iac1.getA(), iac2.getA(), 0.0);
        assertEquals(iac1.getB(), iac2.getB(), 0.0);
        assertEquals(iac1.getC(), iac2.getC(), 0.0);
        assertEquals(iac1.getD(), iac2.getD(), 0.0);
        assertEquals(iac1.getE(), iac2.getE(), 0.0);
        assertEquals(iac1.getF(), iac2.getF(), 0.0);
    }

    /** Checks that the covariance of the estimate is computed from the covariances of the homographies. */
    @Test
    void estimate_whenInputCovariances_returnsCovariance() throws Exception {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator();
        HomographyCovarianceScene.configure(estimator, HomographyCovarianceScene.addNoise(
                HomographyCovarianceScene.createHomographies(NUM_COVARIANCE_VIEWS), 0));
        final var qualityScores = new double[NUM_COVARIANCE_VIEWS];
        Arrays.fill(qualityScores, 1.0);
        estimator.setQualityScores(qualityScores);
        estimator.setSeed(COVARIANCE_ESTIMATION_SEED);
        estimator.setCovariances(HomographyCovarianceScene.createCovariances(NUM_COVARIANCE_VIEWS));

        assertNotNull(estimator.estimate());

        final var covariance = estimator.getIntrinsicParametersCovariance();
        assertNotNull(covariance);
        assertTrue(covariance.getElementAt(0, 0) > 0.0);
        assertTrue(covariance.getElementAt(1, 1) > 0.0);
        assertNull(estimator.getInliers());
    }

    /**
     * Estimates the image of absolute conic with a fixed estimator seed.
     *
     * @param homographies input homographies.
     * @param qualityScores quality score of each homography.
     * @return estimated conic.
     * @throws LockedException if the estimator is locked.
     * @throws NotReadyException if the estimator is not ready.
     * @throws RobustEstimatorException if estimation fails.
     */
    private ImageOfAbsoluteConic estimateWithSeed(
            final List<Transformation2D> homographies, final double[] qualityScores)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = new PROMedSImageOfAbsoluteConicRobustEstimator(homographies, qualityScores, listener);
        estimator.setZeroSkewness(true);
        // principal point is estimated too, so minimal samples have more than one homography
        estimator.setPrincipalPointAtOrigin(false);
        estimator.setStopThreshold(STOP_THRESHOLD);
        estimator.setSeed(ESTIMATION_SEED);

        return estimator.estimate();
    }

    /**
     * Simulates homographies containing outliers.
     *
     * @param random source of randomness.
     * @param qualityScores array filled with a random quality score per homography.
     * @return simulated homographies.
     * @throws AlgebraException if a matrix operation fails.
     * @throws InvalidPinholeCameraIntrinsicParametersException if intrinsic parameters are invalid.
     */
    private static List<Transformation2D> createSeededHomographies(final Random random, final double[] qualityScores)
            throws AlgebraException, InvalidPinholeCameraIntrinsicParametersException {
        final var randomizer = new UniformRandomizer(random);
        final var noiseRandomizer = new GaussianRandomizer(random, 0.0, HOMOGRAPHY_NOISE);

        final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, 0.0, 0.0, 0.0);

        final var homographies = new ArrayList<Transformation2D>();
        for (var i = 0; i < NUM_SEEDED_HOMOGRAPHIES; i++) {
            final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

            final var cameraCenterArray = new double[INHOM_3D_COORDS];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // outliers are generated by a camera having different (non-square) focal distances
            final var outlier = randomizer.nextInt(0, PERCENTAGE_SCALE) < SEEDED_PERCENTAGE_OUTLIERS;
            final PinholeCameraIntrinsicParameters cameraIntrinsic;
            if (outlier) {
                cameraIntrinsic = new PinholeCameraIntrinsicParameters(
                        focalLength * randomizer.nextDouble(MIN_OUTLIER_FOCAL_FACTOR, MAX_OUTLIER_FOCAL_FACTOR),
                        focalLength, 0.0, 0.0, 0.0);
            } else {
                cameraIntrinsic = intrinsic;
            }
            qualityScores[i] = randomizer.nextDouble();

            final var camera = new PinholeCamera(cameraIntrinsic, rotation, cameraCenter);
            camera.normalize();

            // homography of the plane Z = 0 is made of the 1st, 2nd and 4th columns of the camera matrix
            final var cameraMatrix = camera.getInternalMatrix();
            final var homographyMatrix = new Matrix(HOMOGRAPHY_SIZE, HOMOGRAPHY_SIZE);
            for (var row = 0; row < HOMOGRAPHY_SIZE; row++) {
                homographyMatrix.setElementAt(row, 0, cameraMatrix.getElementAt(row, 0) + noiseRandomizer.nextDouble());
                homographyMatrix.setElementAt(row, 1, cameraMatrix.getElementAt(row, 1) + noiseRandomizer.nextDouble());
                homographyMatrix.setElementAt(row, 2, cameraMatrix.getElementAt(row, LAST_CAMERA_COLUMN) +
                        noiseRandomizer.nextDouble());
            }
            homographies.add(new ProjectiveTransformation2D(homographyMatrix));
        }

        return homographies;
    }

    /**
     * Makes every listener callback check that the estimator is locked while it is running.
     */
    private void assertLockedOnCallbacks() {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateEnd(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateNextIteration(any(), anyInt());
        // progress might not be notified when estimation finishes in very few iterations
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateProgressChange(any(), anyFloat());
    }

    /**
     * Counts the iterations notified to the listener since its invocations were last cleared.
     *
     * @return number of notified iterations.
     */
    private long countNextIterations() {
        return mockingDetails(listener).getInvocations().stream()
                .filter(invocation -> "onEstimateNextIteration".equals(invocation.getMethod().getName()))
                .count();
    }

    /**
     * Computes the distance between a transformed point and its expected position.
     *
     * @param homography homography to evaluate.
     * @param inputPoint point to transform.
     * @param outputPoint expected point.
     * @return distance.
     */
    private double homographyResidual(
            final ProjectiveTransformation2D homography, final Point2D inputPoint, final Point2D outputPoint) {
        homography.transform(inputPoint, testPoint);
        return outputPoint.distanceTo(testPoint);
    }

    /**
     * Computes the average residual of a homography.
     *
     * @param homography homography to evaluate.
     * @param inputPoints points to transform.
     * @param outputPoints expected points.
     * @return average distance.
     */
    private double avgHomographyResidual(final ProjectiveTransformation2D homography, final List<Point2D> inputPoints,
                                         final List<Point2D> outputPoints) {
        final var size = inputPoints.size();
        var avg = 0.0;
        for (var i = 0; i < size; i++) {
            avg += homographyResidual(homography, inputPoints.get(i), outputPoints.get(i));
        }

        return avg / (double) size;
    }

    /**
     * Checks that a locked estimator rejects every modification.
     *
     * @param estimator estimator to check.
     */
    private void assertLocked(final PROMedSImageOfAbsoluteConicRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setConfidence(NEW_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setHomographies(null));
        assertThrows(LockedException.class, () -> estimator.setListener(listener));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(NEW_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setPrincipalPointAtOrigin(true));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(NEW_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setStopThreshold(LOCKED_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setZeroSkewness(true));
        assertThrows(LockedException.class, () -> estimator.setQualityScores(null));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }
}
