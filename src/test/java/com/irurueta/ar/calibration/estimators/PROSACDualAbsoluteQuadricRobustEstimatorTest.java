/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.ar.calibration.DualImageOfAbsoluteConic;
import com.irurueta.ar.calibration.InvalidTransformationException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.ProjectiveTransformation3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.lenient;

/**
 * Tests for {@link PROSACDualAbsoluteQuadricRobustEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class PROSACDualAbsoluteQuadricRobustEstimatorTest {

    /**
     * Minimum focal length of random cameras.
     */
    private static final double MIN_FOCAL_LENGTH = 1.0;

    /**
     * Maximum focal length of random cameras.
     */
    private static final double MAX_FOCAL_LENGTH = 100.0;

    /**
     * Minimum value of random coordinates and matrix elements.
     */
    private static final double MIN_RANDOM_VALUE = -10.0;

    /**
     * Maximum value of random coordinates and matrix elements.
     */
    private static final double MAX_RANDOM_VALUE = 10.0;

    /**
     * Minimum random rotation angle in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = 0.0;

    /**
     * Maximum random rotation angle in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 90.0;

    /**
     * Tolerance to compare matrices.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance to compare decomposed camera parameters.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-3;

    /**
     * Number of attempts of the randomized estimation.
     */
    private static final int TIMES = 1000;

    /**
     * Number of cameras used for estimation.
     */
    private static final int NUM_CAMS = 100;

    /**
     * Percentage of outlier cameras.
     */
    private static final int PERCENTAGE_OUTLIERS = 10;

    /**
     * Standard deviation of the error added to outliers.
     */
    private static final double STD_ERROR = 1.0;

    /**
     * Seed of the simulated data.
     */
    private static final long SIMULATION_SEED = 123456789L;

    /**
     * Seed of the estimator.
     */
    private static final long ESTIMATION_SEED = 987654321L;

    /**
     * Upper bound of the random percentage used to decide outliers.
     */
    private static final int TOTAL_PERCENTAGE = 100;

    /**
     * Quality score separating outliers from inliers.
     */
    private static final double QUALITY_SCORE_LIMIT = 0.5;

    /**
     * Focal distance aspect ratio set by tests.
     */
    private static final double NEW_ASPECT_RATIO = 0.5;

    /**
     * Determinant threshold set by tests.
     */
    private static final double NEW_DETERMINANT_THRESHOLD = 1e-3;

    /**
     * Progress delta set by tests.
     */
    private static final float NEW_PROGRESS_DELTA = 0.1f;

    /**
     * Confidence set by tests.
     */
    private static final double NEW_CONFIDENCE = 0.8;

    /**
     * Maximum number of iterations set by tests.
     */
    private static final int NEW_MAX_ITERATIONS = 100;

    /**
     * Inlier threshold set by tests.
     */
    private static final double NEW_THRESHOLD = 0.5;

    /**
     * Seed set by tests.
     */
    private static final long SEED = 1234L;

    /**
     * Required cameras when skewness is unknown.
     */
    private static final int MIN_CAMERAS_WITH_SKEWNESS = 4;

    /**
     * Required cameras when the aspect ratio is unknown.
     */
    private static final int MIN_CAMERAS_WITH_UNKNOWN_ASPECT_RATIO = 3;

    /**
     * Required cameras without skewness nor singularity constraints.
     */
    private static final int MIN_CAMERAS_WITHOUT_CONSTRAINTS = 5;

    /**
     * Seed of the estimator in the covariance tests.
     */
    private static final long COVARIANCE_SEED = 1L;

    /**
     * Inlier threshold of the covariance tests. It accepts every camera, because the residual of the robust
     * estimators is not zero for the exact quadric of a general scene.
     */
    private static final double ALL_INLIERS_THRESHOLD = 10.0;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private DualAbsoluteQuadricRobustEstimatorListener listener;

    /**
     * Checks the values of an estimator created without arguments.
     */
    @Test
    void constructor_whenNoArguments_createsEstimatorWithExpectedValues() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks the values of an estimator created with a listener.
     */
    @Test
    void constructor_whenListener_createsEstimatorWithExpectedValues() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(listener);

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks the values of an estimator created with cameras.
     */
    @Test
    void constructor_whenCameras_createsEstimatorWithExpectedValues() {
        final var cameras = createCameras();

        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(cameras);

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(cameras, estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that the constructor rejects an empty list of cameras.
     */
    @Test
    void constructor_whenEmptyCameras_throwsIllegalArgumentException() {
        final var empty = Collections.<PinholeCamera>emptyList();

        assertThrows(IllegalArgumentException.class, () -> new PROSACDualAbsoluteQuadricRobustEstimator(empty));
    }

    /**
     * Checks the values of an estimator created with cameras and a listener.
     */
    @Test
    void constructor_whenCamerasAndListener_createsEstimatorWithExpectedValues() {
        final var cameras = createCameras();

        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(cameras, listener);

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(cameras, estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that the constructor rejects an empty list of cameras and a listener.
     */
    @Test
    void constructor_whenEmptyCamerasAndListener_throwsIllegalArgumentException() {
        final var empty = Collections.<PinholeCamera>emptyList();

        assertThrows(IllegalArgumentException.class, () -> new PROSACDualAbsoluteQuadricRobustEstimator(empty,
                listener));
    }

    /**
     * Checks the values of an estimator created with quality scores.
     */
    @Test
    void constructor_whenQualityScores_createsEstimatorWithExpectedValues() {
        final var qualityScores = new double[2];

        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(qualityScores);

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that the constructor rejects too few quality scores.
     */
    @Test
    void constructor_whenTooFewQualityScores_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new PROSACDualAbsoluteQuadricRobustEstimator(new double[1]));
    }

    /**
     * Checks the values of an estimator created with quality scores and a listener.
     */
    @Test
    void constructor_whenQualityScoresAndListener_createsEstimatorWithExpectedValues() {
        final var qualityScores = new double[2];

        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(qualityScores, listener);

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that the constructor rejects too few quality scores and a listener.
     */
    @Test
    void constructor_whenTooFewQualityScoresAndListener_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACDualAbsoluteQuadricRobustEstimator(new double[1], listener));
    }

    /**
     * Checks the values of an estimator created with cameras and quality scores.
     */
    @Test
    void constructor_whenCamerasAndQualityScores_createsEstimatorWithExpectedValues() {
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(cameras, qualityScores);

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(cameras, estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that the constructor rejects empty cameras or too few quality scores.
     */
    @Test
    void constructor_whenEmptyCamerasOrTooFewQualityScores_throwsIllegalArgumentException() {
        final var cameras = createCameras();
        final var qualityScores = new double[2];
        final var empty = Collections.<PinholeCamera>emptyList();

        assertThrows(IllegalArgumentException.class, () -> new PROSACDualAbsoluteQuadricRobustEstimator(empty,
                qualityScores));
        assertThrows(IllegalArgumentException.class, () -> new PROSACDualAbsoluteQuadricRobustEstimator(cameras,
                new double[1]));
    }

    /**
     * Checks the values of an estimator created with cameras, quality scores and a listener.
     */
    @Test
    void constructor_whenCamerasQualityScoresAndListener_createsEstimatorWithExpectedValues() {
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(cameras, qualityScores, listener);

        // check correctness
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertSame(cameras, estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertSame(qualityScores, estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that the constructor rejects empty cameras or too few quality scores, with a listener.
     */
    @Test
    void constructor_whenEmptyCamerasOrTooFewQualityScoresWithListener_throwsIllegalArgumentException() {
        final var cameras = createCameras();
        final var qualityScores = new double[2];
        final var empty = Collections.<PinholeCamera>emptyList();

        assertThrows(IllegalArgumentException.class, () -> new PROSACDualAbsoluteQuadricRobustEstimator(empty,
                qualityScores, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROSACDualAbsoluteQuadricRobustEstimator(cameras,
                new double[1], listener));
    }

    /**
     * Checks the default value returned by {@code getThreshold}.
     */
    @Test
    void getThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertEquals(PROSACDualAbsoluteQuadricRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that the threshold can be set.
     */
    @Test
    void setThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setThreshold(NEW_THRESHOLD);

        // check correctness
        assertEquals(NEW_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks the default value returned by {@code getQualityScores}.
     */
    @Test
    void getQualityScores_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertNull(estimator.getQualityScores());
    }

    /**
     * Checks that the quality scores can be set.
     */
    @Test
    void setQualityScores_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        final var qualityScores = new double[2];
        estimator.setQualityScores(qualityScores);

        // check correctness
        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks the default value returned by {@code isZeroSkewness}.
     */
    @Test
    void isZeroSkewness_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertTrue(estimator.isZeroSkewness());
    }

    /**
     * Checks that the zero skewness can be set.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setZeroSkewness(false);

        // check correctness
        assertFalse(estimator.isZeroSkewness());
    }

    /**
     * Checks the default value returned by {@code isPrincipalPointAtOrigin}.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertTrue(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks that the principal point at origin can be set.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setPrincipalPointAtOrigin(false);

        // check correctness
        assertFalse(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks the default value returned by {@code isFocalDistanceAspectRatioKnown}.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks that the focal distance aspect ratio known can be set.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setFocalDistanceAspectRatioKnown(false);

        // check correctness
        assertFalse(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks the default value returned by {@code getFocalDistanceAspectRatio}.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that the focal distance aspect ratio can be set.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setFocalDistanceAspectRatio(NEW_ASPECT_RATIO);

        // check correctness
        assertEquals(NEW_ASPECT_RATIO, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks the default value returned by {@code isSingularityEnforced}.
     */
    @Test
    void isSingularityEnforced_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertTrue(estimator.isSingularityEnforced());
    }

    /**
     * Checks that the singularity enforced can be set.
     */
    @Test
    void setSingularityEnforced_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setSingularityEnforced(false);

        // check correctness
        assertFalse(estimator.isSingularityEnforced());
    }

    /**
     * Checks the default value returned by {@code isEnforcedSingularityValidated}.
     */
    @Test
    void isEnforcedSingularityValidated_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertTrue(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks that the enforced singularity validated can be set.
     */
    @Test
    void setEnforcedSingularityValidated_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setEnforcedSingularityValidated(false);

        // check correctness
        assertFalse(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks the default value returned by {@code getDeterminantThreshold}.
     */
    @Test
    void getDeterminantThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
    }

    /**
     * Checks that the determinant threshold can be set.
     */
    @Test
    void setDeterminantThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setDeterminantThreshold(NEW_DETERMINANT_THRESHOLD);

        // check correctness
        assertEquals(NEW_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(), 0.0);
    }

    /**
     * Checks the default value returned by {@code getListener}.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertNull(estimator.getListener());
    }

    /**
     * Checks the default value returned by {@code isListenerAvailable}.
     */
    @Test
    void isListenerAvailable_whenDefault_returnsFalse() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertFalse(estimator.isListenerAvailable());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setListener(listener);

        // check correctness
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks the default value returned by {@code getProgressDelta}.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
    }

    /**
     * Checks that the progress delta can be set.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setProgressDelta(NEW_PROGRESS_DELTA);

        // check correctness
        assertEquals(NEW_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that {@code setProgressDelta} rejects a value that is out of range.
     */
    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /**
     * Checks the default value returned by {@code getConfidence}.
     */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that the confidence can be set.
     */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setConfidence(NEW_CONFIDENCE);

        // check correctness
        assertEquals(NEW_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that {@code setConfidence} rejects a value that is out of range.
     */
    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /**
     * Checks the default value returned by {@code getMaxIterations}.
     */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that the max iterations can be set.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setMaxIterations(NEW_MAX_ITERATIONS);

        // check correctness
        assertEquals(NEW_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that {@code setMaxIterations} rejects a value that is zero.
     */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks the default value returned by {@code getSeed}.
     */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertNull(estimator.getSeed());
    }

    /**
     * Checks that the seed can be set.
     */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        estimator.setSeed(SEED);

        // check correctness
        assertEquals(SEED, estimator.getSeed());
    }

    /**
     * Checks that setting a null seed clears it.
     */
    @Test
    void setSeed_whenNull_clearsValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();
        estimator.setSeed(SEED);

        // set null value
        estimator.setSeed(null);

        // check correctness
        assertNull(estimator.getSeed());
    }

    /**
     * Checks the default value returned by {@code getCameras}.
     */
    @Test
    void getCameras_whenDefault_returnsNull() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // initial value
        assertNull(estimator.getCameras());
    }

    /**
     * Checks that the cameras can be set.
     */
    @Test
    void setCameras_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // set new value
        final var cameras = createCameras();
        estimator.setCameras(cameras);

        // check correctness
        assertSame(cameras, estimator.getCameras());
    }

    /**
     * Checks that {@code setCameras} rejects a value that is null.
     */
    @Test
    void setCameras_whenNull_throwsIllegalArgumentException() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setCameras(null));
    }

    /**
     * Checks that {@code setCameras} rejects a value that is empty.
     */
    @Test
    void setCameras_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        final var empty = Collections.<PinholeCamera>emptyList();
        assertThrows(IllegalArgumentException.class, () -> estimator.setCameras(empty));
    }

    /**
     * Checks the required number of cameras for each combination of constraints.
     */
    @Test
    void getMinNumberOfRequiredCameras_whenConstraintsChange_returnsExpectedValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());

        // disable principal point at origin
        estimator.setPrincipalPointAtOrigin(false);

        // check correctness
        assertEquals(-1, estimator.getMinNumberOfRequiredCameras());

        // disable zero skewness
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setZeroSkewness(false);

        // check correctness
        assertEquals(MIN_CAMERAS_WITH_SKEWNESS, estimator.getMinNumberOfRequiredCameras());

        // disable focal distance aspect ratio known
        estimator.setZeroSkewness(true);
        estimator.setFocalDistanceAspectRatioKnown(false);

        // check correctness
        assertEquals(MIN_CAMERAS_WITH_UNKNOWN_ASPECT_RATIO, estimator.getMinNumberOfRequiredCameras());

        // disable zero skewness and singularity enforcement
        estimator.setZeroSkewness(false);
        estimator.setSingularityEnforced(false);

        // check correctness
        assertEquals(MIN_CAMERAS_WITHOUT_CONSTRAINTS, estimator.getMinNumberOfRequiredCameras());

        // disable focal distance aspect ratio known and singularity enforcement
        estimator.setZeroSkewness(true);

        // check correctness
        assertEquals(MIN_CAMERAS_WITH_UNKNOWN_ASPECT_RATIO, estimator.getMinNumberOfRequiredCameras());
    }

    /**
     * Checks which combinations of constraints are valid.
     */
    @Test
    void areValidConstraints_whenConstraintsChange_returnsExpectedValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertTrue(estimator.areValidConstraints());

        // disable principal point at origin
        estimator.setPrincipalPointAtOrigin(false);

        // check correctness
        assertFalse(estimator.areValidConstraints());

        // disable zero skewness
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setZeroSkewness(false);

        // check correctness
        assertTrue(estimator.areValidConstraints());

        // disable focal distance aspect ratio known
        estimator.setZeroSkewness(true);
        estimator.setFocalDistanceAspectRatioKnown(false);

        // check correctness
        assertFalse(estimator.areValidConstraints());

        // disable singularity enforcement
        estimator.setSingularityEnforced(false);

        // check correctness
        assertTrue(estimator.areValidConstraints());
    }

    /**
     * Checks readiness as inputs and constraints change.
     */
    @Test
    void isReady_whenInputsAndConstraintsChange_returnsExpectedValue() throws LockedException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();

        // check default value
        assertNull(estimator.getCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());

        final var cameras = createCameras();

        estimator.setCameras(cameras);
        estimator.setQualityScores(new double[cameras.size()]);

        // check correctness
        assertTrue(estimator.isReady());

        // disable principal point at origin
        estimator.setPrincipalPointAtOrigin(false);

        // check correctness
        assertFalse(estimator.areValidConstraints());
        assertFalse(estimator.isReady());

        // enable principal point at origin
        estimator.setPrincipalPointAtOrigin(true);

        // check correctness
        assertTrue(estimator.isReady());

        // clear cameras
        cameras.clear();

        // check correctness
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that the quadric is estimated despite outlier cameras.
     */
    @Test
    void estimate_whenCamerasContainOutliers_estimatesDualAbsoluteQuadric()
            throws AlgebraException, InvalidTransformationException, LockedException, NotReadyException,
            CameraException, NotAvailableException {
        stubListenerToAssertLocked();

        var numSucceeded = 0;
        for (var times = 0; times < TIMES; times++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = 1.0;
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = aspectRatio * horizontalFocalLength;
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var metricIntrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var metricDiac = new DualImageOfAbsoluteConic(metricIntrinsic);
            metricDiac.normalize();
            final var metricDiacMatrix = metricDiac.asMatrix();

            // generate random projective transformation to transform ground
            // truth cameras
            final var t = Matrix.createWithUniformRandomValues(ProjectiveTransformation3D.HOM_COORDS,
                    ProjectiveTransformation3D.HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            // ensure last element is not zero
            t.setElementAt(ProjectiveTransformation3D.HOM_COORDS - 1,
                    ProjectiveTransformation3D.HOM_COORDS - 1, 1.0);

            final var transformation = new ProjectiveTransformation3D(t);

            transformation.normalize();

            final var projectiveDaq = new DualAbsoluteQuadric(transformation);
            projectiveDaq.normalize();

            final var projectiveDaqMatrix = projectiveDaq.asMatrix();

            double roll;
            double pitch;
            double yaw;
            double x;
            double y;
            double z;
            Quaternion q;
            InhomogeneousPoint3D cameraCenter;
            PinholeCamera metricCamera;
            PinholeCamera projectiveCamera;
            final var metricCameras = new ArrayList<PinholeCamera>();
            final var projectiveCameras = new ArrayList<PinholeCamera>();

            final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();
            estimator.setListener(listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);
            estimator.setSingularityEnforced(false);

            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var inliers = new boolean[NUM_CAMS];
            final var qualityScores = new double[NUM_CAMS];
            for (var i = 0; i < NUM_CAMS; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                if (randomizer.nextInt(0, TOTAL_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier (add error to metric intrinsics)
                    inliers[i] = false;
                    final var errorHorizontalFocalLength = errorRandomizer.nextDouble();
                    final var errorAspectRatio = errorRandomizer.nextDouble();
                    final var errorSkewness = errorRandomizer.nextDouble();
                    final var errorHorizontalPrincipalPoint = errorRandomizer.nextDouble();
                    final var errorVerticalPrincipalPoint = errorRandomizer.nextDouble();

                    final var avgAbsError = (Math.abs(errorHorizontalFocalLength) + Math.abs(errorAspectRatio)
                            + Math.abs(errorSkewness) + Math.abs(errorHorizontalPrincipalPoint)
                            + Math.abs(errorVerticalPrincipalPoint)) / 5.0;
                    qualityScores[i] = 1.0 / (1.0 + avgAbsError);

                    final var outlierHorizontalFocalLength = horizontalFocalLength + errorHorizontalFocalLength;
                    final var outlierAspectRatio = aspectRatio + errorAspectRatio;
                    final var outlierVerticalFocalLength = outlierAspectRatio * outlierHorizontalFocalLength;
                    final var outlierSkewness = skewness + errorSkewness;
                    final var outlierHorizontalPrincipalPoint = horizontalPrincipalPoint
                            + errorHorizontalPrincipalPoint;
                    final var outlierVerticalPrincipalPoint = verticalPrincipalPoint + errorVerticalPrincipalPoint;

                    final var outlierMetricIntrinsic = new PinholeCameraIntrinsicParameters(
                            outlierHorizontalFocalLength, outlierVerticalFocalLength, outlierHorizontalPrincipalPoint,
                            outlierVerticalPrincipalPoint, outlierSkewness);

                    metricCamera = new PinholeCamera(outlierMetricIntrinsic, q, cameraCenter);
                } else {
                    // inlier
                    inliers[i] = true;
                    qualityScores[i] = 1.0;
                    metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                }
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);
            estimator.setQualityScores(qualityScores);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                // check that DAQ has rank 3 (zero determinant)
                if (Math.abs(Utils.det(estimatedDaqMatrix)) > ABSOLUTE_ERROR) {
                    continue;
                }
                assertEquals(0.0, Utils.det(estimatedDaqMatrix), ABSOLUTE_ERROR);

                if (!projectiveDaqMatrix.equals(estimatedDaqMatrix, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(projectiveDaqMatrix.equals(estimatedDaqMatrix, ABSOLUTE_ERROR));

                final var estimatedTransformation = estimatedDaq.getMetricToProjectiveTransformation();
                estimatedTransformation.normalize();
                final var invEstimatedTransformation =
                        (ProjectiveTransformation3D) estimatedTransformation.inverseAndReturnNew();

                // projected estimated DAQ using projective cameras to obtain
                // DIAC and check that DIAC in projective stratum is equal to
                // DIAC in metric stratum (for inlier cameras only)
                Point3D previousEstimatedMetricCenter = null;
                Point3D previousMetricCenter = null;
                Point3D estimatedMetricCenter;
                Point3D metricCenter;
                Rotation3D previousEstimatedMetricRotation = null;
                Rotation3D previousMetricRotation = null;
                Rotation3D estimatedMetricRotation;
                Rotation3D metricRotation;
                double distanceEstimatedCenter;
                double distanceCenter;
                var previousScale = 1.0;
                var scale = 1.0;
                var anyFailed = false;
                var count = 0;
                PinholeCamera estimatedMetricCamera;
                for (var i = 0; i < NUM_CAMS; i++) {
                    if (!inliers[i]) {
                        continue;
                    }

                    projectiveCamera = projectiveCameras.get(i);

                    final var projectedProjectiveDiac = new DualImageOfAbsoluteConic(projectiveCamera, estimatedDaq);
                    projectedProjectiveDiac.normalize();

                    final var projectedProjectiveDiacMatrix = projectedProjectiveDiac.asMatrix();

                    if (!metricDiacMatrix.equals(projectedProjectiveDiacMatrix, ABSOLUTE_ERROR)) {
                        anyFailed = true;
                        continue;
                    }
                    assertTrue(metricDiacMatrix.equals(projectedProjectiveDiacMatrix, ABSOLUTE_ERROR));

                    estimatedMetricCamera = invEstimatedTransformation.transformAndReturnNew(projectiveCamera);

                    estimatedMetricCamera.decompose();
                    final var estimatedIntrinsic = estimatedMetricCamera.getIntrinsicParameters();

                    assertEquals(horizontalFocalLength, estimatedIntrinsic.getHorizontalFocalLength(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    assertEquals(verticalFocalLength, estimatedIntrinsic.getVerticalFocalLength(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    assertEquals(skewness, estimatedIntrinsic.getSkewness(), 5 * LARGE_ABSOLUTE_ERROR);
                    assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(),
                            5 * LARGE_ABSOLUTE_ERROR);

                    if (anyFailed) {
                        continue;
                    }

                    // check that when DAQ is successfully estimated, estimated
                    // metric cameras are in the metric stratum up to an
                    // arbitrary scale

                    metricCamera = metricCameras.get(i);
                    metricCamera.decompose();

                    estimatedMetricCenter = estimatedMetricCamera.getCameraCenter();
                    metricCenter = metricCamera.getCameraCenter();
                    estimatedMetricRotation = estimatedMetricCamera.getCameraRotation();
                    metricRotation = metricCamera.getCameraRotation();

                    if (count > 0) {
                        distanceEstimatedCenter = previousEstimatedMetricCenter.distanceTo(estimatedMetricCenter);
                        distanceCenter = previousMetricCenter.distanceTo(metricCenter);
                        scale = distanceEstimatedCenter / distanceCenter;

                        final var diffEstimatedRotation = estimatedMetricRotation.combineAndReturnNew(
                                previousEstimatedMetricRotation.inverseRotationAndReturnNew());
                        final var diffRotation = metricRotation.combineAndReturnNew(
                                previousMetricRotation.inverseRotationAndReturnNew());

                        final var rot1 = diffEstimatedRotation.asInhomogeneousMatrix();
                        final var rot2 = diffRotation.asInhomogeneousMatrix();
                        assertTrue(rot1.equals(rot2, LARGE_ABSOLUTE_ERROR));
                    }

                    if (count > 1) {
                        if (Math.abs(scale - previousScale) > 5 * LARGE_ABSOLUTE_ERROR) {
                            count++;
                            continue;
                        }
                        assertEquals(scale, previousScale, 5 * LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;

                    count++;
                }

                numSucceeded++;
                break;
            } catch (final RobustEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works one
        // if we retry multiple times.
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks that estimations with the same seed are identical.
     */
    @Test
    void estimate_whenSameSeed_returnsSameResult()
            throws AlgebraException, InvalidTransformationException, LockedException,
            NotReadyException, CameraException, RobustEstimatorException {
        final var qualityScores = new double[NUM_CAMS];
        final var cameras = createSeededCameras(new Random(SIMULATION_SEED), qualityScores);

        final var iterations = stubListenerToAssertLocked();

        // without a seed estimations might differ, with the same seed they must be exactly the same
        final var daq1 = estimateWithSeed(cameras, qualityScores);
        final var iterations1 = iterations.get();
        iterations.set(0);

        final var daq2 = estimateWithSeed(cameras, qualityScores);
        final var iterations2 = iterations.get();
        iterations.set(0);

        assertTrue(iterations1 > 0);
        assertEquals(iterations1, iterations2);

        final var daqMatrix1 = daq1.asMatrix();
        final var daqMatrix2 = daq2.asMatrix();
        for (var row = 0; row < daqMatrix1.getRows(); row++) {
            for (var col = 0; col < daqMatrix1.getColumns(); col++) {
                assertEquals(daqMatrix1.getElementAt(row, col), daqMatrix2.getElementAt(row, col), 0.0);
            }
        }
    }

    /**
     * Stubs every callback of the listener to check that the estimator is locked while estimating.
     *
     * @return counter of notified iterations.
     */
    private AtomicInteger stubListenerToAssertLocked() {
        final var iterations = new AtomicInteger();
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateEnd(any());
        doAnswer(invocation -> {
            iterations.incrementAndGet();
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateNextIteration(any(), anyInt());
        // progress might not be notified when estimation finishes early
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateProgressChange(any(), anyFloat());
        return iterations;
    }

    /**
     * Checks {@code estimate} when input covariances: returns the covariance of the solution of the winning subset,
     * without changing the estimation.
     */
    @Test
    void estimate_whenInputCovariances_returnsCovarianceOfWinningSubset() throws Exception {
        QuadricCovarianceSimulation.assertCovarianceOfWinningSubset(
                PROSACDualAbsoluteQuadricRobustEstimatorTest::covarianceEstimator,
                PROSACDualAbsoluteQuadricRobustEstimatorTest::referenceEstimator);
    }

    /**
     * Creates a robust estimator with a fixed seed and rank 3 not enforced.
     *
     * @param cameras cameras of the estimator.
     * @return configured estimator.
     */
    private static DualAbsoluteQuadricRobustEstimator covarianceEstimator(final List<PinholeCamera> cameras) {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator(cameras,
                new double[cameras.size()]);
        try {
            estimator.setSingularityEnforced(false);
            estimator.setSeed(COVARIANCE_SEED);
            estimator.setThreshold(ALL_INLIERS_THRESHOLD);
        } catch (final LockedException e) {
            throw new IllegalStateException(e);
        }
        return estimator;
    }

    /**
     * Creates a non robust estimator configured as the robust ones.
     *
     * @param cameras cameras of the estimator.
     * @return configured estimator.
     */
    private static DualAbsoluteQuadricEstimator referenceEstimator(final List<PinholeCamera> cameras) {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator(cameras);
        try {
            estimator.setSingularityEnforced(false);
        } catch (final LockedException e) {
            throw new IllegalStateException(e);
        }
        return estimator;
    }

    /**
     * Creates the two cameras needed by the default constraints.
     *
     * @return list of cameras.
     */
    private static ArrayList<PinholeCamera> createCameras() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        return cameras;
    }

    /**
     * Estimates the dual absolute quadric with a fixed seed, notifying the mocked listener.
     *
     * @param cameras projective cameras used for the estimation.
     * @param qualityScores quality score of each camera.
     * @return estimated dual absolute quadric.
     * @throws LockedException if the estimator is locked.
     * @throws NotReadyException if the estimator is not ready.
     * @throws RobustEstimatorException if estimation fails.
     */
    private DualAbsoluteQuadric estimateWithSeed(final List<PinholeCamera> cameras, final double[] qualityScores)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = new PROSACDualAbsoluteQuadricRobustEstimator();
        estimator.setListener(listener);
        estimator.setZeroSkewness(true);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(true);
        estimator.setFocalDistanceAspectRatio(1.0);
        estimator.setSingularityEnforced(false);
        estimator.setCameras(cameras);
        estimator.setQualityScores(qualityScores);
        estimator.setSeed(ESTIMATION_SEED);

        return estimator.estimate();
    }

    /**
     * Creates reproducible projective cameras, a fraction of them being outliers.
     *
     * @param random source of randomness.
     * @param qualityScores array filled with the quality score of each camera.
     * @return projective cameras.
     * @throws AlgebraException if a numerical error occurs.
     * @throws InvalidTransformationException if the projective transformation is invalid.
     * @throws CameraException if a camera cannot be transformed.
     */
    private static List<PinholeCamera> createSeededCameras(final Random random, final double[] qualityScores)
            throws AlgebraException, InvalidTransformationException, CameraException {
        final var randomizer = new UniformRandomizer(random);
        final var errorRandomizer = new GaussianRandomizer(random, 0.0, STD_ERROR);

        final var aspectRatio = 1.0;
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = aspectRatio * horizontalFocalLength;
        final var metricIntrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                0.0, 0.0, 0.0);

        // random projective transformation to transform metric cameras
        final var t = new Matrix(ProjectiveTransformation3D.HOM_COORDS, ProjectiveTransformation3D.HOM_COORDS);
        for (var row = 0; row < ProjectiveTransformation3D.HOM_COORDS; row++) {
            for (var col = 0; col < ProjectiveTransformation3D.HOM_COORDS; col++) {
                t.setElementAt(row, col, randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            }
        }
        // ensure last element is not zero
        t.setElementAt(ProjectiveTransformation3D.HOM_COORDS - 1, ProjectiveTransformation3D.HOM_COORDS - 1, 1.0);

        final var transformation = new ProjectiveTransformation3D(t);
        transformation.normalize();

        final var projectiveCameras = new ArrayList<PinholeCamera>();
        for (var i = 0; i < NUM_CAMS; i++) {
            final var roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
            final var pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
            final var q = new Quaternion(roll, pitch, yaw);

            final var x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(x, y, z);

            final var outlier = randomizer.nextInt(0, TOTAL_PERCENTAGE) < PERCENTAGE_OUTLIERS;
            final PinholeCamera metricCamera;
            if (outlier) {
                // outlier (add error to metric intrinsics)
                final var outlierHorizontalFocalLength = horizontalFocalLength + errorRandomizer.nextDouble();
                final var outlierAspectRatio = aspectRatio + errorRandomizer.nextDouble();
                final var outlierVerticalFocalLength = outlierAspectRatio * outlierHorizontalFocalLength;
                final var outlierIntrinsic = new PinholeCameraIntrinsicParameters(outlierHorizontalFocalLength,
                        outlierVerticalFocalLength, errorRandomizer.nextDouble(), errorRandomizer.nextDouble(),
                        errorRandomizer.nextDouble());
                metricCamera = new PinholeCamera(outlierIntrinsic, q, cameraCenter);
            } else {
                // inlier
                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
            }
            metricCamera.normalize();

            qualityScores[i] = outlier ? randomizer.nextDouble(0.0, QUALITY_SCORE_LIMIT)
                    : randomizer.nextDouble(QUALITY_SCORE_LIMIT, 1.0);

            projectiveCameras.add(transformation.transformAndReturnNew(metricCamera));
        }

        return projectiveCameras;
    }

    /**
     * Asserts that the estimator is locked and rejects any modification.
     *
     * @param estimator estimator being checked.
     */
    private static void assertLocked(final DualAbsoluteQuadricRobustEstimator estimator) {
        assertTrue(estimator.isLocked());

        final var prosacEstimator = (PROSACDualAbsoluteQuadricRobustEstimator) estimator;
        assertThrows(LockedException.class, () -> prosacEstimator.setThreshold(1.0));
        assertThrows(LockedException.class, () -> prosacEstimator.setQualityScores(new double[2]));
        assertThrows(LockedException.class, () -> prosacEstimator.setZeroSkewness(true));
        assertThrows(LockedException.class, () -> prosacEstimator.setPrincipalPointAtOrigin(true));
        assertThrows(LockedException.class, () -> prosacEstimator.setFocalDistanceAspectRatioKnown(true));
        assertThrows(LockedException.class, () -> prosacEstimator.setFocalDistanceAspectRatio(2.0));
        assertThrows(LockedException.class, () -> prosacEstimator.setSingularityEnforced(true));
        assertThrows(LockedException.class, () -> prosacEstimator.setEnforcedSingularityValidated(true));
        assertThrows(LockedException.class, () -> prosacEstimator.setDeterminantThreshold(NEW_DETERMINANT_THRESHOLD));
        assertThrows(LockedException.class, () -> prosacEstimator.setListener(null));
        assertThrows(LockedException.class, () -> prosacEstimator.setProgressDelta(NEW_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> prosacEstimator.setSeed(1L));
        assertThrows(LockedException.class, () -> prosacEstimator.setConfidence(NEW_CONFIDENCE));
        assertThrows(LockedException.class, () -> prosacEstimator.setMaxIterations(NEW_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> prosacEstimator.setCameras(null));
        assertThrows(LockedException.class, prosacEstimator::estimate);
    }
}
