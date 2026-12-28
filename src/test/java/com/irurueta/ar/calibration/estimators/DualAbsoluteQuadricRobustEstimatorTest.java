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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Collections;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Unit tests for {@link DualAbsoluteQuadricRobustEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class DualAbsoluteQuadricRobustEstimatorTest {

    /**
     * Aspect ratio set by tests.
     */
    private static final double NEW_ASPECT_RATIO = 0.5;

    /**
     * Number of elements of a camera matrix.
     */
    private static final int CAMERA_ELEMENTS = 12;

    /**
     * Size of a covariance that is rejected.
     */
    private static final int WRONG_SIZE = 8;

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
     * Cameras required when the principal point is at origin and skewness is unknown.
     */
    private static final int REQUIRED_CAMERAS_WITH_SKEWNESS = 4;

    /**
     * Cameras required when the focal distance aspect ratio is unknown.
     */
    private static final int REQUIRED_CAMERAS_UNKNOWN_ASPECT_RATIO = 3;

    /**
     * Cameras required when skewness and aspect ratio are unknown and singularity is not enforced.
     */
    private static final int REQUIRED_CAMERAS_WITHOUT_CONSTRAINTS = 5;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private DualAbsoluteQuadricRobustEstimatorListener listener;

    /**
     * Checks {@code create} when LMedS method: returns LMedS estimator.
     */
    @Test
    void create_whenLMedSMethod_returnsLMedSEstimator() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create(RobustEstimatorMethod.LMEDS);

        assertInstanceOf(LMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when MSAC method: returns MSAC estimator.
     */
    @Test
    void create_whenMsacMethod_returnsMsacEstimator() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create(RobustEstimatorMethod.MSAC);

        assertInstanceOf(MSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertEquals(RobustEstimatorMethod.MSAC, estimator.getMethod());
    }

    /**
     * Checks {@code create} when PROSAC method: returns PROSAC estimator.
     */
    @Test
    void create_whenProsacMethod_returnsProsacEstimator() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create(RobustEstimatorMethod.PROSAC);

        assertInstanceOf(PROSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
    }

    /**
     * Checks {@code create} when PROMedS method: returns PROMedS estimator.
     */
    @Test
    void create_whenPROMedSMethod_returnsPROMedSEstimator() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create(RobustEstimatorMethod.PROMEDS);

        assertInstanceOf(PROMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when RANSAC method: returns RANSAC estimator.
     */
    @Test
    void create_whenRansacMethod_returnsRansacEstimator() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create(RobustEstimatorMethod.RANSAC);

        assertInstanceOf(RANSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
    }

    /**
     * Checks {@code create} when cameras quality scores and LMedS method: returns LMedS estimator.
     */
    @Test
    void create_whenCamerasQualityScoresAndLMedSMethod_returnsLMedSEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        final var qualityScores = new double[cameras.size()];

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, qualityScores,
                RobustEstimatorMethod.LMEDS);

        assertInstanceOf(LMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when empty cameras quality scores and LMedS method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasQualityScoresAndLMedSMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), new double[1], RobustEstimatorMethod.LMEDS));
    }

    /**
     * Checks {@code create} when cameras quality scores and MSAC method: returns MSAC estimator.
     */
    @Test
    void create_whenCamerasQualityScoresAndMsacMethod_returnsMsacEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        final var qualityScores = new double[cameras.size()];

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, qualityScores,
                RobustEstimatorMethod.MSAC);

        assertInstanceOf(MSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertSame(estimator.getCameras(), cameras);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.MSAC, estimator.getMethod());
    }

    /**
     * Checks {@code create} when empty cameras quality scores and MSAC method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasQualityScoresAndMsacMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), new double[1], RobustEstimatorMethod.MSAC));
    }

    /**
     * Checks {@code create} when cameras quality scores and PROSAC method: returns PROSAC estimator.
     */
    @Test
    void create_whenCamerasQualityScoresAndProsacMethod_returnsProsacEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        final var qualityScores = new double[cameras.size()];

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, qualityScores,
                RobustEstimatorMethod.PROSAC);

        assertInstanceOf(PROSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
    }

    /**
     * Checks {@code create} when mismatched quality scores and PROSAC method: throws illegal argument exception.
     */
    @Test
    void create_whenMismatchedQualityScoresAndProsacMethod_throwsIllegalArgumentException() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(cameras,
                new double[1], RobustEstimatorMethod.PROSAC));
    }

    /**
     * Checks {@code create} when empty cameras quality scores and PROSAC method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasQualityScoresAndProsacMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), new double[1], RobustEstimatorMethod.PROSAC));
    }

    /**
     * Checks {@code create} when cameras quality scores and PROMedS method: returns PROMedS estimator.
     */
    @Test
    void create_whenCamerasQualityScoresAndPROMedSMethod_returnsPROMedSEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        final var qualityScores = new double[cameras.size()];

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, qualityScores,
                RobustEstimatorMethod.PROMEDS);

        assertInstanceOf(PROMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when mismatched quality scores and PROMedS method: throws illegal argument exception.
     */
    @Test
    void create_whenMismatchedQualityScoresAndPROMedSMethod_throwsIllegalArgumentException() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(cameras,
                new double[1], RobustEstimatorMethod.PROMEDS));
    }

    /**
     * Checks {@code create} when empty cameras quality scores and PROMedS method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasQualityScoresAndPROMedSMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), new double[1], RobustEstimatorMethod.PROMEDS));
    }

    /**
     * Checks {@code create} when cameras quality scores and RANSAC method: returns RANSAC estimator.
     */
    @Test
    void create_whenCamerasQualityScoresAndRansacMethod_returnsRansacEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        final var qualityScores = new double[cameras.size()];

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras,
                qualityScores, RobustEstimatorMethod.RANSAC);

        assertInstanceOf(RANSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
    }

    /**
     * Checks {@code create} when empty cameras quality scores and RANSAC method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasQualityScoresAndRansacMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), new double[1], RobustEstimatorMethod.RANSAC));
    }

    /**
     * Checks {@code create} when cameras and LMedS method: returns LMedS estimator.
     */
    @Test
    void create_whenCamerasAndLMedSMethod_returnsLMedSEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, RobustEstimatorMethod.LMEDS);

        assertInstanceOf(LMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when empty cameras and LMedS method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasAndLMedSMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), RobustEstimatorMethod.LMEDS));
    }

    /**
     * Checks {@code create} when cameras and MSAC method: returns MSAC estimator.
     */
    @Test
    void create_whenCamerasAndMsacMethod_returnsMsacEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, RobustEstimatorMethod.MSAC);

        assertInstanceOf(MSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertSame(estimator.getCameras(), cameras);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.MSAC, estimator.getMethod());
    }

    /**
     * Checks {@code create} when empty cameras and MSAC method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasAndMsacMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), RobustEstimatorMethod.MSAC));
    }

    /**
     * Checks {@code create} when cameras and PROSAC method: returns PROSAC estimator.
     */
    @Test
    void create_whenCamerasAndProsacMethod_returnsProsacEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, RobustEstimatorMethod.PROSAC);

        assertInstanceOf(PROSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
    }

    /**
     * Checks {@code create} when empty cameras and PROSAC method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasAndProsacMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), RobustEstimatorMethod.PROSAC));
    }

    /**
     * Checks {@code create} when cameras and PROMedS method: returns PROMedS estimator.
     */
    @Test
    void create_whenCamerasAndPROMedSMethod_returnsPROMedSEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, RobustEstimatorMethod.PROMEDS);

        assertInstanceOf(PROMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertEquals(RobustEstimatorMethod.PROMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when empty cameras and PROMedS method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasAndPROMedSMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), RobustEstimatorMethod.PROMEDS));
    }

    /**
     * Checks {@code create} when cameras and RANSAC method: returns RANSAC estimator.
     */
    @Test
    void create_whenCamerasAndRansacMethod_returnsRansacEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, RobustEstimatorMethod.RANSAC);

        assertInstanceOf(RANSACDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
    }

    /**
     * Checks {@code create} when empty cameras and RANSAC method: throws illegal argument exception.
     */
    @Test
    void create_whenEmptyCamerasAndRansacMethod_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricRobustEstimator.create(
                Collections.emptyList(), RobustEstimatorMethod.RANSAC));
    }

    /**
     * Checks {@code create} when no arguments: returns LMedS estimator.
     */
    @Test
    void create_whenNoArguments_returnsLMedSEstimator() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertInstanceOf(LMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when cameras and quality scores: returns LMedS estimator.
     */
    @Test
    void create_whenCamerasAndQualityScores_returnsLMedSEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        final var qualityScores = new double[cameras.size()];

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras, qualityScores);

        assertInstanceOf(LMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code create} when cameras: returns LMedS estimator.
     */
    @Test
    void create_whenCameras_returnsLMedSEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricRobustEstimator.create(cameras);

        assertInstanceOf(LMedSDualAbsoluteQuadricRobustEstimator.class, estimator);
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
        assertNull(estimator.getQualityScores());
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
    }

    /**
     * Checks {@code isZeroSkewness} when default: returns true.
     */
    @Test
    void isZeroSkewness_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertTrue(estimator.isZeroSkewness());
    }

    /**
     * Checks {@code setZeroSkewness} when valid: updates value.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setZeroSkewness(false);

        assertFalse(estimator.isZeroSkewness());
    }

    /**
     * Checks {@code isPrincipalPointAtOrigin} when default: returns true.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertTrue(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks {@code setPrincipalPointAtOrigin} when valid: updates value.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setPrincipalPointAtOrigin(false);

        assertFalse(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks {@code isFocalDistanceAspectRatioKnown} when default: returns true.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks {@code setFocalDistanceAspectRatioKnown} when valid: updates value.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setFocalDistanceAspectRatioKnown(false);

        assertFalse(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks {@code getFocalDistanceAspectRatio} when default: returns default value.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks {@code setFocalDistanceAspectRatio} when valid: updates value.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setFocalDistanceAspectRatio(NEW_ASPECT_RATIO);

        assertEquals(NEW_ASPECT_RATIO, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks {@code isSingularityEnforced} when default: returns true.
     */
    @Test
    void isSingularityEnforced_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertTrue(estimator.isSingularityEnforced());
    }

    /**
     * Checks {@code setSingularityEnforced} when valid: updates value.
     */
    @Test
    void setSingularityEnforced_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setSingularityEnforced(false);

        assertFalse(estimator.isSingularityEnforced());
    }

    /**
     * Checks {@code isEnforcedSingularityValidated} when default: returns true.
     */
    @Test
    void isEnforcedSingularityValidated_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertTrue(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks {@code setEnforcedSingularityValidated} when valid: updates value.
     */
    @Test
    void setEnforcedSingularityValidated_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setEnforcedSingularityValidated(false);

        assertFalse(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks {@code getDeterminantThreshold} when default: returns default value.
     */
    @Test
    void getDeterminantThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
    }

    /**
     * Checks {@code setDeterminantThreshold} when valid: updates value.
     */
    @Test
    void setDeterminantThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setDeterminantThreshold(NEW_DETERMINANT_THRESHOLD);

        assertEquals(NEW_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(), 0.0);
    }

    /**
     * Checks {@code getListener} when default: returns null.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertNull(estimator.getListener());
    }

    /**
     * Checks {@code isListenerAvailable} when default: returns false.
     */
    @Test
    void isListenerAvailable_whenDefault_returnsFalse() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertFalse(estimator.isListenerAvailable());
    }

    /**
     * Checks {@code setListener} when valid: updates listener.
     */
    @Test
    void setListener_whenValid_updatesListener() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks {@code getProgressDelta} when default: returns default value.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
    }

    /**
     * Checks {@code setProgressDelta} when valid: updates value.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setProgressDelta(NEW_PROGRESS_DELTA);

        assertEquals(NEW_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /**
     * Checks {@code setProgressDelta} when negative: throws illegal argument exception.
     */
    @Test
    void setProgressDelta_whenNegative_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
    }

    /**
     * Checks {@code setProgressDelta} when above one: throws illegal argument exception.
     */
    @Test
    void setProgressDelta_whenAboveOne_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /**
     * Checks {@code getConfidence} when default: returns default value.
     */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks {@code setConfidence} when valid: updates value.
     */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setConfidence(NEW_CONFIDENCE);

        assertEquals(NEW_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks {@code setConfidence} when negative: throws illegal argument exception.
     */
    @Test
    void setConfidence_whenNegative_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
    }

    /**
     * Checks {@code setConfidence} when above one: throws illegal argument exception.
     */
    @Test
    void setConfidence_whenAboveOne_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /**
     * Checks {@code getMaxIterations} when default: returns default value.
     */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertEquals(DualAbsoluteQuadricRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks {@code setMaxIterations} when valid: updates value.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        estimator.setMaxIterations(NEW_MAX_ITERATIONS);

        assertEquals(NEW_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks {@code setMaxIterations} when zero: throws illegal argument exception.
     */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks {@code getCameras} when default: returns null.
     */
    @Test
    void getCameras_whenDefault_returnsNull() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertNull(estimator.getCameras());
    }

    /**
     * Checks {@code setCameras} when valid: updates cameras.
     */
    @Test
    void setCameras_whenValid_updatesCameras() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        estimator.setCameras(cameras);

        assertSame(cameras, estimator.getCameras());
    }

    /**
     * Checks {@code setCameras} when null: throws illegal argument exception.
     */
    @Test
    void setCameras_whenNull_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setCameras(null));
    }

    /**
     * Checks {@code setCameras} when empty: throws illegal argument exception.
     */
    @Test
    void setCameras_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setCameras(Collections.emptyList()));
    }

    /**
     * Checks {@code getMinNumberOfRequiredCameras} when constraints change: returns expected value.
     */
    @Test
    void getMinNumberOfRequiredCameras_whenConstraintsChange_returnsExpectedValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        // default configuration
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());

        // disable principal point at origin
        estimator.setPrincipalPointAtOrigin(false);

        // check correctness
        assertEquals(-1, estimator.getMinNumberOfRequiredCameras());

        // disable zero skewness
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setZeroSkewness(false);

        // check correctness
        assertEquals(REQUIRED_CAMERAS_WITH_SKEWNESS, estimator.getMinNumberOfRequiredCameras());

        // disable focal distance aspect ratio known
        estimator.setZeroSkewness(true);
        estimator.setFocalDistanceAspectRatioKnown(false);

        // check correctness
        assertEquals(REQUIRED_CAMERAS_UNKNOWN_ASPECT_RATIO, estimator.getMinNumberOfRequiredCameras());

        // disable zero skewness and singularity enforcement
        estimator.setZeroSkewness(false);
        estimator.setSingularityEnforced(false);

        // check correctness
        assertEquals(REQUIRED_CAMERAS_WITHOUT_CONSTRAINTS, estimator.getMinNumberOfRequiredCameras());

        // disable focal distance aspect ratio known and singularity enforcement
        estimator.setZeroSkewness(true);

        // check correctness
        assertEquals(REQUIRED_CAMERAS_UNKNOWN_ASPECT_RATIO, estimator.getMinNumberOfRequiredCameras());
    }

    /**
     * Checks {@code areValidConstraints} when constraints change: returns expected value.
     */
    @Test
    void areValidConstraints_whenConstraintsChange_returnsExpectedValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        // default configuration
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
     * Checks {@code isReady} when input changes: reflects readiness.
     */
    @Test
    void isReady_whenInputChanges_reflectsReadiness() throws LockedException {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        // default configuration
        assertNull(estimator.getCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());

        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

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
     * Checks {@code getCovariances} when default: returns null, as the covariance of the intrinsic parameters.
     */
    @Test
    void getCovariances_whenDefault_returnsNull() {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();

        assertNull(estimator.getCovariances());
        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * Checks {@code setCovariances} when valid: updates covariances.
     */
    @Test
    void setCovariances_whenValid_updatesCovariances() throws Exception {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();
        final var covariances = Collections.singletonList(Matrix.identity(CAMERA_ELEMENTS, CAMERA_ELEMENTS));

        estimator.setCovariances(covariances);

        assertSame(covariances, estimator.getCovariances());
    }

    /**
     * Checks {@code setCovariances} when wrong size: throws illegal argument exception.
     */
    @Test
    void setCovariances_whenWrongSize_throwsIllegalArgumentException() throws Exception {
        final var estimator = DualAbsoluteQuadricRobustEstimator.create();
        final var covariances = Collections.singletonList(Matrix.identity(WRONG_SIZE, WRONG_SIZE));

        assertThrows(IllegalArgumentException.class, () -> estimator.setCovariances(covariances));
    }
}
