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
import com.irurueta.algebra.AlgebraException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Unit tests for {@link DualAbsoluteQuadricEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class DualAbsoluteQuadricEstimatorTest {

    /**
     * Minimum random aspect ratio.
     */
    private static final double MIN_ASPECT_RATIO = 0.5;

    /**
     * Maximum random aspect ratio.
     */
    private static final double MAX_ASPECT_RATIO = 2.0;

    /**
     * Determinant threshold set by tests.
     */
    private static final double NEW_DETERMINANT_THRESHOLD = 1e-3;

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
     * Number of elements of a camera matrix.
     */
    private static final int CAMERA_ELEMENTS = 12;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private DualAbsoluteQuadricEstimatorListener listener;

    /**
     * Checks {@code create} when no arguments: returns LMSE estimator.
     */
    @Test
    void create_whenNoArguments_returnsLmseEstimator() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when LMSE type: returns LMSE estimator.
     */
    @Test
    void create_whenLmseType_returnsLmseEstimator() {
        final var estimator = DualAbsoluteQuadricEstimator.create(
                DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when weighted type: returns weighted estimator.
     */
    @Test
    void create_whenWeightedType_returnsWeightedEstimator() {
        final var estimator = DualAbsoluteQuadricEstimator.create(
                DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(WeightedDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when listener: returns LMSE estimator.
     */
    @Test
    void create_whenListener_returnsLmseEstimator() {
        final var estimator = DualAbsoluteQuadricEstimator.create(listener);

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when listener and LMSE type: returns LMSE estimator.
     */
    @Test
    void create_whenListenerAndLmseType_returnsLmseEstimator() {
        final var estimator = DualAbsoluteQuadricEstimator.create(listener,
                DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when listener and weighted type: returns weighted estimator.
     */
    @Test
    void create_whenListenerAndWeightedType_returnsWeightedEstimator() {
        final var estimator = DualAbsoluteQuadricEstimator.create(listener,
                DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(WeightedDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when cameras: returns LMSE estimator.
     */
    @Test
    void create_whenCameras_returnsLmseEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricEstimator.create(cameras);

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(cameras, estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when cameras and LMSE type: returns LMSE estimator.
     */
    @Test
    void create_whenCamerasAndLmseType_returnsLmseEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricEstimator.create(cameras,
                DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(cameras, estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when cameras and weighted type: returns weighted estimator.
     */
    @Test
    void create_whenCamerasAndWeightedType_returnsWeightedEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricEstimator.create(cameras,
                DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(WeightedDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(cameras, estimator.getCameras());
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when cameras and listener: returns LMSE estimator.
     */
    @Test
    void create_whenCamerasAndListener_returnsLmseEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricEstimator.create(cameras, listener);

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(estimator.getCameras(), cameras);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when cameras listener and LMSE type: returns LMSE estimator.
     */
    @Test
    void create_whenCamerasListenerAndLmseType_returnsLmseEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricEstimator.create(cameras, listener,
                DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(LMSEDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(estimator.getCameras(), cameras);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertTrue(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code create} when cameras listener and weighted type: returns weighted estimator.
     */
    @Test
    void create_whenCamerasListenerAndWeightedType_returnsWeightedEstimator() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = DualAbsoluteQuadricEstimator.create(cameras, listener,
                DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR);

        assertInstanceOf(WeightedDualAbsoluteQuadricEstimator.class, estimator);
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(estimator.getCameras(), cameras);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());
        assertEquals(DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
    }

    /**
     * Checks {@code isZeroSkewness} when default: returns true.
     */
    @Test
    void isZeroSkewness_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertTrue(estimator.isZeroSkewness());
    }

    /**
     * Checks {@code setZeroSkewness} when valid: updates value.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        estimator.setZeroSkewness(false);

        assertFalse(estimator.isZeroSkewness());
    }

    /**
     * Checks {@code isPrincipalPointAtOrigin} when default: returns true.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertTrue(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks {@code setPrincipalPointAtOrigin} when valid: updates value.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        estimator.setPrincipalPointAtOrigin(false);

        assertFalse(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks {@code isFocalDistanceAspectRatioKnown} when default: returns true.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks {@code setFocalDistanceAspectRatioKnown} when valid: updates value.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        estimator.setFocalDistanceAspectRatioKnown(false);

        assertFalse(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks {@code getFocalDistanceAspectRatio} when default: returns default value.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks {@code setFocalDistanceAspectRatio} when valid: updates value.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        final var randomizer = new UniformRandomizer();
        final var aspectRatio = randomizer.nextDouble(MIN_ASPECT_RATIO, MAX_ASPECT_RATIO);
        estimator.setFocalDistanceAspectRatio(aspectRatio);

        assertEquals(aspectRatio, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks {@code setFocalDistanceAspectRatio} when zero: throws illegal argument exception.
     */
    @Test
    void setFocalDistanceAspectRatio_whenZero_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setFocalDistanceAspectRatio(0.0));
    }

    /**
     * Checks {@code isSingularityEnforced} when default: returns true.
     */
    @Test
    void isSingularityEnforced_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertTrue(estimator.isSingularityEnforced());
    }

    /**
     * Checks {@code setSingularityEnforced} when valid: updates value.
     */
    @Test
    void setSingularityEnforced_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        estimator.setSingularityEnforced(false);

        assertFalse(estimator.isSingularityEnforced());
    }

    /**
     * Checks {@code isEnforcedSingularityValidated} when default: returns true.
     */
    @Test
    void isEnforcedSingularityValidated_whenDefault_returnsTrue() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertTrue(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks {@code setEnforcedSingularityValidated} when valid: updates value.
     */
    @Test
    void setEnforcedSingularityValidated_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        estimator.setEnforcedSingularityValidated(false);

        assertFalse(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks {@code getDeterminantThreshold} when default: returns default value.
     */
    @Test
    void getDeterminantThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
    }

    /**
     * Checks {@code setDeterminantThreshold} when valid: updates value.
     */
    @Test
    void setDeterminantThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        estimator.setDeterminantThreshold(NEW_DETERMINANT_THRESHOLD);

        assertEquals(NEW_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(), 0.0);
    }

    /**
     * Checks {@code setDeterminantThreshold} when negative: throws illegal argument exception.
     */
    @Test
    void setDeterminantThreshold_whenNegative_throwsIllegalArgumentException() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertThrows(IllegalArgumentException.class, () -> estimator.setDeterminantThreshold(-1.0));
    }

    /**
     * Checks {@code getListener} when default: returns null.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertNull(estimator.getListener());
    }

    /**
     * Checks {@code setListener} when valid: updates listener.
     */
    @Test
    void setListener_whenValid_updatesListener() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks {@code getCameras} when default: returns null.
     */
    @Test
    void getCameras_whenDefault_returnsNull() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertNull(estimator.getCameras());
    }

    /**
     * Checks {@code setCameras} when valid: updates cameras.
     */
    @Test
    void setCameras_whenValid_updatesCameras() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        estimator.setCameras(cameras);

        assertSame(cameras, estimator.getCameras());
    }

    /**
     * Checks {@code setCameras} when empty: throws illegal argument exception.
     */
    @Test
    void setCameras_whenEmpty_throwsIllegalArgumentException() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        estimator.setCameras(cameras);
        cameras.clear();

        assertThrows(IllegalArgumentException.class, () -> estimator.setCameras(cameras));
    }

    /**
     * Checks {@code getMinNumberOfRequiredCameras} when constraints change: returns expected value.
     */
    @Test
    void getMinNumberOfRequiredCameras_whenConstraintsChange_returnsExpectedValue() throws LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();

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
        final var estimator = DualAbsoluteQuadricEstimator.create();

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
        final var estimator = DualAbsoluteQuadricEstimator.create();

        // default configuration
        assertNull(estimator.getCameras());
        assertTrue(estimator.areValidConstraints());
        assertFalse(estimator.isReady());

        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        estimator.setCameras(cameras);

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
     * Checks {@code getCovariances} when default: returns null.
     */
    @Test
    void getCovariances_whenDefault_returnsNull() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertNull(estimator.getCovariances());
    }

    /**
     * Checks {@code setCovariances} when valid, including a missing covariance: updates value.
     */
    @Test
    void setCovariances_whenValid_updatesValue() throws AlgebraException, LockedException {
        final var estimator = DualAbsoluteQuadricEstimator.create();
        final var covariances = Arrays.asList(new Matrix(CAMERA_ELEMENTS, CAMERA_ELEMENTS), null);

        estimator.setCovariances(covariances);

        assertSame(covariances, estimator.getCovariances());
    }

    /**
     * Checks {@code getIntrinsicParametersCovariance} when nothing has been estimated: returns null.
     */
    @Test
    void getIntrinsicParametersCovariance_whenNotEstimated_returnsNull() {
        final var estimator = DualAbsoluteQuadricEstimator.create();

        assertNull(estimator.getIntrinsicParametersCovariance());
    }
}
