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
import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.ar.calibration.DualImageOfAbsoluteConic;
import com.irurueta.ar.calibration.InvalidTransformationException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.lenient;

/**
 * Unit tests for {@link LMSEDualAbsoluteQuadricEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class LMSEDualAbsoluteQuadricEstimatorTest {

    /**
     * Minimum random aspect ratio.
     */
    private static final double MIN_ASPECT_RATIO = 0.5;

    /**
     * Maximum random aspect ratio.
     */
    private static final double MAX_ASPECT_RATIO = 2.0;

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 1.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 100.0;

    /**
     * Minimum random skewness.
     */
    private static final double MIN_SKEWNESS = -1e-3;

    /**
     * Maximum random skewness.
     */
    private static final double MAX_SKEWNESS = 1e-3;

    /**
     * Minimum random value.
     */
    private static final double MIN_RANDOM_VALUE = -10.0;

    /**
     * Maximum random value.
     */
    private static final double MAX_RANDOM_VALUE = 10.0;

    /**
     * Minimum random angle in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = 0.0;

    /**
     * Maximum random angle in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 90.0;

    /**
     * Tolerance of accurate comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance of coarse comparisons.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-3;

    /**
     * Number of attempts of the randomized tests.
     */
    private static final int TIMES = 1000;

    /**
     * Number of cameras used to check projections.
     */
    private static final int PROJECTION_CAMERAS = 12;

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
     * Size of a covariance that is rejected.
     */
    private static final int COVARIANCE_WRONG_SIZE = 9;

    /**
     * Aspect ratio used to check tied focal lengths.
     */
    private static final double COVARIANCE_ASPECT_RATIO = 1.2;

    /**
     * Position of the horizontal principal point in the covariance of the intrinsic parameters.
     */
    private static final int HORIZONTAL_PRINCIPAL_POINT = 2;

    /**
     * Position of the vertical principal point in the covariance of the intrinsic parameters.
     */
    private static final int VERTICAL_PRINCIPAL_POINT = 3;

    /**
     * Position of the skewness in the covariance of the intrinsic parameters.
     */
    private static final int SKEWNESS = 4;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private DualAbsoluteQuadricEstimatorListener listener;

    /**
     * Checks {@code constructor} when no arguments: sets default values.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertNull(estimator.getCameras());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isLMSESolutionAllowed());
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
    }

    /**
     * Checks {@code constructor} when listener: sets listener and default values.
     */
    @Test
    void constructor_whenListener_setsListenerAndDefaultValues() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator(listener);

        assertNull(estimator.getCameras());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
        assertSame(listener, estimator.getListener());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isLMSESolutionAllowed());
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
    }

    /**
     * Checks {@code constructor} when cameras: sets cameras and default values.
     */
    @Test
    void constructor_whenCameras_setsCamerasAndDefaultValues() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = new LMSEDualAbsoluteQuadricEstimator(cameras);

        assertSame(cameras, estimator.getCameras());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isLMSESolutionAllowed());
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
    }

    /**
     * Checks {@code constructor} when cameras and listener: sets cameras listener and default values.
     */
    @Test
    void constructor_whenCamerasAndListener_setsCamerasListenerAndDefaultValues() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());

        final var estimator = new LMSEDualAbsoluteQuadricEstimator(cameras, listener);

        assertSame(cameras, estimator.getCameras());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        assertSame(listener, estimator.getListener());
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR, estimator.getType());
        assertFalse(estimator.isLMSESolutionAllowed());
        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertTrue(estimator.isSingularityEnforced());
        assertTrue(estimator.isEnforcedSingularityValidated());
        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
        assertEquals(2, estimator.getMinNumberOfRequiredCameras());
        assertTrue(estimator.areValidConstraints());
    }

    /**
     * Checks {@code isZeroSkewness} when default: returns true.
     */
    @Test
    void isZeroSkewness_whenDefault_returnsTrue() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertTrue(estimator.isZeroSkewness());
    }

    /**
     * Checks {@code setZeroSkewness} when valid: updates value.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setZeroSkewness(false);

        assertFalse(estimator.isZeroSkewness());
    }

    /**
     * Checks {@code isPrincipalPointAtOrigin} when default: returns true.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsTrue() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertTrue(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks {@code setPrincipalPointAtOrigin} when valid: updates value.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setPrincipalPointAtOrigin(false);

        assertFalse(estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks {@code isFocalDistanceAspectRatioKnown} when default: returns true.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsTrue() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks {@code setFocalDistanceAspectRatioKnown} when valid: updates value.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setFocalDistanceAspectRatioKnown(false);

        assertFalse(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks {@code getFocalDistanceAspectRatio} when default: returns default value.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks {@code setFocalDistanceAspectRatio} when valid: updates value.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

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
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setFocalDistanceAspectRatio(0.0));
    }

    /**
     * Checks {@code isSingularityEnforced} when default: returns true.
     */
    @Test
    void isSingularityEnforced_whenDefault_returnsTrue() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertTrue(estimator.isSingularityEnforced());
    }

    /**
     * Checks {@code setSingularityEnforced} when valid: updates value.
     */
    @Test
    void setSingularityEnforced_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setSingularityEnforced(false);

        assertFalse(estimator.isSingularityEnforced());
    }

    /**
     * Checks {@code isEnforcedSingularityValidated} when default: returns true.
     */
    @Test
    void isEnforcedSingularityValidated_whenDefault_returnsTrue() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertTrue(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks {@code setEnforcedSingularityValidated} when valid: updates value.
     */
    @Test
    void setEnforcedSingularityValidated_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setEnforcedSingularityValidated(false);

        assertFalse(estimator.isEnforcedSingularityValidated());
    }

    /**
     * Checks {@code getDeterminantThreshold} when default: returns default value.
     */
    @Test
    void getDeterminantThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertEquals(DualAbsoluteQuadricEstimator.DEFAULT_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(),
                0.0);
    }

    /**
     * Checks {@code setDeterminantThreshold} when valid: updates value.
     */
    @Test
    void setDeterminantThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setDeterminantThreshold(NEW_DETERMINANT_THRESHOLD);

        assertEquals(NEW_DETERMINANT_THRESHOLD, estimator.getDeterminantThreshold(), 0.0);
    }

    /**
     * Checks {@code setDeterminantThreshold} when negative: throws illegal argument exception.
     */
    @Test
    void setDeterminantThreshold_whenNegative_throwsIllegalArgumentException() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setDeterminantThreshold(-1.0));
    }

    /**
     * Checks {@code getListener} when default: returns null.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Checks {@code setListener} when valid: updates listener.
     */
    @Test
    void setListener_whenValid_updatesListener() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks {@code getCameras} when default: returns null.
     */
    @Test
    void getCameras_whenDefault_returnsNull() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertNull(estimator.getCameras());
    }

    /**
     * Checks {@code setCameras} when valid: updates cameras.
     */
    @Test
    void setCameras_whenValid_updatesCameras() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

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
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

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
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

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
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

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
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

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
     * Checks {@code isLMSESolutionAllowed} when default: returns false.
     */
    @Test
    void isLMSESolutionAllowed_whenDefault_returnsFalse() {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        assertFalse(estimator.isLMSESolutionAllowed());
    }

    /**
     * Checks {@code setLMSESolutionAllowed} when valid: updates value.
     */
    @Test
    void setLMSESolutionAllowed_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();

        estimator.setLMSESolutionAllowed(true);

        assertTrue(estimator.isLMSESolutionAllowed());
    }

    /**
     * Checks that projecting the dual absolute quadric gives the same dual image of the absolute conic.
     */
    @Test
    void project_whenProjectiveStratum_preservesDualImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException, AlgebraException, NonSymmetricMatrixException,
            InvalidTransformationException {
        var numSucceeded = 0;
        for (var times = 0; times < TIMES; times++) {
            // projecting DAQ with cameras results in the same DIAC for all
            // cameras
            final var randomizer = new UniformRandomizer();

            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var metricIntrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var metricDaq = new DualAbsoluteQuadric();
            final var metricDiac = new DualImageOfAbsoluteConic(metricIntrinsic);
            metricDiac.normalize();

            final var metricDiacMatrix = metricDiac.asMatrix();

            PinholeCamera metricCamera;
            final var metricCameras = new ArrayList<PinholeCamera>();

            double roll;
            double pitch;
            double yaw;
            double x;
            double y;
            double z;
            Quaternion q;
            InhomogeneousPoint3D cameraCenter;
            for (var i = 0; i < PROJECTION_CAMERAS; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();

                final var projectedMetricDiac = new DualImageOfAbsoluteConic(metricCamera, metricDaq);
                projectedMetricDiac.normalize();

                final var projectedMetricDiacMatrix = projectedMetricDiac.asMatrix();

                if (!metricDiacMatrix.equals(projectedMetricDiacMatrix, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(metricDiacMatrix.equals(projectedMetricDiacMatrix, ABSOLUTE_ERROR));

                metricCameras.add(metricCamera);

                final var projectedMetricIntrinsic = projectedMetricDiac.getIntrinsicParameters();

                assertEquals(horizontalFocalLength, projectedMetricIntrinsic.getHorizontalFocalLength(),
                        ABSOLUTE_ERROR);
                assertEquals(verticalFocalLength, projectedMetricIntrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
                assertEquals(skewness, projectedMetricIntrinsic.getSkewness(), ABSOLUTE_ERROR);
                assertEquals(horizontalPrincipalPoint, projectedMetricIntrinsic.getHorizontalPrincipalPoint(),
                        ABSOLUTE_ERROR);
                assertEquals(verticalPrincipalPoint, projectedMetricIntrinsic.getVerticalPrincipalPoint(),
                        ABSOLUTE_ERROR);
            }

            // test in a projective stratum, and check that in any arbitrary
            // stratum projection does not change

            // generate random projective transformation to transform ground
            // truth cameras
            final var t = Matrix.createWithUniformRandomValues(ProjectiveTransformation3D.HOM_COORDS,
                    ProjectiveTransformation3D.HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            // ensure last element is not zero
            t.setElementAt(ProjectiveTransformation3D.HOM_COORDS - 1,
                    ProjectiveTransformation3D.HOM_COORDS - 1, 1.0);
            final var transformation = new ProjectiveTransformation3D(t);

            transformation.normalize();

            final var invTransT = Utils.inverse(t).transposeAndReturnNew();
            final var invTransTransformation = new ProjectiveTransformation3D(invTransT);

            final var projectiveDaq = new DualAbsoluteQuadric();
            invTransTransformation.transform(metricDaq, projectiveDaq);

            final var projectiveDaq2 = new DualAbsoluteQuadric(transformation);

            PinholeCamera projectiveCamera;
            for (final var c : metricCameras) {
                projectiveCamera = transformation.transformAndReturnNew(c);
                projectiveCamera.normalize();

                final var projectedProjectiveDiac = new DualImageOfAbsoluteConic(projectiveCamera, projectiveDaq);
                projectedProjectiveDiac.normalize();

                final var projectedProjectiveDiac2 = new DualImageOfAbsoluteConic(projectiveCamera, projectiveDaq2);
                projectedProjectiveDiac2.normalize();

                final var projectedProjectiveDiacMatrix = projectedProjectiveDiac.asMatrix();
                final var projectedProjectiveDiacMatrix2 = projectedProjectiveDiac2.asMatrix();

                if (!metricDiacMatrix.equals(projectedProjectiveDiacMatrix, ABSOLUTE_ERROR)) {
                    continue;
                }
                if (!metricDiacMatrix.equals(projectedProjectiveDiacMatrix2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(metricDiacMatrix.equals(projectedProjectiveDiacMatrix, ABSOLUTE_ERROR));
                assertTrue(metricDiacMatrix.equals(projectedProjectiveDiacMatrix2, ABSOLUTE_ERROR));

                final var projectedProjectiveIntrinsic = projectedProjectiveDiac.getIntrinsicParameters();

                assertEquals(horizontalFocalLength, projectedProjectiveIntrinsic.getHorizontalFocalLength(),
                        5 * LARGE_ABSOLUTE_ERROR);
                assertEquals(verticalFocalLength, projectedProjectiveIntrinsic.getVerticalFocalLength(),
                        5 * LARGE_ABSOLUTE_ERROR);
                assertEquals(skewness, projectedProjectiveIntrinsic.getSkewness(), 5 * LARGE_ABSOLUTE_ERROR);
                assertEquals(horizontalPrincipalPoint, projectedProjectiveIntrinsic.getHorizontalPrincipalPoint(),
                        5 * LARGE_ABSOLUTE_ERROR);
                assertEquals(verticalPrincipalPoint, projectedProjectiveIntrinsic.getVerticalPrincipalPoint(),
                        5 * LARGE_ABSOLUTE_ERROR);
            }

            numSucceeded++;
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: disabled, zero skewness, principal point at origin, focal distance aspect
     * ratio known (1.0), singularity not enforced.
     */
    @Test
    void estimate_whenNoLmseZeroSkewnessKnownAspectRatioAndSingularityNotEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(false);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);
            estimator.setSingularityEnforced(false);

            final var numCams = estimator.getMinNumberOfRequiredCameras();
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), 5 * ABSOLUTE_ERROR));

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

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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
                            7 * LARGE_ABSOLUTE_ERROR);
                    assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(),
                            7 * LARGE_ABSOLUTE_ERROR);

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

                    if (i > 0) {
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

                    if (i > 1) {
                        if (Math.abs(scale - previousScale) > 5 * LARGE_ABSOLUTE_ERROR) {
                            continue;
                        }
                        assertEquals(scale, previousScale, 5 * LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                numSucceeded++;
                break;
            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: disabled, zero skewness, principal point at origin, focal distance aspect
     * ratio known (1.0), singularity enforced.
     */
    @Test
    void estimate_whenNoLmseZeroSkewnessKnownAspectRatioAndSingularityEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(false);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);
            estimator.setSingularityEnforced(true);

            final var numCams = estimator.getMinNumberOfRequiredCameras();
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR));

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

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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

                    if (i > 0) {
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

                    if (i > 1) {
                        assertEquals(scale, previousScale, LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                numSucceeded++;
                break;
            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: disabled, arbitrary skewness, principal point at origin, focal distance
     * aspect ratio known (1.0), singularity not enforced.
     */
    @Test
    void estimate_whenNoLmseSkewnessKnownAspectRatioAndSingularityNotEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

        var numSucceeded = 0;
        for (var times = 0; times < TIMES; times++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = 1.0;
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = aspectRatio * horizontalFocalLength;
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(false);
            estimator.setZeroSkewness(false);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);
            estimator.setSingularityEnforced(false);

            final var numCams = estimator.getMinNumberOfRequiredCameras();
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR));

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

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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

                    if (Math.abs(horizontalFocalLength - estimatedIntrinsic.getHorizontalFocalLength())
                            > 10 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(horizontalFocalLength, estimatedIntrinsic.getHorizontalFocalLength(),
                            10 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(verticalFocalLength - estimatedIntrinsic.getVerticalFocalLength())
                            > 10 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(verticalFocalLength, estimatedIntrinsic.getVerticalFocalLength(),
                            10 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(skewness - estimatedIntrinsic.getSkewness()) > 10 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(skewness, estimatedIntrinsic.getSkewness(), 10 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(horizontalPrincipalPoint - estimatedIntrinsic.getHorizontalPrincipalPoint())
                            > 10 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(),
                            10 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(verticalPrincipalPoint - estimatedIntrinsic.getVerticalPrincipalPoint())
                            > 10 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(verticalPrincipalPoint, estimatedIntrinsic.getVerticalPrincipalPoint(),
                            10 * LARGE_ABSOLUTE_ERROR);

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

                    if (i > 0 && previousEstimatedMetricCenter != null) {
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

                    if (i > 1) {
                        if (Math.abs(scale - previousScale) > 10.0 * LARGE_ABSOLUTE_ERROR) {
                            anyFailed = true;
                            break;
                        }
                        assertEquals(scale, previousScale, 10.0 * LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                if (anyFailed) {
                    continue;
                }

                numSucceeded++;

            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }

            if (numSucceeded > 0) {
                break;
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: disabled, arbitrary skewness, principal point at origin, focal distance
     * aspect ratio known (1.0), singularity enforced.
     */
    @Test
    void estimate_whenNoLmseSkewnessKnownAspectRatioAndSingularityEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

        var numSucceeded = 0;
        for (var times = 0; times < TIMES; times++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = 1.0;
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = aspectRatio * horizontalFocalLength;
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(false);
            estimator.setZeroSkewness(false);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);
            estimator.setSingularityEnforced(true);

            final var numCams = estimator.getMinNumberOfRequiredCameras();
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR));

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

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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

                    if (i > 0) {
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

                    if (i > 1) {
                        if (Math.abs(scale - previousScale) > LARGE_ABSOLUTE_ERROR) {
                            continue;
                        }
                        assertEquals(scale, previousScale, LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                numSucceeded++;
                break;
            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: disabled, zero skewness, principal point at origin, arbitrary focal
     * distance aspect ratio, singularity not enforced.
     */
    @Test
    void estimate_whenNoLmseZeroSkewnessUnknownAspectRatioAndSingularityNotEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

        var numSucceeded = 0;
        for (var times = 0; times < TIMES; times++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = randomizer.nextDouble(MIN_ASPECT_RATIO, MAX_ASPECT_RATIO);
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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(false);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(false);
            estimator.setFocalDistanceAspectRatio(aspectRatio);
            estimator.setSingularityEnforced(false);

            final var numCams = estimator.getMinNumberOfRequiredCameras();
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR));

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

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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

                    if (Math.abs(horizontalFocalLength - estimatedIntrinsic.getHorizontalFocalLength())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(horizontalFocalLength, estimatedIntrinsic.getHorizontalFocalLength(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(verticalFocalLength - estimatedIntrinsic.getVerticalFocalLength())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(verticalFocalLength, estimatedIntrinsic.getVerticalFocalLength(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(skewness - estimatedIntrinsic.getSkewness()) > 5 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(skewness, estimatedIntrinsic.getSkewness(), 5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(horizontalPrincipalPoint - estimatedIntrinsic.getHorizontalPrincipalPoint())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
                    assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(verticalPrincipalPoint - estimatedIntrinsic.getVerticalPrincipalPoint())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        continue;
                    }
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

                    if (i > 0 && previousEstimatedMetricCenter != null) {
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

                    if (i > 1) {
                        if (Math.abs(scale - previousScale) > 5 * LARGE_ABSOLUTE_ERROR) {
                            continue;
                        }
                        assertEquals(scale, previousScale, 5 * LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                numSucceeded++;
            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: disabled, zero skewness, principal point at origin, arbitrary focal
     * distance aspect ratio, singularity enforced.
     */
    @Test
    void estimate_whenNoLmseZeroSkewnessUnknownAspectRatioAndSingularityEnforced_throwsNotReadyException()
            throws LockedException, AlgebraException, InvalidTransformationException {

        final var randomizer = new UniformRandomizer();

        // create ground truth intrinsic parameters
        final var aspectRatio = randomizer.nextDouble(MIN_ASPECT_RATIO, MAX_ASPECT_RATIO);
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = aspectRatio * horizontalFocalLength;
        final var skewness = 0.0;
        final var horizontalPrincipalPoint = 0.0;
        final var verticalPrincipalPoint = 0.0;

        final var metricIntrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        // generate random projective transformation to transform ground
        // truth cameras
        final var t = Matrix.createWithUniformRandomValues(ProjectiveTransformation3D.HOM_COORDS,
                ProjectiveTransformation3D.HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        // ensure last element is not zero
        t.setElementAt(ProjectiveTransformation3D.HOM_COORDS - 1, ProjectiveTransformation3D.HOM_COORDS - 1,
                1.0);

        final var transformation = new ProjectiveTransformation3D(t);

        transformation.normalize();

        final var projectiveDaq = new DualAbsoluteQuadric(transformation);
        projectiveDaq.normalize();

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
        final var projectiveCameras = new ArrayList<PinholeCamera>();

        final var estimator = new LMSEDualAbsoluteQuadricEstimator();
        estimator.setListener(listener);
        estimator.setLMSESolutionAllowed(false);
        estimator.setZeroSkewness(true);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(false);
        estimator.setFocalDistanceAspectRatio(aspectRatio);
        estimator.setSingularityEnforced(true);

        final var numCams = estimator.getMinNumberOfRequiredCameras();
        for (var i = 0; i < numCams; i++) {
            roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
            pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

            q = new Quaternion(roll, pitch, yaw);

            x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            cameraCenter = new InhomogeneousPoint3D(x, y, z);

            metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
            metricCamera.normalize();

            // transform camera
            projectiveCamera = transformation.transformAndReturnNew(metricCamera);

            projectiveCameras.add(projectiveCamera);
        }

        estimator.setCameras(projectiveCameras);

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks estimation with: LMSE: enabled, zero skewness, principal point at origin, focal distance aspect
     * ratio known (1.0), singularity not enforced.
     */
    @Test
    void estimate_whenLmseZeroSkewnessKnownAspectRatioAndSingularityNotEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(true);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);
            estimator.setSingularityEnforced(false);

            final var numCams = estimator.getMinNumberOfRequiredCameras() + 1;
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                if (!estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR));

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

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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

                    if (i > 0) {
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

                    if (i > 1) {
                        if (Math.abs(scale - previousScale) > 20 * LARGE_ABSOLUTE_ERROR) {
                            continue;
                        }
                        assertEquals(scale, previousScale, 20 * LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                numSucceeded++;
                break;
            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: enabled, zero skewness, principal point at origin, focal distance aspect
     * ratio known (1.0), singularity enforced.
     */
    @Test
    void estimate_whenLmseZeroSkewnessKnownAspectRatioAndSingularityEnforced_throwsNotReadyException()
            throws LockedException, AlgebraException, InvalidTransformationException {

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
        final var projectiveCameras = new ArrayList<PinholeCamera>();

        final var estimator = new LMSEDualAbsoluteQuadricEstimator();
        estimator.setListener(listener);
        estimator.setLMSESolutionAllowed(true);
        estimator.setZeroSkewness(true);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(true);
        estimator.setFocalDistanceAspectRatio(1.0);
        estimator.setSingularityEnforced(true);

        final var numCams = estimator.getMinNumberOfRequiredCameras() + 1;
        for (var i = 0; i < numCams; i++) {
            roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
            pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

            q = new Quaternion(roll, pitch, yaw);

            x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            cameraCenter = new InhomogeneousPoint3D(x, y, z);

            metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
            metricCamera.normalize();

            // transform camera
            projectiveCamera = transformation.transformAndReturnNew(metricCamera);

            projectiveCameras.add(projectiveCamera);
        }

        estimator.setCameras(projectiveCameras);

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks estimation with: LMSE: enabled, arbitrary skewness, principal point at origin, focal distance
     * aspect ratio known (1.0), singularity not enforced.
     */
    @Test
    void estimate_whenLmseSkewnessKnownAspectRatioAndSingularityNotEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

        var numSucceeded = 0;
        for (var times = 0; times < TIMES; times++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = 1.0;
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = aspectRatio * horizontalFocalLength;
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(true);
            estimator.setZeroSkewness(false);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);
            estimator.setSingularityEnforced(false);

            final var numCams = estimator.getMinNumberOfRequiredCameras() + 1;
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR));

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
                final var invEstimatedTransformation = (ProjectiveTransformation3D) estimatedTransformation
                        .inverseAndReturnNew();

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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

                    if (Math.abs(horizontalFocalLength - estimatedIntrinsic.getHorizontalFocalLength())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        anyFailed = true;
                        continue;
                    }
                    assertEquals(horizontalFocalLength, estimatedIntrinsic.getHorizontalFocalLength(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(verticalFocalLength - estimatedIntrinsic.getVerticalFocalLength())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        anyFailed = true;
                        continue;
                    }
                    assertEquals(verticalFocalLength, estimatedIntrinsic.getVerticalFocalLength(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(skewness - estimatedIntrinsic.getSkewness()) > 5 * LARGE_ABSOLUTE_ERROR) {
                        anyFailed = true;
                        continue;
                    }
                    assertEquals(skewness, estimatedIntrinsic.getSkewness(), 5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(horizontalPrincipalPoint - estimatedIntrinsic.getHorizontalPrincipalPoint())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        anyFailed = true;
                        continue;
                    }
                    assertEquals(horizontalPrincipalPoint, estimatedIntrinsic.getHorizontalPrincipalPoint(),
                            5 * LARGE_ABSOLUTE_ERROR);
                    if (Math.abs(verticalPrincipalPoint - estimatedIntrinsic.getVerticalPrincipalPoint())
                            > 5 * LARGE_ABSOLUTE_ERROR) {
                        anyFailed = true;
                        continue;
                    }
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

                    if (i > 0) {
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

                    if (i > 1) {
                        if (Math.abs(scale - previousScale) > 5 * LARGE_ABSOLUTE_ERROR) {
                            continue;
                        }
                        assertEquals(scale, previousScale, 5 * LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                numSucceeded++;
                break;
            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: enabled, arbitrary skewness, principal point at origin, focal distance
     * aspect ratio known (1.0), singularity enforced.
     */
    @Test
    void estimate_whenLmseSkewnessKnownAspectRatioAndSingularityEnforced_throwsNotReadyException()
            throws LockedException, AlgebraException, InvalidTransformationException {

        final var randomizer = new UniformRandomizer();

        // create ground truth intrinsic parameters
        final var aspectRatio = 1.0;
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = aspectRatio * horizontalFocalLength;
        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var horizontalPrincipalPoint = 0.0;
        final var verticalPrincipalPoint = 0.0;

        final var metricIntrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        // generate random projective transformation to transform ground
        // truth cameras
        final var t = Matrix.createWithUniformRandomValues(ProjectiveTransformation3D.HOM_COORDS,
                ProjectiveTransformation3D.HOM_COORDS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        // ensure last element is not zero
        t.setElementAt(ProjectiveTransformation3D.HOM_COORDS - 1, ProjectiveTransformation3D.HOM_COORDS - 1,
                1.0);

        final var transformation = new ProjectiveTransformation3D(t);

        transformation.normalize();

        final var projectiveDaq = new DualAbsoluteQuadric(transformation);
        projectiveDaq.normalize();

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
        final var projectiveCameras = new ArrayList<PinholeCamera>();

        final var estimator = new LMSEDualAbsoluteQuadricEstimator();
        estimator.setListener(listener);
        estimator.setLMSESolutionAllowed(true);
        estimator.setZeroSkewness(false);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(true);
        estimator.setFocalDistanceAspectRatio(1.0);
        estimator.setSingularityEnforced(true);

        final var numCams = estimator.getMinNumberOfRequiredCameras() + 1;
        for (var i = 0; i < numCams; i++) {
            roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
            pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

            q = new Quaternion(roll, pitch, yaw);

            x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            cameraCenter = new InhomogeneousPoint3D(x, y, z);

            metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
            metricCamera.normalize();

            // transform camera
            projectiveCamera = transformation.transformAndReturnNew(metricCamera);

            projectiveCameras.add(projectiveCamera);
        }

        estimator.setCameras(projectiveCameras);

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks estimation with: LMSE: enabled, zero skewness, principal point at origin, arbitrary focal
     * distance aspect ratio, singularity not enforced.
     */
    @Test
    void estimate_whenLmseZeroSkewnessUnknownAspectRatioAndSingularityNotEnforced_estimatesQuadric()
            throws LockedException, AlgebraException, NotReadyException, InvalidTransformationException,
            NotAvailableException, CameraException {
        stubLockedAssertions();

        var numSucceeded = 0;
        for (var times = 0; times < TIMES; times++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = randomizer.nextDouble(MIN_ASPECT_RATIO, MAX_ASPECT_RATIO);
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = aspectRatio * horizontalFocalLength;
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var metricIntrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength,
                    verticalFocalLength, horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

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

            final var estimator = new LMSEDualAbsoluteQuadricEstimator();
            estimator.setListener(listener);
            estimator.setLMSESolutionAllowed(true);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(false);
            estimator.setFocalDistanceAspectRatio(aspectRatio);
            estimator.setSingularityEnforced(false);

            final var numCams = estimator.getMinNumberOfRequiredCameras() + 1;
            for (var i = 0; i < numCams; i++) {
                roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
                pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

                q = new Quaternion(roll, pitch, yaw);

                x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                cameraCenter = new InhomogeneousPoint3D(x, y, z);

                metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
                metricCamera.normalize();
                metricCameras.add(metricCamera);

                // transform camera
                projectiveCamera = transformation.transformAndReturnNew(metricCamera);

                projectiveCameras.add(projectiveCamera);
            }

            estimator.setCameras(projectiveCameras);

            try {
                final var estimatedDaq = estimator.estimate();
                estimatedDaq.normalize();
                final var estimatedDaqMatrix = estimatedDaq.asMatrix();

                final var estimatedDaq2 = new DualAbsoluteQuadric();
                estimator.estimate(estimatedDaq2);
                estimatedDaq2.normalize();

                assertTrue(estimatedDaqMatrix.equals(estimatedDaq2.asMatrix(), ABSOLUTE_ERROR));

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

                // project estimated DAQ using projective cameras to obtain DIAC
                // and check that DIAC in projective stratum is equal to DIAC in
                // metric stratum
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
                PinholeCamera estimatedMetricCamera;
                var anyFailed = false;
                for (var i = 0; i < numCams; i++) {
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
                            10 * LARGE_ABSOLUTE_ERROR);
                    assertEquals(verticalFocalLength, estimatedIntrinsic.getVerticalFocalLength(),
                            10 * LARGE_ABSOLUTE_ERROR);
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

                    if (i > 0) {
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

                    if (i > 1) {
                        if (Math.abs(scale - previousScale) > 5 * LARGE_ABSOLUTE_ERROR) {
                            continue;
                        }
                        assertEquals(scale, previousScale, 5 * LARGE_ABSOLUTE_ERROR);
                    }

                    previousEstimatedMetricCenter = estimatedMetricCenter;
                    previousMetricCenter = metricCenter;
                    previousScale = scale;

                    previousEstimatedMetricRotation = estimatedMetricRotation;
                    previousMetricRotation = metricRotation;
                }

                numSucceeded++;
                break;
            } catch (final DualAbsoluteQuadricEstimatorException ignore) {
                // no action needed
            }
        }

        // sometimes if cameras are in degenerate configurations, DAQ estimation
        // can fail, for that reason we check that algorithm at least works once
        // if we retry multiple times
        assertTrue(numSucceeded > 0);
    }

    /**
     * Checks estimation with: LMSE: enabled, zero skewness, principal point at origin, arbitrary focal
     * distance aspect ratio, singularity enforced.
     */
    @Test
    void estimate_whenLmseZeroSkewnessUnknownAspectRatioAndSingularityEnforced_throwsNotReadyException()
            throws LockedException, AlgebraException, InvalidTransformationException {

        final var randomizer = new UniformRandomizer();

        // create ground truth intrinsic parameters
        final var aspectRatio = randomizer.nextDouble(MIN_ASPECT_RATIO, MAX_ASPECT_RATIO);
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = aspectRatio * horizontalFocalLength;
        final var skewness = 0.0;
        final var horizontalPrincipalPoint = 0.0;
        final var verticalPrincipalPoint = 0.0;

        final var metricIntrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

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
        final var projectiveCameras = new ArrayList<PinholeCamera>();

        final var estimator = new LMSEDualAbsoluteQuadricEstimator();
        estimator.setListener(listener);
        estimator.setLMSESolutionAllowed(true);
        estimator.setZeroSkewness(true);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(false);
        estimator.setFocalDistanceAspectRatio(aspectRatio);
        estimator.setSingularityEnforced(true);

        final var numCams = estimator.getMinNumberOfRequiredCameras() + 1;
        for (var i = 0; i < numCams; i++) {
            roll = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
            pitch = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            yaw = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));

            q = new Quaternion(roll, pitch, yaw);

            x = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            y = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            z = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            cameraCenter = new InhomogeneousPoint3D(x, y, z);

            metricCamera = new PinholeCamera(metricIntrinsic, q, cameraCenter);
            metricCamera.normalize();

            // transform camera
            projectiveCamera = transformation.transformAndReturnNew(metricCamera);

            projectiveCameras.add(projectiveCamera);
        }

        estimator.setCameras(projectiveCameras);

        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks {@code estimate} when input covariances: returns a covariance matching the spread of the estimations.
     */
    @Test
    void estimate_whenInputCovariances_returnsCovarianceMatchingSpread() throws Exception {
        QuadricCovarianceSimulation.assertSpreadMatches(LMSEDualAbsoluteQuadricEstimatorTest::covarianceEstimator);
    }

    /**
     * Checks {@code estimate} when input covariances: returns the same estimation as without them.
     */
    @Test
    void estimate_whenInputCovariances_returnsSameEstimate() throws Exception {
        QuadricCovarianceSimulation.assertSameEstimate(LMSEDualAbsoluteQuadricEstimatorTest::covarianceEstimator);
    }

    /**
     * Checks {@code estimate} when no input covariances: returns no covariance, even if a previous estimation had one.
     */
    @Test
    void estimate_whenNoInputCovariances_returnsNoCovariance() throws Exception {
        final var estimator = covarianceEstimator(QuadricCovarianceSimulation.noisyCameras(
                QuadricCovarianceSimulation.scene(1.0), 0));
        estimator.estimate();
        assertNull(estimator.getIntrinsicParametersCovariance());

        estimator.setCovariances(QuadricCovarianceSimulation.covariances());
        estimator.estimate();
        assertNotNull(estimator.getIntrinsicParametersCovariance());

        estimator.setCovariances(null);
        estimator.estimate();
        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * Checks {@code estimate} when an input lacks its covariance: returns no covariance.
     */
    @Test
    void estimate_whenInputLacksCovariance_returnsNoCovariance() throws Exception {
        final var estimator = covarianceEstimator(QuadricCovarianceSimulation.noisyCameras(
                QuadricCovarianceSimulation.scene(1.0), 0));
        final var covariances = new ArrayList<>(QuadricCovarianceSimulation.covariances());
        covariances.set(1, null);
        estimator.setCovariances(covariances);

        estimator.estimate();

        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * Checks {@code estimate} when the list of covariances has another length: returns no covariance.
     */
    @Test
    void estimate_whenCovariancesOfAnotherLength_returnsNoCovariance() throws Exception {
        final var estimator = covarianceEstimator(QuadricCovarianceSimulation.noisyCameras(
                QuadricCovarianceSimulation.scene(1.0), 0));
        estimator.setCovariances(QuadricCovarianceSimulation.covariances().subList(1,
                QuadricCovarianceSimulation.CAMERAS));

        estimator.estimate();

        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * Checks {@code setCovariances} when wrong size: throws illegal argument exception.
     */
    @Test
    void setCovariances_whenWrongSize_throwsIllegalArgumentException() throws AlgebraException {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator();
        final var covariances = List.of(new Matrix(COVARIANCE_WRONG_SIZE, COVARIANCE_WRONG_SIZE));

        assertThrows(IllegalArgumentException.class, () -> estimator.setCovariances(covariances));
        assertNull(estimator.getCovariances());
    }

    /**
     * Checks {@code estimate} when the rank-3 constraint is enforced: the estimation cannot be differentiated
     * reliably, so no covariance is returned.
     */
    @Test
    void estimate_whenSingularityEnforced_returnsNullCovariance() throws Exception {
        final var estimator = covarianceEstimator(QuadricCovarianceSimulation.noisyCameras(
                QuadricCovarianceSimulation.scene(1.0), 0));
        // with a known aspect ratio, an LMSE solution cannot enforce the rank-3 constraint
        estimator.setLMSESolutionAllowed(false);
        estimator.setSingularityEnforced(true);
        estimator.setCovariances(QuadricCovarianceSimulation.covariances());

        estimator.estimate();

        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * Checks {@code estimate} when known aspect ratio: focal lengths are tied and principal point and skewness fixed.
     */
    @Test
    void estimate_whenKnownAspectRatio_returnsCovarianceWithTiedFocalLengths() throws Exception {
        final var estimator = covarianceEstimator(QuadricCovarianceSimulation.noisyCameras(
                QuadricCovarianceSimulation.scene(COVARIANCE_ASPECT_RATIO), 0));
        estimator.setFocalDistanceAspectRatio(COVARIANCE_ASPECT_RATIO);
        estimator.setCovariances(QuadricCovarianceSimulation.covariances());

        estimator.estimate();

        final var covariance = estimator.getIntrinsicParametersCovariance();
        final var variance = covariance.getElementAt(0, 0);
        assertTrue(variance > 0.0);
        assertEquals(COVARIANCE_ASPECT_RATIO * variance, covariance.getElementAt(1, 0), ABSOLUTE_ERROR * variance);
        assertEquals(COVARIANCE_ASPECT_RATIO * COVARIANCE_ASPECT_RATIO * variance, covariance.getElementAt(1, 1),
                ABSOLUTE_ERROR * variance);
        assertZeroRows(covariance, HORIZONTAL_PRINCIPAL_POINT, VERTICAL_PRINCIPAL_POINT, SKEWNESS);
    }

    /**
     * Checks {@code estimate} when unknown aspect ratio: focal lengths are free and principal point and skewness fixed.
     */
    @Test
    void estimate_whenUnknownAspectRatio_returnsCovarianceOfFreeParameters() throws Exception {
        final var estimator = covarianceEstimator(QuadricCovarianceSimulation.noisyCameras(
                QuadricCovarianceSimulation.scene(1.0), 0));
        estimator.setFocalDistanceAspectRatioKnown(false);
        estimator.setCovariances(QuadricCovarianceSimulation.covariances());

        estimator.estimate();

        final var covariance = estimator.getIntrinsicParametersCovariance();
        assertTrue(covariance.getElementAt(0, 0) > 0.0);
        assertTrue(covariance.getElementAt(1, 1) > 0.0);
        assertNotEquals(covariance.getElementAt(0, 0), covariance.getElementAt(1, 1));
        assertZeroRows(covariance, HORIZONTAL_PRINCIPAL_POINT, VERTICAL_PRINCIPAL_POINT, SKEWNESS);
    }

    /**
     * Checks {@code estimate} when unknown skewness: only the principal point is fixed.
     */
    @Test
    void estimate_whenUnknownSkewness_returnsCovarianceOfFreeParameters() throws Exception {
        final var estimator = covarianceEstimator(QuadricCovarianceSimulation.noisyCameras(
                QuadricCovarianceSimulation.scene(1.0), 0));
        estimator.setZeroSkewness(false);
        estimator.setCovariances(QuadricCovarianceSimulation.covariances());

        estimator.estimate();

        final var covariance = estimator.getIntrinsicParametersCovariance();
        assertTrue(covariance.getElementAt(0, 0) > 0.0);
        assertTrue(covariance.getElementAt(1, 1) > 0.0);
        assertNotEquals(covariance.getElementAt(0, 0), covariance.getElementAt(1, 1));
        assertTrue(covariance.getElementAt(SKEWNESS, SKEWNESS) > 0.0);
        assertZeroRows(covariance, HORIZONTAL_PRINCIPAL_POINT, VERTICAL_PRINCIPAL_POINT);
    }

    /**
     * Makes the listener check that the estimator is locked whenever it is notified.
     */
    private void stubLockedAssertions() {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateEnd(any());
        // lenient because these estimators never report progress
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimationProgressChange(any(), anyFloat());
    }

    /**
     * Asserts that the estimator is locked and rejects any modification.
     *
     * @param estimator estimator notifying the listener.
     */
    private static void assertLocked(final DualAbsoluteQuadricEstimator estimator) {
        assertTrue(estimator.isLocked());

        final var lmseEstimator = (LMSEDualAbsoluteQuadricEstimator) estimator;
        assertThrows(LockedException.class, () -> lmseEstimator.setLMSESolutionAllowed(true));
        assertThrows(LockedException.class, lmseEstimator::estimate);
        assertThrows(LockedException.class, () -> lmseEstimator.setZeroSkewness(true));
        assertThrows(LockedException.class, () -> lmseEstimator.setPrincipalPointAtOrigin(true));
        assertThrows(LockedException.class, () -> lmseEstimator.setFocalDistanceAspectRatioKnown(true));
        assertThrows(LockedException.class, () -> lmseEstimator.setFocalDistanceAspectRatio(1.0));
        assertThrows(LockedException.class, () -> lmseEstimator.setSingularityEnforced(true));
        assertThrows(LockedException.class, () -> lmseEstimator.setEnforcedSingularityValidated(false));
        assertThrows(LockedException.class, () -> lmseEstimator.setDeterminantThreshold(1.0));
        assertThrows(LockedException.class, () -> lmseEstimator.setCameras(null));
        assertThrows(LockedException.class, () -> lmseEstimator.setCovariances(null));
    }

    /**
     * Checks that rows and columns of fixed parameters are zero.
     *
     * @param covariance covariance of the intrinsic parameters.
     * @param rows       positions of the fixed parameters.
     */
    private static void assertZeroRows(final Matrix covariance, final int... rows) {
        for (final var row : rows) {
            for (var i = 0; i < covariance.getColumns(); i++) {
                assertEquals(0.0, covariance.getElementAt(row, i), 0.0);
                assertEquals(0.0, covariance.getElementAt(i, row), 0.0);
            }
        }
    }

    /**
     * Creates an estimator that does not enforce a rank 3 quadric, whose estimation varies continuously with the
     * cameras.
     *
     * @param cameras cameras used to estimate the quadric.
     * @return estimator.
     */
    private static LMSEDualAbsoluteQuadricEstimator covarianceEstimator(final List<PinholeCamera> cameras) {
        final var estimator = new LMSEDualAbsoluteQuadricEstimator(cameras);
        try {
            estimator.setSingularityEnforced(false);
            estimator.setLMSESolutionAllowed(true);
        } catch (final LockedException e) {
            throw new IllegalStateException(e);
        }
        return estimator;
    }
}
