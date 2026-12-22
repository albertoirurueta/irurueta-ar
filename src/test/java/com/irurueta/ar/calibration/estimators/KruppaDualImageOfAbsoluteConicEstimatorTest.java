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

import com.irurueta.ar.calibration.DualImageOfAbsoluteConic;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidPinholeCameraIntrinsicParametersException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;

/**
 * Unit tests for {@link KruppaDualImageOfAbsoluteConicEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class KruppaDualImageOfAbsoluteConicEstimatorTest {

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 1.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 100.0;

    /**
     * Minimum random value for principal points and camera centers.
     */
    private static final double MIN_RANDOM_VALUE = -10.0;

    /**
     * Maximum random value for principal points and camera centers.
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
     * Minimum random focal distance aspect ratio.
     */
    private static final double MIN_ASPECT_RATIO = 0.5;

    /**
     * Maximum random focal distance aspect ratio.
     */
    private static final double MAX_ASPECT_RATIO = 2.0;

    /**
     * Tolerance for accurate comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance for focal lengths when the aspect ratio is unknown.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 5.0;

    /**
     * Maximum number of attempts of the estimation tests.
     */
    private static final int TIMES = 1000;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private KruppaDualImageOfAbsoluteConicEstimatorListener listener;

    /**
     * Checks the default values of the empty constructor.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        // check default values
        assertEquals(0.0, estimator.getPrincipalPointX(), 0.0);
        assertEquals(0.0, estimator.getPrincipalPointY(), 0.0);
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getFundamentalMatrix());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks the constructor receiving a listener.
     */
    @Test
    void constructor_whenListener_setsListener() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator(listener);

        // check default values
        assertEquals(0.0, estimator.getPrincipalPointX(), 0.0);
        assertEquals(0.0, estimator.getPrincipalPointY(), 0.0);
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getFundamentalMatrix());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks the constructor receiving a fundamental matrix.
     */
    @Test
    void constructor_whenFundamentalMatrix_setsFundamentalMatrix() {
        final var f = new FundamentalMatrix();
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator(f);

        // check default values
        assertEquals(0.0, estimator.getPrincipalPointX(), 0.0);
        assertEquals(0.0, estimator.getPrincipalPointY(), 0.0);
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(f, estimator.getFundamentalMatrix());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks the constructor receiving a fundamental matrix and a listener.
     */
    @Test
    void constructor_whenFundamentalMatrixAndListener_setsBoth() {
        final var f = new FundamentalMatrix();
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator(f, listener);

        // check default values
        assertEquals(0.0, estimator.getPrincipalPointX(), 0.0);
        assertEquals(0.0, estimator.getPrincipalPointY(), 0.0);
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(f, estimator.getFundamentalMatrix());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks the default X coordinate of the principal point.
     */
    @Test
    void getPrincipalPointX_whenDefault_returnsZero() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        assertEquals(0.0, estimator.getPrincipalPointX(), 0.0);
    }

    /**
     * Checks that the X coordinate of the principal point can be set.
     */
    @Test
    void setPrincipalPointX_whenValid_updatesValue() throws LockedException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        final var randomizer = new UniformRandomizer();
        final var principalPointX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        estimator.setPrincipalPointX(principalPointX);

        assertEquals(principalPointX, estimator.getPrincipalPointX(), 0.0);
    }

    /**
     * Checks the default Y coordinate of the principal point.
     */
    @Test
    void getPrincipalPointY_whenDefault_returnsZero() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        assertEquals(0.0, estimator.getPrincipalPointY(), 0.0);
    }

    /**
     * Checks that the Y coordinate of the principal point can be set.
     */
    @Test
    void setPrincipalPointY_whenValid_updatesValue() throws LockedException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        final var randomizer = new UniformRandomizer();
        final var principalPointY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        estimator.setPrincipalPointY(principalPointY);

        assertEquals(principalPointY, estimator.getPrincipalPointY(), 0.0);
    }

    /**
     * Checks that the aspect ratio is known by default.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsTrue() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks that the aspect ratio can be set as unknown.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenFalse_updatesValue() throws LockedException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        estimator.setFocalDistanceAspectRatioKnown(false);

        assertFalse(estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks the default focal distance aspect ratio.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsOne() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that the focal distance aspect ratio can be set.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        final var randomizer = new UniformRandomizer();
        final var aspectRatio = randomizer.nextDouble(MIN_ASPECT_RATIO, MAX_ASPECT_RATIO);

        estimator.setFocalDistanceAspectRatio(aspectRatio);

        assertEquals(aspectRatio, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks that there is no fundamental matrix by default.
     */
    @Test
    void getFundamentalMatrix_whenDefault_returnsNullAndIsNotReady() {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        assertNull(estimator.getFundamentalMatrix());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that setting a fundamental matrix makes the estimator ready.
     */
    @Test
    void setFundamentalMatrix_whenValid_updatesValueAndBecomesReady() throws LockedException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();

        final var f = new FundamentalMatrix();
        estimator.setFundamentalMatrix(f);

        assertSame(f, estimator.getFundamentalMatrix());
        assertTrue(estimator.isReady());
    }

    /**
     * Checks the estimation of the DIAC when the focal distance aspect ratio is known.
     */
    @Test
    void estimate_whenAspectRatioIsKnown_estimatesDualImageOfAbsoluteConic()
            throws LockedException, NotReadyException,
            InvalidPinholeCameraIntrinsicParametersException {

        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateEnd(any());

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = 1.0;
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = aspectRatio * horizontalFocalLength;
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var rollLeft = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES,
                    2.0 * MAX_ANGLE_DEGREES));
            final var pitchLeft = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES,
                    MAX_ANGLE_DEGREES));
            final var yawLeft = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES, 2.0 * MAX_ANGLE_DEGREES));
            final var xLeft = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var yLeft = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var zLeft = Math.toRadians(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var rollRight = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES,
                    2.0 * MAX_ANGLE_DEGREES));
            final var pitchRight = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yawRight = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES,
                    2.0 * MAX_ANGLE_DEGREES));
            final var xRight = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var yRight = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var zRight = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var qLeft = new Quaternion(rollLeft, pitchLeft, yawLeft);
            final var qRight = new Quaternion(rollRight, pitchRight, yawRight);
            final var leftCameraCenter = new InhomogeneousPoint3D(xLeft, yLeft, zLeft);
            final var rightCameraCenter = new InhomogeneousPoint3D(xRight, yRight, zRight);
            final var leftCamera = new PinholeCamera(intrinsic, qLeft, leftCameraCenter);
            final var rightCamera = new PinholeCamera(intrinsic, qRight, rightCameraCenter);

            final FundamentalMatrix fundamentalMatrix;
            try {
                fundamentalMatrix = new FundamentalMatrix(leftCamera, rightCamera);
            } catch (final InvalidPairOfCamerasException e) {
                continue;
            }

            final var estimator = new KruppaDualImageOfAbsoluteConicEstimator(fundamentalMatrix, listener);
            estimator.setPrincipalPointX(horizontalPrincipalPoint);
            estimator.setPrincipalPointY(verticalPrincipalPoint);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(aspectRatio);

            // check
            clearInvocations(listener);
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            assertTrue(estimator.isReady());

            final DualImageOfAbsoluteConic diac;
            final var diac2 = new DualImageOfAbsoluteConic(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            try {
                diac = estimator.estimate();
                estimator.estimate(diac2);
            } catch (final KruppaDualImageOfAbsoluteConicEstimatorException e) {
                continue;
            }

            // check correctness
            verify(listener, times(2)).onEstimateStart(estimator);
            verify(listener, times(2)).onEstimateEnd(estimator);
            diac.normalize();
            diac2.normalize();

            assertTrue(diac.asMatrix().equals(diac2.asMatrix(), ABSOLUTE_ERROR));

            final var intrinsic2 = diac.getIntrinsicParameters();
            final var intrinsic3 = diac2.getIntrinsicParameters();

            if (Math.abs(intrinsic2.getHorizontalFocalLength() - horizontalFocalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(horizontalFocalLength, intrinsic2.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(verticalFocalLength, intrinsic2.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, intrinsic2.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, intrinsic2.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2.getSkewness(), ABSOLUTE_ERROR);

            assertEquals(horizontalFocalLength, intrinsic3.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(verticalFocalLength, intrinsic3.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, intrinsic3.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, intrinsic3.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic3.getSkewness(), ABSOLUTE_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks the estimation of the DIAC when the focal distance aspect ratio is unknown.
     */
    @Test
    void estimate_whenAspectRatioIsUnknown_estimatesDualImageOfAbsoluteConic()
            throws LockedException, NotReadyException,
            InvalidPinholeCameraIntrinsicParametersException {

        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateEnd(any());

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // create ground truth intrinsic parameters
            final var aspectRatio = randomizer.nextDouble(MIN_ASPECT_RATIO, MAX_ASPECT_RATIO);
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = aspectRatio * horizontalFocalLength;
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var rollLeft = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES,
                    2.0 * MAX_ANGLE_DEGREES));
            final var pitchLeft = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yawLeft = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES,
                    2.0 * MAX_ANGLE_DEGREES));
            final var xLeft = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var yLeft = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var zLeft = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var rollRight = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES,
                    2.0 * MAX_ANGLE_DEGREES));
            final var pitchRight = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var yawRight = Math.toRadians(randomizer.nextDouble(2.0 * MIN_ANGLE_DEGREES,
                    2.0 * MAX_ANGLE_DEGREES));
            final var xRight = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var yRight = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var zRight = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var qLeft = new Quaternion(rollLeft, pitchLeft, yawLeft);
            final var qRight = new Quaternion(rollRight, pitchRight, yawRight);
            final var leftCameraCenter = new InhomogeneousPoint3D(xLeft, yLeft, zLeft);
            final var rightCameraCenter = new InhomogeneousPoint3D(xRight, yRight, zRight);
            final var leftCamera = new PinholeCamera(intrinsic, qLeft, leftCameraCenter);
            final var rightCamera = new PinholeCamera(intrinsic, qRight, rightCameraCenter);

            final FundamentalMatrix fundamentalMatrix;
            try {
                fundamentalMatrix = new FundamentalMatrix(leftCamera, rightCamera);
            } catch (final InvalidPairOfCamerasException e) {
                continue;
            }

            final var estimator = new KruppaDualImageOfAbsoluteConicEstimator(fundamentalMatrix, listener);
            estimator.setPrincipalPointX(horizontalPrincipalPoint);
            estimator.setPrincipalPointY(verticalPrincipalPoint);
            estimator.setFocalDistanceAspectRatioKnown(false);

            // check
            clearInvocations(listener);
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            assertTrue(estimator.isReady());

            final DualImageOfAbsoluteConic diac;
            final var diac2 = new DualImageOfAbsoluteConic(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
            try {
                diac = estimator.estimate();
                estimator.estimate(diac2);
            } catch (final KruppaDualImageOfAbsoluteConicEstimatorException e) {
                continue;
            }

            // check correctness
            verify(listener, times(2)).onEstimateStart(estimator);
            verify(listener, times(2)).onEstimateEnd(estimator);
            diac.normalize();
            diac2.normalize();

            assertTrue(diac.asMatrix().equals(diac2.asMatrix(), ABSOLUTE_ERROR));

            final var intrinsic2 = diac.getIntrinsicParameters();
            final var intrinsic3 = diac2.getIntrinsicParameters();

            if (Math.abs(intrinsic2.getHorizontalFocalLength() - horizontalFocalLength) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(horizontalFocalLength, intrinsic2.getHorizontalFocalLength(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2.getVerticalFocalLength() - verticalFocalLength) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(verticalFocalLength, intrinsic2.getVerticalFocalLength(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2.getHorizontalPrincipalPoint() - horizontalPrincipalPoint) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(horizontalPrincipalPoint, intrinsic2.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, intrinsic2.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2.getSkewness(), ABSOLUTE_ERROR);

            assertEquals(horizontalFocalLength, intrinsic3.getHorizontalFocalLength(), LARGE_ABSOLUTE_ERROR);
            assertEquals(verticalFocalLength, intrinsic3.getVerticalFocalLength(), LARGE_ABSOLUTE_ERROR);
            assertEquals(horizontalPrincipalPoint, intrinsic3.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(verticalPrincipalPoint, intrinsic3.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic3.getSkewness(), ABSOLUTE_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Asserts that the estimator is locked while it is notifying its listener.
     * 
     * @param estimator estimator being checked.
     */
    private static void assertLocked(final KruppaDualImageOfAbsoluteConicEstimator estimator) {
        assertTrue(estimator.isLocked());

        assertThrows(LockedException.class, () -> estimator.setPrincipalPointX(0.0));
        assertThrows(LockedException.class, () -> estimator.setPrincipalPointY(0.0));
        assertThrows(LockedException.class, () -> estimator.setFocalDistanceAspectRatioKnown(true));
        assertThrows(LockedException.class, () -> estimator.setFocalDistanceAspectRatio(1.0));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, () -> estimator.setFundamentalMatrix(null));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.estimate(null));
    }
}
