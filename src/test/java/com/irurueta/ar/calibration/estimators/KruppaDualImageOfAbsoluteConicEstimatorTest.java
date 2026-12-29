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
import com.irurueta.ar.calibration.DualImageOfAbsoluteConic;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;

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
     * Seed of a scene where Kruppa's equations are accurately solved with a known aspect ratio.
     */
    private static final long KNOWN_ASPECT_RATIO_SCENE_SEED = 10L;

    /**
     * Seed of a scene where Kruppa's equations are accurately solved with an unknown aspect ratio.
     */
    private static final long UNKNOWN_ASPECT_RATIO_SCENE_SEED = 313L;

    /**
     * Number of estimations used to measure the spread of the focal length.
     */
    private static final int SPREAD_TRIALS = 50;

    /**
     * Standard deviation of the noise of the camera parameters, small enough for the linear propagation to hold.
     */
    private static final double NOISE_STANDARD_DEVIATION = 1e-4;

    /**
     * Step used to differentiate the fundamental matrix respect to the camera parameters.
     */
    private static final double DIFFERENCE_STEP = 1e-6;

    /**
     * Minimum ratio between the predicted and the observed standard deviations.
     */
    private static final double MIN_DEVIATION_RATIO = 0.7;

    /**
     * Maximum ratio between the predicted and the observed standard deviations.
     */
    private static final double MAX_DEVIATION_RATIO = 1.4;

    /**
     * Focal length of the scene used to check covariances.
     */
    private static final double SCENE_FOCAL_LENGTH = 50.0;

    /**
     * Aspect ratio of the scene used to check covariances when it is unknown.
     */
    private static final double SCENE_UNKNOWN_ASPECT_RATIO = 1.2;

    /**
     * Ratio smaller than one between the focal lengths of the cameras of a scene when it is unknown.
     */
    private static final double SCENE_SMALL_ASPECT_RATIO = 0.7;

    /**
     * Horizontal principal point of the scene used to check covariances.
     */
    private static final double SCENE_PRINCIPAL_POINT_X = 3.0;

    /**
     * Vertical principal point of the scene used to check covariances.
     */
    private static final double SCENE_PRINCIPAL_POINT_Y = -2.0;

    /**
     * Maximum absolute value in degrees of the rotation angles of the scene used to check covariances.
     */
    private static final double SCENE_MAX_ANGLE_DEGREES = 30.0;

    /**
     * Maximum absolute value of the camera center coordinates of the scene used to check covariances.
     */
    private static final double SCENE_MAX_CENTER_COORDINATE = 5.0;

    /**
     * Number of parameters of each camera: 4 intrinsic parameters, 3 rotation angles and 3 center coordinates.
     */
    private static final int CAMERA_PARAMETERS = 10;

    /**
     * Position of the first rotation angle within the parameters of a camera.
     */
    private static final int ROTATION_POSITION = 4;

    /**
     * Position of the first center coordinate within the parameters of a camera.
     */
    private static final int CENTER_POSITION = 7;

    /**
     * Number of elements of a fundamental matrix.
     */
    private static final int ELEMENTS = 9;

    /**
     * Number of intrinsic parameters.
     */
    private static final int PARAMETERS = 5;

    /**
     * Number of rows and columns of a covariance of wrong size.
     */
    private static final int WRONG_SIZE = 8;

    /**
     * Variance of each element of the fundamental matrix, for tests not depending on its value.
     */
    private static final double ELEMENT_VARIANCE = 1e-10;

    /**
     * Relative tolerance to check ties between covariances.
     */
    private static final double RELATIVE_ERROR = 1e-9;

    /**
     * Number of scenes used to check the focal lengths estimated from exact fundamental matrices.
     */
    private static final int EXACT_SCENES = 200;

    /**
     * Focal length of cameras whose images are about one thousand pixels wide.
     */
    private static final double LARGE_FOCAL_LENGTH = 1000.0;

    /**
     * Maximum relative error of the focal lengths estimated from exact fundamental matrices. It is far larger than the
     * usual error, because rounding matters in the few scenes where one of the equations nearly vanishes, and far
     * smaller than the error of a wrong root.
     */
    private static final double FOCAL_LENGTH_RELATIVE_ERROR = 1e-2;

    /**
     * Minimum proportion of scenes for which the actual focal lengths are estimated when the aspect ratio is unknown.
     * About 95% is expected, because other focal lengths can satisfy the equations too.
     */
    private static final double MIN_ACTUAL_SCENES_RATIO = 0.9;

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
     * The predicted standard deviation of the focal lengths matches the one observed when the parameters of the
     * cameras are noisy, and principal point and skewness are fixed.
     *
     * @param aspectRatioKnown whether the aspect ratio of the focal lengths is known.
     * @param sceneSeed        seed used to create the scene.
     */
    @ParameterizedTest
    @CsvSource({"true, " + KNOWN_ASPECT_RATIO_SCENE_SEED, "false, " + UNKNOWN_ASPECT_RATIO_SCENE_SEED})
    void estimate_whenInputCovariances_returnsCovarianceMatchingSpread(
            final boolean aspectRatioKnown, final long sceneSeed)
            throws AlgebraException, InvalidPairOfCamerasException, LockedException, NotReadyException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException,
            KruppaDualImageOfAbsoluteConicEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        final var aspectRatio = aspectRatioKnown ? 1.0 : SCENE_UNKNOWN_ASPECT_RATIO;
        final var scene = createScene(sceneSeed, aspectRatio);
        final var covariance = fundamentalMatrixCovariance(scene);
        final var estimator = createSceneEstimator(aspectRatioKnown);

        final var horizontal = new double[SPREAD_TRIALS];
        final var vertical = new double[SPREAD_TRIALS];
        var predictedHorizontal = 0.0;
        var predictedVertical = 0.0;
        for (var seed = 0; seed < SPREAD_TRIALS; seed++) {
            final var random = new Random(seed);
            final var noisy = scene.clone();
            for (var i = 0; i < noisy.length; i++) {
                noisy[i] += NOISE_STANDARD_DEVIATION * random.nextGaussian();
            }
            estimator.setFundamentalMatrix(new FundamentalMatrix(fundamentalMatrixElements(noisy)));
            estimator.setCovariances(List.of(covariance));

            final var intrinsic = estimator.estimate().getIntrinsicParameters();
            final var result = estimator.getIntrinsicParametersCovariance();

            assertNotNull(result);
            assertLayout(result, aspectRatioKnown);
            horizontal[seed] = intrinsic.getHorizontalFocalLength();
            vertical[seed] = intrinsic.getVerticalFocalLength();
            predictedHorizontal += Math.sqrt(result.getElementAt(0, 0)) / SPREAD_TRIALS;
            predictedVertical += Math.sqrt(result.getElementAt(1, 1)) / SPREAD_TRIALS;
        }

        final var horizontalRatio = predictedHorizontal / standardDeviation(horizontal);
        final var verticalRatio = predictedVertical / standardDeviation(vertical);
        assertTrue(horizontalRatio >= MIN_DEVIATION_RATIO && horizontalRatio <= MAX_DEVIATION_RATIO,
                () -> "horizontal ratio: " + horizontalRatio);
        assertTrue(verticalRatio >= MIN_DEVIATION_RATIO && verticalRatio <= MAX_DEVIATION_RATIO,
                () -> "vertical ratio: " + verticalRatio);
    }

    /**
     * With an exact fundamental matrix and a known aspect ratio, the actual focal lengths are estimated for every
     * scene, even if one of Kruppa's equations has another valid root, and whatever the size of the focal lengths is.
     *
     * @param focalLength horizontal focal length of the cameras.
     * @param aspectRatio ratio between vertical and horizontal focal lengths.
     */
    @ParameterizedTest
    @CsvSource({
            SCENE_FOCAL_LENGTH + ", 1.0",
            SCENE_FOCAL_LENGTH + ", " + SCENE_UNKNOWN_ASPECT_RATIO,
            LARGE_FOCAL_LENGTH + ", 1.0",
            LARGE_FOCAL_LENGTH + ", " + SCENE_UNKNOWN_ASPECT_RATIO})
    void estimate_whenAspectRatioIsKnownAndExactMatrix_returnsActualFocalLengths(
            final double focalLength, final double aspectRatio)
            throws AlgebraException, InvalidPairOfCamerasException, LockedException, NotReadyException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException,
            KruppaDualImageOfAbsoluteConicEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        final var estimator = createSceneEstimator(true);
        estimator.setFocalDistanceAspectRatio(aspectRatio);
        final var verticalFocalLength = aspectRatio * focalLength;

        for (var seed = 0; seed < EXACT_SCENES; seed++) {
            final var scene = createScene(seed, aspectRatio);
            setFocalLengths(scene, focalLength, verticalFocalLength);
            estimator.setFundamentalMatrix(new FundamentalMatrix(fundamentalMatrixElements(scene)));

            final var intrinsic = estimator.estimate().getIntrinsicParameters();

            final var message = "scene seed: " + seed;
            assertEquals(focalLength, intrinsic.getHorizontalFocalLength(), FOCAL_LENGTH_RELATIVE_ERROR * focalLength,
                    message);
            assertEquals(verticalFocalLength, intrinsic.getVerticalFocalLength(),
                    FOCAL_LENGTH_RELATIVE_ERROR * verticalFocalLength, message);
        }
    }

    /**
     * With an exact fundamental matrix and an unknown aspect ratio, the actual focal lengths are estimated for every
     * scene, except when other focal lengths having an aspect ratio closer to one satisfy Kruppa's equations too.
     *
     * @param focalLength horizontal focal length of the cameras.
     * @param aspectRatio ratio between vertical and horizontal focal lengths.
     */
    @ParameterizedTest
    @CsvSource({
            SCENE_FOCAL_LENGTH + ", " + SCENE_SMALL_ASPECT_RATIO,
            SCENE_FOCAL_LENGTH + ", 1.0",
            SCENE_FOCAL_LENGTH + ", " + SCENE_UNKNOWN_ASPECT_RATIO,
            LARGE_FOCAL_LENGTH + ", " + SCENE_SMALL_ASPECT_RATIO,
            LARGE_FOCAL_LENGTH + ", 1.0",
            LARGE_FOCAL_LENGTH + ", " + SCENE_UNKNOWN_ASPECT_RATIO})
    void estimate_whenAspectRatioIsUnknownAndExactMatrix_returnsActualOrSquarerFocalLengths(
            final double focalLength, final double aspectRatio)
            throws AlgebraException, InvalidPairOfCamerasException, LockedException, NotReadyException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException,
            KruppaDualImageOfAbsoluteConicEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        final var estimator = createSceneEstimator(false);
        final var verticalFocalLength = aspectRatio * focalLength;

        var numActual = 0;
        for (var seed = 0; seed < EXACT_SCENES; seed++) {
            final var scene = createScene(seed, aspectRatio);
            setFocalLengths(scene, focalLength, verticalFocalLength);
            estimator.setFundamentalMatrix(new FundamentalMatrix(fundamentalMatrixElements(scene)));

            final var intrinsic = estimator.estimate().getIntrinsicParameters();

            final var horizontal = intrinsic.getHorizontalFocalLength();
            final var vertical = intrinsic.getVerticalFocalLength();
            if (Math.abs(horizontal - focalLength) <= FOCAL_LENGTH_RELATIVE_ERROR * focalLength
                    && Math.abs(vertical - verticalFocalLength) <= FOCAL_LENGTH_RELATIVE_ERROR * verticalFocalLength) {
                numActual++;
            } else {
                assertTrue(Math.abs(Math.log(vertical / horizontal)) < Math.abs(Math.log(aspectRatio)),
                        "scene seed: " + seed);
            }
        }

        assertTrue(numActual >= MIN_ACTUAL_SCENES_RATIO * EXACT_SCENES, "actual focal lengths: " + numActual);
    }

    /**
     * With an unknown aspect ratio, the actual focal lengths are also estimated when one of the cameras moves parallel
     * to the image of the other, although Kruppa's equations have fewer solutions then.
     *
     * @param focalLength focal length of the cameras.
     */
    @ParameterizedTest
    @ValueSource(doubles = {SCENE_FOCAL_LENGTH, LARGE_FOCAL_LENGTH})
    void estimate_whenAspectRatioIsUnknownAndMovementParallelToImage_returnsActualFocalLengths(
            final double focalLength)
            throws AlgebraException, InvalidPairOfCamerasException, LockedException, NotReadyException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException,
            KruppaDualImageOfAbsoluteConicEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        final var estimator = createSceneEstimator(false);

        for (var seed = 0; seed < EXACT_SCENES; seed++) {
            final var scene = createScene(seed, 1.0);
            setFocalLengths(scene, focalLength, focalLength);
            // the left camera is not rotated, and both centers have the same depth
            Arrays.fill(scene, ROTATION_POSITION, CENTER_POSITION, 0.0);
            scene[CAMERA_PARAMETERS + CAMERA_PARAMETERS - 1] = scene[CAMERA_PARAMETERS - 1];
            estimator.setFundamentalMatrix(new FundamentalMatrix(fundamentalMatrixElements(scene)));

            final var intrinsic = estimator.estimate().getIntrinsicParameters();

            final var message = "scene seed: " + seed;
            assertEquals(focalLength, intrinsic.getHorizontalFocalLength(), FOCAL_LENGTH_RELATIVE_ERROR * focalLength,
                    message);
            assertEquals(focalLength, intrinsic.getVerticalFocalLength(), FOCAL_LENGTH_RELATIVE_ERROR * focalLength,
                    message);
        }
    }

    /**
     * When the optical axes of the cameras are on the same plane, which contains the horizontal axes of the images,
     * infinitely many focal lengths satisfy Kruppa's equations if the aspect ratio is unknown, so that none is
     * estimated.
     *
     * @param focalLength focal length of the cameras.
     */
    @ParameterizedTest
    @ValueSource(doubles = {SCENE_FOCAL_LENGTH, LARGE_FOCAL_LENGTH})
    void estimate_whenAspectRatioIsUnknownAndCoplanarAxes_throwsException(final double focalLength)
            throws AlgebraException, InvalidPairOfCamerasException, LockedException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException {
        final var estimator = createSceneEstimator(false);

        for (var seed = 0; seed < EXACT_SCENES; seed++) {
            final var scene = createScene(seed, 1.0);
            setFocalLengths(scene, focalLength, focalLength);
            for (var offset = 0; offset < scene.length; offset += CAMERA_PARAMETERS) {
                // only keep the rotation around the vertical axis, and the center on the horizontal plane
                scene[offset + ROTATION_POSITION] = 0.0;
                scene[offset + ROTATION_POSITION + 2] = 0.0;
                scene[offset + CENTER_POSITION + 1] = 0.0;
            }
            estimator.setFundamentalMatrix(new FundamentalMatrix(fundamentalMatrixElements(scene)));

            assertThrows(KruppaDualImageOfAbsoluteConicEstimatorException.class, estimator::estimate,
                    "scene seed: " + seed);
        }
    }

    /**
     * Any focal length satisfies Kruppa's equations when the cameras only differ in a translation, so that none is
     * estimated.
     *
     * @param focalLength      focal length of the cameras.
     * @param aspectRatioKnown true if the aspect ratio is known.
     */
    @ParameterizedTest
    @CsvSource({
            SCENE_FOCAL_LENGTH + ", true",
            SCENE_FOCAL_LENGTH + ", false",
            LARGE_FOCAL_LENGTH + ", true",
            LARGE_FOCAL_LENGTH + ", false"})
    void estimate_whenCamerasOnlyTranslate_throwsException(final double focalLength, final boolean aspectRatioKnown)
            throws AlgebraException, InvalidPairOfCamerasException, LockedException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException {
        final var estimator = createSceneEstimator(aspectRatioKnown);

        for (var seed = 0; seed < EXACT_SCENES; seed++) {
            final var scene = createScene(seed, 1.0);
            setFocalLengths(scene, focalLength, focalLength);
            System.arraycopy(scene, ROTATION_POSITION, scene, CAMERA_PARAMETERS + ROTATION_POSITION,
                    CENTER_POSITION - ROTATION_POSITION);
            estimator.setFundamentalMatrix(new FundamentalMatrix(fundamentalMatrixElements(scene)));

            assertThrows(KruppaDualImageOfAbsoluteConicEstimatorException.class, estimator::estimate,
                    "scene seed: " + seed);
        }
    }

    /**
     * Without a covariance of the fundamental matrix, either because none is given or because it is unknown, no
     * covariance of the intrinsic parameters is computed.
     */
    @Test
    void estimate_whenNoInputCovariances_returnsNoCovariance() throws AlgebraException,
            InvalidPairOfCamerasException, LockedException, NotReadyException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException,
            KruppaDualImageOfAbsoluteConicEstimatorException {
        final var estimator = createSceneEstimator(true);
        estimator.setFundamentalMatrix(new FundamentalMatrix(
                fundamentalMatrixElements(createScene(KNOWN_ASPECT_RATIO_SCENE_SEED, 1.0))));

        estimator.estimate();

        assertNull(estimator.getCovariances());
        assertNull(estimator.getIntrinsicParametersCovariance());

        estimator.setCovariances(Collections.singletonList(null));
        estimator.estimate();

        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * Providing a covariance neither changes the estimated DIAC nor modifies the fundamental matrix.
     */
    @Test
    void estimate_whenInputCovariances_keepsEstimateAndFundamentalMatrix() throws AlgebraException,
            InvalidPairOfCamerasException, LockedException, NotReadyException,
            com.irurueta.geometry.NotAvailableException, InvalidFundamentalMatrixException,
            KruppaDualImageOfAbsoluteConicEstimatorException {
        final var elements = fundamentalMatrixElements(createScene(KNOWN_ASPECT_RATIO_SCENE_SEED, 1.0));
        elements.multiplyByScalar(SCENE_FOCAL_LENGTH);
        final var fundamentalMatrix = new FundamentalMatrix(elements);
        final var estimator = createSceneEstimator(true);
        estimator.setFundamentalMatrix(fundamentalMatrix);
        final var expected = estimator.estimate().asMatrix();

        estimator.setCovariances(List.of(isotropicCovariance()));
        final var result = estimator.estimate().asMatrix();

        assertNotNull(estimator.getIntrinsicParametersCovariance());
        assertTrue(result.equals(expected, 0.0));
        assertTrue(fundamentalMatrix.getInternalMatrix().equals(elements, 0.0));
    }

    /**
     * A failed estimation discards the covariance of the previous one.
     */
    @Test
    void estimate_whenEstimationFails_clearsCovariance() throws AlgebraException, InvalidPairOfCamerasException,
            LockedException, NotReadyException, com.irurueta.geometry.NotAvailableException,
            InvalidFundamentalMatrixException, KruppaDualImageOfAbsoluteConicEstimatorException {
        final var estimator = createSceneEstimator(true);
        estimator.setFundamentalMatrix(new FundamentalMatrix(
                fundamentalMatrixElements(createScene(KNOWN_ASPECT_RATIO_SCENE_SEED, 1.0))));
        estimator.setCovariances(List.of(isotropicCovariance()));
        estimator.estimate();
        assertNotNull(estimator.getIntrinsicParametersCovariance());

        estimator.setFundamentalMatrix(new FundamentalMatrix());

        assertThrows(KruppaDualImageOfAbsoluteConicEstimatorException.class, estimator::estimate);
        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /**
     * A 9 x 9 covariance can be set.
     */
    @Test
    void setCovariances_whenValid_updatesValue() throws AlgebraException, LockedException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();
        final var covariances = List.of(isotropicCovariance());

        estimator.setCovariances(covariances);

        assertSame(covariances, estimator.getCovariances());
    }

    /**
     * A covariance which is not 9 x 9, or a list not containing exactly one element, is rejected.
     */
    @Test
    void setCovariances_whenWrongSize_throwsIllegalArgumentException() throws AlgebraException {
        final var estimator = new KruppaDualImageOfAbsoluteConicEstimator();
        final var wrong = List.of(new Matrix(WRONG_SIZE, WRONG_SIZE));
        final var two = Arrays.asList(isotropicCovariance(), isotropicCovariance());
        final var empty = List.<Matrix>of();

        assertThrows(IllegalArgumentException.class, () -> estimator.setCovariances(wrong));
        assertThrows(IllegalArgumentException.class, () -> estimator.setCovariances(two));
        assertThrows(IllegalArgumentException.class, () -> estimator.setCovariances(empty));
        assertNull(estimator.getCovariances());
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
        assertThrows(LockedException.class, () -> estimator.setCovariances(null));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.estimate(null));
    }

    /**
     * Creates the parameters of a pair of cameras sharing their intrinsic parameters.
     *
     * @param seed        seed of the poses of the cameras.
     * @param aspectRatio ratio between vertical and horizontal focal lengths.
     * @return the parameters of the left camera followed by the ones of the right camera.
     */
    private static double[] createScene(final long seed, final double aspectRatio) {
        final var random = new Random(seed);
        final var result = new double[2 * CAMERA_PARAMETERS];
        for (var offset = 0; offset < result.length; offset += CAMERA_PARAMETERS) {
            result[offset] = SCENE_FOCAL_LENGTH;
            result[offset + 1] = aspectRatio * SCENE_FOCAL_LENGTH;
            result[offset + 2] = SCENE_PRINCIPAL_POINT_X;
            result[offset + 3] = SCENE_PRINCIPAL_POINT_Y;
            for (var i = ROTATION_POSITION; i < CENTER_POSITION; i++) {
                result[offset + i] = Math.toRadians(SCENE_MAX_ANGLE_DEGREES * (2.0 * random.nextDouble() - 1.0));
            }
            for (var i = CENTER_POSITION; i < CAMERA_PARAMETERS; i++) {
                result[offset + i] = SCENE_MAX_CENTER_COORDINATE * (2.0 * random.nextDouble() - 1.0);
            }
        }
        return result;
    }

    /**
     * Sets the focal lengths of both cameras of a scene.
     *
     * @param scene      parameters of the cameras.
     * @param horizontal horizontal focal length.
     * @param vertical   vertical focal length.
     */
    private static void setFocalLengths(final double[] scene, final double horizontal, final double vertical) {
        for (var offset = 0; offset < scene.length; offset += CAMERA_PARAMETERS) {
            scene[offset] = horizontal;
            scene[offset + 1] = vertical;
        }
    }

    /**
     * Creates one of the cameras of a scene.
     *
     * @param scene  parameters of the cameras.
     * @param offset position of the first parameter of the camera.
     * @return the camera.
     */
    private static PinholeCamera createCamera(final double[] scene, final int offset) {
        final var intrinsic = new PinholeCameraIntrinsicParameters(scene[offset], scene[offset + 1],
                scene[offset + 2], scene[offset + 3], 0.0);
        final var rotation = new Quaternion(scene[offset + ROTATION_POSITION], scene[offset + ROTATION_POSITION + 1],
                scene[offset + ROTATION_POSITION + 2]);
        final var center = new InhomogeneousPoint3D(scene[offset + CENTER_POSITION],
                scene[offset + CENTER_POSITION + 1], scene[offset + CENTER_POSITION + 2]);
        return new PinholeCamera(intrinsic, rotation, center);
    }

    /**
     * Computes the unit norm fundamental matrix of the cameras of a scene.
     *
     * @param scene parameters of the cameras.
     * @return the internal matrix of the fundamental matrix.
     */
    private static Matrix fundamentalMatrixElements(final double[] scene) throws AlgebraException,
            InvalidPairOfCamerasException, com.irurueta.geometry.NotAvailableException {
        final var result = new FundamentalMatrix(createCamera(scene, 0), createCamera(scene, CAMERA_PARAMETERS))
                .getInternalMatrix();
        result.multiplyByScalar(1.0 / Utils.normF(result));
        return result;
    }

    /**
     * Computes numerically the covariance of the elements, in row order, of the fundamental matrix of a scene whose
     * camera parameters are noisy.
     *
     * @param scene parameters of the cameras.
     * @return a 9 x 9 matrix.
     */
    private static Matrix fundamentalMatrixCovariance(final double[] scene) throws AlgebraException,
            InvalidPairOfCamerasException, com.irurueta.geometry.NotAvailableException {
        final var jacobian = new Matrix(ELEMENTS, scene.length);
        for (var column = 0; column < scene.length; column++) {
            final var forward = scene.clone();
            forward[column] += DIFFERENCE_STEP;
            final var backward = scene.clone();
            backward[column] -= DIFFERENCE_STEP;
            final var next = fundamentalMatrixElements(forward).toArray(false);
            final var previous = fundamentalMatrixElements(backward).toArray(false);
            for (var row = 0; row < ELEMENTS; row++) {
                jacobian.setElementAt(row, column, (next[row] - previous[row]) / (2.0 * DIFFERENCE_STEP));
            }
        }

        final var result = jacobian.multiplyAndReturnNew(jacobian.transposeAndReturnNew());
        result.multiplyByScalar(NOISE_STANDARD_DEVIATION * NOISE_STANDARD_DEVIATION);
        return result;
    }

    /**
     * Creates a covariance of independent elements of equal variance.
     *
     * @return a 9 x 9 matrix.
     */
    private static Matrix isotropicCovariance() throws AlgebraException {
        final var result = Matrix.identity(ELEMENTS, ELEMENTS);
        result.multiplyByScalar(ELEMENT_VARIANCE);
        return result;
    }

    /**
     * Creates an estimator for the scene used to check covariances.
     *
     * @param aspectRatioKnown true if the aspect ratio, equal to one, is known.
     * @return the estimator.
     */
    private static KruppaDualImageOfAbsoluteConicEstimator createSceneEstimator(final boolean aspectRatioKnown)
            throws LockedException {
        final var result = new KruppaDualImageOfAbsoluteConicEstimator();
        result.setPrincipalPointX(SCENE_PRINCIPAL_POINT_X);
        result.setPrincipalPointY(SCENE_PRINCIPAL_POINT_Y);
        result.setFocalDistanceAspectRatioKnown(aspectRatioKnown);
        return result;
    }

    /**
     * Asserts that principal point and skewness have zero covariance, and that focal lengths are tied when the
     * aspect ratio (equal to one) is known.
     *
     * @param covariance       covariance of the intrinsic parameters.
     * @param aspectRatioKnown true if the aspect ratio is known.
     */
    private static void assertLayout(final Matrix covariance, final boolean aspectRatioKnown) {
        assertEquals(PARAMETERS, covariance.getRows());
        assertEquals(PARAMETERS, covariance.getColumns());
        for (var i = 2; i < PARAMETERS; i++) {
            for (var j = 0; j < PARAMETERS; j++) {
                assertEquals(0.0, covariance.getElementAt(i, j), 0.0);
                assertEquals(0.0, covariance.getElementAt(j, i), 0.0);
            }
        }
        if (aspectRatioKnown) {
            final var variance = covariance.getElementAt(0, 0);
            assertEquals(variance, covariance.getElementAt(1, 1), RELATIVE_ERROR * variance);
            assertEquals(variance, covariance.getElementAt(0, 1), RELATIVE_ERROR * variance);
        }
    }

    /**
     * Computes the sample standard deviation of some values.
     *
     * @param values values.
     * @return their standard deviation.
     */
    private static double standardDeviation(final double[] values) {
        final var mean = Arrays.stream(values).average().orElseThrow();
        final var sum = Arrays.stream(values).map(value -> (value - mean) * (value - mean)).sum();
        return Math.sqrt(sum / (values.length - 1));
    }
}
