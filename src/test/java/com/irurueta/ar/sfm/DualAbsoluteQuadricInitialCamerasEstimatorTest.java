/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.sfm;

import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.lenient;

/**
 * Tests {@link DualAbsoluteQuadricInitialCamerasEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class DualAbsoluteQuadricInitialCamerasEstimatorTest {

    /**
     * Minimum random point coordinate.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /**
     * Maximum random point coordinate.
     */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 1.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 100.0;

    /**
     * Minimum random camera rotation, in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -30.0;

    /**
     * Maximum random camera rotation, in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 30.0;

    /**
     * Minimum random separation between cameras.
     */
    private static final double MIN_CAMERA_SEPARATION = 5.0;

    /**
     * Maximum random separation between cameras.
     */
    private static final double MAX_CAMERA_SEPARATION = 10.0;

    /**
     * Tolerance of numerical comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Relaxed tolerance of numerical comparisons.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-5;

    /**
     * Number of attempts of the estimation tests.
     */
    private static final int TIMES = 50;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private InitialCamerasEstimatorListener listener;

    /**
     * The empty constructor sets default values.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator();

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertFalse(estimator.isReady());
    }

    /**
     * The constructor keeps the fundamental matrix.
     */
    @Test
    void constructor_whenFundamentalMatrixIsGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator(fundamentalMatrix);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertTrue(estimator.isReady());
    }

    /**
     * The constructor keeps the listener.
     */
    @Test
    void constructor_whenListenerIsGiven_setsExpectedValues() {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator(listener);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertFalse(estimator.isReady());
    }

    /**
     * The constructor keeps the fundamental matrix and the listener.
     */
    @Test
    void constructor_whenFundamentalMatrixAndListenerAreGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator(fundamentalMatrix, listener);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertTrue(estimator.isReady());
    }

    /**
     * There is no fundamental matrix by default.
     */
    @Test
    void getFundamentalMatrix_whenDefault_returnsNull() {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator();

        assertNull(estimator.getFundamentalMatrix());
    }

    /**
     * Setting a fundamental matrix keeps it.
     */
    @Test
    void setFundamentalMatrix_whenValid_updatesValue() throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator();

        final var fundamentalMatrix = new FundamentalMatrix();
        estimator.setFundamentalMatrix(fundamentalMatrix);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
    }

    /**
     * There is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Setting a listener keeps it.
     */
    @Test
    void setListener_whenValid_updatesValue() {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * The aspect ratio is one by default.
     */
    @Test
    void getAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator();

        assertEquals(1.0, estimator.getAspectRatio(), 0.0);
    }

    /**
     * Setting the aspect ratio keeps it.
     */
    @Test
    void setAspectRatio_whenValid_updatesValue() throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator();

        estimator.setAspectRatio(-1.0);

        assertEquals(-1.0, estimator.getAspectRatio(), 0.0);
    }

    /**
     * Initial cameras are estimated while the listener observes a locked instance.
     */
    @Test
    void estimate_whenValidFundamentalMatrix_estimatesCameras() throws InvalidPairOfCamerasException, LockedException,
            NotReadyException,
            InitialCamerasEstimationFailedException, CameraException, NotAvailableException,
            InvalidFundamentalMatrixException {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onFinish(any(), any(), any());
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onFail(any(), any());

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var aspectRatio = 1.0;
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // generate initial cameras from fundamental matrix
            final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator(fundamentalMatrix, listener);
            estimator.setAspectRatio(aspectRatio);

            assertTrue(estimator.isReady());
            assertNull(estimator.getEstimatedLeftCamera());
            assertNull(estimator.getEstimatedRightCamera());

            estimator.estimate();

            final var camera1b = estimator.getEstimatedLeftCamera();
            final var camera2b = estimator.getEstimatedRightCamera();

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            if (Math.abs(intrinsic1b.getHorizontalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic1b.getHorizontalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getVerticalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic1b.getVerticalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getSkewness()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getSkewness(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getHorizontalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getVerticalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            if (Math.abs(intrinsic2b.getHorizontalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic2b.getHorizontalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getVerticalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic2b.getVerticalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getSkewness()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getSkewness(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getHorizontalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getVerticalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            assertNotNull(rotation1b);
            assertNotNull(rotation2b);
            assertNotNull(center1b);
            assertNotNull(center2b);

            // check that estimated cameras generate the same input fundamental
            // matrix
            final var fundamentalMatrixB = new FundamentalMatrix(camera1b, camera2b);

            // compare fundamental matrices by checking generated epipolar
            // geometry
            fundamentalMatrix.normalize();
            fundamentalMatrixB.normalize();

            final var epipole1 = camera1.project(center2);
            final var epipole2 = camera2.project(center1);

            fundamentalMatrix.computeEpipoles();
            fundamentalMatrixB.computeEpipoles();

            final var epipole1a = fundamentalMatrix.getLeftEpipole();
            final var epipole2a = fundamentalMatrix.getRightEpipole();

            final var epipole1b = fundamentalMatrixB.getLeftEpipole();
            final var epipole2b = fundamentalMatrixB.getRightEpipole();

            if (epipole1.distanceTo(epipole1a) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            if (epipole2.distanceTo(epipole2a) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole2.distanceTo(epipole2a), LARGE_ABSOLUTE_ERROR);

            if (epipole1.distanceTo(epipole1b) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            if (epipole2.distanceTo(epipole2b) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate random 3D points
            final var point3Da = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var point3Db = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

            // project 3D points with each pair of cameras
            final var point2D1a = camera1.project(point3Da);
            final var point2D2a = camera2.project(point3Da);

            final var point2D1b = camera1b.project(point3Db);
            final var point2D2b = camera2b.project(point3Db);

            // obtain epipolar lines
            final var line1a = fundamentalMatrix.getLeftEpipolarLine(point2D2a);
            final var line2a = fundamentalMatrix.getRightEpipolarLine(point2D1a);

            final var line1b = fundamentalMatrixB.getLeftEpipolarLine(point2D2b);
            final var line2b = fundamentalMatrixB.getRightEpipolarLine(point2D1b);

            // check that points lie on their corresponding epipolar lines
            if (!line1a.isLocus(point2D1a, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(line1a.isLocus(point2D1a, ABSOLUTE_ERROR));
            if (!line2a.isLocus(point2D2a, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(line2a.isLocus(point2D2a, ABSOLUTE_ERROR));

            if (!line1b.isLocus(point2D1b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(line1b.isLocus(point2D1b, ABSOLUTE_ERROR));
            if (!line2b.isLocus(point2D2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(line2b.isLocus(point2D2b, ABSOLUTE_ERROR));

            // back-project epipolar lines for each pair of cameras and check that
            // each pair of lines correspond to the same epipolar plane
            final var epipolarPlane1a = camera1.backProject(line1a);
            final var epipolarPlane2a = camera2.backProject(line2a);

            final var epipolarPlane1b = camera1b.backProject(line1b);
            final var epipolarPlane2b = camera2b.backProject(line2b);

            if (!epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
            if (!epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

            // check that 3D point and both camera centers for each pair of
            // cameras belong to their corresponding epipolar plane
            if (!epipolarPlane1a.isLocus(point3Da, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1a.isLocus(point3Da, ABSOLUTE_ERROR));
            if (!epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
            if (!epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

            if (!epipolarPlane2a.isLocus(point3Da, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane2a.isLocus(point3Da, ABSOLUTE_ERROR));
            if (!epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
            if (!epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

            if (!epipolarPlane1b.isLocus(point3Db, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1b.isLocus(point3Db, ABSOLUTE_ERROR));
            if (!epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
            if (!epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

            if (!epipolarPlane2b.isLocus(point3Db, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane2b.isLocus(point3Db, ABSOLUTE_ERROR));
            if (!epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
            if (!epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Cameras generated with the default aspect ratio reproduce the input epipolar geometry.
     */
    @Test
    void generateInitialMetricCamerasUsingDAQ_whenDefaultAspectRatio_estimatesCameras()
            throws InvalidPairOfCamerasException,
            InitialCamerasEstimationFailedException, CameraException, NotAvailableException, NotReadyException,
            InvalidFundamentalMatrixException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // generate initial cameras from fundamental matrix
            final var camera1b = new PinholeCamera();
            final var camera2b = new PinholeCamera();
            DualAbsoluteQuadricInitialCamerasEstimator.generateInitialMetricCamerasUsingDAQ(fundamentalMatrix, camera1b,
                    camera2b);

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            if (Math.abs(intrinsic1b.getHorizontalFocalLength() - focalLength) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic1b.getHorizontalFocalLength(), focalLength, LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getVerticalFocalLength() - focalLength) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic1b.getVerticalFocalLength(), focalLength, LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getSkewness()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getSkewness(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getHorizontalPrincipalPoint()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getVerticalPrincipalPoint()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), LARGE_ABSOLUTE_ERROR);

            if (Math.abs(intrinsic2b.getHorizontalFocalLength() - focalLength) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic2b.getHorizontalFocalLength(), focalLength, LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getVerticalFocalLength() - focalLength) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic2b.getVerticalFocalLength(), focalLength, LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getSkewness()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getSkewness(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getHorizontalPrincipalPoint()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), LARGE_ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getVerticalPrincipalPoint()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), LARGE_ABSOLUTE_ERROR);

            assertNotNull(rotation1b);
            assertNotNull(rotation2b);
            assertNotNull(center1b);
            assertNotNull(center2b);

            // check that estimated cameras generate the same input fundamental
            // matrix
            final var fundamentalMatrixB = new FundamentalMatrix(camera1b, camera2b);

            // compare fundamental matrices by checking generated epipolar
            // geometry
            fundamentalMatrix.normalize();
            fundamentalMatrixB.normalize();

            final var epipole1 = camera1.project(center2);
            final var epipole2 = camera2.project(center1);

            fundamentalMatrix.computeEpipoles();
            fundamentalMatrixB.computeEpipoles();

            final var epipole1a = fundamentalMatrix.getLeftEpipole();
            final var epipole2a = fundamentalMatrix.getRightEpipole();

            final var epipole1b = fundamentalMatrixB.getLeftEpipole();
            final var epipole2b = fundamentalMatrixB.getRightEpipole();

            if (epipole1.distanceTo(epipole1a) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            if (epipole2.distanceTo(epipole2a) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole2.distanceTo(epipole2a), LARGE_ABSOLUTE_ERROR);

            if (epipole1.distanceTo(epipole1b) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            if (epipole2.distanceTo(epipole2b) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate random 3D points
            final var point3Da = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var point3Db = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

            // project 3D points with each pair of cameras
            final var point2D1a = camera1.project(point3Da);
            final var point2D2a = camera2.project(point3Da);

            final var point2D1b = camera1b.project(point3Db);
            final var point2D2b = camera2b.project(point3Db);

            // obtain epipolar lines
            final var line1a = fundamentalMatrix.getLeftEpipolarLine(point2D2a);
            final var line2a = fundamentalMatrix.getRightEpipolarLine(point2D1a);

            final var line1b = fundamentalMatrixB.getLeftEpipolarLine(point2D2b);
            final var line2b = fundamentalMatrixB.getRightEpipolarLine(point2D1b);

            // check that points lie on their corresponding epipolar lines
            assertTrue(line1a.isLocus(point2D1a, ABSOLUTE_ERROR));
            assertTrue(line2a.isLocus(point2D2a, ABSOLUTE_ERROR));

            assertTrue(line1b.isLocus(point2D1b, ABSOLUTE_ERROR));
            assertTrue(line2b.isLocus(point2D2b, ABSOLUTE_ERROR));

            // back-project epipolar lines for each pair of cameras and check that
            // each pair of lines correspond to the same epipolar plane
            final var epipolarPlane1a = camera1.backProject(line1a);
            final var epipolarPlane2a = camera2.backProject(line2a);

            final var epipolarPlane1b = camera1b.backProject(line1b);
            final var epipolarPlane2b = camera2b.backProject(line2b);

            assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

            // check that 3D point and both camera centers for each pair of
            // cameras belong to their corresponding epipolar plane
            assertTrue(epipolarPlane1a.isLocus(point3Da, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane2a.isLocus(point3Da, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane1b.isLocus(point3Db, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane2b.isLocus(point3Db, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Cameras generated with a given aspect ratio reproduce the input epipolar geometry.
     */
    @Test
    void generateInitialMetricCamerasUsingDAQ_whenAspectRatioIsGiven_estimatesCameras()
            throws InvalidPairOfCamerasException,
            InitialCamerasEstimationFailedException, CameraException, NotAvailableException, NotReadyException,
            InvalidFundamentalMatrixException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var aspectRatio = 1.0;
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // generate initial cameras from fundamental matrix
            final var camera1b = new PinholeCamera();
            final var camera2b = new PinholeCamera();
            DualAbsoluteQuadricInitialCamerasEstimator.generateInitialMetricCamerasUsingDAQ(fundamentalMatrix,
                    aspectRatio, camera1b, camera2b);

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            if (Math.abs(intrinsic1b.getHorizontalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic1b.getHorizontalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getVerticalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic1b.getVerticalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getSkewness()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getSkewness(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getHorizontalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic1b.getVerticalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            if (Math.abs(intrinsic2b.getHorizontalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic2b.getHorizontalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getVerticalFocalLength() - focalLength) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(intrinsic2b.getVerticalFocalLength(), focalLength, ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getSkewness()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getSkewness(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getHorizontalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            if (Math.abs(intrinsic2b.getVerticalPrincipalPoint()) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            assertNotNull(rotation1b);
            assertNotNull(rotation2b);
            assertNotNull(center1b);
            assertNotNull(center2b);

            // check that estimated cameras generate the same input fundamental
            // matrix
            final var fundamentalMatrixB = new FundamentalMatrix(camera1b, camera2b);

            // compare fundamental matrices by checking generated epipolar
            // geometry
            fundamentalMatrix.normalize();
            fundamentalMatrixB.normalize();

            final var epipole1 = camera1.project(center2);
            final var epipole2 = camera2.project(center1);

            fundamentalMatrix.computeEpipoles();
            fundamentalMatrixB.computeEpipoles();

            final var epipole1a = fundamentalMatrix.getLeftEpipole();
            final var epipole2a = fundamentalMatrix.getRightEpipole();

            final var epipole1b = fundamentalMatrixB.getLeftEpipole();
            final var epipole2b = fundamentalMatrixB.getRightEpipole();

            if (epipole1.distanceTo(epipole1a) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            if (epipole2.distanceTo(epipole2a) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole2.distanceTo(epipole2a), LARGE_ABSOLUTE_ERROR);

            if (epipole1.distanceTo(epipole1b) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            if (epipole2.distanceTo(epipole2b) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate random 3D points
            final var point3Da = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var point3Db = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

            // project 3D points with each pair of cameras
            final var point2D1a = camera1.project(point3Da);
            final var point2D2a = camera2.project(point3Da);

            final var point2D1b = camera1b.project(point3Db);
            final var point2D2b = camera2b.project(point3Db);

            // obtain epipolar lines
            final var line1a = fundamentalMatrix.getLeftEpipolarLine(point2D2a);
            final var line2a = fundamentalMatrix.getRightEpipolarLine(point2D1a);

            final var line1b = fundamentalMatrixB.getLeftEpipolarLine(point2D2b);
            final var line2b = fundamentalMatrixB.getRightEpipolarLine(point2D1b);

            // check that points lie on their corresponding epipolar lines
            assertTrue(line1a.isLocus(point2D1a, ABSOLUTE_ERROR));
            assertTrue(line2a.isLocus(point2D2a, ABSOLUTE_ERROR));

            assertTrue(line1b.isLocus(point2D1b, ABSOLUTE_ERROR));
            assertTrue(line2b.isLocus(point2D2b, ABSOLUTE_ERROR));

            // back-project epipolar lines for each pair of cameras and check that
            // each pair of lines correspond to the same epipolar plane
            final var epipolarPlane1a = camera1.backProject(line1a);
            final var epipolarPlane2a = camera2.backProject(line2a);

            final var epipolarPlane1b = camera1b.backProject(line1b);
            final var epipolarPlane2b = camera2b.backProject(line2b);

            assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

            // check that 3D point and both camera centers for each pair of
            // cameras belong to their corresponding epipolar plane
            assertTrue(epipolarPlane1a.isLocus(point3Da, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane2a.isLocus(point3Da, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane1b.isLocus(point3Db, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane2b.isLocus(point3Db, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));

            numValid++;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the estimator is locked and rejects any change.
     *
     * @param initialCamerasEstimator estimator running an estimation.
     */
    private static void assertLocked(final InitialCamerasEstimator initialCamerasEstimator) {
        final var estimator = (DualAbsoluteQuadricInitialCamerasEstimator) initialCamerasEstimator;
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, estimator::estimate);
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, () -> estimator.setAspectRatio(-1.0));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class,
                () -> estimator.setFundamentalMatrix(null));
    }
}
