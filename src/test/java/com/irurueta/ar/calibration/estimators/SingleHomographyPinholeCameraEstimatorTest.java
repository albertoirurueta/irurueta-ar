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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.refiners.HomogeneousRightEpipoleRefiner;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.ProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;

/**
 * Unit tests for {@link SingleHomographyPinholeCameraEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class SingleHomographyPinholeCameraEstimatorTest {

    /**
     * Minimum random point coordinate.
     */
    private static final double MIN_RANDOM_VALUE = -1500.0;

    /**
     * Maximum random point coordinate.
     */
    private static final double MAX_RANDOM_VALUE = 1500.0;

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 750.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 1500.0;

    /**
     * Minimum random rotation angle in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -30.0;

    /**
     * Maximum random rotation angle in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = -15.0;

    /**
     * Minimum random separation between cameras.
     */
    private static final double MIN_CAMERA_SEPARATION = 500.0;

    /**
     * Maximum random separation between cameras.
     */
    private static final double MAX_CAMERA_SEPARATION = 1000.0;

    /**
     * Minimum random number of points.
     */
    private static final int MIN_NUM_POINTS = 25;

    /**
     * Maximum random number of points.
     */
    private static final int MAX_NUM_POINTS = 50;

    /**
     * Maximum number of attempts of the estimation test.
     */
    private static final int TIMES = 50;

    /**
     * Maximum number of attempts to find a point in front of both cameras.
     */
    private static final int MAX_TRIES = 5000;

    /**
     * Tolerance for accurate comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance for fundamental matrix comparisons.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-3;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private SingleHomographyPinholeCameraEstimatorListener listener;

    /**
     * Checks the default values of the empty constructor.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new SingleHomographyPinholeCameraEstimator();

        assertEquals(SingleHomographyPinholeCameraEstimator.DEFAULT_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertNull(estimator.getHomography());
        assertFalse(estimator.isReady());
        assertNull(estimator.getListener());
    }

    /**
     * Checks the constructor receiving a listener.
     */
    @Test
    void constructor_whenListener_setsListener() {
        final var estimator = new SingleHomographyPinholeCameraEstimator(listener);

        assertEquals(SingleHomographyPinholeCameraEstimator.DEFAULT_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertNull(estimator.getHomography());
        assertFalse(estimator.isReady());
        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks the constructor receiving a homography.
     */
    @Test
    void constructor_whenHomography_setsHomography() {
        final var homography = new ProjectiveTransformation2D();
        final var estimator = new SingleHomographyPinholeCameraEstimator(homography);

        assertEquals(SingleHomographyPinholeCameraEstimator.DEFAULT_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertSame(homography, estimator.getHomography());
        assertTrue(estimator.isReady());
        assertNull(estimator.getListener());
    }

    /**
     * Checks the constructor receiving a homography and a listener.
     */
    @Test
    void constructor_whenHomographyAndListener_setsBoth() {
        final var homography = new ProjectiveTransformation2D();
        final var estimator = new SingleHomographyPinholeCameraEstimator(homography, listener);

        assertEquals(SingleHomographyPinholeCameraEstimator.DEFAULT_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertSame(homography, estimator.getHomography());
        assertTrue(estimator.isReady());
        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks the default focal distance aspect ratio.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new SingleHomographyPinholeCameraEstimator();

        assertEquals(SingleHomographyPinholeCameraEstimator.DEFAULT_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that the focal distance aspect ratio can be set to a negative value.
     */
    @Test
    void setFocalDistanceAspectRatio_whenNegative_updatesValue() throws LockedException {
        final var estimator = new SingleHomographyPinholeCameraEstimator();

        estimator.setFocalDistanceAspectRatio(-SingleHomographyPinholeCameraEstimator.DEFAULT_ASPECT_RATIO);

        assertEquals(-SingleHomographyPinholeCameraEstimator.DEFAULT_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that there is no homography by default.
     */
    @Test
    void getHomography_whenDefault_returnsNullAndIsNotReady() {
        final var estimator = new SingleHomographyPinholeCameraEstimator();

        assertNull(estimator.getHomography());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that setting a homography makes the estimator ready.
     */
    @Test
    void setHomography_whenValid_updatesValueAndBecomesReady() throws LockedException {
        final var estimator = new SingleHomographyPinholeCameraEstimator();

        final var homography = new ProjectiveTransformation2D();
        estimator.setHomography(homography);

        assertSame(estimator.getHomography(), homography);
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new SingleHomographyPinholeCameraEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new SingleHomographyPinholeCameraEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks that a camera is estimated from a single homography, refining the resulting epipolar geometry.
     */
    @Test
    void estimate_whenHomographyOfCoplanarPoints_estimatesCamera() throws AlgebraException, GeometryException {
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
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var aspectRatio = 1.0;
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and in a plane
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                        break;
                    }
                    numTry++;
                } while (!front1 || !front2);

                // at this point 3D point is in front of both cameras

                // project 3D point into both cameras
                final var projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                final var projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            // estimate homography
            final var homographyEstimator = ProjectiveTransformation2DRobustEstimator.createFromPoints(projectedPoints1,
                    projectedPoints2, RobustEstimatorMethod.LMEDS);

            final Transformation2D homography;
            try {
                homography = homographyEstimator.estimate();
            } catch (final RobustEstimatorException e) {
                continue;
            }

            final var estimator = new SingleHomographyPinholeCameraEstimator(homography, listener);

            clearInvocations(listener);
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());

            final PinholeCamera camera;
            try {
                camera = estimator.estimate();
            } catch (final SingleHomographyPinholeCameraEstimatorException e) {
                continue;
            }

            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);

            camera.decompose();

            final var estimatedIntrinsic = camera.getIntrinsicParameters();
            final var estimatedRotation = camera.getCameraRotation();
            final var estimatedCenter = camera.getCameraCenter();

            final var estimatedCamera1 = new PinholeCamera(estimatedIntrinsic, new MatrixRotation3D(),
                    new InhomogeneousPoint3D());
            final var estimatedCamera2 = new PinholeCamera(estimatedIntrinsic, estimatedRotation, estimatedCenter);

            final var estimatedFundamentalMatrix = new FundamentalMatrix(estimatedCamera1, estimatedCamera2);

            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.normalize();

            final var inliers = new BitSet();
            inliers.set(0, numPoints);
            final var residuals = new double[numPoints];
            Arrays.fill(residuals, 1.0);

            estimatedFundamentalMatrix.computeEpipoles();
            final var estimatedEpipoleRight = estimatedFundamentalMatrix.getRightEpipole();
            final var refiner = new HomogeneousRightEpipoleRefiner(estimatedEpipoleRight, true, inliers,
                    residuals, numPoints, projectedPoints1, projectedPoints2, 1.0, homography);

            final var refinedEpipole = new HomogeneousPoint2D();
            refiner.refine(refinedEpipole);

            final var refinedFundamentalMatrix = new FundamentalMatrix();
            HomogeneousRightEpipoleRefiner.computeFundamentalMatrix(homography, refinedEpipole,
                    refinedFundamentalMatrix);

            refinedFundamentalMatrix.normalize();

            if (!fundamentalMatrix.getInternalMatrix().equals(refinedFundamentalMatrix.getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR) && !fundamentalMatrix.getInternalMatrix().
                    multiplyByScalarAndReturnNew(-1.0).equals(refinedFundamentalMatrix.getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }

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
    private static void assertLocked(final SingleHomographyPinholeCameraEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setFocalDistanceAspectRatio(1.0));
        assertThrows(LockedException.class, () -> estimator.setHomography(null));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, estimator::estimate);
        assertThrows(LockedException.class, () -> estimator.estimate(null));
        assertTrue(estimator.isLocked());
    }
}
