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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.epipolar.EssentialMatrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.ProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.verifyNoInteractions;

    /**
     * Unit tests for {@link HomographyDecomposer}.
     */
@ExtendWith(MockitoExtension.class)
class HomographyDecomposerTest {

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
     * Minimum number of points to generate.
     */
    private static final int MIN_NUM_POINTS = 25;

    /**
     * Maximum number of points to generate.
     */
    private static final int MAX_NUM_POINTS = 50;

    /**
     * Minimum random value of generated point coordinates.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /**
     * Maximum random value of generated point coordinates.
     */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /**
     * Minimum random coordinate of points lying on a plane.
     */
    private static final double MIN_RANDOM_VALUE_PLANAR = -1500.0;

    /**
     * Maximum random coordinate of points lying on a plane.
     */
    private static final double MAX_RANDOM_VALUE_PLANAR = 1500.0;

    /**
     * Number of attempts of the randomized tests.
     */
    private static final int TIMES = 500;

    /**
     * Maximum attempts to find a point in front of both cameras.
     */
    private static final int MAX_TRIES = 5000;

    /**
     * Threshold of the robust homography estimator.
     */
    private static final double HOMOGRAPHY_ESTIMATOR_THRESHOLD = 1e-8;

    /**
     * Tolerance of accurate comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance of slightly coarse comparisons.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-5;

    /**
     * Larger number of solutions a planar scene can have.
     */
    private static final int FOUR_SOLUTIONS = 4;

    /**
     * Listener notified by the decomposer under test.
     */
    @Mock
    private HomographyDecomposerListener listener;

    /**
     * Checks the default values of a decomposer built without arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var decomposer = new HomographyDecomposer();

        assertNull(decomposer.getHomography());
        assertNull(decomposer.getLeftIntrinsics());
        assertNull(decomposer.getRightIntrinsics());
        assertNull(decomposer.getListener());
        assertFalse(decomposer.isLocked());
        assertFalse(decomposer.isReady());
    }

    /**
     * Checks that the constructor keeps the homography and intrinsics.
     */
    @Test
    void constructor_whenHomographyAndIntrinsics_setsValues() {
        final var homography = new ProjectiveTransformation2D();
        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();
        final var decomposer = new HomographyDecomposer(homography, leftIntrinsics, rightIntrinsics);

        assertSame(homography, decomposer.getHomography());
        assertSame(leftIntrinsics, decomposer.getLeftIntrinsics());
        assertSame(rightIntrinsics, decomposer.getRightIntrinsics());
        assertNull(decomposer.getListener());
        assertFalse(decomposer.isLocked());
        assertTrue(decomposer.isReady());
    }

    /**
     * Checks that the constructor keeps the input data and the listener.
     */
    @Test
    void constructor_whenListener_setsValuesAndListener() {
        final var homography = new ProjectiveTransformation2D();
        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();
        final var decomposer = new HomographyDecomposer(homography, leftIntrinsics, rightIntrinsics, listener);

        assertSame(homography, decomposer.getHomography());
        assertSame(leftIntrinsics, decomposer.getLeftIntrinsics());
        assertSame(rightIntrinsics, decomposer.getRightIntrinsics());
        assertSame(listener, decomposer.getListener());
        assertFalse(decomposer.isLocked());
        assertTrue(decomposer.isReady());
    }

    /**
     * Checks that there is no homography by default.
     */
    @Test
    void getHomography_whenDefault_returnsNull() {
        final var decomposer = new HomographyDecomposer();

        assertNull(decomposer.getHomography());
    }

    /**
     * Checks that the homography can be set.
     */
    @Test
    void setHomography_whenValid_updatesValue() throws LockedException {
        final var decomposer = new HomographyDecomposer();

        final var homography = new ProjectiveTransformation2D();
        decomposer.setHomography(homography);

        assertSame(homography, decomposer.getHomography());
    }

    /**
     * Checks that there is no left intrinsic parameters by default.
     */
    @Test
    void getLeftIntrinsics_whenDefault_returnsNull() {
        final var decomposer = new HomographyDecomposer();

        assertNull(decomposer.getLeftIntrinsics());
    }

    /**
     * Checks that the left intrinsic parameters can be set.
     */
    @Test
    void setLeftIntrinsics_whenValid_updatesValue() throws LockedException {
        final var decomposer = new HomographyDecomposer();

        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        decomposer.setLeftIntrinsics(leftIntrinsics);

        assertSame(leftIntrinsics, decomposer.getLeftIntrinsics());
    }

    /**
     * Checks that there is no right intrinsic parameters by default.
     */
    @Test
    void getRightIntrinsics_whenDefault_returnsNull() {
        final var decomposer = new HomographyDecomposer();

        assertNull(decomposer.getRightIntrinsics());
    }

    /**
     * Checks that the right intrinsic parameters can be set.
     */
    @Test
    void setRightIntrinsics_whenValid_updatesValue() throws LockedException {
        final var decomposer = new HomographyDecomposer();

        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();
        decomposer.setRightIntrinsics(rightIntrinsics);

        assertSame(rightIntrinsics, decomposer.getRightIntrinsics());
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var decomposer = new HomographyDecomposer();

        assertNull(decomposer.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() {
        final var decomposer = new HomographyDecomposer();

        decomposer.setListener(listener);

        assertSame(listener, decomposer.getListener());
    }

    /**
     * Decomposes the homography of a planar scene into rotation, translation and plane.
     */
    @Test
    void decompose_whenPlanarScene_returnsValidDecompositions() throws AlgebraException, GeometryException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer(new Random());
            final var focalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var focalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var principalPointX = 0.0;
            final var principalPointY = 0.0;

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(focalLength1, focalLength1, principalPointX,
                    principalPointY, skewness);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(focalLength2, focalLength2, principalPointX,
                    principalPointY, skewness);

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

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // create 3D points laying in front of both cameras and laying in
            // a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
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
            Point2D projectedPoint1;
            Point2D projectedPoint2;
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
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);

                // at this line of code, point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new HomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoint1.normalize();

                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new HomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoint2.normalize();

                projectedPoints2.add(projectedPoint2);
            }

            // estimate homography
            final var homographyEstimator = ProjectiveTransformation2DRobustEstimator.createFromPoints(projectedPoints1,
                    projectedPoints2, RobustEstimatorMethod.RANSAC);
            ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator).setThreshold(
                    HOMOGRAPHY_ESTIMATOR_THRESHOLD);
            ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                    .setComputeAndKeepInliersEnabled(true);
            ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                    .setComputeAndKeepResidualsEnabled(true);
            homographyEstimator.setResultRefined(false);
            final ProjectiveTransformation2D homography;
            try {
                homography = homographyEstimator.estimate();
            } catch (final RobustEstimatorException e) {
                continue;
            }

            homography.normalize();

            // check errors on estimated homography
            var failed = false;
            for (var i = 0; i < numPoints; i++) {
                projectedPoint1 = new InhomogeneousPoint2D(projectedPoints1.get(i));
                projectedPoint2 = new InhomogeneousPoint2D(projectedPoints2.get(i));

                final var projectedPoint2b = new InhomogeneousPoint2D();
                homography.transform(projectedPoint1, projectedPoint2b);

                if (!projectedPoint2.equals(projectedPoint2b, LARGE_ABSOLUTE_ERROR)) {
                    failed = true;
                    break;
                }
                assertTrue(projectedPoint2.equals(projectedPoint2b, LARGE_ABSOLUTE_ERROR));
            }

            if (failed) {
                continue;
            }

            final var homographyDecomposer = new HomographyDecomposer(homography, intrinsic1, intrinsic2, listener);

            clearInvocations(listener);
            assertFalse(decomposer.isLocked());
            assertTrue(decomposer.isReady());
            verifyNoInteractions(listener);

            final var result1 = homographyDecomposer.decompose();
            final var result2 = new ArrayList<HomographyDecomposition>();
            homographyDecomposer.decompose(result2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);
            fundamentalMatrix.normalize();

            // check that both results are equal
            assertEquals(result1.size(), result2.size());
            assertTrue(result1.size() == 2 || result1.size() == FOUR_SOLUTIONS);

            var numValidDecompositions = 0;
            var atLeastOneValidFundamentalMatrix = false;
            for (var i = 0; i < result1.size(); i++) {
                // check that both result1 and result2 are equal
                assertEquals(result1.get(i).getPlaneDistance(), result2.get(i).getPlaneDistance(), ABSOLUTE_ERROR);
                assertArrayEquals(result1.get(i).getPlaneNormal(), result2.get(i).getPlaneNormal(), ABSOLUTE_ERROR);
                assertEquals(result1.get(i).getTransformation().getRotation(),
                        result2.get(i).getTransformation().getRotation());
                assertArrayEquals(result1.get(i).getTransformation().getTranslation(),
                        result2.get(i).getTransformation().getTranslation(), ABSOLUTE_ERROR);

                // check that each homography decomposition generates the
                // original homography
                if (validDecomposition(homography, result1.get(i), intrinsic1, intrinsic2)) {
                    numValidDecompositions++;
                }

                // check that at least one of the fundamental matrices generated
                // by one of the solutions is valid (up to scale)
                final var decomposition = result1.get(i);
                final var rotation = decomposition.getTransformation().getRotation();
                final var translation = new HomogeneousPoint2D(decomposition.getTransformation().getTranslation());
                final var essential1 = new EssentialMatrix(rotation, translation);
                final var fundamentalMatrixB = essential1.toFundamentalMatrix(intrinsic1, intrinsic2);
                fundamentalMatrixB.normalize();
                if (areEqualUpToScale(fundamentalMatrix, fundamentalMatrixB)) {
                    atLeastOneValidFundamentalMatrix = true;
                }
            }

            if (numValidDecompositions < result1.size()) {
                continue;
            }

            if (!atLeastOneValidFundamentalMatrix) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that a decomposition generates the original homography.
     * 
     * @param homography original homography, which gets normalized.
     * @param decomposition decomposition to be checked.
     * @param intrinsic1 intrinsic parameters of the left camera.
     * @param intrinsic2 intrinsic parameters of the right camera.
     * @return true if the decomposition is valid up to sign.
     * @throws WrongSizeException if a matrix operation fails.
     */
    private static boolean validDecomposition(
            final ProjectiveTransformation2D homography, final HomographyDecomposition decomposition,
            final PinholeCameraIntrinsicParameters intrinsic1, final PinholeCameraIntrinsicParameters intrinsic2)
            throws WrongSizeException {
        // Homographies can be decomposed as H = d*R + t*n^T
        // H relates points in normalized coordinates and is related to G,
        // which relates non normalized points as follows:
        // H = K2^-1*G*K1 --> G = K2*H*K1^-1

        // normalize to increase accuracy
        homography.normalize();
        final var g1 = homography.asMatrix();

        final var invK1 = intrinsic1.getInverseInternalMatrix();
        final var k2 = intrinsic2.getInternalMatrix();

        final var d = decomposition.getPlaneDistance();
        final var r = decomposition.getTransformation().getRotation().asInhomogeneousMatrix();
        final var t = Matrix.newFromArray(decomposition.getTransformation().getTranslation(),
                true);
        final var transN = Matrix.newFromArray(decomposition.getPlaneNormal(), false);

        final var tmp1 = r.multiplyByScalarAndReturnNew(d);
        final var tmp2 = t.multiplyAndReturnNew(transN);
        final var h2 = tmp1.addAndReturnNew(tmp2);

        final var g2 = k2.multiplyAndReturnNew(h2).multiplyAndReturnNew(invK1);

        return g1.equals(g2, HomographyDecomposerTest.ABSOLUTE_ERROR)
                || g1.equals(g2.multiplyByScalarAndReturnNew(-1.0), HomographyDecomposerTest.ABSOLUTE_ERROR);
    }

    /**
     * Checks whether two fundamental matrices are equal up to sign.
     * 
     * @param fundamentalMatrix1 first matrix, which gets normalized.
     * @param fundamentalMatrix2 second matrix, which gets normalized.
     * @return true if both matrices are equal up to scale.
     * @throws NotAvailableException if a matrix is not available.
     * @throws NotReadyException if a matrix cannot be normalized.
     */
    private static boolean areEqualUpToScale(
            final FundamentalMatrix fundamentalMatrix1, final FundamentalMatrix fundamentalMatrix2)
            throws NotAvailableException, NotReadyException {

        // normalize to increase accuracy
        fundamentalMatrix1.normalize();
        fundamentalMatrix2.normalize();

        final var f1 = fundamentalMatrix1.getInternalMatrix();
        final var f2a = fundamentalMatrix2.getInternalMatrix();
        final var f2b = f2a.multiplyByScalarAndReturnNew(-1.0);

        return f1.equals(f2a, HomographyDecomposerTest.ABSOLUTE_ERROR) ||
                f1.equals(f2b, HomographyDecomposerTest.ABSOLUTE_ERROR);
    }
}
