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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;

    /**
     * Unit tests for {@link SevenPointsFundamentalMatrixEstimator}.
     */
@ExtendWith(MockitoExtension.class)
class SevenPointsFundamentalMatrixEstimatorTest {

    /**
     * Minimum number of point correspondences to generate.
     */
    private static final int MIN_POINTS = 7;

    /**
     * Maximum number of point correspondences to generate.
     */
    private static final int MAX_POINTS = 500;

    /**
     * Tolerance of accurate comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance of coarse comparisons.
     */
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 1e-4;

    /**
     * Tolerance of very coarse comparisons.
     */
    private static final double ULTRA_LARGE_ABSOLUTE_ERROR = 1e-1;

    /**
     * Tolerance of the coarsest comparisons.
     */
    private static final double EXTREME_LARGE_ABSOLUTE_ERROR = 1.0;

    /**
     * Minimum random value of generated point coordinates.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /**
     * Maximum random value of generated point coordinates.
     */
    private static final double MAX_RANDOM_VALUE = -50.0;

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 110.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 130.0;

    /**
     * Minimum random skewness.
     */
    private static final double MIN_SKEWNESS = -0.001;

    /**
     * Maximum random skewness.
     */
    private static final double MAX_SKEWNESS = 0.001;

    /**
     * Minimum random principal point coordinate.
     */
    private static final double MIN_PRINCIPAL_POINT = 90.0;

    /**
     * Maximum random principal point coordinate.
     */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /**
     * Minimum random rotation angle in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = 10.0;

    /**
     * Maximum random rotation angle in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 15.0;

    /**
     * Minimum random separation between cameras.
     */
    private static final double MIN_CAMERA_SEPARATION = 130.0;

    /**
     * Maximum random separation between cameras.
     */
    private static final double MAX_CAMERA_SEPARATION = 150.0;

    /**
     * Number of attempts of the randomized tests.
     */
    private static final int TIMES = 100;

    /**
     * Listener notified by the estimator under test.
     */
    @Mock
    private FundamentalMatrixEstimatorListener listener;

    /**
     * Checks the default values of an estimator built without arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        assertEquals(SevenPointsFundamentalMatrixEstimator.DEFAULT_ALLOW_LMSE_SOLUTION,
                estimator.isLMSESolutionAllowed());
        assertEquals(SevenPointsFundamentalMatrixEstimator.DEFAULT_NORMALIZE_POINT_CORRESPONDENCES,
                estimator.arePointsNormalized());
        assertFalse(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM, estimator.getMethod());
        assertEquals(SevenPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS, estimator.getMinRequiredPoints());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that an estimator built with points keeps them and is ready.
     */
    @Test
    void constructor_whenPoints_setsPoints() {
        final var randomizer = new UniformRandomizer();
        final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        for (var i = 0; i < nPoints; i++) {
            leftPoints.add(Point2D.create());
            rightPoints.add(Point2D.create());
        }

        final var estimator = new SevenPointsFundamentalMatrixEstimator(leftPoints, rightPoints);

        assertEquals(SevenPointsFundamentalMatrixEstimator.DEFAULT_ALLOW_LMSE_SOLUTION,
                estimator.isLMSESolutionAllowed());
        assertEquals(SevenPointsFundamentalMatrixEstimator.DEFAULT_NORMALIZE_POINT_CORRESPONDENCES,
                estimator.arePointsNormalized());
        assertTrue(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM, estimator.getMethod());
        assertEquals(SevenPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS, estimator.getMinRequiredPoints());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
    }

    /**
     * Checks that empty point lists are rejected by the constructor.
     */
    @Test
    void constructor_whenEmptyPoints_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        for (var i = 0; i < nPoints; i++) {
            leftPoints.add(Point2D.create());
            rightPoints.add(Point2D.create());
        }

        final var emptyPoints = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class,
                () -> new SevenPointsFundamentalMatrixEstimator(emptyPoints, rightPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new SevenPointsFundamentalMatrixEstimator(leftPoints, emptyPoints));
    }

    /**
     * Checks whether LMSE solutions are allowed by default.
     */
    @Test
    void isLMSESolutionAllowed_whenDefault_returnsDefaultValue() {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        assertEquals(SevenPointsFundamentalMatrixEstimator.DEFAULT_ALLOW_LMSE_SOLUTION,
                estimator.isLMSESolutionAllowed());
    }

    /**
     * Checks that allowing LMSE solutions can be changed.
     */
    @Test
    void setLMSESolutionAllowed_whenValid_updatesValue() throws LockedException {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        estimator.setLMSESolutionAllowed(!SevenPointsFundamentalMatrixEstimator.DEFAULT_ALLOW_LMSE_SOLUTION);

        assertEquals(!SevenPointsFundamentalMatrixEstimator.DEFAULT_ALLOW_LMSE_SOLUTION,
                estimator.isLMSESolutionAllowed());
    }

    /**
     * Checks whether points are normalized by default.
     */
    @Test
    void arePointsNormalized_whenDefault_returnsDefaultValue() {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        assertEquals(SevenPointsFundamentalMatrixEstimator.DEFAULT_NORMALIZE_POINT_CORRESPONDENCES,
                estimator.arePointsNormalized());
    }

    /**
     * Checks that point normalization can be changed.
     */
    @Test
    void setPointsNormalized_whenValid_updatesValue() throws LockedException {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        estimator.setPointsNormalized(!SevenPointsFundamentalMatrixEstimator.DEFAULT_NORMALIZE_POINT_CORRESPONDENCES);

        assertEquals(!SevenPointsFundamentalMatrixEstimator.DEFAULT_NORMALIZE_POINT_CORRESPONDENCES,
                estimator.arePointsNormalized());
    }

    /**
     * Checks that there are no points by default.
     */
    @Test
    void getPoints_whenDefault_returnsNull() {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
    }

    /**
     * Checks that points can be set.
     */
    @Test
    void setPoints_whenValid_updatesPoints() throws LockedException {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        final var randomizer = new UniformRandomizer();
        final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        for (var i = 0; i < nPoints; i++) {
            leftPoints.add(Point2D.create());
            rightPoints.add(Point2D.create());
        }

        estimator.setPoints(leftPoints, rightPoints);

        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
    }

    /**
     * Checks that empty point lists are rejected.
     */
    @Test
    void setPoints_whenEmptyPoints_throwsIllegalArgumentException() {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        final var randomizer = new UniformRandomizer();
        final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        for (var i = 0; i < nPoints; i++) {
            leftPoints.add(Point2D.create());
            rightPoints.add(Point2D.create());
        }

        final var emptyPoints = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, rightPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(leftPoints, emptyPoints));
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new SevenPointsFundamentalMatrixEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * Estimates from noiseless correspondences without LMSE solution and without point normalization.
     */
    @Test
    void estimateAll_whenNoLMSEAndNoNormalization_computesValidFundamentalMatrices()
            throws LockedException, NotReadyException, FundamentalMatrixEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {

        stubLockedAssertions();

        SevenPointsFundamentalMatrixEstimator estimator;

        double leftEpipoleError;
        double rightEpipoleError;
        var avgLeftEpipoleError = 0.0;
        var avgRightEpipoleError = 0.0;
        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // estimate fundamental matrix
            estimator = new SevenPointsFundamentalMatrixEstimator(leftPoints, rightPoints);
            estimator.setLMSESolutionAllowed(false);
            estimator.setPointsNormalized(false);
            estimator.setListener(listener);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            verifyNoInteractions(listener);

            // estimate all
            final var fundMatrixList = estimator.estimateAll();

            assertFalse(estimator.isLocked());
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(eq(estimator), any());
            clearInvocations(listener);

            if (fundMatrixList.size() > 1) {
                // we have more than one solution, so estimate method should
                // fail!
                assertThrows(FundamentalMatrixEstimatorException.class, estimator::estimate);

                verify(listener).onEstimateStart(estimator);
                verify(listener).onEstimateEnd(eq(estimator), any());
                clearInvocations(listener);
            }

            // check correctness
            // (at least one of the fundamental matrix solutions must be valid)
            boolean epipoleLeftCorrect;
            boolean epipoleRightCorrect;
            for (final var fundMatrix : fundMatrixList) {

                // compute epipoles
                final var epipole1a = camera1.project(center2);
                final var epipole2a = camera2.project(center1);

                fundMatrix.computeEpipoles();

                final var epipole1b = fundMatrix.getLeftEpipole();
                final var epipole2b = fundMatrix.getRightEpipole();

                // check correctness of epipoles
                leftEpipoleError = epipole1a.distanceTo(epipole1b);
                rightEpipoleError = epipole2a.distanceTo(epipole2b);
                epipoleLeftCorrect = leftEpipoleError <= EXTREME_LARGE_ABSOLUTE_ERROR;
                epipoleRightCorrect = rightEpipoleError <= EXTREME_LARGE_ABSOLUTE_ERROR;

                var validPoints = true;
                if (epipoleLeftCorrect && epipoleRightCorrect) {
                    // check that all points lie within their corresponding epipolar
                    // lines
                    for (var i = 0; i < nPoints; i++) {
                        final var leftPoint = leftPoints.get(i);
                        final var rightPoint = rightPoints.get(i);
                        final var point3D = points3D.get(i);

                        // obtain epipolar line on left view using 2D point on
                        // right view
                        final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                        // obtain epipolar line on right view using 2D point on
                        // left view
                        final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                        // check that 2D point on left view belongs to left
                        // epipolar line
                        if (!line1.isLocus(leftPoint, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(line1.isLocus(leftPoint, ULTRA_LARGE_ABSOLUTE_ERROR));

                        // check that 2D point on right view belongs to right
                        // epipolar line
                        if (!line2.isLocus(rightPoint, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(line2.isLocus(rightPoint, ULTRA_LARGE_ABSOLUTE_ERROR));

                        // obtain epipolar planes
                        final var epipolarPlane1 = camera1.backProject(line1);
                        final var epipolarPlane2 = camera2.backProject(line2);

                        // check that both planes are the same
                        if (!epipolarPlane1.equals(epipolarPlane2, 2.0 * ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(epipolarPlane1.equals(epipolarPlane2, 2.0 * ULTRA_LARGE_ABSOLUTE_ERROR));

                        // check that point3D and camera centers belong to
                        // epipolar plane
                        if (!epipolarPlane1.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane1.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane1.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR));

                        if (!epipolarPlane2.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane2.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane2.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            validPoints = false;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR));
                    }
                }

                if (epipoleLeftCorrect && epipoleRightCorrect && validPoints) {
                    avgLeftEpipoleError += leftEpipoleError;
                    avgRightEpipoleError += rightEpipoleError;
                    numValid++;
                }
            }
        }

        assertTrue(numValid > 0);
        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;


        assertEquals(0.0, avgLeftEpipoleError, ULTRA_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, ULTRA_LARGE_ABSOLUTE_ERROR);

        // Force NotReadyException
        estimator = new SevenPointsFundamentalMatrixEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates from noiseless correspondences without LMSE solution and with point normalization.
     */
    @Test
    void estimateAll_whenNoLMSEAndNormalization_computesValidFundamentalMatrices()
            throws LockedException, NotReadyException, FundamentalMatrixEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {

        stubLockedAssertions();

        SevenPointsFundamentalMatrixEstimator estimator;

        double leftEpipoleError;
        double rightEpipoleError;
        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // estimate fundamental matrix
            estimator = new SevenPointsFundamentalMatrixEstimator(leftPoints, rightPoints);
            estimator.setLMSESolutionAllowed(false);
            estimator.setPointsNormalized(true);
            estimator.setListener(listener);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            verifyNoInteractions(listener);

            // estimate all
            final var fundMatrixList = estimator.estimateAll();

            assertFalse(estimator.isLocked());
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(eq(estimator), any());
            clearInvocations(listener);

            if (fundMatrixList.size() > 1) {
                // we have more than one solution, so estimate method should
                // fail!
                assertThrows(FundamentalMatrixEstimatorException.class, estimator::estimate);

                verify(listener).onEstimateStart(estimator);
                verify(listener).onEstimateEnd(eq(estimator), any());
                clearInvocations(listener);
            }

            // check correctness
            // (at least one of the fundamental matrix solutions must be valid)
            boolean epipoleLeftCorrect;
            boolean epipoleRightCorrect;
            for (final var fundMatrix : fundMatrixList) {
                // compute epipoles
                final var epipole1a = camera1.project(center2);
                final var epipole2a = camera2.project(center1);

                fundMatrix.computeEpipoles();

                final var epipole1b = fundMatrix.getLeftEpipole();
                final var epipole2b = fundMatrix.getRightEpipole();

                // check correctness of epipoles
                leftEpipoleError = epipole1a.distanceTo(epipole1b);
                rightEpipoleError = epipole2a.distanceTo(epipole2b);
                epipoleLeftCorrect = leftEpipoleError <= ULTRA_LARGE_ABSOLUTE_ERROR;
                epipoleRightCorrect = rightEpipoleError <= ULTRA_LARGE_ABSOLUTE_ERROR;

                if (epipoleLeftCorrect && epipoleRightCorrect) {
                    // check that all points lie within their corresponding epipolar
                    // lines
                    for (var i = 0; i < nPoints; i++) {
                        final var leftPoint = leftPoints.get(i);
                        final var rightPoint = rightPoints.get(i);
                        final var point3D = points3D.get(i);

                        // obtain epipolar line on left view using 2D point on
                        // right view
                        final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                        // obtain epipolar line on right view using 2D point on
                        // left view
                        final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                        // check that 2D point on left view belongs to left
                        // epipolar line
                        assertTrue(line1.isLocus(leftPoint, ULTRA_LARGE_ABSOLUTE_ERROR));
                        // check that 2D point on right view belongs to right
                        // epipolar line
                        assertTrue(line2.isLocus(rightPoint, ULTRA_LARGE_ABSOLUTE_ERROR));

                        // obtain epipolar planes
                        final var epipolarPlane1 = camera1.backProject(line1);
                        final var epipolarPlane2 = camera2.backProject(line2);

                        // check that both planes are the same
                        assertTrue(epipolarPlane1.equals(epipolarPlane2, VERY_LARGE_ABSOLUTE_ERROR));

                        // check that point3D and camera centers belong to
                        // epipolar plane
                        assertTrue(epipolarPlane1.isLocus(point3D, ULTRA_LARGE_ABSOLUTE_ERROR));
                        assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                        assertTrue(epipolarPlane1.isLocus(center2, ULTRA_LARGE_ABSOLUTE_ERROR));

                        assertTrue(epipolarPlane2.isLocus(point3D, ULTRA_LARGE_ABSOLUTE_ERROR));
                        assertTrue(epipolarPlane2.isLocus(center1, ULTRA_LARGE_ABSOLUTE_ERROR));
                        assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
                    }
                }

                if (epipoleLeftCorrect && epipoleRightCorrect) {
                    numValid++;
                }
            }

            if (numValid > 0) {
                break;
            }
        }

        assertTrue(numValid > 0);

        // Force NotReadyException
        estimator = new SevenPointsFundamentalMatrixEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates from noiseless correspondences with LMSE solution and without point normalization.
     */
    @Test
    void estimateAll_whenLMSEAndNoNormalization_computesValidFundamentalMatrices()
            throws LockedException, NotReadyException, FundamentalMatrixEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {

        stubLockedAssertions();

        SevenPointsFundamentalMatrixEstimator estimator;

        double leftEpipoleError;
        double rightEpipoleError;
        var avgLeftEpipoleError = 0.0;
        var avgRightEpipoleError = 0.0;
        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // estimate fundamental matrix
            estimator = new SevenPointsFundamentalMatrixEstimator(leftPoints, rightPoints);
            estimator.setLMSESolutionAllowed(true);
            estimator.setPointsNormalized(false);
            estimator.setListener(listener);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            verifyNoInteractions(listener);

            // estimate all
            final var fundMatrixList = estimator.estimateAll();

            assertFalse(estimator.isLocked());
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(eq(estimator), any());
            clearInvocations(listener);

            if (fundMatrixList.size() > 1) {
                // we have more than one solution, so estimate method should
                // fail!
                assertThrows(FundamentalMatrixEstimatorException.class, estimator::estimate);

                verify(listener).onEstimateStart(estimator);
                verify(listener).onEstimateEnd(eq(estimator), any());
                clearInvocations(listener);
            }

            // check correctness
            // (at least one of the fundamental matrix solutions must be valid)
            boolean epipoleLeftCorrect;
            boolean epipoleRightCorrect;
            for (final var fundMatrix : fundMatrixList) {

                // compute epipoles
                final var epipole1a = camera1.project(center2);
                final var epipole2a = camera2.project(center1);

                fundMatrix.computeEpipoles();

                final var epipole1b = fundMatrix.getLeftEpipole();
                final var epipole2b = fundMatrix.getRightEpipole();

                // check correctness of epipoles
                leftEpipoleError = epipole1a.distanceTo(epipole1b);
                rightEpipoleError = epipole2a.distanceTo(epipole2b);
                epipoleLeftCorrect = leftEpipoleError <= EXTREME_LARGE_ABSOLUTE_ERROR;
                epipoleRightCorrect = rightEpipoleError <= EXTREME_LARGE_ABSOLUTE_ERROR;

                if (epipoleLeftCorrect && epipoleRightCorrect) {
                    // check that all points lie within their corresponding
                    // epipolar lines
                    var failed = false;
                    for (var i = 0; i < nPoints; i++) {
                        final var leftPoint = leftPoints.get(i);
                        final var rightPoint = rightPoints.get(i);
                        final var point3D = points3D.get(i);

                        // obtain epipolar line on left view using 2D point on
                        // right view
                        final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                        // obtain epipolar line on right view using 2D point on
                        // left view
                        final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                        // check that 2D point on left view belongs to left
                        // epipolar line
                        if (!line1.isLocus(leftPoint, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(line1.isLocus(leftPoint, ULTRA_LARGE_ABSOLUTE_ERROR));
                        // check that 2D point on right view belongs to right
                        // epipolar line
                        if (!line2.isLocus(rightPoint, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(line2.isLocus(rightPoint, ULTRA_LARGE_ABSOLUTE_ERROR));

                        // obtain epipolar planes
                        final var epipolarPlane1 = camera1.backProject(line1);
                        final var epipolarPlane2 = camera2.backProject(line2);

                        // check that both planes are the same
                        if (!epipolarPlane1.equals(epipolarPlane2, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.equals(epipolarPlane2, ULTRA_LARGE_ABSOLUTE_ERROR));

                        // check that point3D and camera centers belong to
                        // epipolar plane
                        if (!epipolarPlane1.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane1.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane1.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR));

                        if (!epipolarPlane2.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(point3D, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane2.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(center1, EXTREME_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane2.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(center2, EXTREME_LARGE_ABSOLUTE_ERROR));
                    }

                    if (failed) {
                        continue;
                    }
                }

                if (epipoleLeftCorrect && epipoleRightCorrect) {
                    avgLeftEpipoleError += leftEpipoleError;
                    avgRightEpipoleError += rightEpipoleError;
                    numValid++;
                }
            }
        }

        assertTrue(numValid > 0);
        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;


        assertEquals(0.0, avgLeftEpipoleError, ULTRA_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, ULTRA_LARGE_ABSOLUTE_ERROR);

        // Force NotReadyException
        estimator = new SevenPointsFundamentalMatrixEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates from noiseless correspondences with LMSE solution and with point normalization.
     */
    @Test
    void estimateAll_whenLMSEAndNormalization_computesValidFundamentalMatrices()
            throws LockedException, NotReadyException, FundamentalMatrixEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {

        stubLockedAssertions();

        SevenPointsFundamentalMatrixEstimator estimator;

        double leftEpipoleError;
        double rightEpipoleError;
        var avgLeftEpipoleError = 0.0;
        var avgRightEpipoleError = 0.0;
        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // estimate fundamental matrix
            estimator = new SevenPointsFundamentalMatrixEstimator(leftPoints, rightPoints);
            estimator.setLMSESolutionAllowed(true);
            estimator.setPointsNormalized(true);
            estimator.setListener(listener);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());

            verifyNoInteractions(listener);

            // estimate all
            final var fundMatrixList = estimator.estimateAll();

            assertFalse(estimator.isLocked());
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(eq(estimator), any());
            clearInvocations(listener);

            if (fundMatrixList.size() > 1) {
                // we have more than one solution, so estimate method should
                // fail!
                assertThrows(FundamentalMatrixEstimatorException.class, estimator::estimate);

                verify(listener).onEstimateStart(estimator);
                verify(listener).onEstimateEnd(eq(estimator), any());
                clearInvocations(listener);
            }

            // check correctness
            // (at least one of the fundamental matrix solutions must be valid)
            boolean epipoleLeftCorrect;
            boolean epipoleRightCorrect;
            for (final var fundMatrix : fundMatrixList) {

                // compute epipoles
                final var epipole1a = camera1.project(center2);
                final var epipole2a = camera2.project(center1);

                fundMatrix.computeEpipoles();

                final var epipole1b = fundMatrix.getLeftEpipole();
                final var epipole2b = fundMatrix.getRightEpipole();

                // check correctness of epipoles
                leftEpipoleError = epipole1a.distanceTo(epipole1b);
                rightEpipoleError = epipole2a.distanceTo(epipole2b);
                epipoleLeftCorrect = leftEpipoleError <= ULTRA_LARGE_ABSOLUTE_ERROR;
                epipoleRightCorrect = rightEpipoleError <= ULTRA_LARGE_ABSOLUTE_ERROR;

                if (epipoleLeftCorrect && epipoleRightCorrect) {
                    // check that all points lie within their corresponding
                    // epipolar lines
                    var failed = false;
                    for (var i = 0; i < nPoints; i++) {
                        final var leftPoint = leftPoints.get(i);
                        final var rightPoint = rightPoints.get(i);
                        final var point3D = points3D.get(i);

                        // obtain epipolar line on left view using 2D point on
                        // right view
                        final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                        // obtain epipolar line on right view using 2D point on
                        // left view
                        final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                        // check that 2D point on left view belongs to left
                        // epipolar line
                        if (!line1.isLocus(leftPoint, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(line1.isLocus(leftPoint, ULTRA_LARGE_ABSOLUTE_ERROR));
                        // check that 2D point on right view belongs to right
                        // epipolar line
                        if (!line2.isLocus(rightPoint, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(line2.isLocus(rightPoint, ULTRA_LARGE_ABSOLUTE_ERROR));

                        // obtain epipolar planes
                        final var epipolarPlane1 = camera1.backProject(line1);
                        final var epipolarPlane2 = camera2.backProject(line2);

                        // check that both planes are the same
                        if (!epipolarPlane1.equals(epipolarPlane2, VERY_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.equals(epipolarPlane2, VERY_LARGE_ABSOLUTE_ERROR));

                        // check that point3D and camera centers belong to
                        // epipolar plane
                        if (!epipolarPlane1.isLocus(point3D, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(point3D, ULTRA_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                        if (!epipolarPlane1.isLocus(center2, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane1.isLocus(center2, ULTRA_LARGE_ABSOLUTE_ERROR));

                        if (!epipolarPlane2.isLocus(point3D, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(point3D, ULTRA_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane2.isLocus(center1, ULTRA_LARGE_ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(center1, ULTRA_LARGE_ABSOLUTE_ERROR));
                        if (!epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR)) {
                            failed = true;
                            break;
                        }
                        assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
                    }

                    if (failed) {
                        continue;
                    }
                }

                if (epipoleLeftCorrect && epipoleRightCorrect) {
                    avgLeftEpipoleError += leftEpipoleError;
                    avgRightEpipoleError += rightEpipoleError;
                    numValid++;
                }
            }
        }

        assertTrue(numValid > 0);
        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;

        assertEquals(0.0, avgLeftEpipoleError, 10.0 * VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, 10.0 * VERY_LARGE_ABSOLUTE_ERROR);

        // Force NotReadyException
        estimator = new SevenPointsFundamentalMatrixEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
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
        }).when(listener).onEstimateEnd(any(), any());
    }

    /**
     * Asserts that the estimator is locked and rejects any modification.
     * 
     * @param estimator estimator notifying the listener.
     */
    private void assertLocked(final FundamentalMatrixEstimator estimator) {
        final var lockedEstimator = (SevenPointsFundamentalMatrixEstimator) estimator;

        assertTrue(lockedEstimator.isLocked());
        assertThrows(LockedException.class, () -> lockedEstimator.setLMSESolutionAllowed(true));
        assertThrows(LockedException.class, () -> lockedEstimator.setPointsNormalized(true));
        assertThrows(LockedException.class, () -> lockedEstimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> lockedEstimator.setListener(listener));
        assertThrows(LockedException.class, lockedEstimator::estimate);
    }
}
