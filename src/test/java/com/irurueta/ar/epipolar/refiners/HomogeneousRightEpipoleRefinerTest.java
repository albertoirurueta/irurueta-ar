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
package com.irurueta.ar.epipolar.refiners;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.ProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.refiners.RefinerListener;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyBoolean;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link HomogeneousRightEpipoleRefiner}.
 */
@ExtendWith(MockitoExtension.class)
class HomogeneousRightEpipoleRefinerTest {

    /**
     * Minimum random value.
     */
    private static final double MIN_RANDOM_VALUE = -1500.0;

    /**
     * Maximum random value.
     */
    private static final double MAX_RANDOM_VALUE = 1500.0;

    /**
     * Minimum focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 750.0;

    /**
     * Maximum focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 1500.0;

    /**
     * Minimum rotation angle in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -30.0;

    /**
     * Maximum rotation angle in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = -15.0;

    /**
     * Minimum separation between cameras.
     */
    private static final double MIN_CAMERA_SEPARATION = 500.0;

    /**
     * Maximum separation between cameras.
     */
    private static final double MAX_CAMERA_SEPARATION = 1000.0;

    /**
     * Minimum number of points.
     */
    private static final int MIN_NUM_POINTS = 25;

    /**
     * Maximum number of points.
     */
    private static final int MAX_NUM_POINTS = 50;

    /**
     * Tolerance used in comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Standard deviation of the noise added to the epipole.
     */
    private static final double ERROR_STD = 1e-3;

    /**
     * Maximum number of attempts to generate a point in front of both cameras.
     */
    private static final int MAX_TRIES = 5000;

    /**
     * Maximum number of attempts to obtain a valid result.
     */
    private static final int TIMES = 500;

    /**
     * Size of the inliers set and residuals used by setter tests.
     */
    private static final int NUM_SAMPLES = 100;

    /**
     * Number of inliers used by the setter test.
     */
    private static final int NUM_INLIERS = 10;

    /**
     * Factor to average the sum of two vectors.
     */
    private static final double AVERAGE_FACTOR = 0.5;

    /**
     * Factor to change the sign of a matrix.
     */
    private static final double NEGATE = -1.0;

    /**
     * Listener notified by the refiner under test.
     */
    @Mock
    private RefinerListener<Point2D> listener;

    /**
     * Checks the values set by the empty constructor.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);
        assertNull(refiner.getHomography());
        assertNull(refiner.getSamples1());
        assertNull(refiner.getSamples2());
        assertFalse(refiner.isReady());
        assertNull(refiner.getInliers());
        assertNull(refiner.getResiduals());
        assertEquals(0, refiner.getNumInliers());
        assertEquals(0, refiner.getTotalSamples());
        assertNull(refiner.getInitialEstimation());
        assertFalse(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    /**
     * Checks the values set by the constructor receiving inliers and residuals.
     */
    @Test
    void constructor_whenInliersAndResiduals_setsProvidedValues()
            throws GeometryException, AlgebraException, RobustEstimatorException {
        final var refinementStandardDeviation = 1.0;
        final var camera1 = new PinholeCamera();
        final var camera2 = new PinholeCamera();
        final var fundamentalMatrix = new FundamentalMatrix();
        final var samples1 = new ArrayList<Point2D>();
        final var samples2 = new ArrayList<Point2D>();
        final var homography = generateHomography(camera1, camera2, fundamentalMatrix, samples1, samples2);

        final var numPoints = samples1.size();
        final var inliers = new BitSet(numPoints);
        final var res = new double[numPoints];

        fundamentalMatrix.normalize();
        fundamentalMatrix.computeEpipoles();
        final var rightEpipole = fundamentalMatrix.getRightEpipole();

        final var refiner = new HomogeneousRightEpipoleRefiner(rightEpipole, true, inliers, res, numPoints,
                samples1, samples2, refinementStandardDeviation, homography);

        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(homography, refiner.getHomography());
        assertSame(samples1, refiner.getSamples1());
        assertSame(samples2, refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliers, refiner.getInliers());
        assertSame(res, refiner.getResiduals());
        assertEquals(numPoints, refiner.getNumInliers());
        assertEquals(numPoints, refiner.getTotalSamples());
        assertSame(rightEpipole, refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    /**
     * Checks the values set by the constructor receiving inliers data.
     */
    @Test
    void constructor_whenInliersData_setsProvidedValues()
            throws GeometryException, AlgebraException, RobustEstimatorException {
        final var refinementStandardDeviation = 1.0;
        final var camera1 = new PinholeCamera();
        final var camera2 = new PinholeCamera();
        final var fundamentalMatrix = new FundamentalMatrix();
        final var samples1 = new ArrayList<Point2D>();
        final var samples2 = new ArrayList<Point2D>();
        final var homography = generateHomography(camera1, camera2, fundamentalMatrix, samples1, samples2);

        final var numPoints = samples1.size();
        final var inliers = new BitSet(numPoints);
        final var res = new double[numPoints];
        final var inliersData = mockInliersData(inliers, res, numPoints);

        fundamentalMatrix.normalize();
        fundamentalMatrix.computeEpipoles();
        final var rightEpipole = fundamentalMatrix.getRightEpipole();

        final var refiner = new HomogeneousRightEpipoleRefiner(rightEpipole, true, inliersData, samples1, samples2,
                refinementStandardDeviation, homography);

        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(homography, refiner.getHomography());
        assertSame(samples1, refiner.getSamples1());
        assertSame(samples2, refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliers, refiner.getInliers());
        assertSame(res, refiner.getResiduals());
        assertEquals(numPoints, refiner.getNumInliers());
        assertEquals(numPoints, refiner.getTotalSamples());
        assertSame(rightEpipole, refiner.getInitialEstimation());
        assertTrue(refiner.isCovarianceKept());
        assertFalse(refiner.isLocked());
        assertNull(refiner.getCovariance());
        assertNull(refiner.getListener());
    }

    /**
     * Checks the default listener.
     */
    @Test
    void getListener_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertNull(refiner.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        refiner.setListener(listener);

        assertSame(listener, refiner.getListener());
    }

    /**
     * Checks the default refinement standard deviation.
     */
    @Test
    void getRefinementStandardDeviation_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);
    }

    /**
     * Checks that the refinement standard deviation can be set.
     */
    @Test
    void setRefinementStandardDeviation_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        final var randomizer = new UniformRandomizer();
        final var refinementStandardDeviation = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        refiner.setRefinementStandardDeviation(refinementStandardDeviation);

        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
    }

    /**
     * Checks the default homography.
     */
    @Test
    void getHomography_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertNull(refiner.getHomography());
    }

    /**
     * Checks that the homography can be set.
     */
    @Test
    void setHomography_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        final var homography = new ProjectiveTransformation2D();
        refiner.setHomography(homography);

        assertSame(homography, refiner.getHomography());
    }

    /**
     * Checks the default samples 1.
     */
    @Test
    void getSamples1_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertNull(refiner.getSamples1());
    }

    /**
     * Checks that the samples 1 can be set.
     */
    @Test
    void setSamples1_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        final var samples1 = new ArrayList<Point2D>();
        refiner.setSamples1(samples1);

        assertSame(samples1, refiner.getSamples1());
    }

    /**
     * Checks the default samples 2.
     */
    @Test
    void getSamples2_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertNull(refiner.getSamples2());
    }

    /**
     * Checks that the samples 2 can be set.
     */
    @Test
    void setSamples2_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        final var samples2 = new ArrayList<Point2D>();
        refiner.setSamples2(samples2);

        assertSame(samples2, refiner.getSamples2());
    }

    /**
     * Checks the default inliers.
     */
    @Test
    void getInliers_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertNull(refiner.getInliers());
    }

    /**
     * Checks that the inliers can be set.
     */
    @Test
    void setInliers_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        final var inliers = new BitSet(NUM_SAMPLES);
        refiner.setInliers(inliers);

        assertSame(inliers, refiner.getInliers());
    }

    /**
     * Checks the default residuals.
     */
    @Test
    void getResiduals_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertNull(refiner.getResiduals());
    }

    /**
     * Checks that the residuals can be set.
     */
    @Test
    void setResiduals_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        final var residuals = new double[NUM_SAMPLES];
        refiner.setResiduals(residuals);

        assertSame(residuals, refiner.getResiduals());
    }

    /**
     * Checks the default number of inliers.
     */
    @Test
    void getNumInliers_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertEquals(0, refiner.getNumInliers());
    }

    /**
     * Checks that the number of inliers can be set.
     */
    @Test
    void setNumInliers_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        refiner.setNumInliers(NUM_INLIERS);

        assertEquals(NUM_INLIERS, refiner.getNumInliers());
    }

    /**
     * Checks that inliers data sets inliers, residuals and number of inliers.
     */
    @Test
    void setInliersData_whenValid_updatesValues() throws LockedException {
        final var numPoints = MIN_NUM_POINTS;
        final var inliers = new BitSet(numPoints);
        final var res = new double[numPoints];
        final var inliersData = mockInliersData(inliers, res, numPoints);
        final var numInliers = inliersData.getNumInliers();

        final var refiner = new HomogeneousRightEpipoleRefiner();

        // check default values
        assertNull(refiner.getInliers());
        assertNull(refiner.getResiduals());
        assertEquals(0, refiner.getNumInliers());

        // set new value
        refiner.setInliersData(inliersData);

        // check correctness
        assertSame(inliers, refiner.getInliers());
        assertSame(res, refiner.getResiduals());
        assertEquals(numInliers, refiner.getNumInliers());
    }

    /**
     * Checks the default initial estimation.
     */
    @Test
    void getInitialEstimation_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertNull(refiner.getInitialEstimation());
    }

    /**
     * Checks that the initial estimation can be set.
     */
    @Test
    void setInitialEstimation_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        final var initialEstimation = new HomogeneousPoint2D();
        refiner.setInitialEstimation(initialEstimation);

        assertSame(initialEstimation, refiner.getInitialEstimation());
    }

    /**
     * Checks the default covariance flag.
     */
    @Test
    void isCovarianceKept_whenDefault_returnsDefaultValue() {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        assertFalse(refiner.isCovarianceKept());
    }

    /**
     * Checks that the covariance flag can be set.
     */
    @Test
    void setCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var refiner = new HomogeneousRightEpipoleRefiner();

        refiner.setCovarianceKept(true);

        assertTrue(refiner.isCovarianceKept());
    }

    /**
     * Checks that refinement recovers the epipole, notifying the listener while the refiner is locked.
     */
    @Test
    void refine_whenNoisyEpipole_recoversEpipoleAndNotifiesListener() throws GeometryException, AlgebraException,
            RobustEstimatorException {
        stubListenerToCheckLocked();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var camera1 = new PinholeCamera();
            final var camera2 = new PinholeCamera();
            final var groundTruthFundamentalMatrix = new FundamentalMatrix();
            final var samples1 = new ArrayList<Point2D>();
            final var samples2 = new ArrayList<Point2D>();
            final var homography = generateHomography(camera1, camera2, groundTruthFundamentalMatrix, samples1,
                    samples2);

            final var numPoints = samples1.size();
            final var inliers = new BitSet(numPoints);
            inliers.set(0, numPoints);
            final var residuals = new double[numPoints];
            Arrays.fill(residuals, 1.0);

            groundTruthFundamentalMatrix.normalize();
            groundTruthFundamentalMatrix.computeEpipoles();
            final var groundTruthRightEpipole = groundTruthFundamentalMatrix.getRightEpipole();

            // add noise to epipole
            final var noiseRandomizer = new GaussianRandomizer(0.0, ERROR_STD);
            final var noiseX = noiseRandomizer.nextDouble();
            final var noiseY = noiseRandomizer.nextDouble();
            final var noisyRightEpipole = new HomogeneousPoint2D(groundTruthRightEpipole.getInhomX() + noiseX,
                    groundTruthRightEpipole.getInhomY() + noiseY, 1.0);
            noisyRightEpipole.normalize();

            final var refiner = new HomogeneousRightEpipoleRefiner(noisyRightEpipole, true, inliers,
                    residuals, numPoints, samples1, samples2, ERROR_STD, homography);
            refiner.setListener(listener);

            clearInvocations(listener);
            verify(listener, never()).onRefineStart(any(), any());
            verify(listener, never()).onRefineEnd(any(), any(), any(), anyBoolean());

            final var refinedEpipole1 = new HomogeneousPoint2D();
            refiner.refine(refinedEpipole1);
            final var refinedEpipole2 = refiner.refine();

            verify(listener, times(2)).onRefineStart(eq(refiner), any());
            verify(listener, times(2)).onRefineEnd(eq(refiner), any(), any(), anyBoolean());

            refinedEpipole1.normalize();
            refinedEpipole2.normalize();

            if (!refinedEpipole1.equals(groundTruthRightEpipole, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(refinedEpipole1.equals(groundTruthRightEpipole, ABSOLUTE_ERROR));
            if (!refinedEpipole2.equals(groundTruthRightEpipole, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(refinedEpipole2.equals(groundTruthRightEpipole, ABSOLUTE_ERROR));

            final var refinedFundamentalMatrix1 = new FundamentalMatrix();
            HomogeneousRightEpipoleRefiner.computeFundamentalMatrix(homography, refinedEpipole1,
                    refinedFundamentalMatrix1);
            refinedFundamentalMatrix1.normalize();

            final var refinedFundamentalMatrix2 = new FundamentalMatrix();
            HomogeneousRightEpipoleRefiner.computeFundamentalMatrix(homography, new HomogeneousPoint2D(refinedEpipole2),
                    refinedFundamentalMatrix2);
            refinedFundamentalMatrix2.normalize();

            // check correctness
            if (!groundTruthFundamentalMatrix.getInternalMatrix().equals(
                    refinedFundamentalMatrix1.getInternalMatrix(), ABSOLUTE_ERROR)
                    && !groundTruthFundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(NEGATE).equals(
                            refinedFundamentalMatrix1.getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(groundTruthFundamentalMatrix.getInternalMatrix().equals(
                    refinedFundamentalMatrix1.getInternalMatrix(), ABSOLUTE_ERROR)
                    || groundTruthFundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(NEGATE)
                    .equals(refinedFundamentalMatrix1.getInternalMatrix(), ABSOLUTE_ERROR));

            if (!groundTruthFundamentalMatrix.getInternalMatrix().equals(
                    refinedFundamentalMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    && !groundTruthFundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(NEGATE)
                    .equals(refinedFundamentalMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(groundTruthFundamentalMatrix.getInternalMatrix().equals(
                    refinedFundamentalMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    || groundTruthFundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(NEGATE)
                    .equals(refinedFundamentalMatrix2.getInternalMatrix(), ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Sets up two random cameras, their fundamental matrix and projections of coplanar points, and estimates the
     * homography relating those projections.
     *
     * @param camera1           first camera to be set up.
     * @param camera2           second camera to be set up.
     * @param fundamentalMatrix fundamental matrix to be set from both cameras.
     * @param projectedPoints1  list to be filled with points projected by the first camera.
     * @param projectedPoints2  list to be filled with points projected by the second camera.
     * @return estimated homography, or null if no point in front of both cameras could be generated.
     * @throws GeometryException        if a geometric computation fails.
     * @throws AlgebraException         if a numerical computation fails.
     * @throws RobustEstimatorException if the homography cannot be estimated.
     */
    private static Transformation2D generateHomography(
            final PinholeCamera camera1, final PinholeCamera camera2, final FundamentalMatrix fundamentalMatrix,
            final List<Point2D> projectedPoints1, final List<Point2D> projectedPoints2) throws GeometryException,
            AlgebraException, RobustEstimatorException {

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

        camera1.setIntrinsicAndExtrinsicParameters(intrinsic, rotation1, center1);
        camera2.setIntrinsicAndExtrinsicParameters(intrinsic, rotation2, center2);

        fundamentalMatrix.setFromPairOfCameras(camera1, camera2);

        // create 3D points laying in front of both cameras an in a plane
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
                ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), AVERAGE_FACTOR);

        final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
        plane.normalize();

        final var planeA = plane.getA();
        final var planeB = plane.getB();
        final var planeC = plane.getC();
        final var planeD = plane.getD();

        final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

        HomogeneousPoint3D point3D;
        projectedPoints1.clear();
        projectedPoints2.clear();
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
                    return null;
                }
                numTry++;
            } while (!front1 || !front2);

            // check that 3D point is in front of both cameras
            assertTrue(front1);
            assertTrue(front2);

            // project 3D point into both cameras
            projectedPoints1.add(camera1.project(point3D));
            projectedPoints2.add(camera2.project(point3D));
        }

        // estimate homography
        final var homographyEstimator = ProjectiveTransformation2DRobustEstimator.createFromPoints(projectedPoints1,
                projectedPoints2, RobustEstimatorMethod.LMEDS);

        return homographyEstimator.estimate();
    }

    /**
     * Creates inliers data returning the provided values.
     *
     * @param inliers    set of inliers.
     * @param residuals  residuals of the samples.
     * @param numInliers number of inliers.
     * @return mocked inliers data.
     */
    private static InliersData mockInliersData(final BitSet inliers, final double[] residuals, final int numInliers) {
        final var inliersData = mock(InliersData.class);
        when(inliersData.getInliers()).thenReturn(inliers);
        when(inliersData.getResiduals()).thenReturn(residuals);
        when(inliersData.getNumInliers()).thenReturn(numInliers);
        return inliersData;
    }

    /**
     * Makes the listener check that the refiner is locked on every notification.
     */
    private void stubListenerToCheckLocked() {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onRefineStart(any(), any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onRefineEnd(any(), any(), any(), anyBoolean());
    }

    /**
     * Checks that a refiner is locked and rejects modifications.
     *
     * @param refiner refiner to check.
     */
    private static void assertLocked(final HomogeneousRightEpipoleRefiner refiner) {
        assertTrue(refiner.isLocked());
        assertThrows(LockedException.class, () -> refiner.setRefinementStandardDeviation(0.0));
        assertThrows(LockedException.class, () -> refiner.setHomography(null));
        assertThrows(LockedException.class, refiner::refine);
        assertThrows(LockedException.class, () -> refiner.refine(new HomogeneousPoint2D()));
    }
}
