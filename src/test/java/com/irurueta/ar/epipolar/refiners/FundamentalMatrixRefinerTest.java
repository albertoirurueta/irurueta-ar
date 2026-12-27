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

import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.estimators.RANSACFundamentalMatrixRobustEstimator;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.geometry.refiners.RefinerListener;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyBoolean;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;

/**
 * Tests for {@link FundamentalMatrixRefiner}.
 */
@ExtendWith(MockitoExtension.class)
class FundamentalMatrixRefinerTest {

    /**
     * Minimum number of points.
     */
    private static final int MIN_POINTS = 100;

    /**
     * Maximum number of points.
     */
    private static final int MAX_POINTS = 500;

    /**
     * Minimum random value.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /**
     * Maximum random value.
     */
    private static final double MAX_RANDOM_VALUE = -50.0;

    /**
     * Minimum focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 110.0;

    /**
     * Maximum focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 130.0;

    /**
     * Minimum skewness.
     */
    private static final double MIN_SKEWNESS = -0.001;

    /**
     * Maximum skewness.
     */
    private static final double MAX_SKEWNESS = 0.001;

    /**
     * Minimum principal point coordinate.
     */
    private static final double MIN_PRINCIPAL_POINT = 90.0;

    /**
     * Maximum principal point coordinate.
     */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /**
     * Minimum rotation angle in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = 10.0;

    /**
     * Maximum rotation angle in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 15.0;

    /**
     * Minimum separation between cameras.
     */
    private static final double MIN_CAMERA_SEPARATION = 130.0;

    /**
     * Maximum separation between cameras.
     */
    private static final double MAX_CAMERA_SEPARATION = 150.0;

    /**
     * Percentage of outliers.
     */
    private static final int PERCENTAGE_OUTLIERS = 20;

    /**
     * Upper bound of the random percentage used to decide outliers.
     */
    private static final int PERCENT_SCALE = 100;

    /**
     * Standard deviation of the error added to outliers.
     */
    private static final double STD_ERROR = 10.0;

    /**
     * Inlier threshold of the robust estimator.
     */
    private static final double THRESHOLD = 1e-6;

    /**
     * Maximum number of attempts to obtain a valid result.
     */
    private static final int TIMES = 100;

    /**
     * Seeds of the noisy sequences used to check that refinement lowers the error.
     */
    private static final int NOISE_SEEDS = 10;

    /**
     * Number of matched points of a noisy sequence.
     */
    private static final int NOISY_POINTS = 100;

    /**
     * Standard deviation, in pixels, of the noise added to the matched points.
     */
    private static final double NOISE_STD = 0.5;

    /**
     * Standard deviation of the fitting of noisy samples, in pixels.
     */
    private static final double REFINEMENT_STD = 1.0;

    /**
     * Perturbation of the elements of the fundamental matrix, relative to each element, of the initial estimation.
     */
    private static final double PERTURBATION = 0.01;

    /**
     * Focal length of the cameras of noisy sequences, in pixels.
     */
    private static final double NOISY_FOCAL_LENGTH = 1000.0;

    /**
     * Principal point coordinate of the cameras of noisy sequences, in pixels.
     */
    private static final double NOISY_PRINCIPAL_POINT = 500.0;

    /**
     * Rotation of the second camera of noisy sequences, in radians.
     */
    private static final double NOISY_ANGLE = 0.1;

    /**
     * Baseline of the cameras of noisy sequences.
     */
    private static final double NOISY_BASELINE = 1.0;

    /**
     * Half the size of the cube containing the points of noisy sequences.
     */
    private static final double NOISY_HALF_SIZE = 2.0;

    /**
     * Depth of the center of the points of noisy sequences.
     */
    private static final double NOISY_DEPTH = 10.0;

    /**
     * Tolerance used to compare covariances, relative to their largest element.
     */
    private static final double COVARIANCE_TOLERANCE = 1e-9;

    /**
     * Listener notified by the refiner under test.
     */
    @Mock
    private RefinerListener<FundamentalMatrix> listener;

    /**
     * Checks the values set by the empty constructor.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var refiner = new FundamentalMatrixRefiner();

        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);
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
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();
        final var fundamentalMatrix = estimator.estimate();
        final var inliersData = estimator.getInliersData();
        final var inliers = inliersData.getInliers();
        final var residuals = inliersData.getResiduals();
        final var numInliers = inliersData.getNumInliers();
        final var refinementStandardDeviation = estimator.getThreshold();
        final var samples1 = estimator.getLeftPoints();
        final var samples2 = estimator.getRightPoints();

        assertNotNull(fundamentalMatrix);
        assertNotNull(inliersData);

        final var refiner = new FundamentalMatrixRefiner(fundamentalMatrix, true, inliers, residuals, numInliers,
                samples1, samples2, refinementStandardDeviation);

        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(samples1, refiner.getSamples1());
        assertSame(samples2, refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(numInliers, refiner.getNumInliers());
        assertEquals(samples1.size(), refiner.getTotalSamples());
        assertSame(fundamentalMatrix, refiner.getInitialEstimation());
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
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();
        final var fundamentalMatrix = estimator.estimate();
        final var inliersData = estimator.getInliersData();
        final var inliers = inliersData.getInliers();
        final var residuals = inliersData.getResiduals();
        final var numInliers = inliersData.getNumInliers();
        final var refinementStandardDeviation = estimator.getThreshold();
        final var samples1 = estimator.getLeftPoints();
        final var samples2 = estimator.getRightPoints();

        assertNotNull(fundamentalMatrix);
        assertNotNull(inliersData);

        final var refiner = new FundamentalMatrixRefiner(fundamentalMatrix, true, inliersData, samples1, samples2,
                refinementStandardDeviation);

        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
        assertSame(samples1, refiner.getSamples1());
        assertSame(samples2, refiner.getSamples2());
        assertTrue(refiner.isReady());
        assertSame(inliers, refiner.getInliers());
        assertSame(residuals, refiner.getResiduals());
        assertEquals(numInliers, refiner.getNumInliers());
        assertEquals(samples1.size(), refiner.getTotalSamples());
        assertSame(fundamentalMatrix, refiner.getInitialEstimation());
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
        final var refiner = new FundamentalMatrixRefiner();

        assertNull(refiner.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() {
        final var refiner = new FundamentalMatrixRefiner();

        refiner.setListener(listener);

        assertSame(listener, refiner.getListener());
    }

    /**
     * Checks the default refinement standard deviation.
     */
    @Test
    void getRefinementStandardDeviation_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertEquals(0.0, refiner.getRefinementStandardDeviation(), 0.0);
    }

    /**
     * Checks that the refinement standard deviation can be set.
     */
    @Test
    void setRefinementStandardDeviation_whenValid_updatesValue() throws LockedException {
        final var refiner = new FundamentalMatrixRefiner();

        final var randomizer = new UniformRandomizer();
        final var refinementStandardDeviation = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        refiner.setRefinementStandardDeviation(refinementStandardDeviation);

        assertEquals(refinementStandardDeviation, refiner.getRefinementStandardDeviation(), 0.0);
    }

    /**
     * Checks the default samples 1.
     */
    @Test
    void getSamples1_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertNull(refiner.getSamples1());
    }

    /**
     * Checks that the samples 1 can be set.
     */
    @Test
    void setSamples1_whenValid_updatesValue() throws LockedException {
        final var estimator = createRobustEstimator();
        final var samples1 = estimator.getLeftPoints();

        final var refiner = new FundamentalMatrixRefiner();

        refiner.setSamples1(samples1);

        assertSame(samples1, refiner.getSamples1());
    }

    /**
     * Checks the default samples 2.
     */
    @Test
    void getSamples2_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertNull(refiner.getSamples2());
    }

    /**
     * Checks that the samples 2 can be set.
     */
    @Test
    void setSamples2_whenValid_updatesValue() throws LockedException {
        final var estimator = createRobustEstimator();
        final var samples2 = estimator.getRightPoints();

        final var refiner = new FundamentalMatrixRefiner();

        refiner.setSamples2(samples2);

        assertSame(samples2, refiner.getSamples2());
    }

    /**
     * Checks the default inliers.
     */
    @Test
    void getInliers_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertNull(refiner.getInliers());
    }

    /**
     * Checks that the inliers can be set.
     */
    @Test
    void setInliers_whenValid_updatesValue() throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();
        final var inliers = inliersData.getInliers();

        final var refiner = new FundamentalMatrixRefiner();

        refiner.setInliers(inliers);

        assertSame(inliers, refiner.getInliers());
    }

    /**
     * Checks the default residuals.
     */
    @Test
    void getResiduals_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertNull(refiner.getResiduals());
    }

    /**
     * Checks that the residuals can be set.
     */
    @Test
    void setResiduals_whenValid_updatesValue() throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();
        final var residuals = inliersData.getResiduals();

        final var refiner = new FundamentalMatrixRefiner();

        refiner.setResiduals(residuals);

        assertSame(residuals, refiner.getResiduals());
    }

    /**
     * Checks the default number of inliers.
     */
    @Test
    void getNumInliers_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertEquals(0, refiner.getNumInliers());
    }

    /**
     * Checks that the number of inliers can be set.
     */
    @Test
    void setNumInliers_whenValid_updatesValue() throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();
        final var numInliers = inliersData.getNumInliers();

        final var refiner = new FundamentalMatrixRefiner();

        refiner.setNumInliers(numInliers);

        assertEquals(numInliers, refiner.getNumInliers());
    }

    /**
     * Checks that a zero number of inliers is rejected.
     */
    @Test
    void setNumInliers_whenZero_throwsIllegalArgumentException() {
        final var refiner = new FundamentalMatrixRefiner();

        assertThrows(IllegalArgumentException.class, () -> refiner.setNumInliers(0));
    }

    /**
     * Checks that inliers data sets inliers, residuals and number of inliers.
     */
    @Test
    void setInliersData_whenValid_updatesValues() throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = createRobustEstimator();

        assertNotNull(estimator.estimate());
        final var inliersData = estimator.getInliersData();

        final var refiner = new FundamentalMatrixRefiner();

        // check default values
        assertNull(refiner.getInliers());
        assertNull(refiner.getResiduals());
        assertEquals(0, refiner.getNumInliers());

        // set new value
        refiner.setInliersData(inliersData);

        // check correctness
        assertSame(inliersData.getInliers(), refiner.getInliers());
        assertSame(inliersData.getResiduals(), refiner.getResiduals());
        assertEquals(inliersData.getNumInliers(), refiner.getNumInliers());
    }

    /**
     * Checks the default initial estimation.
     */
    @Test
    void getInitialEstimation_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertNull(refiner.getInitialEstimation());
    }

    /**
     * Checks that the initial estimation can be set.
     */
    @Test
    void setInitialEstimation_whenValid_updatesValue() throws LockedException {
        final var refiner = new FundamentalMatrixRefiner();

        final var fundamentalMatrix = new FundamentalMatrix();
        refiner.setInitialEstimation(fundamentalMatrix);

        assertSame(fundamentalMatrix, refiner.getInitialEstimation());
    }

    /**
     * Checks the default covariance flag.
     */
    @Test
    void isCovarianceKept_whenDefault_returnsDefaultValue() {
        final var refiner = new FundamentalMatrixRefiner();

        assertFalse(refiner.isCovarianceKept());
    }

    /**
     * Checks that the covariance flag can be set.
     */
    @Test
    void setCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var refiner = new FundamentalMatrixRefiner();

        refiner.setCovarianceKept(true);

        assertTrue(refiner.isCovarianceKept());
    }

    /**
     * Checks that refinement notifies the listener, locks the refiner and gives repeatable results.
     */
    @Test
    void refine_whenValidInput_notifiesListenerAndReturnsSameResult() throws LockedException, NotReadyException,
            RobustEstimatorException, RefinerException, NotAvailableException {
        stubListenerToCheckLocked();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var estimator = createRobustEstimator();

            final var fundamentalMatrix = estimator.estimate();
            final var inliersData = estimator.getInliersData();
            final var refinementStandardDeviation = estimator.getThreshold();
            final var samples1 = estimator.getLeftPoints();
            final var samples2 = estimator.getRightPoints();

            final var refiner = new FundamentalMatrixRefiner(fundamentalMatrix, true, inliersData,
                    samples1, samples2, refinementStandardDeviation);
            refiner.setListener(listener);

            final var result1 = new FundamentalMatrix();

            clearInvocations(listener);
            verify(listener, never()).onRefineStart(any(), any());
            verify(listener, never()).onRefineEnd(any(), any(), any(), anyBoolean());

            if (!refiner.refine(result1)) {
                continue;
            }

            final var result2 = refiner.refine();

            verify(listener, times(2)).onRefineStart(eq(refiner), any());
            verify(listener, times(2)).onRefineEnd(eq(refiner), any(), any(), anyBoolean());

            result1.normalize();
            result2.normalize();

            assertEquals(result1.getInternalMatrix(), result2.getInternalMatrix());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Refines a perturbed matrix on noisy samples, expecting a lower error and a matrix of rank 2.
     */
    @Test
    void refine_whenNoise_reducesError() throws Exception {
        for (var seed = 0; seed < NOISE_SEEDS; seed++) {
            final var refiner = createNoisyRefiner(seed);
            final var initialError = totalError(refiner.getInitialEstimation(), refiner);

            final var result = new FundamentalMatrix();
            final var errorDecreased = refiner.refine(result);

            assertTrue(errorDecreased);
            assertTrue(totalError(result, refiner) < initialError);
            assertEquals(FundamentalMatrix.FUNDAMENTAL_MATRIX_RANK, Utils.rank(result.getInternalMatrix()));
        }
    }

    /**
     * Refines keeping the covariance, expecting a symmetric 9x9 covariance with non negative variances.
     */
    @Test
    void refine_whenCovarianceKept_returnsNineByNineCovariance() throws Exception {
        final var refiner = createNoisyRefiner(0);
        refiner.setCovarianceKept(true);

        final var result = refiner.refine();

        assertNotNull(result);
        final var covariance = refiner.getCovariance();
        final var size = FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS * FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS;
        assertEquals(size, covariance.getRows());
        assertEquals(size, covariance.getColumns());
        final var tolerance = COVARIANCE_TOLERANCE * Utils.normInf(covariance);
        for (var i = 0; i < size; i++) {
            assertTrue(covariance.getElementAt(i, i) >= 0.0);
            for (var j = 0; j < size; j++) {
                assertEquals(covariance.getElementAt(i, j), covariance.getElementAt(j, i), tolerance);
            }
        }
    }

    /**
     * Creates a RANSAC estimator for two random cameras, with outliers added to the matched points.
     *
     * @return a ready to use estimator.
     * @throws LockedException if the estimator is locked.
     */
    private RANSACFundamentalMatrixRobustEstimator createRobustEstimator() throws LockedException {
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

        // add outliers
        final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);

        final var leftPointsWithError = new ArrayList<Point2D>();
        for (final var leftPoint : leftPoints) {
            if (randomizer.nextInt(0, PERCENT_SCALE) < PERCENTAGE_OUTLIERS) {
                // outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorX,
                        leftPoint.getInhomY() + errorY, 1.0));
            } else {
                // inlier
                leftPointsWithError.add(leftPoint);
            }
        }

        final var rightPointsWithError = new ArrayList<Point2D>();
        for (final var rightPoint : rightPoints) {
            if (randomizer.nextInt(0, PERCENT_SCALE) < PERCENTAGE_OUTLIERS) {
                // outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                rightPointsWithError.add(new HomogeneousPoint2D(rightPoint.getInhomX() + errorX,
                        rightPoint.getInhomY() + errorY, 1.0));
            } else {
                // inlier
                rightPointsWithError.add(rightPoint);
            }
        }

        // create fundamental matrix estimator
        final var estimator = new RANSACFundamentalMatrixRobustEstimator(leftPointsWithError, rightPointsWithError);
        estimator.setThreshold(THRESHOLD);
        estimator.setComputeAndKeepInliersEnabled(true);
        estimator.setComputeAndKeepResidualsEnabled(true);
        estimator.setResultRefined(false);
        estimator.setCovarianceKept(false);

        return estimator;
    }

    /**
     * Creates a refiner for two cameras observing points with noise, starting from a perturbed fundamental matrix.
     *
     * @param seed seed of the random values.
     * @return a ready to use refiner.
     * @throws Exception if the sequence cannot be created.
     */
    private static FundamentalMatrixRefiner createNoisyRefiner(final int seed) throws Exception {
        final var random = new Random(seed);
        final var uniform = new UniformRandomizer(random);
        final var noise = new GaussianRandomizer(random, 0.0, NOISE_STD);

        final var intrinsic = new PinholeCameraIntrinsicParameters(NOISY_FOCAL_LENGTH, NOISY_FOCAL_LENGTH,
                NOISY_PRINCIPAL_POINT, NOISY_PRINCIPAL_POINT, 0.0);
        final var camera1 = new PinholeCamera(intrinsic, new MatrixRotation3D(),
                new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        final var camera2 = new PinholeCamera(intrinsic, new MatrixRotation3D(0.0, NOISY_ANGLE, 0.0),
                new InhomogeneousPoint3D(NOISY_BASELINE, 0.0, 0.0));

        final var samples1 = new ArrayList<Point2D>();
        final var samples2 = new ArrayList<Point2D>();
        final var inliers = new BitSet(NOISY_POINTS);
        for (var i = 0; i < NOISY_POINTS; i++) {
            final var point = new InhomogeneousPoint3D(uniform.nextDouble(-NOISY_HALF_SIZE, NOISY_HALF_SIZE),
                    uniform.nextDouble(-NOISY_HALF_SIZE, NOISY_HALF_SIZE),
                    NOISY_DEPTH + uniform.nextDouble(-NOISY_HALF_SIZE, NOISY_HALF_SIZE));
            samples1.add(addNoise(camera1.project(point), noise));
            samples2.add(addNoise(camera2.project(point), noise));
            inliers.set(i);
        }

        final var exact = new FundamentalMatrix(camera1, camera2);
        exact.normalize();
        final var matrix = exact.getInternalMatrix();
        for (var i = 0; i < FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS; i++) {
            for (var j = 0; j < FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS; j++) {
                matrix.setElementAt(i, j,
                        matrix.getElementAt(i, j) * (1.0 + uniform.nextDouble(-PERTURBATION, PERTURBATION)));
            }
        }
        // perturbation breaks rank 2, which is restored by removing the smallest singular value
        final var decomposer = new SingularValueDecomposer(matrix);
        decomposer.decompose();
        final var singularValues = decomposer.getW();
        final var last = FundamentalMatrix.FUNDAMENTAL_MATRIX_RANK;
        singularValues.setElementAt(last, last, 0.0);
        final var initial = new FundamentalMatrix(decomposer.getU().multiplyAndReturnNew(singularValues)
                .multiplyAndReturnNew(decomposer.getV().transposeAndReturnNew()));

        return new FundamentalMatrixRefiner(initial, false, inliers, new double[NOISY_POINTS], NOISY_POINTS,
                samples1, samples2, REFINEMENT_STD);
    }

    /**
     * Adds noise to a point.
     *
     * @param point point to add noise to.
     * @param noise generator of the noise of each coordinate.
     * @return a noisy point.
     */
    private static Point2D addNoise(final Point2D point, final GaussianRandomizer noise) {
        return new HomogeneousPoint2D(point.getInhomX() + noise.nextDouble(),
                point.getInhomY() + noise.nextDouble(), 1.0);
    }

    /**
     * Computes the sum of the mean distances of all the samples of a refiner to their epipolar lines.
     *
     * @param fundamentalMatrix matrix defining the epipolar lines.
     * @param refiner           refiner holding the samples.
     * @return total error.
     * @throws NotReadyException if the matrix is not defined.
     */
    private static double totalError(
            final FundamentalMatrix fundamentalMatrix, final FundamentalMatrixRefiner refiner)
            throws NotReadyException {
        return RefinementSupport.totalResidual(fundamentalMatrix, refiner.getInliers(), refiner.getSamples1(),
                refiner.getSamples2(), new Line2D());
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
     * Checks that a refiner is locked and rejects any modification.
     *
     * @param refiner refiner to check.
     */
    private static void assertLocked(final FundamentalMatrixRefiner refiner) {
        assertTrue(refiner.isLocked());
        assertThrows(LockedException.class, () -> refiner.setInitialEstimation(null));
        assertThrows(LockedException.class, () -> refiner.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> refiner.refine(null));
        assertThrows(LockedException.class, refiner::refine);
        assertThrows(LockedException.class, () -> refiner.setInliers(null));
        assertThrows(LockedException.class, () -> refiner.setResiduals(null));
        assertThrows(LockedException.class, () -> refiner.setNumInliers(0));
        assertThrows(LockedException.class, () -> refiner.setInliersData(null));
        assertThrows(LockedException.class, () -> refiner.setSamples1(null));
        assertThrows(LockedException.class, () -> refiner.setSamples2(null));
        assertThrows(LockedException.class, () -> refiner.setRefinementStandardDeviation(0.0));
    }
}
