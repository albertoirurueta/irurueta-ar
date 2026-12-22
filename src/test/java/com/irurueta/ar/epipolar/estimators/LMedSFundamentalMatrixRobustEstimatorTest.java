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

import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;
import org.mockito.stubbing.Answer;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/** Unit tests of {@link LMedSFundamentalMatrixRobustEstimator}. */
@ExtendWith(MockitoExtension.class)
class LMedSFundamentalMatrixRobustEstimatorTest {

    /** Minimum number of points required by the affine algorithm. */
    private static final int MIN_REQUIRED_POINTS_AFFINE = 4;

    /** Minimum number of points required by the seven points algorithm. */
    private static final int MIN_REQUIRED_POINTS_7 = 7;

    /** Minimum number of points required by the eight points algorithm. */
    private static final int MIN_REQUIRED_POINTS_8 = 8;

    /** Minimum number of simulated points. */
    private static final int MIN_POINTS = 100;

    /** Maximum number of simulated points. */
    private static final int MAX_POINTS = 500;

    /** Tolerance of the estimated epipolar geometry. */
    private static final double ABSOLUTE_ERROR = 5e-6;

    /** Minimum coordinate of the simulated points and camera centers. */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /** Maximum coordinate of the simulated points and camera centers. */
    private static final double MAX_RANDOM_VALUE = -50.0;

    /** Minimum focal length of the simulated cameras. */
    private static final double MIN_FOCAL_LENGTH = 110.0;

    /** Maximum focal length of the simulated cameras. */
    private static final double MAX_FOCAL_LENGTH = 130.0;

    /** Minimum skewness of the simulated cameras. */
    private static final double MIN_SKEWNESS = -0.001;

    /** Maximum skewness of the simulated cameras. */
    private static final double MAX_SKEWNESS = 0.001;

    /** Minimum principal point coordinate of the simulated cameras. */
    private static final double MIN_PRINCIPAL_POINT = 90.0;

    /** Maximum principal point coordinate of the simulated cameras. */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /** Minimum Euler angle of the second camera, in degrees. */
    private static final double MIN_ANGLE_DEGREES = 10.0;

    /** Maximum Euler angle of the second camera, in degrees. */
    private static final double MAX_ANGLE_DEGREES = 15.0;

    /** Minimum separation between the camera centers on each axis. */
    private static final double MIN_CAMERA_SEPARATION = 130.0;

    /** Maximum separation between the camera centers on each axis. */
    private static final double MAX_CAMERA_SEPARATION = 150.0;

    /** Maximum number of repetitions of the estimations. */
    private static final int TIMES = 100;

    /** Percentage of projected points that are outliers. */
    private static final int PERCENTAGE_OUTLIERS = 20;

    /** Standard deviation of the error added to outliers. */
    private static final double STD_ERROR = 10.0;

    /** Stop threshold of the robust estimator. */
    private static final double STOP_THRESHOLD = 1e-9;

    /** Upper bound of a random percentage. */
    private static final int PERCENTAGE_SCALE = 100;

    /** Percentage of outliers of the seeded estimation. */
    private static final int SEEDED_PERCENTAGE_OUTLIERS = 30;

    /** Seed of the robust estimator. */
    private static final long SEED = 1234L;

    /** Stop threshold set on the estimator. */
    private static final double NEW_THRESHOLD = 0.5;

    /** Progress delta set on the estimator. */
    private static final float NEW_PROGRESS_DELTA = 0.5f;

    /** Confidence set on the estimator. */
    private static final double NEW_CONFIDENCE = 0.5;

    /** Maximum number of iterations set on the estimator. */
    private static final int NEW_MAX_ITERATIONS = 10;

    /** Listener notified by the estimators under test. */
    @Mock
    private FundamentalMatrixRobustEstimatorListener listener;

    /** Constructor without arguments sets default values. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertDefaultValues(estimator);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());
    }

    /** Constructor with a listener sets it and default values. */
    @Test
    void constructor_whenListenerProvided_setsListener() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator(listener);

        assertDefaultValues(estimator);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isReady());
    }

    /** Constructor with points sets them and default values. */
    @Test
    void constructor_whenPointsProvided_setsPoints() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var estimator = new LMedSFundamentalMatrixRobustEstimator(leftPoints, rightPoints);

        assertDefaultValues(estimator);
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertTrue(estimator.isReady());
    }

    /** Constructor rejects empty points. */
    @Test
    void constructor_whenPointsAreEmpty_throwsIllegalArgumentException() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var emptyPoints = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSFundamentalMatrixRobustEstimator(emptyPoints, rightPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSFundamentalMatrixRobustEstimator(leftPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSFundamentalMatrixRobustEstimator(emptyPoints, emptyPoints));
    }

    /** Constructor with points and a listener sets both. */
    @Test
    void constructor_whenPointsAndListenerProvided_setsBoth() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var estimator = new LMedSFundamentalMatrixRobustEstimator(leftPoints, rightPoints, listener);

        assertDefaultValues(estimator);
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertTrue(estimator.isReady());
    }

    /** Constructor with a listener rejects empty points. */
    @Test
    void constructor_whenEmptyPointsAndListener_throwsIllegalArgumentException() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var emptyPoints = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSFundamentalMatrixRobustEstimator(emptyPoints, rightPoints, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSFundamentalMatrixRobustEstimator(leftPoints, emptyPoints, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSFundamentalMatrixRobustEstimator(emptyPoints, emptyPoints, listener));
    }

    /** The default non robust estimator method is returned. */
    @Test
    void getNonRobustFundamentalMatrixEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(MIN_REQUIRED_POINTS_7, estimator.getMinRequiredPoints());
    }

    /** A valid non robust estimator method is stored. */
    @Test
    void setNonRobustFundamentalMatrixEstimatorMethod_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setNonRobustFundamentalMatrixEstimatorMethod(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        // check correctness
        assertEquals(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(MIN_REQUIRED_POINTS_8, estimator.getMinRequiredPoints());
    }

    /** The default stop threshold is returned. */
    @Test
    void getStopThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertEquals(LMedSFundamentalMatrixRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
    }

    /** A valid stop threshold is stored. */
    @Test
    void setStopThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setStopThreshold(NEW_THRESHOLD);

        // check correctness
        assertEquals(NEW_THRESHOLD, estimator.getStopThreshold(), 0.0);
    }

    /** A zero stop threshold is rejected. */
    @Test
    void setStopThreshold_whenZero_throwsIllegalArgumentException() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setStopThreshold(0.0));
    }

    /** No points are set by default. */
    @Test
    void getPoints_whenDefault_returnsNull() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertFalse(estimator.isReady());
    }

    /** Valid points are stored and make the estimator ready. */
    @Test
    void setPoints_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        for (var i = 0; i < MIN_REQUIRED_POINTS_7; i++) {
            leftPoints.add(Point2D.create());
            rightPoints.add(Point2D.create());
        }

        estimator.setPoints(leftPoints, rightPoints);

        // check correctness
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertTrue(estimator.isReady());
    }

    /** Empty points are rejected. */
    @Test
    void setPoints_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        for (var i = 0; i < MIN_REQUIRED_POINTS_7; i++) {
            leftPoints.add(Point2D.create());
            rightPoints.add(Point2D.create());
        }

        final var emptyPoints = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, rightPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(leftPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, emptyPoints));
    }

    /** No listener is set by default. */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
    }

    /** A listener is stored and reported as available. */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setListener(listener);

        // check correctness
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /** The default progress delta is returned. */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /** A valid progress delta is stored. */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setProgressDelta(NEW_PROGRESS_DELTA);

        // check correctness
        assertEquals(NEW_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /** A negative progress delta is rejected. */
    @Test
    void setProgressDelta_whenNegative_throwsIllegalArgumentException() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
    }

    /** A progress delta greater than one is rejected. */
    @Test
    void setProgressDelta_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /** The default confidence is returned. */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /** A valid confidence is stored. */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setConfidence(NEW_CONFIDENCE);

        // check correctness
        assertEquals(NEW_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /** A negative confidence is rejected. */
    @Test
    void setConfidence_whenNegative_throwsIllegalArgumentException() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
    }

    /** A confidence greater than one is rejected. */
    @Test
    void setConfidence_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /** The default maximum number of iterations is returned. */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /** A valid maximum number of iterations is stored. */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setMaxIterations(NEW_MAX_ITERATIONS);

        // check correctness
        assertEquals(NEW_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /** A zero maximum number of iterations is rejected. */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /** No seed is set by default. */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertNull(estimator.getSeed());
    }

    /** A seed is stored. */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setSeed(SEED);

        // check correctness
        assertEquals(SEED, estimator.getSeed());
    }

    /** A null seed removes the previous one. */
    @Test
    void setSeed_whenNull_removesSeed() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setSeed(SEED);
        estimator.setSeed(null);

        // check correctness
        assertNull(estimator.getSeed());
    }

    /** Two estimations using the same seed are identical. */
    @Test
    void estimate_whenSameSeed_returnsSameResult() throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {
        final var randomizer = new UniformRandomizer();
        final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);

        // two cameras
        final var rotation = new MatrixRotation3D(Math.toRadians(12.0), Math.toRadians(11.0),
                Math.toRadians(13.0));
        final var intrinsic1 = new PinholeCameraIntrinsicParameters(120.0, 118.0, 95.0, 96.0, 0.0);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(122.0, 119.0, 94.0, 97.0, 0.0);
        final var center1 = new InhomogeneousPoint3D(-75.0, -70.0, -80.0);
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + 140.0, center1.getInhomY() + 140.0,
                center1.getInhomZ() + 140.0);
        final var camera1 = new PinholeCamera(intrinsic1, new MatrixRotation3D(0.0, 0.0, 0.0), center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation, center2);

        final var nPoints = 300;
        final var points3D = new ArrayList<Point3D>();
        for (var i = 0; i < nPoints; i++) {
            points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
        }

        final var leftPoints = camera1.project(points3D);
        final var rightPoints = camera2.project(points3D);

        // add outliers
        final var outlier = new boolean[nPoints];
        final var leftPointsWithError = new ArrayList<Point2D>();
        final var rightPointsWithError = new ArrayList<Point2D>();
        for (var i = 0; i < nPoints; i++) {
            final var leftPoint = leftPoints.get(i);
            final var rightPoint = rightPoints.get(i);
            if (randomizer.nextInt(0, PERCENTAGE_SCALE) < SEEDED_PERCENTAGE_OUTLIERS) {
                outlier[i] = true;
                leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorRandomizer.nextDouble(),
                        leftPoint.getInhomY() + errorRandomizer.nextDouble(), 1.0));
                rightPointsWithError.add(new HomogeneousPoint2D(
                        rightPoint.getInhomX() + errorRandomizer.nextDouble(),
                        rightPoint.getInhomY() + errorRandomizer.nextDouble(), 1.0));
            } else {
                leftPointsWithError.add(leftPoint);
                rightPointsWithError.add(rightPoint);
            }
        }

        // estimate twice with the same seed
        final var seed = SEED;
        final var estimator1 = new LMedSFundamentalMatrixRobustEstimator(leftPointsWithError, rightPointsWithError);
        estimator1.setStopThreshold(STOP_THRESHOLD);
        estimator1.setResultRefined(false);
        estimator1.setSeed(seed);
        assertEquals(seed, estimator1.getSeed());

        final var estimator2 = new LMedSFundamentalMatrixRobustEstimator(leftPointsWithError, rightPointsWithError);
        estimator2.setStopThreshold(STOP_THRESHOLD);
        estimator2.setResultRefined(false);
        estimator2.setSeed(seed);

        final var fundMatrix1 = estimator1.estimate();
        final var fundMatrix2 = estimator2.estimate();

        // both results must be exactly equal
        assertArrayEquals(fundMatrix1.getInternalMatrix().getBuffer(), fundMatrix2.getInternalMatrix().getBuffer(),
                0.0);
    }

    /** The default result refinement flag is returned. */
    @Test
    void isResultRefined_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
    }

    /** A valid result refinement flag is stored. */
    @Test
    void setResultRefined_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setResultRefined(!FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT);

        // check correctness
        assertEquals(!FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
    }

    /** The default covariance keeping flag is returned. */
    @Test
    void isCovarianceKept_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
    }

    /** A valid covariance keeping flag is stored. */
    @Test
    void setCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        estimator.setCovarianceKept(!FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE);

        // check correctness
        assertEquals(!FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
    }

    /** No quality scores are set by default. */
    @Test
    void getQualityScores_whenDefault_returnsNull() {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        assertNull(estimator.getQualityScores());
    }

    /** Quality scores are ignored. */
    @Test
    void setQualityScores_whenProvided_ignoresThem() throws LockedException {
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();

        final var qualityScores = new double[0];
        estimator.setQualityScores(qualityScores);

        // check correctness
        assertNull(estimator.getQualityScores());
    }

    /** Estimation using the seven points algorithm and refining the result. */
    @Test
    void estimate_whenSevenPointsAlgorithmWithRefinement_estimatesFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException, InvalidFundamentalMatrixException,
            NotAvailableException {
        stubLockedAssertions();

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

            // add outliers
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);

            final var leftPointsWithError = new ArrayList<Point2D>();
            for (final var leftPoint : leftPoints) {
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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

            // estimate fundamental matrix
            final var estimator = new LMedSFundamentalMatrixRobustEstimator(leftPointsWithError, rightPointsWithError,
                    listener);
            estimator.setStopThreshold(STOP_THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_7, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNotNull(estimator.getCovariance());

            // check correctness
            verifyEstimationNotified(estimator);
            clearInvocations(listener);

            // compute epipoles
            final var epipole1a = camera1.project(center2);
            final var epipole2a = camera2.project(center1);

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            final var leftEpipoleError = epipole1a.distanceTo(epipole1b);
            final var rightEpipoleError = epipole2a.distanceTo(epipole2b);
            if (leftEpipoleError > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, leftEpipoleError, ABSOLUTE_ERROR);
            if (rightEpipoleError > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, rightEpipoleError, ABSOLUTE_ERROR);

            avgLeftEpipoleError += leftEpipoleError;
            avgRightEpipoleError += rightEpipoleError;

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);

        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;

        assertEquals(0.0, avgLeftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /** Estimation using the eight points algorithm and refining the result. */
    @Test
    void estimate_whenEightPointsAlgorithmWithRefinement_estimatesFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException, InvalidFundamentalMatrixException,
            NotAvailableException {
        stubLockedAssertions();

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

            // add outliers
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);

            final var leftPointsWithError = new ArrayList<Point2D>();
            for (final var leftPoint : leftPoints) {
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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

            // estimate fundamental matrix
            final var estimator = new LMedSFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM, leftPointsWithError, rightPointsWithError,
                    listener);
            estimator.setStopThreshold(STOP_THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_8, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNotNull(estimator.getCovariance());

            // check correctness
            verifyEstimationNotified(estimator);
            clearInvocations(listener);

            // compute epipoles
            final var epipole1a = camera1.project(center2);
            final var epipole2a = camera2.project(center1);

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            final var leftEpipoleError = epipole1a.distanceTo(epipole1b);
            final var rightEpipoleError = epipole2a.distanceTo(epipole2b);
            if (leftEpipoleError > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, leftEpipoleError, ABSOLUTE_ERROR);
            if (rightEpipoleError > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, rightEpipoleError, ABSOLUTE_ERROR);

            avgLeftEpipoleError += leftEpipoleError;
            avgRightEpipoleError += rightEpipoleError;

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);

        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;

        assertEquals(0.0, avgLeftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /** Estimation using the affine algorithm and refining the result. */
    @Test
    void estimate_whenAffineAlgorithmWithRefinement_estimatesFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException, InvalidFundamentalMatrixException,
            NotAvailableException, WrongSizeException, InvalidPairOfCamerasException {
        stubLockedAssertions();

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

            // convert cameras into affine cameras
            final var cameraMatrix1 = camera1.getInternalMatrix();
            cameraMatrix1.setElementAt(2, 0, 0.0);
            cameraMatrix1.setElementAt(2, 1, 0.0);
            cameraMatrix1.setElementAt(2, 2, 0.0);
            cameraMatrix1.setElementAt(2, 3, 1.0);
            camera1.setInternalMatrix(cameraMatrix1);

            final var cameraMatrix2 = camera2.getInternalMatrix();
            cameraMatrix2.setElementAt(2, 0, 0.0);
            cameraMatrix2.setElementAt(2, 1, 0.0);
            cameraMatrix2.setElementAt(2, 2, 0.0);
            cameraMatrix2.setElementAt(2, 3, 1.0);
            camera2.setInternalMatrix(cameraMatrix2);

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
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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

            // estimate fundamental matrix
            final var estimator = new LMedSFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM, leftPointsWithError, rightPointsWithError,
                    listener);
            estimator.setStopThreshold(STOP_THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_AFFINE, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);

            // check correctness
            verifyEstimationNotified(estimator);
            clearInvocations(listener);

            // compute epipoles
            final var fundMatrix2 = new FundamentalMatrix(camera1, camera2);
            fundMatrix2.computeEpipoles();

            final var epipole1a = fundMatrix2.getLeftEpipole();
            final var epipole2a = fundMatrix2.getRightEpipole();

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            if (!epipole1a.equals(epipole1b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole1a.equals(epipole1b, ABSOLUTE_ERROR));
            if (!epipole2a.equals(epipole2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole2a.equals(epipole2b, ABSOLUTE_ERROR));

            fundMatrix.normalize();
            fundMatrix2.normalize();

            // check that both matrices are equal up to scale (i.e. sign)
            if (!fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR));

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                if (!epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

                if (!epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);

        // Force NotReadyException
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /** Estimation using the seven points algorithm and not refining the result. */
    @Test
    void estimate_whenSevenPointsAlgorithmWithoutRefinement_estimatesFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException, InvalidFundamentalMatrixException,
            NotAvailableException {
        stubLockedAssertions();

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
            if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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
            if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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

        // estimate fundamental matrix
        var estimator = new LMedSFundamentalMatrixRobustEstimator(leftPointsWithError, rightPointsWithError,
                listener);
        estimator.setStopThreshold(STOP_THRESHOLD);
        estimator.setResultRefined(false);
        estimator.setCovarianceKept(false);

        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getCovariance());

        verifyNoInteractions(listener);

        final var fundMatrix = estimator.estimate();
        assertEquals(MIN_REQUIRED_POINTS_7, estimator.getMinRequiredPoints());
        assertNotNull(estimator.getInliersData());
        assertNotNull(estimator.getInliersData().getInliers());
        assertNotNull(estimator.getInliersData().getResiduals());
        assertTrue(estimator.getInliersData().getNumInliers() > 0);
        assertNull(estimator.getCovariance());

        // check correctness
        verifyEstimationNotified(estimator);

        // compute epipoles
        final var epipole1a = camera1.project(center2);
        final var epipole2a = camera2.project(center1);

        fundMatrix.computeEpipoles();

        final var epipole1b = fundMatrix.getLeftEpipole();
        final var epipole2b = fundMatrix.getRightEpipole();

        // check correctness of epipoles
        final var leftEpipoleError = epipole1a.distanceTo(epipole1b);
        final var rightEpipoleError = epipole2a.distanceTo(epipole2b);
        assertEquals(0.0, leftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, rightEpipoleError, ABSOLUTE_ERROR);

        // check that all points lie within their corresponding epipolar
        // lines
        for (var i = 0; i < nPoints; i++) {
            final var leftPoint = leftPoints.get(i);
            final var rightPoint = rightPoints.get(i);
            final var point3D = points3D.get(i);

            // obtain epipolar line on left view using 2D point on right view
            final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
            // obtain epipolar line on right view using 2D point on left view
            final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

            // check that 2D point on left view belongs to left epipolar line
            assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
            // check that 2D point on right view belongs to right epipolar
            // line
            assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

            // obtain epipolar planes
            final var epipolarPlane1 = camera1.backProject(line1);
            final var epipolarPlane2 = camera2.backProject(line2);

            // check that both planes are the same
            assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

            // check that point3D and camera centers belong to epipolar plane
            assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
        }

        assertEquals(0.0, leftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, rightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /** Estimation using the eight points algorithm and not refining the result. */
    @Test
    void estimate_whenEightPointsAlgorithmWithoutRefinement_estimatesFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException, InvalidFundamentalMatrixException,
            NotAvailableException {
        stubLockedAssertions();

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

            // add outliers
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);

            final var leftPointsWithError = new ArrayList<Point2D>();
            for (final var leftPoint : leftPoints) {
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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

            // estimate fundamental matrix
            final var estimator = new LMedSFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM, leftPointsWithError, rightPointsWithError,
                    listener);
            estimator.setStopThreshold(STOP_THRESHOLD);
            estimator.setResultRefined(false);
            estimator.setCovarianceKept(false);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_8, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNull(estimator.getCovariance());

            // check correctness
            verifyEstimationNotified(estimator);
            clearInvocations(listener);

            // compute epipoles
            final var epipole1a = camera1.project(center2);
            final var epipole2a = camera2.project(center1);

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            final var leftEpipoleError = epipole1a.distanceTo(epipole1b);
            final var rightEpipoleError = epipole2a.distanceTo(epipole2b);
            if (Math.abs(leftEpipoleError) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, leftEpipoleError, ABSOLUTE_ERROR);
            if (Math.abs(rightEpipoleError) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, rightEpipoleError, ABSOLUTE_ERROR);

            avgLeftEpipoleError += leftEpipoleError;
            avgRightEpipoleError += rightEpipoleError;

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            numValid++;
        }

        assertTrue(numValid > 0);

        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;

        assertEquals(0.0, avgLeftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /** Estimation using the affine algorithm and not refining the result. */
    @Test
    void estimate_whenAffineAlgorithmWithoutRefinement_estimatesFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException, InvalidFundamentalMatrixException,
            NotAvailableException, WrongSizeException, InvalidPairOfCamerasException {
        stubLockedAssertions();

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

            // convert cameras into affine cameras
            final var cameraMatrix1 = camera1.getInternalMatrix();
            cameraMatrix1.setElementAt(2, 0, 0.0);
            cameraMatrix1.setElementAt(2, 1, 0.0);
            cameraMatrix1.setElementAt(2, 2, 0.0);
            cameraMatrix1.setElementAt(2, 3, 1.0);
            camera1.setInternalMatrix(cameraMatrix1);

            final var cameraMatrix2 = camera2.getInternalMatrix();
            cameraMatrix2.setElementAt(2, 0, 0.0);
            cameraMatrix2.setElementAt(2, 1, 0.0);
            cameraMatrix2.setElementAt(2, 2, 0.0);
            cameraMatrix2.setElementAt(2, 3, 1.0);
            camera2.setInternalMatrix(cameraMatrix2);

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
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    leftPointsWithError.add(new HomogeneousPoint2D(
                            leftPoint.getInhomX() + errorX, leftPoint.getInhomY() + errorY, 1.0));
                } else {
                    // inlier
                    leftPointsWithError.add(leftPoint);
                }
            }

            final var rightPointsWithError = new ArrayList<Point2D>();
            for (final var rightPoint : rightPoints) {
                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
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

            // estimate fundamental matrix
            final var estimator = new LMedSFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM, leftPointsWithError, rightPointsWithError,
                    listener);
            estimator.setStopThreshold(STOP_THRESHOLD);
            estimator.setResultRefined(false);
            estimator.setCovarianceKept(false);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_AFFINE, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNull(estimator.getCovariance());

            // check correctness
            verifyEstimationNotified(estimator);
            clearInvocations(listener);

            // compute epipoles
            final var fundMatrix2 = new FundamentalMatrix(camera1, camera2);
            fundMatrix2.computeEpipoles();

            final var epipole1a = fundMatrix2.getLeftEpipole();
            final var epipole2a = fundMatrix2.getRightEpipole();

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            if (!epipole1a.equals(epipole1b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole1a.equals(epipole1b, ABSOLUTE_ERROR));
            if (!epipole2a.equals(epipole2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole2a.equals(epipole2b, ABSOLUTE_ERROR));

            fundMatrix.normalize();
            fundMatrix2.normalize();

            // check that both matrices are equal up to scale (i.e. sign)
            if (!fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR));

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                if (!epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

                if (!epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);

        // Force NotReadyException
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Checks the values that every constructor sets by default.
     *
     * @param estimator estimator to be checked.
     */
    private static void assertDefaultValues(final LMedSFundamentalMatrixRobustEstimator estimator) {
        assertEquals(LMedSFundamentalMatrixRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertEquals(MIN_REQUIRED_POINTS_7, estimator.getMinRequiredPoints());
        assertNull(estimator.getQualityScores());
    }

    /**
     * Creates the minimum number of points required by the seven points algorithm.
     *
     * @return the points.
     */
    private static ArrayList<Point2D> createPoints() {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < MIN_REQUIRED_POINTS_7; i++) {
            points.add(Point2D.create());
        }

        return points;
    }

    /** Makes every listener notification check that the estimator is locked. */
    private void stubLockedAssertions() {
        final Answer<Void> answer = invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        };
        doAnswer(answer).when(listener).onEstimateStart(any());
        doAnswer(answer).when(listener).onEstimateEnd(any());
        doAnswer(answer).when(listener).onEstimateNextIteration(any(), anyInt());
        // progress changes are not notified by every estimation
        lenient().doAnswer(answer).when(listener).onEstimateProgressChange(any(), anyFloat());
    }

    /**
     * Verifies the notifications of a single successful estimation.
     *
     * @param estimator estimator that has been run.
     */
    private void verifyEstimationNotified(final LMedSFundamentalMatrixRobustEstimator estimator) {
        verify(listener).onEstimateStart(estimator);
        verify(listener).onEstimateEnd(estimator);
        verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
        verify(listener, atLeast(0)).onEstimateProgressChange(eq(estimator), anyFloat());
    }

    /**
     * Checks that the estimator is locked and rejects every modification.
     *
     * @param estimator estimator that is running.
     */
    private static void assertLocked(final LMedSFundamentalMatrixRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setConfidence(NEW_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(NEW_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(true));
        assertThrows(LockedException.class, () -> estimator.setCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(NEW_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setStopThreshold(NEW_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }
}
