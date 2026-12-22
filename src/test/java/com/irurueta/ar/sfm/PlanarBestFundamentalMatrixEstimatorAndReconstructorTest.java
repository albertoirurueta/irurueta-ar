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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.Corrector;
import com.irurueta.ar.epipolar.CorrectorType;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.PointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;

/**
 * Tests {@link PlanarBestFundamentalMatrixEstimatorAndReconstructor}.
 */
@ExtendWith(MockitoExtension.class)
class PlanarBestFundamentalMatrixEstimatorAndReconstructorTest {

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 750.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 1500.0;

    /**
     * Minimum random camera rotation, in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -30.0;

    /**
     * Maximum random camera rotation, in degrees.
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
     * Minimum number of random points.
     */
    private static final int MIN_NUM_POINTS = 25;

    /**
     * Maximum number of random points.
     */
    private static final int MAX_NUM_POINTS = 50;

    /**
     * Minimum random point coordinate.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /**
     * Maximum random point coordinate.
     */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /**
     * Minimum random coordinate of points in the plane.
     */
    private static final double MIN_RANDOM_VALUE_PLANAR = -1500.0;

    /**
     * Maximum random coordinate of points in the plane.
     */
    private static final double MAX_RANDOM_VALUE_PLANAR = 1500.0;

    /**
     * Maximum number of attempts of the reconstruction test.
     */
    private static final int TIMES = 500;

    /**
     * Maximum attempts to draw a point in front of both cameras.
     */
    private static final int MAX_TRIES = 5000;

    /**
     * Tolerance of numerical comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Relaxed tolerance of numerical comparisons.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-5;

    /**
     * Homography confidence set by the tests.
     */
    private static final double HOMOGRAPHY_CONFIDENCE = 0.5;

    /**
     * Homography maximum number of iterations set by the tests.
     */
    private static final int HOMOGRAPHY_MAX_ITERATIONS = 10;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private PlanarBestFundamentalMatrixEstimatorAndReconstructorListener listener;

    /**
     * The empty constructor sets default values.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        // check default values
        assertNull(er.getLeftPoints());
        assertNull(er.getRightPoints());
        assertNull(er.getLeftIntrinsics());
        assertNull(er.getRightIntrinsics());
        assertNotNull(er.getHomographyEstimator());
        assertEquals(Corrector.DEFAULT_TYPE, er.getEssentialCameraEstimatorCorrectorType());
        assertEquals(er.getHomographyEstimator().getConfidence(), er.getHomographyConfidence(), 0.0);
        assertEquals(er.getHomographyEstimator().getMaxIterations(), er.getHomographyMaxIterations());
        assertEquals(er.getHomographyEstimator().isResultRefined(), er.isHomographyRefined());
        assertEquals(er.getHomographyEstimator().isCovarianceKept(), er.isHomographyCovarianceKept());
        assertNull(er.getHomographyCovariance());
        assertEquals(er.getHomographyEstimator().getMethod(), er.getHomographyMethod());
        assertNull(er.getQualityScores());
        assertNull(er.getListener());
        assertFalse(er.isLocked());
        assertFalse(er.isReady());
        assertNull(er.getFundamentalMatrix());
        assertNull(er.getTriangulatedPoints());
        assertNull(er.getValidTriangulatedPoints());
        assertNull(er.getEstimatedLeftCamera());
        assertNull(er.getEstimatedRightCamera());
    }

    /**
     * The constructor with points and intrinsics keeps them.
     */
    @Test
    void constructor_whenPointsAndIntrinsicsAreGiven_setsExpectedValues() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();

        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor(leftPoints, rightPoints, leftIntrinsics,
                rightIntrinsics);

        // check correctness
        assertSame(leftPoints, er.getLeftPoints());
        assertSame(rightPoints, er.getRightPoints());
        assertSame(leftIntrinsics, er.getLeftIntrinsics());
        assertSame(rightIntrinsics, er.getRightIntrinsics());
        assertNotNull(er.getHomographyEstimator());
        assertEquals(Corrector.DEFAULT_TYPE, er.getEssentialCameraEstimatorCorrectorType());
        assertEquals(er.getHomographyEstimator().getConfidence(), er.getHomographyConfidence(), 0.0);
        assertEquals(er.getHomographyEstimator().getMaxIterations(), er.getHomographyMaxIterations());
        assertEquals(er.getHomographyEstimator().isResultRefined(), er.isHomographyRefined());
        assertEquals(er.getHomographyEstimator().isCovarianceKept(), er.isHomographyCovarianceKept());
        assertNull(er.getHomographyCovariance());
        assertEquals(er.getHomographyEstimator().getMethod(), er.getHomographyMethod());
        assertNotNull(er.getQualityScores());
        assertNull(er.getListener());
        assertFalse(er.isLocked());
        assertTrue(er.isReady());
        assertNull(er.getFundamentalMatrix());
        assertNull(er.getTriangulatedPoints());
        assertNull(er.getValidTriangulatedPoints());
        assertNull(er.getEstimatedLeftCamera());
        assertNull(er.getEstimatedRightCamera());
    }

    /**
     * The constructor with points and intrinsics rejects too few points.
     */
    @Test
    void constructor_whenTooFewPoints_throwsIllegalArgumentException() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();

        final var wrong = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> new PlanarBestFundamentalMatrixEstimatorAndReconstructor(
                wrong, rightPoints, leftIntrinsics, rightIntrinsics));
        assertThrows(IllegalArgumentException.class, () -> new PlanarBestFundamentalMatrixEstimatorAndReconstructor(
                leftPoints, wrong, leftIntrinsics, rightIntrinsics));
        assertThrows(IllegalArgumentException.class, () -> new PlanarBestFundamentalMatrixEstimatorAndReconstructor(
                wrong, wrong, leftIntrinsics, rightIntrinsics));
    }

    /**
     * The constructor with a listener keeps points, intrinsics and listener.
     */
    @Test
    void constructor_whenPointsIntrinsicsAndListenerAreGiven_setsExpectedValues() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();

        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor(leftPoints, rightPoints, leftIntrinsics,
                rightIntrinsics, listener);

        // check correctness
        assertSame(leftPoints, er.getLeftPoints());
        assertSame(rightPoints, er.getRightPoints());
        assertSame(leftIntrinsics, er.getLeftIntrinsics());
        assertSame(rightIntrinsics, er.getRightIntrinsics());
        assertNotNull(er.getHomographyEstimator());
        assertEquals(Corrector.DEFAULT_TYPE, er.getEssentialCameraEstimatorCorrectorType());
        assertEquals(er.getHomographyEstimator().getConfidence(), er.getHomographyConfidence(), 0.0);
        assertEquals(er.getHomographyEstimator().getMaxIterations(), er.getHomographyMaxIterations());
        assertEquals(er.getHomographyEstimator().isResultRefined(), er.isHomographyRefined());
        assertEquals(er.getHomographyEstimator().isCovarianceKept(), er.isHomographyCovarianceKept());
        assertNull(er.getHomographyCovariance());
        assertEquals(er.getHomographyEstimator().getMethod(), er.getHomographyMethod());
        assertNotNull(er.getQualityScores());
        assertSame(listener, er.getListener());
        assertFalse(er.isLocked());
        assertTrue(er.isReady());
        assertNull(er.getFundamentalMatrix());
        assertNull(er.getTriangulatedPoints());
        assertNull(er.getValidTriangulatedPoints());
        assertNull(er.getEstimatedLeftCamera());
        assertNull(er.getEstimatedRightCamera());
    }

    /**
     * The constructor with a listener rejects too few points.
     */
    @Test
    void constructor_whenTooFewPointsAndListenerIsGiven_throwsIllegalArgumentException() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();

        final var wrong = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> new PlanarBestFundamentalMatrixEstimatorAndReconstructor(
                wrong, rightPoints, leftIntrinsics, rightIntrinsics, listener));
        assertThrows(IllegalArgumentException.class, () -> new PlanarBestFundamentalMatrixEstimatorAndReconstructor(
                leftPoints, wrong, leftIntrinsics, rightIntrinsics, listener));
        assertThrows(IllegalArgumentException.class, () -> new PlanarBestFundamentalMatrixEstimatorAndReconstructor(
                wrong, wrong, leftIntrinsics, rightIntrinsics, listener));
    }

    /**
     * There are no left points by default.
     */
    @Test
    void getLeftPoints_whenDefault_returnsNull() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertNull(er.getLeftPoints());
    }

    /**
     * Setting enough left points keeps them.
     */
    @Test
    void setLeftPoints_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var leftPoints = createPoints();

        er.setLeftPoints(leftPoints);

        assertSame(leftPoints, er.getLeftPoints());
    }

    /**
     * Too few left points are rejected.
     */
    @Test
    void setLeftPoints_whenTooFewPoints_throwsIllegalArgumentException() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var wrong = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> er.setLeftPoints(wrong));
    }

    /**
     * There are no right points by default.
     */
    @Test
    void getRightPoints_whenDefault_returnsNull() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertNull(er.getRightPoints());
    }

    /**
     * Setting enough right points keeps them.
     */
    @Test
    void setRightPoints_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var rightPoints = createPoints();

        er.setRightPoints(rightPoints);

        assertSame(rightPoints, er.getRightPoints());
    }

    /**
     * Too few right points are rejected.
     */
    @Test
    void setRightPoints_whenTooFewPoints_throwsIllegalArgumentException() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var wrong = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> er.setRightPoints(wrong));
    }

    /**
     * Setting both lists of points updates the homography estimator too.
     */
    @Test
    void setLeftAndRightPoints_whenValid_updatesValues() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        // check default values
        assertNull(er.getLeftPoints());
        assertNull(er.getRightPoints());

        // set new value
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        er.setLeftAndRightPoints(leftPoints, rightPoints);

        // check correctness
        assertSame(leftPoints, er.getLeftPoints());
        assertSame(rightPoints, er.getRightPoints());
        assertSame(leftPoints, er.getHomographyEstimator().getInputPoints());
        assertSame(rightPoints, er.getHomographyEstimator().getOutputPoints());
    }

    /**
     * Too few points or lists of different sizes are rejected.
     */
    @Test
    void setLeftAndRightPoints_whenInvalidPoints_throwsIllegalArgumentException() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var wrong = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> er.setLeftAndRightPoints(wrong, rightPoints));
        assertThrows(IllegalArgumentException.class, () -> er.setLeftAndRightPoints(leftPoints, wrong));
        assertThrows(IllegalArgumentException.class, () -> er.setLeftAndRightPoints(wrong, wrong));

        rightPoints.add(Point2D.create());
        assertThrows(IllegalArgumentException.class, () -> er.setLeftAndRightPoints(leftPoints, rightPoints));
    }

    /**
     * There are no left intrinsics by default.
     */
    @Test
    void getLeftIntrinsics_whenDefault_returnsNull() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertNull(er.getLeftIntrinsics());
    }

    /**
     * Setting the left intrinsics keeps them.
     */
    @Test
    void setLeftIntrinsics_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var leftIntrinsics = new PinholeCameraIntrinsicParameters();
        er.setLeftIntrinsics(leftIntrinsics);

        assertSame(leftIntrinsics, er.getLeftIntrinsics());
    }

    /**
     * There are no right intrinsics by default.
     */
    @Test
    void getRightIntrinsics_whenDefault_returnsNull() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertNull(er.getRightIntrinsics());
    }

    /**
     * Setting the right intrinsics keeps them.
     */
    @Test
    void setRightIntrinsics_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var rightIntrinsics = new PinholeCameraIntrinsicParameters();
        er.setRightIntrinsics(rightIntrinsics);

        assertSame(rightIntrinsics, er.getRightIntrinsics());
    }

    /**
     * There is a homography estimator by default.
     */
    @Test
    void getHomographyEstimator_whenDefault_returnsNotNull() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertNotNull(er.getHomographyEstimator());
    }

    /**
     * Setting a homography estimator keeps it.
     */
    @Test
    void setHomographyEstimator_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var homographyEstimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create();
        er.setHomographyEstimator(homographyEstimator);

        assertSame(homographyEstimator, er.getHomographyEstimator());
    }

    /**
     * A null homography estimator is rejected.
     */
    @Test
    void setHomographyEstimator_whenNull_throwsNullPointerException() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertThrows(NullPointerException.class, () -> er.setHomographyEstimator(null));
    }

    /**
     * The corrector type has a default value.
     */
    @Test
    void getEssentialCameraEstimatorCorrectorType_whenDefault_returnsDefaultValue() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertEquals(Corrector.DEFAULT_TYPE, er.getEssentialCameraEstimatorCorrectorType());
    }

    /**
     * Setting the corrector type keeps it.
     */
    @Test
    void setEssentialCameraEstimatorCorrectorType_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        er.setEssentialCameraEstimatorCorrectorType(CorrectorType.GOLD_STANDARD);

        assertEquals(CorrectorType.GOLD_STANDARD, er.getEssentialCameraEstimatorCorrectorType());
    }

    /**
     * The confidence is the one of the homography estimator by default.
     */
    @Test
    void getHomographyConfidence_whenDefault_returnsEstimatorValue() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertEquals(er.getHomographyEstimator().getConfidence(), er.getHomographyConfidence(), 0.0);
    }

    /**
     * Setting the confidence updates the homography estimator.
     */
    @Test
    void setHomographyConfidence_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        er.setHomographyConfidence(HOMOGRAPHY_CONFIDENCE);

        assertEquals(HOMOGRAPHY_CONFIDENCE, er.getHomographyConfidence(), 0.0);
        assertEquals(HOMOGRAPHY_CONFIDENCE, er.getHomographyEstimator().getConfidence(), 0.0);
    }

    /**
     * The maximum iterations are the ones of the homography estimator by default.
     */
    @Test
    void getHomographyMaxIterations_whenDefault_returnsEstimatorValue() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertEquals(er.getHomographyEstimator().getMaxIterations(), er.getHomographyMaxIterations());
    }

    /**
     * Setting the maximum iterations updates the homography estimator.
     */
    @Test
    void setHomographyMaxIterations_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        er.setHomographyMaxIterations(HOMOGRAPHY_MAX_ITERATIONS);

        assertEquals(HOMOGRAPHY_MAX_ITERATIONS, er.getHomographyMaxIterations());
        assertEquals(HOMOGRAPHY_MAX_ITERATIONS, er.getHomographyEstimator().getMaxIterations());
    }

    /**
     * The refinement flag is the one of the homography estimator by default.
     */
    @Test
    void isHomographyRefined_whenDefault_returnsEstimatorValue() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertEquals(er.getHomographyEstimator().isResultRefined(), er.isHomographyRefined());
    }

    /**
     * Setting the refinement flag updates the homography estimator.
     */
    @Test
    void setHomographyRefined_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var refined = er.isHomographyRefined();

        er.setHomographyRefined(!refined);

        assertEquals(!refined, er.isHomographyRefined());
        assertEquals(!refined, er.getHomographyEstimator().isResultRefined());
    }

    /**
     * The covariance flag is the one of the homography estimator by default.
     */
    @Test
    void isHomographyCovarianceKept_whenDefault_returnsEstimatorValue() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertEquals(er.getHomographyEstimator().isCovarianceKept(), er.isHomographyCovarianceKept());
    }

    /**
     * Setting the covariance flag updates the homography estimator.
     */
    @Test
    void setHomographyCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var covarianceKept = er.isHomographyCovarianceKept();

        er.setHomographyCovarianceKept(!covarianceKept);

        assertEquals(!covarianceKept, er.isHomographyCovarianceKept());
        assertEquals(!covarianceKept, er.getHomographyEstimator().isCovarianceKept());
    }

    /**
     * There are no quality scores by default.
     */
    @Test
    void getQualityScores_whenDefault_returnsNull() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertNull(er.getQualityScores());
    }

    /**
     * Setting quality scores on a PROSAC estimator keeps them.
     */
    @Test
    void setQualityScores_whenValid_updatesValue() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        // set new estimator
        final var homographyEstimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create(
                RobustEstimatorMethod.PROSAC);
        er.setHomographyEstimator(homographyEstimator);
        assertNull(er.getQualityScores());

        // set new value
        final var qualityScores = new double[PlanarBestFundamentalMatrixEstimatorAndReconstructor.MINIMUM_SIZE];
        er.setQualityScores(qualityScores);

        // check correctness
        assertSame(qualityScores, er.getQualityScores());
    }

    /**
     * Too few quality scores are rejected.
     */
    @Test
    void setQualityScores_whenTooFewScores_throwsIllegalArgumentException() throws LockedException {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        final var homographyEstimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create(
                RobustEstimatorMethod.PROSAC);
        er.setHomographyEstimator(homographyEstimator);

        final var wrong = new double[1];
        assertThrows(IllegalArgumentException.class, () -> er.setQualityScores(wrong));
    }

    /**
     * There is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        assertNull(er.getListener());
    }

    /**
     * Setting a listener keeps it.
     */
    @Test
    void setListener_whenValid_updatesValue() {
        final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();

        er.setListener(listener);

        assertSame(listener, er.getListener());
    }

    /**
     * A planar scene is reconstructed and the listener is notified while the instance is locked.
     */
    @Test
    void estimateAndReconstruct_whenPlanarScene_reconstructsPointsAndNotifiesListener()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException, LockedException,
            NotReadyException, NotAvailableException {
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
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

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

                // here 3D point is in front of both cameras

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

            final var er = new PlanarBestFundamentalMatrixEstimatorAndReconstructor(projectedPoints1, projectedPoints2,
                    intrinsic1, intrinsic2, listener);

            clearInvocations(listener);
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            assertFalse(er.isLocked());
            assertTrue(er.isReady());

            try {
                er.estimateAndReconstruct();
            } catch (final FundamentalMatrixEstimatorException e) {
                continue;
            }

            // check correctness
            verify(listener).onEstimateStart(er);
            verify(listener).onEstimateEnd(er);
            assertFalse(er.isLocked());

            // check correctness of homography
            var failed = false;
            InhomogeneousPoint2D point1;
            InhomogeneousPoint2D point2;
            InhomogeneousPoint2D point2b;
            for (var i = 0; i < numPoints; i++) {
                point1 = new InhomogeneousPoint2D(projectedPoints1.get(i));
                point2 = new InhomogeneousPoint2D(projectedPoints2.get(i));

                point2b = new InhomogeneousPoint2D();
                er.getHomography().transform(point1, point2b);

                if (!point2.equals(point2b, LARGE_ABSOLUTE_ERROR)) {
                    failed = true;
                    break;
                }
                assertTrue(point2.equals(point2b, LARGE_ABSOLUTE_ERROR));
            }

            if (failed) {
                continue;
            }

            // check that estimated fundamental matrix is equal up to scale to
            // the original one
            if (!areEqualUpToScale(fundamentalMatrix, er.getFundamentalMatrix())) {
                continue;
            }
            assertTrue(areEqualUpToScale(fundamentalMatrix, er.getFundamentalMatrix()));

            // check that triangulated points lie in front of both estimated
            // cameras
            // NOTE: points and cameras are reconstructed up to scale respect to
            // original ones
            final var camera1b = er.getEstimatedLeftCamera();
            final var camera2b = er.getEstimatedRightCamera();

            final var triangulatedPoints = er.getTriangulatedPoints();
            final var validTriangulatedPoints = er.getValidTriangulatedPoints();
            for (var i = 0; i < validTriangulatedPoints.length(); i++) {
                final var point = triangulatedPoints.get(i);

                assertTrue(validTriangulatedPoints.get(i));

                assertTrue(camera1b.isPointInFrontOfCamera(point));
                assertTrue(camera2b.isPointInFrontOfCamera(point));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks whether two fundamental matrices are equal up to scale.
     *
     * @param fundamentalMatrix1 first matrix, which gets normalized.
     * @param fundamentalMatrix2 second matrix, which gets normalized.
     * @return true if both matrices are equal up to sign once normalized.
     * @throws NotAvailableException if a matrix is not available.
     * @throws NotReadyException     if a matrix cannot be normalized.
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

        return f1.equals(f2a, ABSOLUTE_ERROR) || f1.equals(f2b, ABSOLUTE_ERROR);
    }

    /**
     * Creates the minimum amount of points accepted by the estimator.
     *
     * @return new list of points.
     */
    private static ArrayList<Point2D> createPoints() {
        final var points = new ArrayList<Point2D>();
        points.add(Point2D.create());
        points.add(Point2D.create());
        points.add(Point2D.create());
        points.add(Point2D.create());
        return points;
    }

    /**
     * Checks that the instance is locked and rejects any change.
     *
     * @param estimatorAndReconstructor instance running an estimation.
     */
    private static void assertLocked(
            final PlanarBestFundamentalMatrixEstimatorAndReconstructor estimatorAndReconstructor) {
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setLeftPoints(null));
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setRightPoints(null));
        assertThrows(LockedException.class,
                () -> estimatorAndReconstructor.setLeftAndRightPoints(null, null));
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setLeftIntrinsics(null));
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setRightIntrinsics(null));
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setHomographyEstimator(null));
        assertThrows(LockedException.class,
                () -> estimatorAndReconstructor.setEssentialCameraEstimatorCorrectorType(null));
        assertThrows(LockedException.class,
                () -> estimatorAndReconstructor.setHomographyConfidence(HOMOGRAPHY_CONFIDENCE));
        assertThrows(LockedException.class,
                () -> estimatorAndReconstructor.setHomographyMaxIterations(HOMOGRAPHY_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setHomographyRefined(true));
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setHomographyCovarianceKept(true));
        assertThrows(LockedException.class, () -> estimatorAndReconstructor.setQualityScores(null));
        assertTrue(estimatorAndReconstructor.isLocked());
    }
}
