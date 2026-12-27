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
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.Corrector;
import com.irurueta.ar.epipolar.CorrectorType;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.ar.epipolar.estimators.EightPointsFundamentalMatrixEstimator;
import com.irurueta.geometry.*;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.NullSource;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.lenient;
import static org.mockito.Mockito.mockStatic;

/**
 * Tests {@link EssentialMatrixInitialCamerasEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class EssentialMatrixInitialCamerasEstimatorTest {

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
    private static final double MAX_ANGLE_DEGREES = -15.0;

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
     * Minimum number of random points.
     */
    private static final int MIN_POINTS = 50;

    /**
     * Maximum number of random points.
     */
    private static final int MAX_POINTS = 100;

    /**
     * Minimum random displacement along a principal axis.
     */
    private static final double MIN_LAMBDA = 100.0;

    /**
     * Maximum random displacement along a principal axis.
     */
    private static final double MAX_LAMBDA = 500.0;

    /**
     * Number of attempts of the estimation tests.
     */
    private static final int TIMES = 50;

    /**
     * Maximum attempts to draw a point in front of both cameras.
     */
    private static final int MAX_TRIES = 2000;

    /**
     * Number of rows and columns of an inhomogeneous rotation matrix.
     */
    private static final int ROTATION_SIZE = 3;

    /**
     * Standard deviation of the noise of each coordinate of noisy points, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Maximum median reprojection error of noisy points, in pixels.
     */
    private static final double MAXIMUM_MEDIAN_ERROR = 1.0;

    /**
     * Number of noisy scenes.
     */
    private static final int NOISY_SCENES = 10;

    /**
     * Tolerance of values that only differ because of rounding errors.
     */
    private static final double ROUNDING_ERROR = 1e-12;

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
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(fundamentalMatrix);

        // check default values
        assertSame(estimator.getFundamentalMatrix(), fundamentalMatrix);
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking intrinsic parameters keeps them.
     */
    @Test
    void constructor_whenIntrinsicsGiven_setsExpectedValues() {
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(leftIntrinsic, rightIntrinsic);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertSame(estimator.getLeftIntrinsic(), leftIntrinsic);
        assertSame(estimator.getRightIntrinsic(), rightIntrinsic);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix and intrinsic parameters keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixAndIntrinsicsGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic);

        // check default values
        assertSame(estimator.getFundamentalMatrix(), fundamentalMatrix);
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertSame(estimator.getLeftIntrinsic(), leftIntrinsic);
        assertSame(estimator.getRightIntrinsic(), rightIntrinsic);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking points keeps them.
     */
    @Test
    void constructor_whenPointsGiven_setsExpectedValues() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(leftPoints, rightPoints);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking points rejects a missing list of points.
     */
    @Test
    void constructor_whenNullPoints_throwsIllegalArgumentException() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class,
                () -> new EssentialMatrixInitialCamerasEstimator(leftPoints, null));
        assertThrows(IllegalArgumentException.class,
                () -> new EssentialMatrixInitialCamerasEstimator(null, rightPoints));
    }

    /**
     * The constructor taking fundamental matrix and points keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixAndPointsGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(fundamentalMatrix, leftPoints, rightPoints);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix and points rejects a missing list of points.
     */
    @Test
    void constructor_whenNullPointsAndFundamentalMatrix_throwsIllegalArgumentException() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftPoints, null));
        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, null, rightPoints));
    }

    /**
     * The constructor taking intrinsic parameters and points keeps them.
     */
    @Test
    void constructor_whenIntrinsicsAndPointsGiven_setsExpectedValues() {
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(
                leftIntrinsic, rightIntrinsic, leftPoints, rightPoints);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking intrinsic parameters and points rejects a missing list of points.
     */
    @Test
    void constructor_whenNullPointsAndIntrinsics_throwsIllegalArgumentException() {
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                leftIntrinsic, rightIntrinsic, leftPoints, null));
        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                leftIntrinsic, rightIntrinsic, null, rightPoints));
    }

    /**
     * The constructor taking fundamental matrix, intrinsic parameters and points keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixIntrinsicsAndPointsGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, leftPoints, rightPoints);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertTrue(estimator.isReady());
        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix, intrinsic parameters and points rejects a missing list of
     * points.
     */
    @Test
    void constructor_whenNullPointsAndFundamentalMatrixAndIntrinsics_throwsIllegalArgumentException() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, leftPoints, null));
        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, null, rightPoints));
    }

    /**
     * The constructor taking listener keeps them.
     */
    @Test
    void constructor_whenListenerGiven_setsExpectedValues() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator(listener);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix and listener keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixAndListenerGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(fundamentalMatrix, listener);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking intrinsic parameters and listener keeps them.
     */
    @Test
    void constructor_whenIntrinsicsAndListenerGiven_setsExpectedValues() {
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(leftIntrinsic, rightIntrinsic, listener);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix, intrinsic parameters and listener keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixIntrinsicsAndListenerGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, listener);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking points and listener keeps them.
     */
    @Test
    void constructor_whenPointsAndListenerGiven_setsExpectedValues() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(leftPoints, rightPoints, listener);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking points and listener rejects a missing list of points.
     */
    @Test
    void constructor_whenNullPointsAndListener_throwsIllegalArgumentException() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(leftPoints,
                null, listener));
        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(null,
                rightPoints, listener));
    }

    /**
     * The constructor taking fundamental matrix, points and listener keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixPointsAndListenerGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftPoints, rightPoints, listener);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix, points and listener rejects a missing list of points.
     */
    @Test
    void constructor_whenNullPointsAndFundamentalMatrixAndListener_throwsIllegalArgumentException() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftPoints, null, listener));
        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, null, rightPoints, listener));
    }

    /**
     * The constructor taking intrinsic parameters, points and listener keeps them.
     */
    @Test
    void constructor_whenIntrinsicsPointsAndListenerGiven_setsExpectedValues() {
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(
                leftIntrinsic, rightIntrinsic, leftPoints, rightPoints, listener);

        // check default values
        assertNull(estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertFalse(estimator.isReady());
        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking intrinsic parameters, points and listener rejects a missing list of points.
     */
    @Test
    void constructor_whenNullPointsAndIntrinsicsAndListener_throwsIllegalArgumentException() {
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                leftIntrinsic, rightIntrinsic, leftPoints, null, listener));
        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                leftIntrinsic, rightIntrinsic, null, rightPoints, listener));
    }

    /**
     * The constructor taking fundamental matrix, intrinsic parameters, points and listener keeps them.
     */
    @Test
    void constructor_whenFundamentalMatrixIntrinsicsPointsAndListenerGiven_setsExpectedValues() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, leftPoints, rightPoints, listener);

        // check default values
        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getEstimatedLeftCamera());
        assertNull(estimator.getEstimatedRightCamera());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertTrue(estimator.isReady());
        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
        assertNull(estimator.getTriangulatedPoints());
        assertNull(estimator.getValidTriangulatedPoints());
    }

    /**
     * The constructor taking fundamental matrix, intrinsic parameters, points and listener rejects a missing
     * list of points.
     */
    @Test
    void constructor_whenNullPointsAndFundamentalMatrixAndIntrinsicsAndListener_throwsIllegalArgumentException() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, leftPoints, null, listener));
        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrixInitialCamerasEstimator(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, null, rightPoints, listener));
    }

    /**
     * There is no fundamental matrix by default.
     */
    @Test
    void getFundamentalMatrix_whenDefault_returnsNull() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertNull(estimator.getFundamentalMatrix());
    }

    /**
     * Setting a fundamental matrix keeps it.
     */
    @Test
    void setFundamentalMatrix_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        final var fundamentalMatrix = new FundamentalMatrix();
        estimator.setFundamentalMatrix(fundamentalMatrix);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
    }

    /**
     * There is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Setting a listener keeps it.
     */
    @Test
    void setListener_whenValid_updatesValue() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * There are no left intrinsic parameters by default.
     */
    @Test
    void getLeftIntrinsic_whenDefault_returnsNull() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertNull(estimator.getLeftIntrinsic());
    }

    /**
     * Setting the left intrinsic parameters keeps them.
     */
    @Test
    void setLeftIntrinsic_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        estimator.setLeftIntrinsic(leftIntrinsic);

        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
    }

    /**
     * There are no right intrinsic parameters by default.
     */
    @Test
    void getRightIntrinsic_whenDefault_returnsNull() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertNull(estimator.getRightIntrinsic());
    }

    /**
     * Setting the right intrinsic parameters keeps them.
     */
    @Test
    void setRightIntrinsic_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        estimator.setRightIntrinsic(rightIntrinsic);

        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
    }

    /**
     * Setting both intrinsic parameters keeps them.
     */
    @Test
    void setLeftAndRightIntrinsics_whenValid_updatesValues()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        // check default values
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());

        // set new values
        final var leftIntrinsic = new PinholeCameraIntrinsicParameters();
        final var rightIntrinsic = new PinholeCameraIntrinsicParameters();
        estimator.setLeftAndRightIntrinsics(leftIntrinsic, rightIntrinsic);

        // check correctness
        assertSame(leftIntrinsic, estimator.getLeftIntrinsic());
        assertSame(rightIntrinsic, estimator.getRightIntrinsic());
    }

    /**
     * The same intrinsic parameters can be set for both cameras.
     */
    @Test
    void setIntrinsicsForBoth_whenValid_updatesValues()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        // check default values
        assertNull(estimator.getLeftIntrinsic());
        assertNull(estimator.getRightIntrinsic());

        // set new value
        final var intrinsic = new PinholeCameraIntrinsicParameters();
        estimator.setIntrinsicsForBoth(intrinsic);

        // check correctness
        assertSame(intrinsic, estimator.getLeftIntrinsic());
        assertSame(intrinsic, estimator.getRightIntrinsic());
    }

    /**
     * There are no left points by default.
     */
    @Test
    void getLeftPoints_whenDefault_returnsNull() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertNull(estimator.getLeftPoints());
    }

    /**
     * Setting the left points keeps them.
     */
    @Test
    void setLeftPoints_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        final var leftPoints = new ArrayList<Point2D>();
        estimator.setLeftPoints(leftPoints);

        assertSame(leftPoints, estimator.getLeftPoints());
    }

    /**
     * There are no right points by default.
     */
    @Test
    void getRightPoints_whenDefault_returnsNull() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertNull(estimator.getRightPoints());
    }

    /**
     * Setting the right points keeps them.
     */
    @Test
    void setRightPoints_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        final var rightPoints = new ArrayList<Point2D>();
        estimator.setRightPoints(rightPoints);

        assertSame(rightPoints, estimator.getRightPoints());
    }

    /**
     * Setting both lists of points keeps them.
     */
    @Test
    void setLeftAndRightPoints_whenValid_updatesValues()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        // check default values
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());

        // set new values
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();
        estimator.setLeftAndRightPoints(leftPoints, rightPoints);

        // check correctness
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
    }

    /**
     * Missing lists or lists of different sizes are rejected.
     */
    @Test
    void setLeftAndRightPoints_whenInvalidPoints_throwsIllegalArgumentException() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        assertThrows(IllegalArgumentException.class, () -> estimator.setLeftAndRightPoints(leftPoints, null));
        assertThrows(IllegalArgumentException.class, () -> estimator.setLeftAndRightPoints(null, rightPoints));

        final var wrongPoints = new ArrayList<Point2D>();
        assertThrows(IllegalArgumentException.class, () -> estimator.setLeftAndRightPoints(leftPoints, wrongPoints));
    }

    /**
     * The corrector type has a default value.
     */
    @Test
    void getCorrectorType_whenDefault_returnsDefaultValue() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertEquals(Corrector.DEFAULT_TYPE, estimator.getCorrectorType());
    }

    /**
     * Setting the corrector type keeps it.
     */
    @Test
    void setCorrectorType_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        estimator.setCorrectorType(CorrectorType.GOLD_STANDARD);

        assertEquals(CorrectorType.GOLD_STANDARD, estimator.getCorrectorType());
    }

    /**
     * Triangulation of points has a default value.
     */
    @Test
    void arePointsTriangulated_whenDefault_returnsDefaultValue() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
    }

    /**
     * Triangulation of points can be changed.
     */
    @Test
    void setPointsTriangulated_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        estimator.setPointsTriangulated(!EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS);

        assertEquals(!EssentialMatrixInitialCamerasEstimator.DEFAULT_TRIANGULATE_POINTS,
                estimator.arePointsTriangulated());
    }

    /**
     * Marking of valid triangulated points has a default value.
     */
    @Test
    void areValidTriangulatedPointsMarked_whenDefault_returnsDefaultValue() {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertEquals(EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
    }

    /**
     * Marking of valid triangulated points can be changed.
     */
    @Test
    void setValidTriangulatedPointsMarked_whenValid_updatesValue()
            throws com.irurueta.geometry.estimators.LockedException {
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        estimator.setValidTriangulatedPointsMarked(
                !EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS);

        assertEquals(!EssentialMatrixInitialCamerasEstimator.DEFAULT_MARK_VALID_TRIANGULATED_POINTS,
                estimator.areValidTriangulatedPointsMarked());
    }

    /**
     * Cameras and triangulated points are estimated while the listener observes a locked instance.
     */
    @Test
    void estimate_whenValidFundamentalMatrixAndPoints_estimatesCamerasAndTriangulatesPoints()
            throws InvalidPairOfCamerasException, CameraException,
            com.irurueta.geometry.estimators.LockedException, com.irurueta.geometry.estimators.NotReadyException,
            InitialCamerasEstimationFailedException, com.irurueta.geometry.NotAvailableException,
            InvalidFundamentalMatrixException, AlgebraException {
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

        var numValidTimes = 0;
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

            // create 3D points laying in front of both cameras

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
            double lambda1;
            double lambda2;

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            InhomogeneousPoint3D worldPoint;
            final var worldPoints = new ArrayList<InhomogeneousPoint3D>();
            Point2D leftPoint;
            Point2D rightPoint;
            final var leftPoints = new ArrayList<Point2D>();
            final var rightPoints = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            for (var i = 0; i < nPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambda1 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);
                    lambda2 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);

                    worldPoint = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + principalAxis1[0] * lambda1
                                    + principalAxis2[0] * lambda2,
                            centralCommonPoint.getInhomY() + principalAxis1[1] * lambda1
                                    + principalAxis2[1] * lambda2,
                            centralCommonPoint.getInhomZ() + principalAxis1[2] * lambda1
                                    + principalAxis2[2] * lambda2);
                    leftFront = camera1.isPointInFrontOfCamera(worldPoint);
                    rightFront = camera2.isPointInFrontOfCamera(worldPoint);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!leftFront || !rightFront);
                worldPoints.add(worldPoint);

                // here world point is in front of both cameras

                // project world point into both cameras
                leftPoint = camera1.project(worldPoint);
                leftPoints.add(leftPoint);

                rightPoint = camera2.project(worldPoint);
                rightPoints.add(rightPoint);
            }

            final var estimator = new EssentialMatrixInitialCamerasEstimator(fundamentalMatrix, intrinsic, intrinsic,
                    leftPoints, rightPoints, listener);
            estimator.setPointsTriangulated(true);
            estimator.setValidTriangulatedPointsMarked(true);

            assertTrue(estimator.isReady());
            assertNull(estimator.getEstimatedLeftCamera());
            assertNull(estimator.getEstimatedRightCamera());
            assertNull(estimator.getTriangulatedPoints());
            assertNull(estimator.getValidTriangulatedPoints());

            estimator.estimate();

            final var camera1b = estimator.getEstimatedLeftCamera();
            final var camera2b = estimator.getEstimatedRightCamera();
            final var triangulatedPoints = estimator.getTriangulatedPoints();
            final var validTriangulatedPoints = estimator.getValidTriangulatedPoints();

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            assertEquals(focalLength, intrinsic1b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic1b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            assertEquals(focalLength, intrinsic2b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic2b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            final var diffRotation = rotation2b.combineAndReturnNew(rotation1b.inverseRotationAndReturnNew());

            assertTrue(rotation1b.asInhomogeneousMatrix().equals(Matrix.identity(ROTATION_SIZE, ROTATION_SIZE),
                    ABSOLUTE_ERROR));
            assertTrue(rotation2.asInhomogeneousMatrix().equals(diffRotation.asInhomogeneousMatrix(), ABSOLUTE_ERROR));

            assertNotNull(center1b);
            assertNotNull(center2b);

            // compute scale factor
            final var distanceA = center1.distanceTo(center2);
            final var distanceB = center1b.distanceTo(center2b);
            final var scaleFactor = distanceB / distanceA;
            final var invScaleFactor = distanceA / distanceB;

            // NOTE: distance between estimated cameras is always normalized
            assertEquals(1.0, distanceB, ABSOLUTE_ERROR);

            final var scaleTransformation = new MetricTransformation3D(scaleFactor);
            final var invScaleTransformation = scaleTransformation.inverseAndReturnNew();
            final var invScaleTransformation2 = new MetricTransformation3D(invScaleFactor);

            assertTrue(invScaleTransformation.asMatrix().equals(invScaleTransformation2.asMatrix(), ABSOLUTE_ERROR));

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

            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2a), ABSOLUTE_ERROR);

            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate epipolar lines
            Point3D scaledWorldPoint;
            Point3D triangulatedPoint;
            Point3D scaledTriangulatedPoint;
            var numValid1a = 0;
            var numValid2a = 0;
            var numValid1b = 0;
            var numValid2b = 0;
            var numValidEqual = 0;
            for (var i = 0; i < nPoints; i++) {
                worldPoint = worldPoints.get(i);
                leftPoint = leftPoints.get(i);
                rightPoint = rightPoints.get(i);

                triangulatedPoint = triangulatedPoints.get(i);
                assertTrue(validTriangulatedPoints.get(i));

                final var line1a = fundamentalMatrix.getLeftEpipolarLine(rightPoint);
                final var line2a = fundamentalMatrix.getRightEpipolarLine(leftPoint);

                final var line1b = fundamentalMatrixB.getLeftEpipolarLine(rightPoint);
                final var line2b = fundamentalMatrixB.getRightEpipolarLine(leftPoint);

                // check that points lie on their corresponding epipolar lines
                assertTrue(line1a.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2a.isLocus(rightPoint, ABSOLUTE_ERROR));

                assertTrue(line1b.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2b.isLocus(rightPoint, ABSOLUTE_ERROR));

                // back-project epipolar lines for each pair of cameras and check
                // that each pair of lines correspond to the same epipolar plane
                final var epipolarPlane1a = camera1.backProject(line1a);
                final var epipolarPlane2a = camera2.backProject(line2a);

                final var epipolarPlane1b = camera1b.backProject(line1b);
                final var epipolarPlane2b = camera2b.backProject(line2b);

                assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

                // check that 3D point and both camera centers for each pair of
                // cameras belong to their corresponding epipolar plane
                if (epipolarPlane1a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid1a++;
                }
                assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

                if (epipolarPlane2a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid2a++;
                }
                assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

                // notice that since estimated cameras have an arbitrary scale,
                // original world point doesn't need to lie on epipolar plane
                // because first a scale transformation needs to be done
                scaledWorldPoint = scaleTransformation.transformAndReturnNew(worldPoint);
                if (epipolarPlane1a.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid1b++;
                }
                assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

                if (epipolarPlane2b.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid2b++;
                }
                assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));

                // recover scale in triangulated point
                scaledTriangulatedPoint = invScaleTransformation.transformAndReturnNew(triangulatedPoint);

                // check that triangulated point after recovering scale matches
                // original point
                if (worldPoint.equals(scaledTriangulatedPoint, LARGE_ABSOLUTE_ERROR)) {
                    numValidEqual++;
                }
            }

            if (numValid1a > 0 && numValid2a > 0 && numValid1b > 0 && numValid2b > 0 && numValidEqual > 0) {
                numValidTimes++;
            }

            // recover scale of cameras by undoing their transformations
            final var camera1c = invScaleTransformation.transformAndReturnNew(camera1b);
            final var camera2c = invScaleTransformation.transformAndReturnNew(camera2b);

            // check that now cameras are equal to the original ones
            camera1.normalize();
            camera2.normalize();
            camera1c.normalize();
            camera2c.normalize();

            final var camera1Matrix = camera1.getInternalMatrix();
            final var camera1cMatrix = camera1c.getInternalMatrix();
            assertTrue(camera1Matrix.equals(camera1cMatrix, ABSOLUTE_ERROR));

            final var camera2Matrix = camera2.getInternalMatrix();
            final var camera2cMatrix = camera2c.getInternalMatrix();
            assertTrue(camera2Matrix.equals(camera2cMatrix, ABSOLUTE_ERROR));
        }

        assertTrue(numValidTimes > 0);
    }

    /**
     * Estimation is rejected when the estimator has no data.
     */
    @Test
    void estimate_whenNotReady_throwsNotReadyException() {
        // force NotReadyException
        final var estimator = new EssentialMatrixInitialCamerasEstimator();

        assertFalse(estimator.isReady());
        assertThrows(com.irurueta.geometry.estimators.NotReadyException.class, estimator::estimate);
    }

    /**
     * Cameras are generated using the default corrector.
     */
    @Test
    void generateInitialMetricCamerasFromEssentialMatrix_whenDefaultCorrector_estimatesCameras()
            throws InvalidPairOfCamerasException, CameraException,
            InitialCamerasEstimationFailedException, com.irurueta.geometry.NotAvailableException,
            com.irurueta.geometry.estimators.NotReadyException, InvalidFundamentalMatrixException, AlgebraException {
        var numValidTimes = 0;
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

            // create 3D points laying in front of both cameras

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
            double lambda1;
            double lambda2;

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            InhomogeneousPoint3D worldPoint;
            final var worldPoints = new ArrayList<InhomogeneousPoint3D>();
            Point2D leftPoint;
            Point2D rightPoint;
            final var leftPoints = new ArrayList<Point2D>();
            final var rightPoints = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            for (var i = 0; i < nPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambda1 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);
                    lambda2 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);

                    worldPoint = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + principalAxis1[0] * lambda1
                                    + principalAxis2[0] * lambda2,
                            centralCommonPoint.getInhomY() + principalAxis1[1] * lambda1
                                    + principalAxis2[1] * lambda2,
                            centralCommonPoint.getInhomZ() + principalAxis1[2] * lambda1
                                    + principalAxis2[2] * lambda2);
                    leftFront = camera1.isPointInFrontOfCamera(worldPoint);
                    rightFront = camera2.isPointInFrontOfCamera(worldPoint);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!leftFront || !rightFront);
                worldPoints.add(worldPoint);

                // here world point is in front of both cameras

                // project world point into both cameras
                leftPoint = camera1.project(worldPoint);
                leftPoints.add(leftPoint);

                rightPoint = camera2.project(worldPoint);
                rightPoints.add(rightPoint);
            }

            final var camera1b = new PinholeCamera();
            final var camera2b = new PinholeCamera();
            final var numValid = EssentialMatrixInitialCamerasEstimator.generateInitialMetricCamerasFromEssentialMatrix(
                    fundamentalMatrix, intrinsic, intrinsic, leftPoints, rightPoints, camera1b, camera2b);

            // check correctness
            assertEquals(numValid, nPoints);

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            assertEquals(focalLength, intrinsic1b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic1b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            assertEquals(focalLength, intrinsic2b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic2b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            final var diffRotation = rotation2b.combineAndReturnNew(rotation1b.inverseRotationAndReturnNew());

            assertTrue(rotation1b.asInhomogeneousMatrix().equals(Matrix.identity(ROTATION_SIZE, ROTATION_SIZE),
                    ABSOLUTE_ERROR));
            assertTrue(rotation2.asInhomogeneousMatrix().equals(diffRotation.asInhomogeneousMatrix(), ABSOLUTE_ERROR));

            assertNotNull(center1b);
            assertNotNull(center2b);

            // compute scale factor
            final var distanceA = center1.distanceTo(center2);
            final var distanceB = center1b.distanceTo(center2b);
            final var scaleFactor = distanceB / distanceA;
            final var invScaleFactor = distanceA / distanceB;

            // NOTE: distance between estimated cameras is always normalized
            assertEquals(1.0, distanceB, ABSOLUTE_ERROR);

            final var scaleTransformation = new MetricTransformation3D(scaleFactor);
            final var invScaleTransformation = scaleTransformation.inverseAndReturnNew();
            final var invScaleTransformation2 = new MetricTransformation3D(invScaleFactor);

            assertTrue(invScaleTransformation.asMatrix().equals(invScaleTransformation2.asMatrix(), ABSOLUTE_ERROR));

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

            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2a), ABSOLUTE_ERROR);

            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate epipolar lines
            Point3D scaledWorldPoint;
            var numValid1a = 0;
            var numValid2a = 0;
            var numValid1b = 0;
            var numValid2b = 0;
            for (var i = 0; i < nPoints; i++) {
                worldPoint = worldPoints.get(i);
                leftPoint = leftPoints.get(i);
                rightPoint = rightPoints.get(i);

                final var line1a = fundamentalMatrix.getLeftEpipolarLine(rightPoint);
                final var line2a = fundamentalMatrix.getRightEpipolarLine(leftPoint);

                final var line1b = fundamentalMatrixB.getLeftEpipolarLine(rightPoint);
                final var line2b = fundamentalMatrixB.getRightEpipolarLine(leftPoint);

                // check that points lie on their corresponding epipolar lines
                assertTrue(line1a.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2a.isLocus(rightPoint, ABSOLUTE_ERROR));

                assertTrue(line1b.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2b.isLocus(rightPoint, ABSOLUTE_ERROR));

                // back-project epipolar lines for each pair of cameras and check
                // that each pair of lines correspond to the same epipolar plane
                final var epipolarPlane1a = camera1.backProject(line1a);
                final var epipolarPlane2a = camera2.backProject(line2a);

                final var epipolarPlane1b = camera1b.backProject(line1b);
                final var epipolarPlane2b = camera2b.backProject(line2b);

                assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

                // check that 3D point and both camera centers for each pair of
                // cameras belong to their corresponding epipolar plane
                if (epipolarPlane1a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid1a++;
                }
                assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

                if (epipolarPlane2a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid2a++;
                }
                assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

                // notice that since estimated cameras have an arbitrary scale,
                // original world point doesn't need to lie on epipolar plane
                // because first a scale transformation needs to be done
                scaledWorldPoint = scaleTransformation.transformAndReturnNew(worldPoint);
                if (epipolarPlane1a.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid1b++;
                }
                assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

                if (epipolarPlane2b.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid2b++;
                }
                assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));
            }

            if (numValid1a > 0 && numValid2a > 0 && numValid1b > 0 && numValid2b > 0) {
                numValidTimes++;
            }

            // recover scale of cameras by undoing their transformations
            final var camera1c = invScaleTransformation.transformAndReturnNew(camera1b);
            final var camera2c = invScaleTransformation.transformAndReturnNew(camera2b);

            // check that now cameras are equal to the original ones
            camera1.normalize();
            camera2.normalize();
            camera1c.normalize();
            camera2c.normalize();

            final var camera1Matrix = camera1.getInternalMatrix();
            final var camera1cMatrix = camera1c.getInternalMatrix();
            assertTrue(camera1Matrix.equals(camera1cMatrix, ABSOLUTE_ERROR));

            final var camera2Matrix = camera2.getInternalMatrix();
            final var camera2cMatrix = camera2c.getInternalMatrix();
            assertTrue(camera2Matrix.equals(camera2cMatrix, ABSOLUTE_ERROR));
        }

        assertTrue(numValidTimes > 0);
    }

    /**
     * Cameras are generated without correcting points.
     */
    @Test
    void generateInitialMetricCamerasFromEssentialMatrix_whenNullCorrectorType_estimatesCameras()
            throws InvalidPairOfCamerasException, CameraException,
            InitialCamerasEstimationFailedException, com.irurueta.geometry.NotAvailableException,
            com.irurueta.geometry.estimators.NotReadyException, InvalidFundamentalMatrixException, AlgebraException {
        var numValidTimes = 0;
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
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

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
            double lambda1;
            double lambda2;

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            InhomogeneousPoint3D worldPoint;
            final var worldPoints = new ArrayList<InhomogeneousPoint3D>();
            Point2D leftPoint;
            Point2D rightPoint;
            final var leftPoints = new ArrayList<Point2D>();
            final var rightPoints = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            for (var i = 0; i < nPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambda1 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);
                    lambda2 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);

                    worldPoint = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + principalAxis1[0] * lambda1
                                    + principalAxis2[0] * lambda2,
                            centralCommonPoint.getInhomY() + principalAxis1[1] * lambda1
                                    + principalAxis2[1] * lambda2,
                            centralCommonPoint.getInhomZ() + principalAxis1[2] * lambda1
                                    + principalAxis2[2] * lambda2);
                    leftFront = camera1.isPointInFrontOfCamera(worldPoint);
                    rightFront = camera2.isPointInFrontOfCamera(worldPoint);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!leftFront || !rightFront);
                worldPoints.add(worldPoint);

                // here world point is in front of both cameras

                // project world point into both cameras
                leftPoint = camera1.project(worldPoint);
                leftPoints.add(leftPoint);

                rightPoint = camera2.project(worldPoint);
                rightPoints.add(rightPoint);
            }

            final var camera1b = new PinholeCamera();
            final var camera2b = new PinholeCamera();
            final var numValid = EssentialMatrixInitialCamerasEstimator.generateInitialMetricCamerasFromEssentialMatrix(
                    fundamentalMatrix, intrinsic, intrinsic, leftPoints, rightPoints, null, camera1b,
                    camera2b);

            // check correctness
            assertEquals(numValid, nPoints);

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            assertEquals(focalLength, intrinsic1b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic1b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            assertEquals(focalLength, intrinsic2b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic2b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            final var diffRotation = rotation2b.combineAndReturnNew(rotation1b.inverseRotationAndReturnNew());

            assertTrue(rotation1b.asInhomogeneousMatrix().equals(Matrix.identity(ROTATION_SIZE, ROTATION_SIZE),
                    ABSOLUTE_ERROR));
            assertTrue(rotation2.asInhomogeneousMatrix().equals(diffRotation.asInhomogeneousMatrix(), ABSOLUTE_ERROR));

            assertNotNull(center1b);
            assertNotNull(center2b);

            // compute scale factor
            final var distanceA = center1.distanceTo(center2);
            final var distanceB = center1b.distanceTo(center2b);
            final var scaleFactor = distanceB / distanceA;
            final var invScaleFactor = distanceA / distanceB;

            // NOTE: distance between estimated cameras is always normalized
            assertEquals(1.0, distanceB, ABSOLUTE_ERROR);

            final var scaleTransformation = new MetricTransformation3D(scaleFactor);
            final var invScaleTransformation = scaleTransformation.inverseAndReturnNew();
            final var invScaleTransformation2 = new MetricTransformation3D(invScaleFactor);

            assertTrue(invScaleTransformation.asMatrix().equals(invScaleTransformation2.asMatrix(), ABSOLUTE_ERROR));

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

            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2a), ABSOLUTE_ERROR);

            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate epipolar lines
            Point3D scaledWorldPoint;
            var numValid1a = 0;
            var numValid2a = 0;
            var numValid1b = 0;
            var numValid2b = 0;
            for (var i = 0; i < nPoints; i++) {
                worldPoint = worldPoints.get(i);
                leftPoint = leftPoints.get(i);
                rightPoint = rightPoints.get(i);

                final var line1a = fundamentalMatrix.getLeftEpipolarLine(rightPoint);
                final var line2a = fundamentalMatrix.getRightEpipolarLine(leftPoint);

                final var line1b = fundamentalMatrixB.getLeftEpipolarLine(rightPoint);
                final var line2b = fundamentalMatrixB.getRightEpipolarLine(leftPoint);

                // check that points lie on their corresponding epipolar lines
                assertTrue(line1a.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2a.isLocus(rightPoint, ABSOLUTE_ERROR));

                assertTrue(line1b.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2b.isLocus(rightPoint, ABSOLUTE_ERROR));

                // back-project epipolar lines for each pair of cameras and check
                // that each pair of lines correspond to the same epipolar plane
                final var epipolarPlane1a = camera1.backProject(line1a);
                final var epipolarPlane2a = camera2.backProject(line2a);

                final var epipolarPlane1b = camera1b.backProject(line1b);
                final var epipolarPlane2b = camera2b.backProject(line2b);

                assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

                // check that 3D point and both camera centers for each pair of
                // cameras belong to their corresponding epipolar plane
                if (epipolarPlane1a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid1a++;
                }
                assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

                if (epipolarPlane2a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid2a++;
                }
                assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

                // notice that since estimated cameras have an arbitrary scale,
                // original world point doesn't need to lie on epipolar plane
                // because first a scale transformation needs to be done
                scaledWorldPoint = scaleTransformation.transformAndReturnNew(worldPoint);
                if (epipolarPlane1a.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid1b++;
                }
                assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

                if (epipolarPlane2b.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid2b++;
                }
                assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));
            }

            if (numValid1a > 0 && numValid2a > 0 && numValid1b > 0 && numValid2b > 0) {
                numValidTimes++;
            }

            // recover scale of cameras by undoing their transformations
            final var camera1c = invScaleTransformation.transformAndReturnNew(camera1b);
            final var camera2c = invScaleTransformation.transformAndReturnNew(camera2b);

            // check that now cameras are equal to the original ones
            camera1.normalize();
            camera2.normalize();
            camera1c.normalize();
            camera2c.normalize();

            final var camera1Matrix = camera1.getInternalMatrix();
            final var camera1cMatrix = camera1c.getInternalMatrix();
            assertTrue(camera1Matrix.equals(camera1cMatrix, ABSOLUTE_ERROR));

            final var camera2Matrix = camera2.getInternalMatrix();
            final var camera2cMatrix = camera2c.getInternalMatrix();
            assertTrue(camera2Matrix.equals(camera2cMatrix, ABSOLUTE_ERROR));
        }

        assertTrue(numValidTimes > 0);
    }

    /**
     * Cameras and triangulated points are generated.
     */
    @Test
    void generateInitialMetricCamerasFromEssentialMatrix_whenTriangulatedPointsAreRequested_triangulatesPoints()
            throws InvalidPairOfCamerasException, CameraException,
            InitialCamerasEstimationFailedException, com.irurueta.geometry.NotAvailableException,
            com.irurueta.geometry.estimators.NotReadyException, InvalidFundamentalMatrixException, AlgebraException {
        var numValidTimes = 0;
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
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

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
            double lambda1;
            double lambda2;

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            InhomogeneousPoint3D worldPoint;
            final var worldPoints = new ArrayList<InhomogeneousPoint3D>();
            Point2D leftPoint;
            Point2D rightPoint;
            final var leftPoints = new ArrayList<Point2D>();
            final var rightPoints = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            for (var i = 0; i < nPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambda1 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);
                    lambda2 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);

                    worldPoint = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + principalAxis1[0] * lambda1
                                    + principalAxis2[0] * lambda2,
                            centralCommonPoint.getInhomY() + principalAxis1[1] * lambda1
                                    + principalAxis2[1] * lambda2,
                            centralCommonPoint.getInhomZ() + principalAxis1[2] * lambda1
                                    + principalAxis2[2] * lambda2);
                    leftFront = camera1.isPointInFrontOfCamera(worldPoint);
                    rightFront = camera2.isPointInFrontOfCamera(worldPoint);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!leftFront || !rightFront);
                worldPoints.add(worldPoint);

                // here world point is in front of both cameras

                // project world point into both cameras
                leftPoint = camera1.project(worldPoint);
                leftPoints.add(leftPoint);

                rightPoint = camera2.project(worldPoint);
                rightPoints.add(rightPoint);
            }

            final var camera1b = new PinholeCamera();
            final var camera2b = new PinholeCamera();
            final var triangulatedPoints = new ArrayList<Point3D>();
            final var validTriangulatedPoints = new BitSet(nPoints);
            final var numValid = EssentialMatrixInitialCamerasEstimator.generateInitialMetricCamerasFromEssentialMatrix(
                    fundamentalMatrix, intrinsic, intrinsic, leftPoints, rightPoints, camera1b, camera2b,
                    triangulatedPoints, validTriangulatedPoints);

            // check correctness
            assertEquals(numValid, nPoints);

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            assertEquals(focalLength, intrinsic1b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic1b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            assertEquals(focalLength, intrinsic2b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic2b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            final var diffRotation = rotation2b.combineAndReturnNew(rotation1b.inverseRotationAndReturnNew());

            assertTrue(rotation1b.asInhomogeneousMatrix().equals(Matrix.identity(ROTATION_SIZE, ROTATION_SIZE),
                    ABSOLUTE_ERROR));
            assertTrue(rotation2.asInhomogeneousMatrix().equals(diffRotation.asInhomogeneousMatrix(), ABSOLUTE_ERROR));

            assertNotNull(center1b);
            assertNotNull(center2b);

            // compute scale factor
            final var distanceA = center1.distanceTo(center2);
            final var distanceB = center1b.distanceTo(center2b);
            final var scaleFactor = distanceB / distanceA;
            final var invScaleFactor = distanceA / distanceB;

            // NOTE: distance between estimated cameras is always normalized
            assertEquals(1.0, distanceB, ABSOLUTE_ERROR);

            final var scaleTransformation = new MetricTransformation3D(scaleFactor);
            final var invScaleTransformation = scaleTransformation.inverseAndReturnNew();
            final var invScaleTransformation2 = new MetricTransformation3D(invScaleFactor);

            assertTrue(invScaleTransformation.asMatrix().equals(invScaleTransformation2.asMatrix(), ABSOLUTE_ERROR));

            // check that estimated cameras generate the same input fundamental
            // matrix
            final var fundamentalMatrixB = new FundamentalMatrix(camera1b, camera2b);

            // compare fundamental matrices by checking generated epipolar geometry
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

            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2a), ABSOLUTE_ERROR);

            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate epipolar lines
            Point3D scaledWorldPoint;
            Point3D triangulatedPoint;
            Point3D scaledTriangulatedPoint;
            var numValid1a = 0;
            var numValid2a = 0;
            var numValid1b = 0;
            var numValid2b = 0;
            var numValidEqual = 0;
            for (var i = 0; i < nPoints; i++) {
                worldPoint = worldPoints.get(i);
                leftPoint = leftPoints.get(i);
                rightPoint = rightPoints.get(i);

                triangulatedPoint = triangulatedPoints.get(i);
                assertTrue(validTriangulatedPoints.get(i));

                final var line1a = fundamentalMatrix.getLeftEpipolarLine(rightPoint);
                final var line2a = fundamentalMatrix.getRightEpipolarLine(leftPoint);

                final var line1b = fundamentalMatrixB.getLeftEpipolarLine(rightPoint);
                final var line2b = fundamentalMatrixB.getRightEpipolarLine(leftPoint);

                // check that points lie on their corresponding epipolar lines
                assertTrue(line1a.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2a.isLocus(rightPoint, ABSOLUTE_ERROR));

                assertTrue(line1b.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2b.isLocus(rightPoint, ABSOLUTE_ERROR));

                // back-project epipolar lines for each pair of cameras and check
                // that each pair of lines correspond to the same epipolar plane
                final var epipolarPlane1a = camera1.backProject(line1a);
                final var epipolarPlane2a = camera2.backProject(line2a);

                final var epipolarPlane1b = camera1b.backProject(line1b);
                final var epipolarPlane2b = camera2b.backProject(line2b);

                assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

                // check that 3D point and both camera centers for each pair of
                // cameras belong to their corresponding epipolar plane
                if (epipolarPlane1a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid1a++;
                }
                assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

                if (epipolarPlane2a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid2a++;
                }
                assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

                // notice that since estimated cameras have an arbitrary scale,
                // original world point doesn't need to lie on epipolar plane
                // because first a scale transformation needs to be done
                scaledWorldPoint = scaleTransformation.transformAndReturnNew(worldPoint);
                if (epipolarPlane1a.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid1b++;
                }
                assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

                if (epipolarPlane2b.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid2b++;
                }
                assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));

                // recover scale in triangulated point
                scaledTriangulatedPoint = invScaleTransformation.transformAndReturnNew(triangulatedPoint);

                // check that triangulated point after recovering scale matches
                // original point
                if (worldPoint.equals(scaledTriangulatedPoint, LARGE_ABSOLUTE_ERROR)) {
                    numValidEqual++;
                }
            }

            if (numValid1a > 0 && numValid2a > 0 && numValid1b > 0 && numValid2b > 0 && numValidEqual > 0) {
                numValidTimes++;
            }

            // recover scale of cameras by undoing their transformations
            final var camera1c = invScaleTransformation.transformAndReturnNew(camera1b);
            final var camera2c = invScaleTransformation.transformAndReturnNew(camera2b);

            // check that now cameras are equal to the original ones
            camera1.normalize();
            camera2.normalize();
            camera1c.normalize();
            camera2c.normalize();

            final var camera1Matrix = camera1.getInternalMatrix();
            final var camera1cMatrix = camera1c.getInternalMatrix();
            assertTrue(camera1Matrix.equals(camera1cMatrix, ABSOLUTE_ERROR));

            final var camera2Matrix = camera2.getInternalMatrix();
            final var camera2cMatrix = camera2c.getInternalMatrix();
            assertTrue(camera2Matrix.equals(camera2cMatrix, ABSOLUTE_ERROR));
        }

        assertTrue(numValidTimes > 0);
    }

    /**
     * Cameras and triangulated points are generated using the Sampson corrector.
     */
    @Test
    void generateInitialMetricCamerasFromEssentialMatrix_whenSampsonCorrectorIsGiven_triangulatesPoints()
            throws InvalidPairOfCamerasException, CameraException,
            InitialCamerasEstimationFailedException, com.irurueta.geometry.NotAvailableException,
            com.irurueta.geometry.estimators.NotReadyException, InvalidFundamentalMatrixException, AlgebraException {
        var numValidTimes = 0;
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
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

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
            double lambda1;
            double lambda2;

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            InhomogeneousPoint3D worldPoint;
            final var worldPoints = new ArrayList<InhomogeneousPoint3D>();
            Point2D leftPoint;
            Point2D rightPoint;
            final var leftPoints = new ArrayList<Point2D>();
            final var rightPoints = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            for (var i = 0; i < nPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambda1 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);
                    lambda2 = randomizer.nextDouble(MIN_LAMBDA, MAX_LAMBDA);

                    worldPoint = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + principalAxis1[0] * lambda1
                                    + principalAxis2[0] * lambda2,
                            centralCommonPoint.getInhomY() + principalAxis1[1] * lambda1
                                    + principalAxis2[1] * lambda2,
                            centralCommonPoint.getInhomZ() + principalAxis1[2] * lambda1
                                    + principalAxis2[2] * lambda2);
                    leftFront = camera1.isPointInFrontOfCamera(worldPoint);
                    rightFront = camera2.isPointInFrontOfCamera(worldPoint);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!leftFront || !rightFront);
                worldPoints.add(worldPoint);

                // here world point is in front of both cameras

                // project world point into both cameras
                leftPoint = camera1.project(worldPoint);
                leftPoints.add(leftPoint);

                rightPoint = camera2.project(worldPoint);
                rightPoints.add(rightPoint);
            }

            final var camera1b = new PinholeCamera();
            final var camera2b = new PinholeCamera();
            final var triangulatedPoints = new ArrayList<Point3D>();
            final var validTriangulatedPoints = new BitSet(nPoints);
            final var numValid = EssentialMatrixInitialCamerasEstimator.generateInitialMetricCamerasFromEssentialMatrix(
                    fundamentalMatrix, intrinsic, intrinsic, leftPoints, rightPoints, CorrectorType.SAMPSON_CORRECTOR,
                    camera1b, camera2b, triangulatedPoints, validTriangulatedPoints);

            // check correctness
            assertEquals(numValid, nPoints);

            camera1b.decompose();
            camera2b.decompose();

            final var intrinsic1b = camera1b.getIntrinsicParameters();
            final var intrinsic2b = camera2b.getIntrinsicParameters();

            final var rotation1b = camera1b.getCameraRotation();
            final var rotation2b = camera2b.getCameraRotation();

            final var center1b = camera1b.getCameraCenter();
            final var center2b = camera2b.getCameraCenter();

            assertEquals(focalLength, intrinsic1b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic1b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic1b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            assertEquals(focalLength, intrinsic2b.getHorizontalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(focalLength, intrinsic2b.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getHorizontalPrincipalPoint(), ABSOLUTE_ERROR);
            assertEquals(0.0, intrinsic2b.getVerticalPrincipalPoint(), ABSOLUTE_ERROR);

            final var diffRotation = rotation2b.combineAndReturnNew(rotation1b.inverseRotationAndReturnNew());

            assertTrue(rotation1b.asInhomogeneousMatrix().equals(Matrix.identity(ROTATION_SIZE, ROTATION_SIZE),
                    ABSOLUTE_ERROR));
            assertTrue(rotation2.asInhomogeneousMatrix().equals(diffRotation.asInhomogeneousMatrix(), ABSOLUTE_ERROR));

            assertNotNull(center1b);
            assertNotNull(center2b);

            // compute scale factor
            final var distanceA = center1.distanceTo(center2);
            final var distanceB = center1b.distanceTo(center2b);
            final var scaleFactor = distanceB / distanceA;
            final var invScaleFactor = distanceA / distanceB;

            // NOTE: distance between estimated cameras is always normalized
            assertEquals(1.0, distanceB, ABSOLUTE_ERROR);

            final var scaleTransformation = new MetricTransformation3D(scaleFactor);
            final var invScaleTransformation = scaleTransformation.inverseAndReturnNew();
            final var invScaleTransformation2 = new MetricTransformation3D(invScaleFactor);

            assertTrue(invScaleTransformation.asMatrix().equals(invScaleTransformation2.asMatrix(), ABSOLUTE_ERROR));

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

            assertEquals(0.0, epipole1.distanceTo(epipole1a), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2a), ABSOLUTE_ERROR);

            assertEquals(0.0, epipole1.distanceTo(epipole1b), ABSOLUTE_ERROR);
            assertEquals(0.0, epipole2.distanceTo(epipole2b), LARGE_ABSOLUTE_ERROR);

            // generate epipolar lines
            Point3D scaledWorldPoint;
            Point3D triangulatedPoint;
            Point3D scaledTriangulatedPoint;
            var numValid1a = 0;
            var numValid2a = 0;
            var numValid1b = 0;
            var numValid2b = 0;
            var numValidEqual = 0;
            for (var i = 0; i < nPoints; i++) {
                worldPoint = worldPoints.get(i);
                leftPoint = leftPoints.get(i);
                rightPoint = rightPoints.get(i);

                triangulatedPoint = triangulatedPoints.get(i);
                assertTrue(validTriangulatedPoints.get(i));

                final var line1a = fundamentalMatrix.getLeftEpipolarLine(rightPoint);
                final var line2a = fundamentalMatrix.getRightEpipolarLine(leftPoint);

                final var line1b = fundamentalMatrixB.getLeftEpipolarLine(rightPoint);
                final var line2b = fundamentalMatrixB.getRightEpipolarLine(leftPoint);

                // check that points lie on their corresponding epipolar lines
                assertTrue(line1a.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2a.isLocus(rightPoint, ABSOLUTE_ERROR));

                assertTrue(line1b.isLocus(leftPoint, ABSOLUTE_ERROR));
                assertTrue(line2b.isLocus(rightPoint, ABSOLUTE_ERROR));

                // back-project epipolar lines for each pair of cameras and check
                // that each pair of lines correspond to the same epipolar plane
                final var epipolarPlane1a = camera1.backProject(line1a);
                final var epipolarPlane2a = camera2.backProject(line2a);

                final var epipolarPlane1b = camera1b.backProject(line1b);
                final var epipolarPlane2b = camera2b.backProject(line2b);

                assertTrue(epipolarPlane1a.equals(epipolarPlane2a, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.equals(epipolarPlane2b, ABSOLUTE_ERROR));

                // check that 3D point and both camera centers for each pair of
                // cameras belong to their corresponding epipolar plane
                if (epipolarPlane1a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid1a++;
                }
                assertTrue(epipolarPlane1a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1a.isLocus(center2, ABSOLUTE_ERROR));

                if (epipolarPlane2a.isLocus(worldPoint, ABSOLUTE_ERROR)) {
                    numValid2a++;
                }
                assertTrue(epipolarPlane2a.isLocus(center1, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2a.isLocus(center2, ABSOLUTE_ERROR));

                // notice that since estimated cameras have an arbitrary scale,
                // original world point doesn't need to lie on epipolar plane
                // because first a scale transformation needs to be done
                scaledWorldPoint = scaleTransformation.transformAndReturnNew(worldPoint);
                if (epipolarPlane1a.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid1b++;
                }
                assertTrue(epipolarPlane1b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane1b.isLocus(center2b, ABSOLUTE_ERROR));

                if (epipolarPlane2b.isLocus(scaledWorldPoint, ABSOLUTE_ERROR)) {
                    numValid2b++;
                }
                assertTrue(epipolarPlane2b.isLocus(center1b, ABSOLUTE_ERROR));
                assertTrue(epipolarPlane2b.isLocus(center2b, ABSOLUTE_ERROR));

                // recover scale in triangulated point
                scaledTriangulatedPoint = invScaleTransformation.transformAndReturnNew(triangulatedPoint);

                // check that triangulated point after recovering scale matches
                // original point
                if (worldPoint.equals(scaledTriangulatedPoint, LARGE_ABSOLUTE_ERROR)) {
                    numValidEqual++;
                }
            }

            if (numValid1a > 0 && numValid2a > 0 && numValid1b > 0 && numValid2b > 0 && numValidEqual > 0) {
                numValidTimes++;
            }

            // recover scale of cameras by undoing their transformations
            final var camera1c = invScaleTransformation.transformAndReturnNew(camera1b);
            final var camera2c = invScaleTransformation.transformAndReturnNew(camera2b);

            // check that now cameras are equal to the original ones
            camera1.normalize();
            camera2.normalize();
            camera1c.normalize();
            camera2c.normalize();

            final var camera1Matrix = camera1.getInternalMatrix();
            final var camera1cMatrix = camera1c.getInternalMatrix();
            assertTrue(camera1Matrix.equals(camera1cMatrix, ABSOLUTE_ERROR));

            final var camera2Matrix = camera2.getInternalMatrix();
            final var camera2cMatrix = camera2c.getInternalMatrix();
            assertTrue(camera2Matrix.equals(camera2cMatrix, ABSOLUTE_ERROR));
        }

        assertTrue(numValidTimes > 0);
    }

    /**
     * When the relative pose cannot be refined, the cameras are estimated from the decomposed pose instead of failing.
     *
     * @throws Exception if the fundamental matrix or the cameras cannot be estimated.
     */
    @Test
    void generateInitialMetricCamerasFromEssentialMatrix_whenRefinementFails_usesDecomposedPose() throws Exception {
        final var scene = SequenceScene.builder().views(2).build();
        final var leftPoints = scene.createViewSamples(0).stream().map(Sample2D::getPoint).toList();
        final var rightPoints = scene.createViewSamples(1).stream().map(Sample2D::getPoint).toList();
        final var intrinsic = scene.getIntrinsics();
        final var fundamentalMatrix = new EightPointsFundamentalMatrixEstimator(leftPoints, rightPoints).estimate();
        final var leftCamera = new PinholeCamera();
        final var rightCamera = new PinholeCamera();

        final int valid;
        try (final var refinement = mockStatic(RelativePoseRefinement.class)) {
            refinement.when(() -> RelativePoseRefinement.refine(any(), any(), any(), any(), any(), any(), any()))
                    .thenThrow(new IllegalStateException());

            valid = EssentialMatrixInitialCamerasEstimator.generateInitialMetricCamerasFromEssentialMatrix(
                    fundamentalMatrix, intrinsic, intrinsic, leftPoints, rightPoints, leftCamera, rightCamera);
        }

        assertEquals(leftPoints.size(), valid);
    }

    /**
     * With noisy points, the estimated cameras fit them: the median reprojection error of the triangulated points stays
     * below a pixel, both with any corrector and without one. The fundamental matrix given by the caller is not
     * modified.
     *
     * @param correctorType corrector type, or null to use none.
     * @throws Exception if the fundamental matrix or the cameras cannot be estimated.
     */
    @ParameterizedTest
    @NullSource
    @EnumSource(CorrectorType.class)
    void generateInitialMetricCamerasFromEssentialMatrix_whenPointsAreNoisy_fitsPoints(
            final CorrectorType correctorType) throws Exception {
        for (var seed = 1; seed <= NOISY_SCENES; seed++) {
            final var scene = SequenceScene.builder().views(2).noise(NOISE).seed(seed).build();
            final var leftPoints = scene.createViewSamples(0).stream().map(Sample2D::getPoint).toList();
            final var rightPoints = scene.createViewSamples(1).stream().map(Sample2D::getPoint).toList();
            final var intrinsic = scene.getIntrinsics();
            final var fundamentalMatrix =
                    new EightPointsFundamentalMatrixEstimator(leftPoints, rightPoints).estimate();
            fundamentalMatrix.normalize();
            final var givenMatrix = fundamentalMatrix.getInternalMatrix();

            final var leftCamera = new PinholeCamera();
            final var rightCamera = new PinholeCamera();
            final var triangulatedPoints = new ArrayList<Point3D>();
            EssentialMatrixInitialCamerasEstimator.generateInitialMetricCamerasFromEssentialMatrix(
                    fundamentalMatrix, intrinsic, intrinsic, leftPoints, rightPoints, correctorType, leftCamera,
                    rightCamera, triangulatedPoints, null);

            final var errors = new double[2 * leftPoints.size()];
            for (var i = 0; i < leftPoints.size(); i++) {
                errors[2 * i] = leftCamera.project(triangulatedPoints.get(i)).distanceTo(leftPoints.get(i));
                errors[2 * i + 1] = rightCamera.project(triangulatedPoints.get(i)).distanceTo(rightPoints.get(i));
            }
            Arrays.sort(errors);
            final var median = errors[errors.length / 2];
            assertTrue(median < MAXIMUM_MEDIAN_ERROR, "seed " + seed + ": median error " + median);
            // the given matrix is not replaced by the refined one, at most it is normalized again
            fundamentalMatrix.normalize();
            assertArrayEquals(givenMatrix.toArray(), fundamentalMatrix.getInternalMatrix().toArray(), ROUNDING_ERROR);
        }
    }

    /**
     * Creates a list containing a single point.
     *
     * @return new list of points.
     */
    private static ArrayList<Point2D> createPoints() {
        final var points = new ArrayList<Point2D>();
        points.add(Point2D.create());
        return points;
    }

    /**
     * Checks that the estimator is locked and rejects any change.
     *
     * @param initialCamerasEstimator estimator running an estimation.
     */
    private static void assertLocked(final InitialCamerasEstimator initialCamerasEstimator) {
        final var estimator = (EssentialMatrixInitialCamerasEstimator) initialCamerasEstimator;
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, estimator::estimate);
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, () -> estimator.setLeftIntrinsic(null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, () -> estimator.setRightIntrinsic(null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class,
                () -> estimator.setLeftAndRightIntrinsics(null, null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class,
                () -> estimator.setIntrinsicsForBoth(null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, () -> estimator.setLeftPoints(null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, () -> estimator.setRightPoints(null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class,
                () -> estimator.setLeftAndRightPoints(null, null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class, () -> estimator.setCorrectorType(null));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class,
                () -> estimator.setPointsTriangulated(true));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class,
                () -> estimator.setValidTriangulatedPointsMarked(true));
        assertThrows(com.irurueta.geometry.estimators.LockedException.class,
                () -> estimator.setFundamentalMatrix(null));
    }
}
