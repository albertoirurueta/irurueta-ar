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
package com.irurueta.ar.epipolar;

import com.irurueta.algebra.DecomposerException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

/** Tests for {@link GoldStandardCorrector}. */
@ExtendWith(MockitoExtension.class)
class GoldStandardCorrectorTest {

    /** Tolerance used to check that a point belongs to an epipolar line. */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /** Minimum error added to a projected point coordinate. */
    private static final double MIN_PROJECTED_ERROR = -1.0;

    /** Maximum error added to a projected point coordinate. */
    private static final double MAX_PROJECTED_ERROR = 1.0;

    /** Minimum random value of coordinates and matrix elements. */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /** Maximum random value of coordinates and matrix elements. */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /** Minimum random focal length. */
    private static final double MIN_FOCAL_LENGTH = 1.0;

    /** Maximum random focal length. */
    private static final double MAX_FOCAL_LENGTH = 100.0;

    /** Minimum random skewness. */
    private static final double MIN_SKEWNESS = -1.0;

    /** Maximum random skewness. */
    private static final double MAX_SKEWNESS = 1.0;

    /** Minimum random principal point coordinate. */
    private static final double MIN_PRINCIPAL_POINT = 0.0;

    /** Maximum random principal point coordinate. */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /** Minimum random rotation angle, in degrees. */
    private static final double MIN_ANGLE_DEGREES = -30.0;

    /** Maximum random rotation angle, in degrees. */
    private static final double MAX_ANGLE_DEGREES = 30.0;

    /** Minimum random separation between camera centers. */
    private static final double MIN_CAMERA_SEPARATION = 5.0;

    /** Maximum random separation between camera centers. */
    private static final double MAX_CAMERA_SEPARATION = 10.0;

    /** Minimum number of random points. */
    private static final int MIN_POINTS = 100;

    /** Maximum number of random points. */
    private static final int MAX_POINTS = 500;

    /** Maximum number of repetitions of randomized checks. */
    private static final int TIMES = 100;

    /** Progress delta set in tests. */
    private static final float PROGRESS_DELTA = 0.5f;

    /** Listener notified by the correctors under test. */
    @Mock
    private CorrectorListener listener;

    /**
     * Checks the constructor without arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var corrector = new GoldStandardCorrector();

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks the constructor with a fundamental matrix.
     */
    @Test
    void constructor_whenFundamentalMatrix_setsFundamentalMatrix() {
        final var emptyFundamentalMatrix = new FundamentalMatrix();

        final var corrector = new GoldStandardCorrector(emptyFundamentalMatrix);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertSame(emptyFundamentalMatrix, corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks the constructor with lists of points.
     */
    @Test
    void constructor_whenPoints_setsPoints() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = new GoldStandardCorrector(leftPoints, rightPoints);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks that lists of different sizes are rejected.
     */
    @Test
    void constructor_whenPointSizesDiffer_throwsIllegalArgumentException() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var badPoints = new ArrayList<Point2D>();
        badPoints.add(Point2D.create());

        assertThrows(IllegalArgumentException.class, () -> new GoldStandardCorrector(badPoints, rightPoints));
        assertThrows(IllegalArgumentException.class, () -> new GoldStandardCorrector(leftPoints, badPoints));
    }

    /**
     * Checks the constructor with points and a fundamental matrix having no internal matrix.
     */
    @Test
    void constructor_whenPointsAndUndefinedFundamentalMatrix_isNotReady() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var emptyFundamentalMatrix = new FundamentalMatrix();

        final var corrector = new GoldStandardCorrector(leftPoints, rightPoints, emptyFundamentalMatrix);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertSame(emptyFundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady()); //fundamental matrix not defined
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks the constructor with points and a valid fundamental matrix.
     */
    @Test
    void constructor_whenPointsAndValidFundamentalMatrix_isReady()
            throws WrongSizeException, DecomposerException, InvalidFundamentalMatrixException,
            com.irurueta.algebra.LockedException, com.irurueta.algebra.NotReadyException,
            com.irurueta.algebra.NotAvailableException {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var fundamentalMatrix = createRankTwoFundamentalMatrix();

        final var corrector = new GoldStandardCorrector(leftPoints, rightPoints, fundamentalMatrix);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        // fundamental matrix not defined
        assertTrue(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks that lists of different sizes are rejected when a fundamental matrix is provided.
     */
    @Test
    void constructor_whenPointSizesDifferWithFundamentalMatrix_throwsIllegalArgumentException()
            throws WrongSizeException, DecomposerException, InvalidFundamentalMatrixException,
            com.irurueta.algebra.LockedException, com.irurueta.algebra.NotReadyException,
            com.irurueta.algebra.NotAvailableException {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var badPoints = new ArrayList<Point2D>();
        badPoints.add(Point2D.create());
        final var fundamentalMatrix = createRankTwoFundamentalMatrix();

        assertThrows(IllegalArgumentException.class,
                () -> new GoldStandardCorrector(badPoints, rightPoints, fundamentalMatrix));
        assertThrows(IllegalArgumentException.class,
                () -> new GoldStandardCorrector(leftPoints, badPoints, fundamentalMatrix));
    }

    /**
     * Checks the constructor with a listener.
     */
    @Test
    void constructor_whenListener_setsListener() {
        final var corrector = new GoldStandardCorrector(listener);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks the constructor with a fundamental matrix and a listener.
     */
    @Test
    void constructor_whenFundamentalMatrixAndListener_setsValues()
            throws WrongSizeException, DecomposerException, InvalidFundamentalMatrixException,
            com.irurueta.algebra.LockedException, com.irurueta.algebra.NotReadyException,
            com.irurueta.algebra.NotAvailableException {
        final var fundamentalMatrix = createRankTwoFundamentalMatrix();

        final var corrector = new GoldStandardCorrector(fundamentalMatrix, listener);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks the constructor with points and a listener.
     */
    @Test
    void constructor_whenPointsAndListener_setsValues() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = new GoldStandardCorrector(leftPoints, rightPoints, listener);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks that lists of different sizes are rejected when a listener is provided.
     */
    @Test
    void constructor_whenPointSizesDifferWithListener_throwsIllegalArgumentException() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var badPoints = new ArrayList<Point2D>();
        badPoints.add(Point2D.create());

        assertThrows(IllegalArgumentException.class,
                () -> new GoldStandardCorrector(badPoints, rightPoints, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new GoldStandardCorrector(leftPoints, badPoints, listener));
    }

    /**
     * Checks the constructor with points, a fundamental matrix having no internal matrix and a listener.
     */
    @Test
    void constructor_whenPointsUndefinedFundamentalMatrixAndListener_isNotReady() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var emptyFundamentalMatrix = new FundamentalMatrix();

        final var corrector = new GoldStandardCorrector(leftPoints, rightPoints, emptyFundamentalMatrix, listener);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertSame(emptyFundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        // fundamental matrix not defined
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks the constructor with points, a valid fundamental matrix and a listener.
     */
    @Test
    void constructor_whenPointsValidFundamentalMatrixAndListener_isReady()
            throws WrongSizeException, DecomposerException, InvalidFundamentalMatrixException,
            com.irurueta.algebra.LockedException, com.irurueta.algebra.NotReadyException,
            com.irurueta.algebra.NotAvailableException {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var fundamentalMatrix = createRankTwoFundamentalMatrix();

        final var corrector = new GoldStandardCorrector(leftPoints, rightPoints, fundamentalMatrix, listener);

        // check correctness
        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertTrue(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
    }

    /**
     * Checks that lists of different sizes are rejected when all arguments are provided.
     */
    @Test
    void constructor_whenPointSizesDifferWithAllArguments_throwsIllegalArgumentException()
            throws WrongSizeException, DecomposerException, InvalidFundamentalMatrixException,
            com.irurueta.algebra.LockedException, com.irurueta.algebra.NotReadyException,
            com.irurueta.algebra.NotAvailableException {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var badPoints = new ArrayList<Point2D>();
        badPoints.add(Point2D.create());
        final var fundamentalMatrix = createRankTwoFundamentalMatrix();

        assertThrows(IllegalArgumentException.class,
                () -> new GoldStandardCorrector(badPoints, rightPoints, fundamentalMatrix, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new GoldStandardCorrector(leftPoints, badPoints, fundamentalMatrix, listener));
    }

    /**
     * Checks that the fallback to Sampson has its default value.
     */
    @Test
    void isFallbackToSampsonEnabled_whenDefault_returnsDefaultValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        assertEquals(GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED, corrector.isFallbackToSampsonEnabled());
    }

    /**
     * Checks that the fallback to Sampson can be changed.
     */
    @Test
    void setFallbackToSampsonEnabled_whenValid_updatesValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        // set new value
        corrector.setFallbackToSampsonEnabled(!GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED);

        // check correctness
        assertEquals(!GoldStandardCorrector.DEFAULT_FALLBACK_TO_SAMPSON_ENABLED,
                corrector.isFallbackToSampsonEnabled());
    }

    /**
     * Checks that there is no fundamental matrix by default.
     */
    @Test
    void getFundamentalMatrix_whenDefault_returnsNull() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        assertNull(corrector.getFundamentalMatrix());
    }

    /**
     * Checks that the fundamental matrix can be set.
     */
    @Test
    void setFundamentalMatrix_whenValid_updatesValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        // set new value
        final var fundamentalMatrix = new FundamentalMatrix();
        corrector.setFundamentalMatrix(fundamentalMatrix);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
    }

    /**
     * Checks that there are no points by default.
     */
    @Test
    void getLeftAndRightPoints_whenDefault_returnsNull() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
    }

    /**
     * Checks that the lists of points can be set.
     */
    @Test
    void setLeftAndRightPoints_whenValid_updatesValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        // set new values
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        corrector.setLeftAndRightPoints(leftPoints, rightPoints);

        // check correctness
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
    }

    /**
     * Checks that lists of points having different sizes are rejected.
     */
    @Test
    void setLeftAndRightPoints_whenSizesDiffer_throwsIllegalArgumentException() throws LockedException {
        final var corrector = new GoldStandardCorrector();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var badPoints = new ArrayList<Point2D>();
        badPoints.add(Point2D.create());

        assertThrows(IllegalArgumentException.class, () -> corrector.setLeftAndRightPoints(leftPoints, badPoints));
        assertThrows(IllegalArgumentException.class, () -> corrector.setLeftAndRightPoints(badPoints, rightPoints));
    }

    /**
     * Checks that there are no points nor fundamental matrix by default.
     */
    @Test
    void getPointsAndFundamentalMatrix_whenDefault_returnsNull() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getFundamentalMatrix());
    }

    /**
     * Checks that points and fundamental matrix can be set.
     */
    @Test
    void setPointsAndFundamentalMatrix_whenValid_updatesValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        // set new values
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var fundamentalMatrix = new FundamentalMatrix();

        corrector.setPointsAndFundamentalMatrix(leftPoints, rightPoints, fundamentalMatrix);

        // check correctness
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
    }

    /**
     * Checks that lists of points having different sizes are rejected.
     */
    @Test
    void setPointsAndFundamentalMatrix_whenSizesDiffer_throwsIllegalArgumentException() throws LockedException {
        final var corrector = new GoldStandardCorrector();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        final var fundamentalMatrix = new FundamentalMatrix();
        final var badPoints = new ArrayList<Point2D>();
        badPoints.add(Point2D.create());

        assertThrows(IllegalArgumentException.class,
                () -> corrector.setPointsAndFundamentalMatrix(badPoints, rightPoints, fundamentalMatrix));
        assertThrows(IllegalArgumentException.class,
                () -> corrector.setPointsAndFundamentalMatrix(leftPoints, badPoints, fundamentalMatrix));
    }

    /**
     * Checks the default progress delta.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
    }

    /**
     * Checks that the progress delta can be set.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        // set new value
        corrector.setProgressDelta(PROGRESS_DELTA);

        // check correctness
        assertEquals(PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        assertNull(corrector.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var corrector = new GoldStandardCorrector();

        // set new value
        corrector.setListener(listener);

        // check correctness
        assertSame(listener, corrector.getListener());
    }

    /**
     * Checks that missing lists of points are not valid.
     */
    @Test
    void areValidPoints_whenAnyListIsNull_returnsFalse() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        assertFalse(GoldStandardCorrector.areValidPoints(null, null));
        assertFalse(GoldStandardCorrector.areValidPoints(leftPoints, null));
        assertFalse(GoldStandardCorrector.areValidPoints(null, rightPoints));
    }

    /**
     * Checks that two lists of equal size are valid.
     */
    @Test
    void areValidPoints_whenBothListsProvided_returnsTrue() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        assertTrue(GoldStandardCorrector.areValidPoints(leftPoints, rightPoints));
    }

    /**
     * Checks that correction reduces the projection error of points and notifies the listener while locked.
     */
    @Test
    void correct_whenPointsHaveError_reducesProjectionError()
            throws InvalidPairOfCamerasException, com.irurueta.geometry.estimators.NotReadyException, LockedException,
            CorrectionException {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCorrectStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCorrectEnd(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCorrectProgressChange(any(), anyFloat());

        var improved = 0;
        var total = 0;
        for (var t = 0; t < TIMES; t++) {
            // create intrinsic parameters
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

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            // camera centers
            final var cameraCenter1 = new InhomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var cameraCenter2 = new InhomogeneousPoint3D(cameraCenter1.getInhomX() + cameraSeparation,
                    cameraCenter1.getInhomY() + cameraSeparation, cameraCenter1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            // create random list of 3D points to project
            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);
            final var pointsToProject = new ArrayList<Point3D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                pointsToProject.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }
            total += nPoints;

            // create two cameras
            final var camera1 = new PinholeCamera(intrinsic1, rotation1, cameraCenter1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, cameraCenter2);

            // project 3D points with both cameras
            final var leftPoints = camera1.project(pointsToProject);
            final var rightPoints = camera2.project(pointsToProject);

            // add error to projected points
            final var wrongLeftPoints = new ArrayList<Point2D>(nPoints);
            final var wrongRightPoints = new ArrayList<Point2D>(nPoints);
            for (var i = 0; i < nPoints; i++) {
                final var errorLeftX = randomizer.nextDouble(MIN_PROJECTED_ERROR, MAX_PROJECTED_ERROR);
                final var errorLeftY = randomizer.nextDouble(MIN_PROJECTED_ERROR, MAX_PROJECTED_ERROR);
                final var errorRightX = randomizer.nextDouble(MIN_PROJECTED_ERROR, MAX_PROJECTED_ERROR);
                final var errorRightY = randomizer.nextDouble(MIN_PROJECTED_ERROR, MAX_PROJECTED_ERROR);

                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);

                final var wrongLeftPoint = new HomogeneousPoint2D(leftPoint.getInhomX() + errorLeftX,
                        leftPoint.getInhomY() + errorLeftY, 1.0);
                final var wrongRightPoint = new HomogeneousPoint2D(rightPoint.getInhomX() + errorRightX,
                        rightPoint.getInhomY() + errorRightY, 1.0);

                wrongLeftPoints.add(wrongLeftPoint);
                wrongRightPoints.add(wrongRightPoint);
            }

            // create fundamental matrix for the same pair of cameras used to
            // project points
            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // check that points without error belong to epipolar lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);

                final var rightEpipolarLine = fundamentalMatrix.getRightEpipolarLine(leftPoint);
                final var leftEpipolarLine = fundamentalMatrix.getLeftEpipolarLine(rightPoint);

                assertTrue(rightEpipolarLine.isLocus(rightPoint, ABSOLUTE_ERROR));
                assertTrue(leftEpipolarLine.isLocus(leftPoint, 2.0 * ABSOLUTE_ERROR));
            }

            // use corrector to fix points with error
            final var corrector = new GoldStandardCorrector(wrongLeftPoints, wrongRightPoints, fundamentalMatrix,
                    listener);

            assertTrue(corrector.isReady());
            assertFalse(corrector.isLocked());
            verifyNoInteractions(listener);

            corrector.correct();

            assertTrue(corrector.isReady());
            assertFalse(corrector.isLocked());
            verify(listener).onCorrectStart(corrector);
            verify(listener).onCorrectEnd(corrector);
            verify(listener, atLeastOnce()).onCorrectProgressChange(eq(corrector), anyFloat());
            clearInvocations(listener);

            final var correctedLeftPoints = corrector.getLeftCorrectedPoints();
            final var correctedRightPoints = corrector.getRightCorrectedPoints();

            // check correctness
            for (var i = 0; i < nPoints; i++) {
                final var correctedLeftPoint = correctedLeftPoints.get(i);
                final var correctedRightPoint = correctedRightPoints.get(i);

                final var wrongLeftPoint = wrongLeftPoints.get(i);
                final var wrongRightPoint = wrongRightPoints.get(i);

                var rightEpipolarLine = fundamentalMatrix.getRightEpipolarLine(correctedLeftPoint);
                var leftEpipolarLine = fundamentalMatrix.getLeftEpipolarLine(correctedRightPoint);

                final var correctedDistanceLeft = leftEpipolarLine.signedDistance(correctedLeftPoint);
                final var correctedDistanceRight = rightEpipolarLine.signedDistance(correctedRightPoint);

                rightEpipolarLine = fundamentalMatrix.getRightEpipolarLine(wrongLeftPoint);
                leftEpipolarLine = fundamentalMatrix.getLeftEpipolarLine(wrongRightPoint);

                final var wrongDistanceLeft = leftEpipolarLine.signedDistance(wrongLeftPoint);
                final var wrongDistanceRight = rightEpipolarLine.signedDistance(wrongRightPoint);

                // check that corrector has indeed reduced the amount of
                // projection error
                if ((Math.abs(correctedDistanceLeft) <= Math.abs(wrongDistanceLeft))
                        && (Math.abs(correctedDistanceRight) <= Math.abs(wrongDistanceRight))) {
                    improved++;
                }
            }

            if (improved > 3 * total / 4) {
                break;
            }
        }

        assertTrue(improved > 3 * total / 4);
    }

    /**
     * Asserts that a corrector is locked and rejects any modification.
     *
     * @param corrector corrector to be checked.
     */
    private void assertLocked(final GoldStandardCorrector corrector) {
        assertThrows(LockedException.class, () -> corrector.setFundamentalMatrix(null));
        assertThrows(LockedException.class, () -> corrector.setLeftAndRightPoints(null, null));
        assertThrows(LockedException.class, () -> corrector.setListener(listener));
        assertThrows(LockedException.class,
                () -> corrector.setPointsAndFundamentalMatrix(null, null, null));
        assertThrows(LockedException.class, () -> corrector.setProgressDelta(PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> corrector.setFallbackToSampsonEnabled(true));
        assertThrows(LockedException.class, corrector::correct);
        assertTrue(corrector.isLocked());
    }

    /**
     * Creates a random fundamental matrix having rank 2.
     *
     * @return a random valid fundamental matrix.
     * @throws WrongSizeException if a matrix has a wrong size.
     * @throws DecomposerException if the singular value decomposition fails.
     * @throws InvalidFundamentalMatrixException if the matrix is not a valid fundamental matrix.
     * @throws com.irurueta.algebra.LockedException if the decomposer is locked.
     * @throws com.irurueta.algebra.NotReadyException if the decomposer is not ready.
     * @throws com.irurueta.algebra.NotAvailableException if the decomposition is not available.
     */
    private static FundamentalMatrix createRankTwoFundamentalMatrix() throws WrongSizeException, DecomposerException,
            InvalidFundamentalMatrixException, com.irurueta.algebra.LockedException,
            com.irurueta.algebra.NotReadyException, com.irurueta.algebra.NotAvailableException {
        FundamentalMatrix fundamentalMatrix;
        int rank;
        do {
            var internalMatrix = Matrix.createWithUniformRandomValues(FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS,
                    FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            // ensure that internal matrix has rank 2
            final var decomposer = new SingularValueDecomposer(internalMatrix);
            decomposer.decompose();

            // if rank is less than 2 we need to
            // pick another random matrix
            rank = decomposer.getRank();

            final var u = decomposer.getU();
            final var w = decomposer.getW();
            final var v = decomposer.getV();
            final var transV = v.transposeAndReturnNew();

            // set last element to 0 to force rank 2
            w.setElementAt(2, 2, 0.0);

            internalMatrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));

            fundamentalMatrix = new FundamentalMatrix(internalMatrix);
        } while (rank < 2);
        return fundamentalMatrix;
    }
}
