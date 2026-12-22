/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.geometry.refiners.RefinerListener;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.BitSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;
import static org.mockito.Mockito.verifyNoMoreInteractions;
import static org.mockito.Mockito.withSettings;

/**
 * Tests for the concrete behaviour of {@link RightEpipoleRefiner}.
 */
@ExtendWith(MockitoExtension.class)
class RightEpipoleRefinerTest {

    /**
     * Horizontal coordinate of left points.
     */
    private static final double LEFT_X = 10.0;

    /**
     * Vertical coordinate of left points.
     */
    private static final double LEFT_Y = 20.0;

    /**
     * Horizontal coordinate of right points.
     */
    private static final double RIGHT_X = 30.0;

    /**
     * Vertical coordinate of inlier right points.
     */
    private static final double RIGHT_Y = 25.0;

    /**
     * Vertical coordinate of the outlier right point.
     */
    private static final double OUTLIER_Y = 500.0;

    /**
     * Standard deviation used for refinement.
     */
    private static final double STANDARD_DEVIATION = 1.0;

    /**
     * Tolerance used in comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-8;

    /**
     * Number of rows and columns of a homography matrix.
     */
    private static final int HOMOGRAPHY_SIZE = 3;

    /**
     * Maximum number of refinement iterations.
     */
    private static final int MAX_ITERS = 5;

    /**
     * Listener notified by the refiners under test.
     */
    @Mock
    private RefinerListener<Point2D> listener;

    /**
     * Checks that the fundamental matrix is computed from the homography and the epipole.
     */
    @Test
    void computeFundamentalMatrix_whenValidInput_setsEpipolarGeometry()
            throws InvalidFundamentalMatrixException {
        final var result = new FundamentalMatrix();

        RightEpipoleRefiner.computeFundamentalMatrix(new ProjectiveTransformation2D(), createEpipole(), result);

        assertTrue(result.isInternalMatrixAvailable());
    }

    /**
     * Checks that a degenerate homography is rejected.
     */
    @Test
    void computeFundamentalMatrix_whenDegenerateHomography_throwsInvalidMatrixException() throws WrongSizeException {
        final var homography = createDegenerateHomography();
        final var epipole = createEpipole();
        final var result = new FundamentalMatrix();

        assertThrows(InvalidFundamentalMatrixException.class,
                () -> RightEpipoleRefiner.computeFundamentalMatrix(homography, epipole, result));
        assertFalse(result.isInternalMatrixAvailable());
    }

    /**
     * Checks that the residual is the mean distance of the points to their epipolar lines.
     */
    @Test
    void residual_whenPointsOutOfEpipolarLines_returnsDistance()
            throws InvalidFundamentalMatrixException {
        final var refiner = createRefiner();
        final var fundamentalMatrix = createFundamentalMatrix();

        final var residual = refiner.residual(fundamentalMatrix,
                new InhomogeneousPoint2D(LEFT_X, LEFT_Y), new InhomogeneousPoint2D(RIGHT_X, RIGHT_Y));

        assertEquals(RIGHT_Y - LEFT_Y, residual, ABSOLUTE_ERROR);
    }

    /**
     * Checks that the residual is the largest value when the fundamental matrix is not defined.
     */
    @Test
    void residual_whenUndefinedFundamentalMatrix_returnsMaxValue() {
        final var refiner = createRefiner();

        final var residual = refiner.residual(new FundamentalMatrix(),
                new InhomogeneousPoint2D(LEFT_X, LEFT_Y), new InhomogeneousPoint2D(RIGHT_X, RIGHT_Y));

        assertEquals(Double.MAX_VALUE, residual, 0.0);
    }

    /**
     * Checks that only the residuals of inliers are added.
     */
    @Test
    void totalResidual_whenOutliersPresent_addsOnlyInliers()
            throws InvalidFundamentalMatrixException {
        final var inliers = new BitSet();
        inliers.set(0);
        inliers.set(2);
        final var samples1 = List.<Point2D>of(new InhomogeneousPoint2D(LEFT_X, LEFT_Y),
                new InhomogeneousPoint2D(LEFT_X, LEFT_Y), new InhomogeneousPoint2D(LEFT_X, LEFT_Y));
        final var samples2 = List.<Point2D>of(new InhomogeneousPoint2D(RIGHT_X, RIGHT_Y),
                new InhomogeneousPoint2D(RIGHT_X, OUTLIER_Y), new InhomogeneousPoint2D(RIGHT_X, RIGHT_Y));
        final var refiner = createRefiner(createEpipole(), false, inliers, new double[samples1.size()],
                inliers.cardinality(), samples1, samples2, STANDARD_DEVIATION, new ProjectiveTransformation2D());

        final var totalResidual = refiner.totalResidual(createFundamentalMatrix());

        assertEquals(inliers.cardinality() * (RIGHT_Y - LEFT_Y), totalResidual, ABSOLUTE_ERROR);
    }

    /**
     * Checks that a refiner having all input data but no homography is not ready.
     */
    @Test
    void isReady_whenNoHomography_returnsFalse() {
        final var refiner = createRefinerWithSamples(null);

        assertFalse(refiner.isReady());
    }

    /**
     * Checks that a refiner having all input data and a homography is ready.
     */
    @Test
    void isReady_whenAllData_returnsTrue() {
        final var refiner = createRefinerWithSamples(new ProjectiveTransformation2D());

        assertTrue(refiner.isReady());
    }

    /**
     * Checks that refining without input data fails without notifying the listener.
     */
    @Test
    void refineEpipole_whenNotReady_throwsNotReadyException() {
        final var refiner = createRefiner();
        refiner.setListener(listener);
        final var result = new HomogeneousPoint2D();

        assertThrows(NotReadyException.class, () -> refiner.refineEpipole(result, true, MAX_ITERS));
        assertFalse(refiner.isLocked());
        verifyNoInteractions(listener);
    }

    /**
     * Checks that a degenerate homography makes the refinement fail and leaves the refiner unlocked.
     */
    @Test
    void refineEpipole_whenDegenerateHomography_throwsRefinerException()
            throws WrongSizeException, LockedException {
        final var refiner = createRefinerWithSamples(createDegenerateHomography());
        refiner.setListener(listener);
        final var result = new HomogeneousPoint2D();

        final var exception = assertThrows(RefinerException.class,
                () -> refiner.refineEpipole(result, true, MAX_ITERS));

        assertInstanceOf(InvalidFundamentalMatrixException.class, exception.getCause());
        assertFalse(refiner.isLocked());
        verify(listener).onRefineStart(refiner, refiner.getInitialEstimation());
        verifyNoMoreInteractions(listener);
    }

    /**
     * Creates an epipole at the infinity of the horizontal axis, as in a rectified pair of views.
     *
     * @return an epipole.
     */
    private static Point2D createEpipole() {
        return new HomogeneousPoint2D(1.0, 0.0, 0.0);
    }

    /**
     * Creates the fundamental matrix of a rectified pair of views, whose epipolar lines are horizontal.
     *
     * @return a fundamental matrix.
     * @throws InvalidFundamentalMatrixException if the matrix cannot be created.
     */
    private static FundamentalMatrix createFundamentalMatrix() throws InvalidFundamentalMatrixException {
        final var fundamentalMatrix = new FundamentalMatrix();
        RightEpipoleRefiner.computeFundamentalMatrix(new ProjectiveTransformation2D(), createEpipole(),
                fundamentalMatrix);
        return fundamentalMatrix;
    }

    /**
     * Creates a homography that cannot generate a valid fundamental matrix.
     *
     * @return a degenerate homography.
     * @throws WrongSizeException never happens.
     */
    private static ProjectiveTransformation2D createDegenerateHomography() throws WrongSizeException {
        return new ProjectiveTransformation2D(new Matrix(HOMOGRAPHY_SIZE, HOMOGRAPHY_SIZE));
    }

    /**
     * Creates a partial mock of the abstract refiner running its real code, with one inlier pair of samples.
     *
     * @param homography homography to be set, possibly null.
     * @return a refiner.
     */
    private static RightEpipoleRefiner createRefinerWithSamples(final ProjectiveTransformation2D homography) {
        final var inliers = new BitSet();
        inliers.set(0);
        final var refiner = createRefiner(createEpipole(), false, inliers, new double[1], 1,
                List.<Point2D>of(new InhomogeneousPoint2D(LEFT_X, LEFT_Y)),
                List.<Point2D>of(new InhomogeneousPoint2D(RIGHT_X, RIGHT_Y)), STANDARD_DEVIATION,
                new ProjectiveTransformation2D());
        refiner.homography = homography;
        return refiner;
    }

    /**
     * Creates a partial mock of the abstract refiner running its real code.
     *
     * @param constructorArguments arguments of the constructor to be called.
     * @return a refiner.
     */
    private static RightEpipoleRefiner createRefiner(final Object... constructorArguments) {
        return mock(RightEpipoleRefiner.class,
                withSettings().useConstructor(constructorArguments).defaultAnswer(CALLS_REAL_METHODS));
    }
}
