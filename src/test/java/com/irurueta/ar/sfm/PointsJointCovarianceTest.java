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
package com.irurueta.ar.sfm;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

/**
 * Tests for {@link PointsJointCovariance}.
 */
class PointsJointCovarianceTest {

    /**
     * Number of coordinates of a point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Number of points of the dense problem.
     */
    private static final int POINTS = 3;

    /**
     * Number of common parameters of the dense problem.
     */
    private static final int COMMON = 4;

    /**
     * Residuals of each point of the dense problem.
     */
    private static final int RESIDUALS_PER_POINT = 10;

    /**
     * Position of the common parameter which is held in some tests.
     */
    private static final int HELD_PARAMETER = 1;

    /**
     * Value meaning that no common parameter is held.
     */
    private static final int NONE_HELD = -1;

    /**
     * Seed of the dense problem.
     */
    private static final long SEED = 91L;

    /**
     * Variance of the residuals.
     */
    private static final double VARIANCE = 2.5;

    /**
     * Tolerance relative to the standard deviations of the parameters of an element.
     */
    private static final double TOLERANCE = 1e-9;

    /**
     * Units of the common parameters when they are all alike.
     */
    private static final double[] EQUAL_SCALES = {1.0, 1.0, 1.0, 1.0};

    /**
     * Units of the common parameters when they are very different.
     */
    private static final double[] DIFFERENT_SCALES = {1e-3, 1e3, 1.0, 1e3};

    /**
     * With all common parameters free, the result matches the inverse of the dense normal matrix.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenAllParametersFree_matchesDenseInverse() throws AlgebraException {
        final var problem = createProblem(EQUAL_SCALES, NONE_HELD);

        final var result = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), VARIANCE);

        assertMatches(problem, result, VARIANCE);
    }

    /**
     * A held common parameter, with null rows and columns, is left out of the inverse.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenParameterHeld_matchesDenseInverse() throws AlgebraException {
        final var problem = createProblem(EQUAL_SCALES, HELD_PARAMETER);

        final var result = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), VARIANCE);

        assertMatches(problem, result, VARIANCE);
    }

    /**
     * Parameters with very different units do not spoil the result.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenDifferentScales_matchesDenseInverse() throws AlgebraException {
        final var problem = createProblem(DIFFERENT_SCALES, NONE_HELD);

        final var result = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), VARIANCE);

        assertMatches(problem, result, VARIANCE);
    }

    /**
     * Parameters with very different units and a held one do not spoil the result.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenDifferentScalesAndParameterHeld_matchesDenseInverse() throws AlgebraException {
        final var problem = createProblem(DIFFERENT_SCALES, HELD_PARAMETER);

        final var result = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), VARIANCE);

        assertMatches(problem, result, VARIANCE);
    }

    /**
     * Without free common parameters the points are not correlated.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenNoFreeParameters_returnsUncorrelatedBlocks() throws AlgebraException {
        final var problem = createProblem(EQUAL_SCALES, NONE_HELD);

        final var result = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                new Matrix(COMMON, COMMON), VARIANCE);

        assertNotNull(result);
        for (var row = 0; row < POINTS * POINT_SIZE; row++) {
            for (var column = 0; column < POINTS * POINT_SIZE; column++) {
                final var expected = row / POINT_SIZE == column / POINT_SIZE
                        ? VARIANCE * problem.covariances().get(row / POINT_SIZE)
                        .getElementAt(Math.min(row, column) % POINT_SIZE, Math.max(row, column) % POINT_SIZE)
                        : 0.0;
                assertEquals(expected, result.getElementAt(row, column));
            }
        }
    }

    /**
     * The blocks of a repeated point are all equal to its covariance.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenRepeatedPoint_returnsEqualBlocks() throws AlgebraException {
        final var problem = createProblem(EQUAL_SCALES, NONE_HELD);
        final var covariance = problem.covariances().getFirst();
        final var commonCovariance = problem.commonCovariances().getFirst();

        final var result = PointsJointCovariance.compute(List.of(covariance, covariance),
                List.of(commonCovariance, commonCovariance), problem.commonCovariance(), VARIANCE);

        assertNotNull(result);
        final var block = result.getSubmatrix(0, 0, POINT_SIZE - 1, POINT_SIZE - 1);
        assertEquals(block, result.getSubmatrix(0, POINT_SIZE, POINT_SIZE - 1, 2 * POINT_SIZE - 1));
        assertEquals(block, result.getSubmatrix(POINT_SIZE, 0, 2 * POINT_SIZE - 1, POINT_SIZE - 1));
        assertEquals(block,
                result.getSubmatrix(POINT_SIZE, POINT_SIZE, 2 * POINT_SIZE - 1, 2 * POINT_SIZE - 1));
    }

    /**
     * The joint covariance of one point is its covariance multiplied by the variance.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenOnePoint_returnsItsCovariance() throws AlgebraException {
        final var problem = createProblem(EQUAL_SCALES, NONE_HELD);

        final var result = PointsJointCovariance.compute(problem.covariances().subList(0, 1),
                problem.commonCovariances().subList(0, 1), problem.commonCovariance(), VARIANCE);

        assertNotNull(result);
        assertEquals(POINT_SIZE, result.getRows());
        assertEquals(POINT_SIZE, result.getColumns());
        for (var row = 0; row < POINT_SIZE; row++) {
            for (var column = row; column < POINT_SIZE; column++) {
                assertEquals(VARIANCE * problem.covariances().getFirst().getElementAt(row, column),
                        result.getElementAt(row, column));
            }
        }
    }

    /**
     * The variance of the residuals multiplies every element.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenVarianceChanges_scalesResult() throws AlgebraException {
        final var problem = createProblem(EQUAL_SCALES, NONE_HELD);

        final var unit = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), 1.0);
        final var result = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), VARIANCE);

        assertNotNull(unit);
        assertNotNull(result);
        assertEquals(unit.multiplyByScalarAndReturnNew(VARIANCE), result);
    }

    /**
     * The result is exactly symmetric.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenDifferentScales_returnsExactlySymmetricMatrix() throws AlgebraException {
        final var problem = createProblem(DIFFERENT_SCALES, NONE_HELD);

        final var result = PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), VARIANCE);

        assertNotNull(result);
        assertEquals(result, result.transposeAndReturnNew());
    }

    /**
     * A singular covariance of the common parameters gives no result.
     *
     * @throws AlgebraException if matrices cannot be created.
     */
    @Test
    void compute_whenSingularCommonCovariance_returnsNull() throws AlgebraException {
        assertNull(computeWithTwoCommonParameters(1.0));
    }

    /**
     * A covariance of the common parameters which is not positive definite gives no result.
     *
     * @throws AlgebraException if matrices cannot be created.
     */
    @Test
    void compute_whenCommonCovarianceNotPositiveDefinite_returnsNull() throws AlgebraException {
        assertNull(computeWithTwoCommonParameters(2.0));
    }

    /**
     * Values which are not finite give no result.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenNotFiniteInput_returnsNull() throws AlgebraException {
        final var problem = createProblem(EQUAL_SCALES, NONE_HELD);
        final var invalidCovariance = new Matrix(problem.covariances().getFirst());
        invalidCovariance.setElementAt(0, 0, Double.NaN);
        final var invalidCommonCovariance = new Matrix(problem.commonCovariance());
        invalidCommonCovariance.setElementAt(0, 0, Double.POSITIVE_INFINITY);

        assertNull(PointsJointCovariance.compute(List.of(invalidCovariance),
                problem.commonCovariances().subList(0, 1), problem.commonCovariance(), VARIANCE));
        assertNull(PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                invalidCommonCovariance, VARIANCE));
        assertNull(PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(),
                problem.commonCovariance(), Double.NaN));
    }

    /**
     * The provided matrices are not modified.
     *
     * @throws AlgebraException if the dense problem cannot be solved.
     */
    @Test
    void compute_whenCalled_keepsInputMatrices() throws AlgebraException {
        final var problem = createProblem(DIFFERENT_SCALES, HELD_PARAMETER);
        final var expected = createProblem(DIFFERENT_SCALES, HELD_PARAMETER);

        PointsJointCovariance.compute(problem.covariances(), problem.commonCovariances(), problem.commonCovariance(),
                VARIANCE);

        assertEquals(expected.covariances(), problem.covariances());
        assertEquals(expected.commonCovariances(), problem.commonCovariances());
        assertEquals(expected.commonCovariance(), problem.commonCovariance());
    }

    /**
     * Computes the joint covariance of two points with two common parameters of unit variance.
     *
     * @param correlation covariance between the two common parameters.
     * @return the joint covariance.
     * @throws AlgebraException if matrices cannot be created.
     */
    private static Matrix computeWithTwoCommonParameters(final double correlation) throws AlgebraException {
        final var commonCovariance = Matrix.identity(2, 2);
        commonCovariance.setElementAt(0, 1, correlation);
        commonCovariance.setElementAt(1, 0, correlation);
        return PointsJointCovariance.compute(
                List.of(Matrix.identity(POINT_SIZE, POINT_SIZE), Matrix.identity(POINT_SIZE, POINT_SIZE)),
                List.of(new Matrix(POINT_SIZE, 2), new Matrix(POINT_SIZE, 2)), commonCovariance, VARIANCE);
    }

    /**
     * Creates a dense least squares problem with common parameters and a block of parameters per point, and computes
     * the covariance of its free parameters. The covariance is obtained in units where the problem is well conditioned
     * and is then converted, so that it is accurate for any units.
     *
     * @param scales units of the common parameters.
     * @param held   position of the held common parameter, or {@link #NONE_HELD}.
     * @return the covariances of the problem.
     * @throws AlgebraException if the normal matrix cannot be inverted.
     */
    private static Problem createProblem(final double[] scales, final int held) throws AlgebraException {
        final var random = new Random(SEED);
        final var parameters = COMMON + POINTS * POINT_SIZE;
        final var jacobian = new Matrix(POINTS * RESIDUALS_PER_POINT, parameters);
        for (var row = 0; row < jacobian.getRows(); row++) {
            final var start = COMMON + row / RESIDUALS_PER_POINT * POINT_SIZE;
            for (var column = 0; column < COMMON; column++) {
                jacobian.setElementAt(row, column, column == held ? 0.0 : random.nextGaussian());
            }
            for (var column = start; column < start + POINT_SIZE; column++) {
                jacobian.setElementAt(row, column, random.nextGaussian());
            }
        }

        final var normal = jacobian.transposeAndReturnNew().multiplyAndReturnNew(jacobian);
        if (held != NONE_HELD) {
            // the held parameter is decoupled, and its variance is removed after inverting
            normal.setElementAt(held, held, 1.0);
        }
        final var covariance = Utils.inverse(normal);
        if (held != NONE_HELD) {
            covariance.setElementAt(held, held, 0.0);
        }
        for (var row = 0; row < parameters; row++) {
            for (var column = 0; column < parameters; column++) {
                final var rowScale = row < COMMON ? scales[row] : 1.0;
                final var columnScale = column < COMMON ? scales[column] : 1.0;
                covariance.setElementAt(row, column, covariance.getElementAt(row, column) * rowScale * columnScale);
            }
        }

        final var covariances = new ArrayList<Matrix>();
        final var commonCovariances = new ArrayList<Matrix>();
        for (var point = 0; point < POINTS; point++) {
            final var start = COMMON + point * POINT_SIZE;
            final var end = start + POINT_SIZE - 1;
            covariances.add(covariance.getSubmatrix(start, start, end, end));
            commonCovariances.add(covariance.getSubmatrix(start, 0, end, COMMON - 1));
        }
        return new Problem(covariances, commonCovariances,
                covariance.getSubmatrix(0, 0, COMMON - 1, COMMON - 1),
                covariance.getSubmatrix(COMMON, COMMON, parameters - 1, parameters - 1));
    }

    /**
     * Checks a joint covariance against that of the dense problem.
     *
     * @param problem  dense problem.
     * @param result   computed joint covariance.
     * @param variance variance of the residuals.
     */
    private static void assertMatches(final Problem problem, final Matrix result, final double variance) {
        final var expected = problem.joint();
        assertNotNull(result);
        assertEquals(expected.getRows(), result.getRows());
        assertEquals(expected.getColumns(), result.getColumns());
        for (var row = 0; row < expected.getRows(); row++) {
            for (var column = 0; column < expected.getColumns(); column++) {
                final var deviations = Math.sqrt(expected.getElementAt(row, row)
                        * expected.getElementAt(column, column));
                assertEquals(variance * expected.getElementAt(row, column), result.getElementAt(row, column),
                        TOLERANCE * variance * deviations);
            }
        }
    }

    /**
     * Covariances of a dense problem.
     *
     * @param covariances       covariance of each point.
     * @param commonCovariances covariance of each point with the common parameters.
     * @param commonCovariance  covariance of the common parameters.
     * @param joint             joint covariance of the points.
     */
    private record Problem(List<Matrix> covariances, List<Matrix> commonCovariances, Matrix commonCovariance,
                           Matrix joint) {
    }
}
