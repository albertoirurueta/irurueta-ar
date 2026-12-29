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
import com.irurueta.algebra.CholeskyDecomposer;
import com.irurueta.algebra.Matrix;

import java.util.List;
import java.util.stream.IntStream;

/**
 * Joint covariance of a set of points adjusted together with some parameters that are common to all of them, such as
 * those of the cameras.
 * <p>
 * The points are only correlated through the common parameters, so that the covariance of two different points
 * {@code i} and {@code j} is {@code C_ic C_cc^-1 C_jc'}, where {@code C_ic} is the covariance of point {@code i} with
 * the common parameters and {@code C_cc} is that of the common parameters.
 */
final class PointsJointCovariance {

    /**
     * Number of coordinates of a point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Constructor.
     */
    private PointsJointCovariance() {
    }

    /**
     * Computes the joint covariance of a set of points. None of the provided matrices is modified.
     * <p>
     * The common parameters whose variance is 0 are held ones, which do not correlate the points. Two points given by
     * the same matrix instances are the same point.
     *
     * @param covariances       3 x 3 covariance of each requested point.
     * @param commonCovariances 3 x C covariance of each requested point with the C common parameters, in the same
     *                          order.
     * @param commonCovariance  C x C covariance of the common parameters.
     * @param variance          variance of the residuals, which multiplies the result.
     * @return a new, exactly symmetric, 3N x 3N matrix for N points, with coordinates {@code x1, y1, z1, x2, ...}, or
     * null if the covariance of the free common parameters is not positive definite or any element of the result is not
     * finite.
     */
    static Matrix compute(
            final List<Matrix> covariances, final List<Matrix> commonCovariances, final Matrix commonCovariance,
            final double variance) {
        try {
            final var free = IntStream.range(0, commonCovariance.getRows())
                    .filter(i -> commonCovariance.getElementAt(i, i) != 0.0)
                    .toArray();
            Matrix[] solutions = null;
            if (free.length > 0) {
                solutions = solve(commonCovariances, commonCovariance, free);
                if (solutions == null) {
                    return null;
                }
            }

            final var size = POINT_SIZE * covariances.size();
            final var result = new Matrix(size, size);
            for (var column = 0; column < size; column++) {
                for (var row = 0; row <= column; row++) {
                    final var value = variance * element(covariances, commonCovariances, solutions, free, row, column);
                    if (!Double.isFinite(value)) {
                        return null;
                    }
                    result.setElementAt(row, column, value);
                    result.setElementAt(column, row, value);
                }
            }
            return result;
        } catch (final AlgebraException e) {
            return null;
        }
    }

    /**
     * Solves {@code C_cc X_j = C_jc'} over the free common parameters for each point. Because parameters can have very
     * different units, the system is scaled so that the matrix has a unit diagonal.
     *
     * @param commonCovariances covariance of each point with the common parameters.
     * @param commonCovariance  covariance of the common parameters.
     * @param free              positions of the free common parameters, at least one.
     * @return the solution of each point, with a row for each free parameter, or null if the covariance of the free
     * common parameters is not positive definite.
     * @throws AlgebraException if the system cannot be solved.
     */
    private static Matrix[] solve(
            final List<Matrix> commonCovariances, final Matrix commonCovariance, final int[] free)
            throws AlgebraException {
        final var scales = new double[free.length];
        for (var i = 0; i < free.length; i++) {
            scales[i] = 1.0 / Math.sqrt(commonCovariance.getElementAt(free[i], free[i]));
        }

        final var scaled = new Matrix(free.length, free.length);
        for (var column = 0; column < free.length; column++) {
            for (var row = 0; row <= column; row++) {
                final var value = scales[row] * commonCovariance.getElementAt(free[row], free[column])
                        * scales[column];
                scaled.setElementAt(row, column, value);
                scaled.setElementAt(column, row, value);
            }
        }

        final var decomposer = new CholeskyDecomposer(scaled);
        decomposer.decompose();
        if (!decomposer.isSPD()) {
            return null;
        }

        final var result = new Matrix[commonCovariances.size()];
        for (var point = 0; point < result.length; point++) {
            final var rightTerm = new Matrix(free.length, POINT_SIZE);
            for (var row = 0; row < free.length; row++) {
                for (var column = 0; column < POINT_SIZE; column++) {
                    rightTerm.setElementAt(row, column,
                            scales[row] * commonCovariances.get(point).getElementAt(column, free[row]));
                }
            }

            final var solution = decomposer.solve(rightTerm);
            for (var row = 0; row < free.length; row++) {
                for (var column = 0; column < POINT_SIZE; column++) {
                    solution.setElementAt(row, column, scales[row] * solution.getElementAt(row, column));
                }
            }
            result[point] = solution;
        }
        return result;
    }

    /**
     * Computes an element of the upper triangle of the joint covariance, without the variance of the residuals.
     *
     * @param covariances       covariance of each point.
     * @param commonCovariances covariance of each point with the common parameters.
     * @param solutions         solution of each point, or null if there are no free common parameters.
     * @param free              positions of the free common parameters.
     * @param row               row of the element.
     * @param column            column of the element, not smaller than the row.
     * @return the element.
     */
    private static double element(
            final List<Matrix> covariances, final List<Matrix> commonCovariances, final Matrix[] solutions,
            final int[] free, final int row, final int column) {
        final var first = row / POINT_SIZE;
        final var second = column / POINT_SIZE;
        final var firstCoordinate = row % POINT_SIZE;
        final var secondCoordinate = column % POINT_SIZE;

        if (covariances.get(first) == covariances.get(second)
                && commonCovariances.get(first) == commonCovariances.get(second)) {
            // the upper triangle is used so that the block is symmetric
            return covariances.get(first).getElementAt(
                    Math.min(firstCoordinate, secondCoordinate), Math.max(firstCoordinate, secondCoordinate));
        }

        var result = 0.0;
        if (solutions != null) {
            for (var i = 0; i < free.length; i++) {
                result += commonCovariances.get(first).getElementAt(firstCoordinate, free[i])
                        * solutions[second].getElementAt(i, secondCoordinate);
            }
        }
        return result;
    }
}
