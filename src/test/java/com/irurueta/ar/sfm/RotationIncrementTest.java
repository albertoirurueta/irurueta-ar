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
import com.irurueta.geometry.AxisRotation3D;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * Tests for {@link RotationIncrement}.
 */
class RotationIncrementTest {

    /**
     * Length of a rotation vector.
     */
    private static final int VECTOR_LENGTH = 3;

    /**
     * Seed of the random generator, so that tests are repeatable.
     */
    private static final long SEED = 73L;

    /**
     * Number of random rotation vectors checked by each test.
     */
    private static final int TIMES = 100;

    /**
     * Maximum absolute value of each component of a random rotation vector.
     */
    private static final double MAX_COMPONENT = 1.5;

    /**
     * Maximum absolute value of each component of a tiny rotation vector, which keeps its angle below the threshold
     * where Taylor series are used.
     */
    private static final double MAX_TINY_COMPONENT = 5e-5;

    /**
     * Step of the central differences.
     */
    private static final double STEP = 1e-6;

    /**
     * Tolerance of the comparison against central differences.
     */
    private static final double DIFFERENCE_ERROR = 1e-8;

    /**
     * Random generator.
     */
    private final UniformRandomizer randomizer = new UniformRandomizer(new Random(SEED));

    /**
     * The left Jacobian of random rotation vectors matches central differences.
     *
     * @throws AlgebraException if the matrices cannot be computed.
     */
    @Test
    void leftJacobian_whenRandomIncrement_equalsCentralDifference() throws AlgebraException {
        for (var t = 0; t < TIMES; t++) {
            assertLeftJacobianEqualsCentralDifference(randomVector(MAX_COMPONENT));
        }
    }

    /**
     * The left Jacobian of tiny rotation vectors matches central differences.
     *
     * @throws AlgebraException if the matrices cannot be computed.
     */
    @Test
    void leftJacobian_whenTinyIncrement_equalsCentralDifference() throws AlgebraException {
        for (var t = 0; t < TIMES; t++) {
            assertLeftJacobianEqualsCentralDifference(randomVector(MAX_TINY_COMPONENT));
        }
    }

    /**
     * The left Jacobian of a null rotation vector matches central differences and is the identity.
     *
     * @throws AlgebraException if the matrices cannot be computed.
     */
    @Test
    void leftJacobian_whenNullIncrement_equalsCentralDifferenceAndIdentity() throws AlgebraException {
        final var d = new double[VECTOR_LENGTH];
        final var result = new Matrix(VECTOR_LENGTH, VECTOR_LENGTH);

        RotationIncrement.leftJacobian(d, result);

        assertArrayEquals(Matrix.identity(VECTOR_LENGTH, VECTOR_LENGTH).getBuffer(), result.getBuffer(), 0.0);
        assertLeftJacobianEqualsCentralDifference(d);
    }

    /**
     * Checks that each column of the left Jacobian is the rotation vector of the central difference of
     * {@code exp(d + h) exp(d)'} along the corresponding component of {@code h}.
     *
     * @param d rotation vector.
     * @throws AlgebraException if the matrices cannot be computed.
     */
    private static void assertLeftJacobianEqualsCentralDifference(final double[] d) throws AlgebraException {
        final var jacobian = new Matrix(VECTOR_LENGTH, VECTOR_LENGTH);
        RotationIncrement.leftJacobian(d, jacobian);

        final var transposed = exp(d).transposeAndReturnNew();

        for (var k = 0; k < VECTOR_LENGTH; k++) {
            final var derivative = delta(d, k, STEP, transposed);
            derivative.subtract(delta(d, k, -STEP, transposed));
            derivative.multiplyByScalar(1.0 / (2.0 * STEP));

            // the derivative is the skew-symmetric matrix of the k-th column of the Jacobian
            assertEquals(0.5 * (derivative.getElementAt(2, 1) - derivative.getElementAt(1, 2)),
                    jacobian.getElementAt(0, k), DIFFERENCE_ERROR);
            assertEquals(0.5 * (derivative.getElementAt(0, 2) - derivative.getElementAt(2, 0)),
                    jacobian.getElementAt(1, k), DIFFERENCE_ERROR);
            assertEquals(0.5 * (derivative.getElementAt(1, 0) - derivative.getElementAt(0, 1)),
                    jacobian.getElementAt(2, k), DIFFERENCE_ERROR);
        }
    }

    /**
     * Computes the rotation matrix of a rotation vector.
     *
     * @param d rotation vector.
     * @return the rotation matrix.
     */
    private static Matrix exp(final double[] d) {
        return new AxisRotation3D(d[0], d[1], d[2], Utils.normF(d)).asInhomogeneousMatrix();
    }

    /**
     * Computes {@code exp(d + h) exp(d)'}, where {@code h} only has one non-zero component.
     *
     * @param d          rotation vector.
     * @param component  index of the non-zero component of {@code h}.
     * @param step       value of the non-zero component of {@code h}.
     * @param transposed transpose of {@code exp(d)}.
     * @return the product.
     * @throws AlgebraException if the matrices cannot be multiplied.
     */
    private static Matrix delta(final double[] d, final int component, final double step,
                                final Matrix transposed) throws AlgebraException {
        final var moved = d.clone();
        moved[component] += step;
        return exp(moved).multiplyAndReturnNew(transposed);
    }

    /**
     * Creates a random rotation vector.
     *
     * @param maxComponent maximum absolute value of each component.
     * @return a rotation vector.
     */
    private double[] randomVector(final double maxComponent) {
        final var result = new double[VECTOR_LENGTH];
        for (var i = 0; i < VECTOR_LENGTH; i++) {
            result[i] = randomizer.nextDouble(-maxComponent, maxComponent);
        }
        return result;
    }
}
