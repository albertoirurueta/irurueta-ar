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

import com.irurueta.geometry.Quaternion;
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
     * Length of a 3x3 matrix stored by rows.
     */
    private static final int MATRIX_LENGTH = 9;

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
     * Tolerance of the comparison of rotation matrices.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Tolerance of the comparison against central differences.
     */
    private static final double DIFFERENCE_ERROR = 1e-8;

    /**
     * Random generator.
     */
    private final UniformRandomizer randomizer = new UniformRandomizer(new Random(SEED));

    /**
     * The exponential of random rotation vectors is the rotation of the equivalent quaternion.
     */
    @Test
    void exp_whenRandomIncrement_equalsQuaternionRotation() {
        for (var t = 0; t < TIMES; t++) {
            assertExpEqualsQuaternion(randomVector(MAX_COMPONENT));
        }
    }

    /**
     * The exponential of tiny rotation vectors is the rotation of the equivalent quaternion.
     */
    @Test
    void exp_whenTinyIncrement_equalsQuaternionRotation() {
        for (var t = 0; t < TIMES; t++) {
            assertExpEqualsQuaternion(randomVector(MAX_TINY_COMPONENT));
        }
    }

    /**
     * The exponential of a null rotation vector is the identity.
     */
    @Test
    void exp_whenNullIncrement_returnsIdentity() {
        final var result = new double[MATRIX_LENGTH];

        RotationIncrement.exp(new double[VECTOR_LENGTH], result);

        assertArrayEquals(identity(), result, 0.0);
    }

    /**
     * The left Jacobian of random rotation vectors matches central differences.
     */
    @Test
    void leftJacobian_whenRandomIncrement_equalsCentralDifference() {
        for (var t = 0; t < TIMES; t++) {
            assertLeftJacobianEqualsCentralDifference(randomVector(MAX_COMPONENT));
        }
    }

    /**
     * The left Jacobian of tiny rotation vectors matches central differences.
     */
    @Test
    void leftJacobian_whenTinyIncrement_equalsCentralDifference() {
        for (var t = 0; t < TIMES; t++) {
            assertLeftJacobianEqualsCentralDifference(randomVector(MAX_TINY_COMPONENT));
        }
    }

    /**
     * The left Jacobian of a null rotation vector matches central differences and is the identity.
     */
    @Test
    void leftJacobian_whenNullIncrement_equalsCentralDifferenceAndIdentity() {
        final var d = new double[VECTOR_LENGTH];
        final var result = new double[MATRIX_LENGTH];

        RotationIncrement.leftJacobian(d, result);

        assertArrayEquals(identity(), result, 0.0);
        assertLeftJacobianEqualsCentralDifference(d);
    }

    /**
     * The product of two matrices stored by rows is computed.
     */
    @Test
    void multiply_whenTwoMatrices_returnsProduct() {
        final var a = new double[]{1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0};
        final var b = new double[]{9.0, 8.0, 7.0, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0};
        final var expected = new double[]{30.0, 24.0, 18.0, 84.0, 69.0, 54.0, 138.0, 114.0, 90.0};
        final var result = new double[MATRIX_LENGTH];

        RotationIncrement.multiply(a, b, result);

        assertArrayEquals(expected, result, 0.0);
    }

    /**
     * Checks that the exponential of a rotation vector equals the rotation of the equivalent quaternion.
     *
     * @param d rotation vector.
     */
    private static void assertExpEqualsQuaternion(final double[] d) {
        final var quaternion = new Quaternion();
        quaternion.setFromRotationVector(d);
        final var expected = quaternion.asInhomogeneousMatrix();
        final var result = new double[MATRIX_LENGTH];

        RotationIncrement.exp(d, result);

        for (var i = 0; i < MATRIX_LENGTH; i++) {
            assertEquals(expected.getElementAt(i / VECTOR_LENGTH, i % VECTOR_LENGTH), result[i], ABSOLUTE_ERROR);
        }
    }

    /**
     * Checks that each column of the left Jacobian is the rotation vector of the central difference of
     * {@code exp(d + h) exp(d)'} along the corresponding component of {@code h}.
     *
     * @param d rotation vector.
     */
    private static void assertLeftJacobianEqualsCentralDifference(final double[] d) {
        final var jacobian = new double[MATRIX_LENGTH];
        RotationIncrement.leftJacobian(d, jacobian);

        final var rotation = new double[MATRIX_LENGTH];
        RotationIncrement.exp(d, rotation);
        final var transposed = new double[MATRIX_LENGTH];
        for (var i = 0; i < MATRIX_LENGTH; i++) {
            transposed[i] = rotation[VECTOR_LENGTH * (i % VECTOR_LENGTH) + i / VECTOR_LENGTH];
        }

        for (var k = 0; k < VECTOR_LENGTH; k++) {
            final var forward = delta(d, k, STEP, transposed);
            final var backward = delta(d, k, -STEP, transposed);
            final var derivative = new double[MATRIX_LENGTH];
            for (var i = 0; i < MATRIX_LENGTH; i++) {
                derivative[i] = (forward[i] - backward[i]) / (2.0 * STEP);
            }

            // the derivative is the skew-symmetric matrix of the k-th column of the Jacobian
            assertEquals(0.5 * (derivative[7] - derivative[5]), jacobian[k], DIFFERENCE_ERROR);
            assertEquals(0.5 * (derivative[2] - derivative[6]), jacobian[VECTOR_LENGTH + k], DIFFERENCE_ERROR);
            assertEquals(0.5 * (derivative[3] - derivative[1]), jacobian[2 * VECTOR_LENGTH + k], DIFFERENCE_ERROR);
        }
    }

    /**
     * Computes {@code exp(d + h) exp(d)'}, where {@code h} only has one non-zero component.
     *
     * @param d          rotation vector.
     * @param component  index of the non-zero component of {@code h}.
     * @param step       value of the non-zero component of {@code h}.
     * @param transposed transpose of {@code exp(d)}.
     * @return the product stored by rows.
     */
    private static double[] delta(final double[] d, final int component, final double step,
                                  final double[] transposed) {
        final var moved = d.clone();
        moved[component] += step;
        final var rotation = new double[MATRIX_LENGTH];
        RotationIncrement.exp(moved, rotation);

        final var result = new double[MATRIX_LENGTH];
        RotationIncrement.multiply(rotation, transposed, result);
        return result;
    }

    /**
     * Returns the 3x3 identity matrix.
     *
     * @return the identity stored by rows.
     */
    private static double[] identity() {
        return new double[]{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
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
