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

/**
 * Operations on rotation increments expressed as rotation vectors, whose norm is the rotation angle and whose direction
 * is the rotation axis.
 * <p>
 * Matrices are 3x3 and are stored by rows in arrays of length 9, so that no memory is allocated by any of these methods.
 */
final class RotationIncrement {

    /**
     * Rotation angle, in radians, below which Taylor series are used to avoid divisions by nearly zero values.
     */
    private static final double SMALL_ANGLE = 1e-4;

    /**
     * Number of rows and columns of the matrices.
     */
    private static final int SIZE = 3;

    /**
     * Half.
     */
    private static final double HALF = 0.5;

    /**
     * Inverse of the factorial of 3, a coefficient of the Taylor series.
     */
    private static final double INVERSE_FACTORIAL_3 = 1.0 / 6.0;

    /**
     * Inverse of the factorial of 4, a coefficient of the Taylor series.
     */
    private static final double INVERSE_FACTORIAL_4 = 1.0 / 24.0;

    /**
     * Inverse of the factorial of 5, a coefficient of the Taylor series.
     */
    private static final double INVERSE_FACTORIAL_5 = 1.0 / 120.0;

    /**
     * Position of the element at row 1 and column 0 of a matrix stored by rows.
     */
    private static final int M10 = 3;

    /**
     * Position of the element at row 1 and column 1 of a matrix stored by rows.
     */
    private static final int M11 = 4;

    /**
     * Position of the element at row 1 and column 2 of a matrix stored by rows.
     */
    private static final int M12 = 5;

    /**
     * Position of the element at row 2 and column 0 of a matrix stored by rows.
     */
    private static final int M20 = 6;

    /**
     * Position of the element at row 2 and column 1 of a matrix stored by rows.
     */
    private static final int M21 = 7;

    /**
     * Position of the element at row 2 and column 2 of a matrix stored by rows.
     */
    private static final int M22 = 8;

    /**
     * Prevents instantiation.
     */
    private RotationIncrement() {
    }

    /**
     * Computes the rotation matrix of a rotation vector (exponential map of SO(3)) using Rodrigues' formula.
     *
     * @param d      rotation vector of length 3.
     * @param result array of length 9 where the rotation matrix is stored by rows.
     */
    static void exp(final double[] d, final double[] result) {
        final var squaredAngle = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        final var angle = Math.sqrt(squaredAngle);

        final double first;
        final double second;
        if (angle < SMALL_ANGLE) {
            first = 1.0 - squaredAngle * INVERSE_FACTORIAL_3;
            second = HALF - squaredAngle * INVERSE_FACTORIAL_4;
        } else {
            final var halfSine = Math.sin(HALF * angle);
            first = Math.sin(angle) / angle;
            second = 2.0 * halfSine * halfSine / squaredAngle;
        }

        compose(d, first, second, result);
    }

    /**
     * Computes the left Jacobian J of the exponential map of SO(3), which satisfies
     * {@code exp(d + h) = exp(J(d) h) exp(d)} to first order in {@code h}.
     *
     * @param d      rotation vector of length 3.
     * @param result array of length 9 where the Jacobian is stored by rows.
     */
    static void leftJacobian(final double[] d, final double[] result) {
        final var squaredAngle = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        final var angle = Math.sqrt(squaredAngle);

        final double first;
        final double second;
        if (angle < SMALL_ANGLE) {
            first = HALF - squaredAngle * INVERSE_FACTORIAL_4;
            second = INVERSE_FACTORIAL_3 - squaredAngle * INVERSE_FACTORIAL_5;
        } else {
            final var halfSine = Math.sin(HALF * angle);
            first = 2.0 * halfSine * halfSine / squaredAngle;
            second = (angle - Math.sin(angle)) / (squaredAngle * angle);
        }

        compose(d, first, second, result);
    }

    /**
     * Multiplies two 3x3 matrices stored by rows.
     *
     * @param a      left operand, of length 9.
     * @param b      right operand, of length 9.
     * @param result array of length 9 where the product {@code a b} is stored. It must be a different array than
     *               {@code a} and {@code b}.
     */
    static void multiply(final double[] a, final double[] b, final double[] result) {
        for (var row = 0; row < SIZE; row++) {
            final var offset = SIZE * row;
            for (var column = 0; column < SIZE; column++) {
                result[offset + column] = a[offset] * b[column] + a[offset + 1] * b[column + SIZE]
                        + a[offset + 2] * b[column + 2 * SIZE];
            }
        }
    }

    /**
     * Computes {@code I + first [d]x + second [d]x^2}, where {@code [d]x} is the skew-symmetric matrix of d. Both the
     * exponential map and its left Jacobian have this form.
     *
     * @param d      rotation vector of length 3.
     * @param first  coefficient of the skew-symmetric matrix.
     * @param second coefficient of the squared skew-symmetric matrix.
     * @param result array of length 9 where the matrix is stored by rows.
     */
    private static void compose(final double[] d, final double first, final double second, final double[] result) {
        final var x = d[0];
        final var y = d[1];
        final var z = d[2];

        final var xy = second * x * y;
        final var xz = second * x * z;
        final var yz = second * y * z;

        result[0] = 1.0 - second * (y * y + z * z);
        result[1] = xy - first * z;
        result[2] = xz + first * y;
        result[M10] = xy + first * z;
        result[M11] = 1.0 - second * (x * x + z * z);
        result[M12] = yz - first * x;
        result[M20] = xz - first * y;
        result[M21] = yz + first * x;
        result[M22] = 1.0 - second * (x * x + y * y);
    }
}
