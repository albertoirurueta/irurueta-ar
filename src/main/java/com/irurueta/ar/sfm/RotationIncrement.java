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

import com.irurueta.algebra.Matrix;

/**
 * Left Jacobian of rotation increments expressed as rotation vectors, whose norm is the rotation angle and whose
 * direction is the rotation axis.
 * <p>
 * It is kept here until a published snapshot of {@code irurueta-geometry} has it, as requested in
 * <a href="https://github.com/albertoirurueta/irurueta-geometry/issues/154">irurueta-geometry#154</a>.
 */
final class RotationIncrement {

    /**
     * Rotation angle, in radians, below which Taylor series are used to avoid divisions by nearly zero values.
     */
    private static final double SMALL_ANGLE = 1e-4;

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
     * Prevents instantiation.
     */
    private RotationIncrement() {
    }

    /**
     * Computes the left Jacobian J of the exponential map of SO(3), which satisfies
     * {@code exp(d + h) = exp(J(d) h) exp(d)} to first order in {@code h}. It has the form
     * {@code I + first [d]x + second [d]x^2}, where {@code [d]x} is the skew-symmetric matrix of d. No memory is
     * allocated.
     *
     * @param d      rotation vector of length 3.
     * @param result 3x3 matrix where the Jacobian is stored.
     */
    static void leftJacobian(final double[] d, final Matrix result) {
        final var x = d[0];
        final var y = d[1];
        final var z = d[2];
        final var squaredAngle = x * x + y * y + z * z;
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

        final var xy = second * x * y;
        final var xz = second * x * z;
        final var yz = second * y * z;

        result.setElementAt(0, 0, 1.0 - second * (y * y + z * z));
        result.setElementAt(0, 1, xy - first * z);
        result.setElementAt(0, 2, xz + first * y);
        result.setElementAt(1, 0, xy + first * z);
        result.setElementAt(1, 1, 1.0 - second * (x * x + z * z));
        result.setElementAt(1, 2, yz - first * x);
        result.setElementAt(2, 0, xz - first * y);
        result.setElementAt(2, 1, yz + first * x);
        result.setElementAt(2, 2, 1.0 - second * (x * x + y * y));
    }
}
