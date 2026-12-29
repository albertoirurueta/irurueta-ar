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
import com.irurueta.algebra.NonSymmetricPositiveDefiniteMatrixException;
import com.irurueta.geometry.Accuracy3D;
import com.irurueta.geometry.Point3D;

import java.util.Arrays;

/**
 * Computes error ellipsoids and standard deviations from the covariances of reconstructed points and cameras.
 */
final class CovarianceAccuracy {

    /**
     * Constructor.
     */
    private CovarianceAccuracy() {
    }

    /**
     * Checks a relative error of the scale of a reconstruction.
     *
     * @param relativeScaleError relative error to be checked.
     * @throws IllegalArgumentException if the error is negative, NaN or infinite.
     */
    static void checkRelativeScaleError(final double relativeScaleError) {
        if (!Double.isFinite(relativeScaleError) || relativeScaleError < 0.0) {
            throw new IllegalArgumentException("relativeScaleError must be finite and not negative");
        }
    }

    /**
     * Computes the accuracy of a position from its covariance.
     * <p>
     * A relative error {@code e} of the scale of the reconstruction moves the position along the line that joins it with
     * the origin, so {@code e^2 X X'} is added to the covariance, where {@code X} are the inhomogeneous coordinates of
     * the position. The result shares nothing with the provided matrix, which is not modified.
     *
     * @param covariance         3 x 3 covariance of the inhomogeneous coordinates of the position, or null.
     * @param confidence         confidence of the accuracy, greater than 0 and up to 1.
     * @param relativeScaleError relative error of the scale of the reconstruction, or 0 to ignore it.
     * @param position           position, or null if unknown. It is only used with a non-zero scale error.
     * @return accuracy of the position, or null if there is no covariance, if it has elements that are not finite, if a
     * non-zero scale error is given and the coordinates of the position are missing or not finite, or if the
     * covariance cannot be decomposed.
     * @throws IllegalArgumentException if the confidence is not greater than 0 and up to 1 or is NaN, if the scale error
     *                                  is negative, NaN or infinite, or if the covariance is not 3 x 3.
     */
    static Accuracy3D accuracy(
            final Matrix covariance, final double confidence, final double relativeScaleError, final Point3D position) {
        final var result = new Accuracy3D(confidence);
        checkRelativeScaleError(relativeScaleError);
        if (covariance == null || (relativeScaleError > 0.0 && position == null)) {
            return null;
        }

        final var matrix = new Matrix(covariance);
        if (relativeScaleError > 0.0) {
            addScaleError(matrix, relativeScaleError, position);
        }
        // coordinates that are not finite also produce elements that are not finite
        if (!Arrays.stream(matrix.getBuffer()).allMatch(Double::isFinite)) {
            return null;
        }

        try {
            result.setCovarianceMatrix(matrix);
        } catch (final NonSymmetricPositiveDefiniteMatrixException e) {
            return null;
        }
        return result;
    }

    /**
     * Gets the standard deviations of consecutive parameters of a covariance.
     * <p>
     * A negative variance, which can only be caused by rounding errors, gives a standard deviation of 0.
     *
     * @param covariance covariance of the parameters.
     * @param start      position of the first parameter.
     * @param count      number of parameters.
     * @return square roots of {@code count} elements of the diagonal from {@code start}, or null if any of those elements
     * is not finite.
     */
    static double[] standardDeviations(final Matrix covariance, final int start, final int count) {
        final var result = new double[count];
        for (var i = 0; i < count; i++) {
            final var variance = covariance.getElementAt(start + i, start + i);
            if (!Double.isFinite(variance)) {
                return null;
            }
            result[i] = Math.sqrt(Math.max(variance, 0.0));
        }
        return result;
    }

    /**
     * Adds to a covariance the effect of the relative error of the scale of a reconstruction.
     *
     * @param covariance         3 x 3 covariance to be modified.
     * @param relativeScaleError relative error of the scale.
     * @param position           position having the covariance.
     */
    private static void addScaleError(
            final Matrix covariance, final double relativeScaleError, final Point3D position) {
        final var deviations = new double[]{
            relativeScaleError * position.getInhomX(),
            relativeScaleError * position.getInhomY(),
            relativeScaleError * position.getInhomZ()
        };
        for (var column = 0; column < deviations.length; column++) {
            for (var row = 0; row < deviations.length; row++) {
                covariance.setElementAt(row, column,
                        covariance.getElementAt(row, column) + deviations[row] * deviations[column]);
            }
        }
    }
}
