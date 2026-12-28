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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link IntrinsicCovariancePropagation}.
 */
class IntrinsicCovariancePropagationTest {

    /**
     * Number of intrinsic parameters.
     */
    private static final int PARAMETERS = 5;

    /**
     * Number of elements of each input.
     */
    private static final int SIZE = 9;

    /**
     * Aspect ratio used when focal lengths are tied.
     */
    private static final double ASPECT_RATIO = 1.5;

    /**
     * Relative tolerance of numerically estimated covariances.
     */
    private static final double TOLERANCE = 1e-5;

    /**
     * Coefficients of the linear function for each of the two inputs.
     */
    private static final double[][][] COEFFICIENTS = coefficients();

    /**
     * Inputs of the linear function, including an element equal to zero and another one near zero.
     */
    private static final List<double[]> INPUTS = List.of(
            new double[]{800.0, 0.0, 320.0, 1e-9, 810.0, 240.0, 1e-4, -2e-4, 1.0},
            new double[]{1.0, -2.0, 3.0, -4.0, 5.0, -6.0, 7.0, -8.0, 9.0});

    /**
     * A linear function has the covariance {@code sum A C A'}, and the result is exactly symmetric.
     */
    @Test
    void propagate_whenFunctionIsLinear_returnsKnownCovariance() throws AlgebraException {
        final var covariances = covariances();
        final var expected = expectedCovariance(covariances);

        final var result = IntrinsicCovariancePropagation.propagate(INPUTS, covariances, linear(),
                new IntrinsicCovariancePropagation.Layout(false, ASPECT_RATIO, false, false));

        assertNotNull(result);
        for (var i = 0; i < PARAMETERS; i++) {
            for (var j = 0; j < PARAMETERS; j++) {
                final var scale = Math.sqrt(expected.getElementAt(i, i) * expected.getElementAt(j, j));
                assertEquals(expected.getElementAt(i, j), result.getElementAt(i, j), TOLERANCE * scale);
                assertEquals(result.getElementAt(i, j), result.getElementAt(j, i), 0.0);
            }
        }
    }

    /**
     * Tied focal lengths make the row and column of the vertical one the aspect ratio times the horizontal ones.
     */
    @Test
    void propagate_whenFocalLengthsAreTied_scalesByAspectRatio() throws AlgebraException {
        final var result = IntrinsicCovariancePropagation.propagate(INPUTS, covariances(), linear(),
                new IntrinsicCovariancePropagation.Layout(true, ASPECT_RATIO, false, false));

        assertNotNull(result);
        final var variance = result.getElementAt(0, 0);
        assertTrue(variance > 0.0);
        assertEquals(ASPECT_RATIO * ASPECT_RATIO * variance, result.getElementAt(1, 1), TOLERANCE * variance);
        assertEquals(ASPECT_RATIO * variance, result.getElementAt(1, 0), TOLERANCE * variance);
        for (var j = 2; j < PARAMETERS; j++) {
            final var covariance = ASPECT_RATIO * result.getElementAt(0, j);
            final var tolerance = TOLERANCE * Math.sqrt(result.getElementAt(1, 1) * result.getElementAt(j, j));
            assertEquals(covariance, result.getElementAt(1, j), tolerance);
            assertEquals(covariance, result.getElementAt(j, 1), tolerance);
        }
    }

    /**
     * A fixed principal point has zero rows and columns.
     */
    @Test
    void propagate_whenPrincipalPointIsFixed_returnsZerosForPrincipalPoint() throws AlgebraException {
        final var result = IntrinsicCovariancePropagation.propagate(INPUTS, covariances(), linear(),
                new IntrinsicCovariancePropagation.Layout(false, ASPECT_RATIO, true, false));

        assertNotNull(result);
        for (var j = 0; j < PARAMETERS; j++) {
            assertEquals(0.0, result.getElementAt(2, j), 0.0);
            assertEquals(0.0, result.getElementAt(j, 2), 0.0);
            assertEquals(0.0, result.getElementAt(3, j), 0.0);
            assertEquals(0.0, result.getElementAt(j, 3), 0.0);
        }
        assertTrue(result.getElementAt(4, 4) > 0.0);
    }

    /**
     * A fixed skewness has a zero row and column.
     */
    @Test
    void propagate_whenSkewnessIsFixed_returnsZerosForSkewness() throws AlgebraException {
        final var result = IntrinsicCovariancePropagation.propagate(INPUTS, covariances(), linear(),
                new IntrinsicCovariancePropagation.Layout(false, ASPECT_RATIO, false, true));

        assertNotNull(result);
        for (var j = 0; j < PARAMETERS; j++) {
            assertEquals(0.0, result.getElementAt(4, j), 0.0);
            assertEquals(0.0, result.getElementAt(j, 4), 0.0);
        }
        assertTrue(result.getElementAt(3, 3) > 0.0);
    }

    /**
     * A function that fails gives no covariance.
     */
    @Test
    void propagate_whenFunctionFails_returnsNull() throws AlgebraException {
        assertNull(IntrinsicCovariancePropagation.propagate(INPUTS, covariances(), inputs -> {
            throw new ArithmeticException();
        }, new IntrinsicCovariancePropagation.Layout(false, ASPECT_RATIO, false, false)));
    }

    /**
     * A function that returns values which are not finite gives no covariance.
     */
    @Test
    void propagate_whenResultIsNotFinite_returnsNull() throws AlgebraException {
        assertNull(IntrinsicCovariancePropagation.propagate(INPUTS, covariances(),
                inputs -> new double[]{Double.NaN, 0.0, 0.0, 0.0, 0.0},
                new IntrinsicCovariancePropagation.Layout(false, ASPECT_RATIO, false, false)));
    }

    /**
     * Covariances having the expected size, null elements and a null list are accepted.
     */
    @Test
    void checkCovariances_whenSizesAreValidOrNull_doesNotThrow() throws AlgebraException {
        final var covariances = Arrays.asList(new Matrix(SIZE, SIZE), null);

        assertDoesNotThrow(() -> IntrinsicCovariancePropagation.checkCovariances(covariances, SIZE));
        assertDoesNotThrow(() -> IntrinsicCovariancePropagation.checkCovariances(null, SIZE));
    }

    /**
     * A covariance with a wrong number of rows or columns is rejected.
     */
    @Test
    void checkCovariances_whenSizeIsWrong_throwsIllegalArgumentException() throws AlgebraException {
        final var wrongRows = List.of(new Matrix(SIZE + 1, SIZE));
        final var wrongColumns = List.of(new Matrix(SIZE, SIZE + 1));

        assertThrows(IllegalArgumentException.class,
                () -> IntrinsicCovariancePropagation.checkCovariances(wrongRows, SIZE));
        assertThrows(IllegalArgumentException.class,
                () -> IntrinsicCovariancePropagation.checkCovariances(wrongColumns, SIZE));
    }

    /**
     * One covariance for each input is usable.
     */
    @Test
    void areUsable_whenThereIsOneCovariancePerInput_returnsTrue() throws AlgebraException {
        assertTrue(IntrinsicCovariancePropagation.areUsable(covariances(), INPUTS.size()));
    }

    /**
     * A null list, a list of another length and a list with null elements are not usable.
     */
    @Test
    void areUsable_whenCovariancesAreMissing_returnsFalse() throws AlgebraException {
        final var covariance = new Matrix(SIZE, SIZE);

        assertFalse(IntrinsicCovariancePropagation.areUsable(null, 2));
        assertFalse(IntrinsicCovariancePropagation.areUsable(List.of(covariance), 2));
        assertFalse(IntrinsicCovariancePropagation.areUsable(List.of(covariance, covariance), 1));
        assertFalse(IntrinsicCovariancePropagation.areUsable(Arrays.asList(covariance, null), 2));
    }

    /**
     * Builds the coefficients of the linear function.
     *
     * @return one 5 x 9 array of coefficients for each input.
     */
    private static double[][][] coefficients() {
        final var result = new double[2][PARAMETERS][SIZE];
        for (var k = 0; k < result.length; k++) {
            for (var i = 0; i < PARAMETERS; i++) {
                for (var j = 0; j < SIZE; j++) {
                    result[k][i][j] = Math.sin(1.0 + k + 7.0 * i + 3.0 * j);
                }
            }
        }
        return result;
    }

    /**
     * Creates the linear function of both inputs.
     *
     * @return the linear function.
     */
    private static IntrinsicCovariancePropagation.IntrinsicsFunction linear() {
        return inputs -> {
            final var result = new double[PARAMETERS];
            for (var k = 0; k < inputs.size(); k++) {
                for (var i = 0; i < PARAMETERS; i++) {
                    for (var j = 0; j < SIZE; j++) {
                        result[i] += COEFFICIENTS[k][i][j] * inputs.get(k)[j];
                    }
                }
            }
            return result;
        };
    }

    /**
     * Creates diagonal covariances with different variances for each input.
     *
     * @return one covariance for each input.
     * @throws AlgebraException never expected.
     */
    private static List<Matrix> covariances() throws AlgebraException {
        final var first = new Matrix(SIZE, SIZE);
        final var second = new Matrix(SIZE, SIZE);
        for (var i = 0; i < SIZE; i++) {
            first.setElementAt(i, i, 1.0 + i);
            second.setElementAt(i, i, 0.5);
        }
        return List.of(first, second);
    }

    /**
     * Computes the exact covariance of the linear function.
     *
     * @param covariances covariance of each input.
     * @return {@code sum A C A'}.
     * @throws AlgebraException never expected.
     */
    private static Matrix expectedCovariance(final List<Matrix> covariances) throws AlgebraException {
        final var result = new Matrix(PARAMETERS, PARAMETERS);
        for (var k = 0; k < covariances.size(); k++) {
            final var a = new Matrix(PARAMETERS, SIZE);
            for (var i = 0; i < PARAMETERS; i++) {
                for (var j = 0; j < SIZE; j++) {
                    a.setElementAt(i, j, COEFFICIENTS[k][i][j]);
                }
            }
            result.add(a.multiplyAndReturnNew(covariances.get(k))
                    .multiplyAndReturnNew(a.transposeAndReturnNew()));
        }
        return result;
    }
}
