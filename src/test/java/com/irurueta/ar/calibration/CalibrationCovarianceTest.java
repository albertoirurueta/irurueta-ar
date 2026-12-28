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
package com.irurueta.ar.calibration;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

/**
 * Tests {@link CalibrationCovariance}.
 */
class CalibrationCovarianceTest {

    /**
     * Known focal length aspect ratio.
     */
    private static final double ASPECT_RATIO = 1.1;

    /**
     * Number of intrinsic parameters.
     */
    private static final int INTRINSIC_PARAMETERS = 5;

    /**
     * Position of the horizontal focal length in the expanded covariance.
     */
    private static final int HORIZONTAL_FOCAL_LENGTH = 0;

    /**
     * Position of the vertical focal length in the expanded covariance.
     */
    private static final int VERTICAL_FOCAL_LENGTH = 1;

    /**
     * Position of the horizontal principal point in the expanded covariance.
     */
    private static final int HORIZONTAL_PRINCIPAL_POINT = 2;

    /**
     * Position of the vertical principal point in the expanded covariance.
     */
    private static final int VERTICAL_PRINCIPAL_POINT = 3;

    /**
     * Position of the skewness in the expanded covariance.
     */
    private static final int SKEWNESS = 4;

    /**
     * Number of distortion parameters.
     */
    private static final int DISTORTION_PARAMETERS = 2;

    /**
     * Relative error allowed because of rounding.
     */
    private static final double RELATIVE_ERROR = 1e-12;

    /**
     * Checks the number of estimated parameters for every combination of settings.
     *
     * @param zeroSkewness           true if skewness is zero.
     * @param principalPointAtOrigin true if principal point is at origin.
     * @param aspectRatioKnown       true if aspect ratio is known.
     * @param distortionParameters   number of distortion parameters.
     * @param expected               expected number of estimated parameters.
     */
    @ParameterizedTest
    @CsvSource({
            "false, false, false, 0, 5",
            "false, false, true, 0, 5",
            "false, true, false, 0, 3",
            "false, true, true, 0, 3",
            "true, false, false, 0, 4",
            "true, false, true, 0, 3",
            "true, true, false, 0, 2",
            "true, true, true, 0, 1",
            "false, false, false, 2, 7",
            "false, false, true, 2, 7",
            "false, true, false, 2, 5",
            "false, true, true, 2, 5",
            "true, false, false, 2, 6",
            "true, false, true, 2, 5",
            "true, true, false, 2, 4",
            "true, true, true, 2, 3"
    })
    void freeParameters_whenAnySettings_returnsNumberOfEstimatedParameters(
            final boolean zeroSkewness, final boolean principalPointAtOrigin, final boolean aspectRatioKnown,
            final int distortionParameters, final int expected) {
        assertEquals(expected, CalibrationCovariance.freeParameters(zeroSkewness, principalPointAtOrigin,
                aspectRatioKnown, distortionParameters));
    }

    /**
     * Checks that every element of the expanded covariance is zero for fixed parameters, is scaled by the aspect
     * ratio for a tied vertical focal length, and is taken from the right estimated parameters otherwise.
     *
     * @param zeroSkewness           true if skewness is zero.
     * @param principalPointAtOrigin true if principal point is at origin.
     * @param aspectRatioKnown       true if aspect ratio is known.
     * @param distortionParameters   number of distortion parameters.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @CsvSource({
            "false, false, false, 0",
            "false, false, true, 0",
            "false, true, false, 0",
            "false, true, true, 0",
            "true, false, false, 0",
            "true, false, true, 0",
            "true, true, false, 0",
            "true, true, true, 0",
            "false, false, false, 2",
            "false, false, true, 2",
            "false, true, false, 2",
            "false, true, true, 2",
            "true, false, false, 2",
            "true, false, true, 2",
            "true, true, false, 2",
            "true, true, true, 2"
    })
    void expand_whenAnySettings_returnsExpandedCovariance(
            final boolean zeroSkewness, final boolean principalPointAtOrigin, final boolean aspectRatioKnown,
            final int distortionParameters) throws WrongSizeException {
        final var n = CalibrationCovariance.freeParameters(zeroSkewness, principalPointAtOrigin, aspectRatioKnown,
                distortionParameters);
        final var free = covariance(n);

        final var result = CalibrationCovariance.expand(free, zeroSkewness, principalPointAtOrigin,
                aspectRatioKnown, ASPECT_RATIO, distortionParameters);

        // expanded positions of the estimated parameters, in the order they are estimated
        final var positions = new ArrayList<Integer>();
        positions.add(HORIZONTAL_FOCAL_LENGTH);
        if (!zeroSkewness) {
            positions.add(VERTICAL_FOCAL_LENGTH);
            positions.add(SKEWNESS);
        } else if (!aspectRatioKnown) {
            positions.add(VERTICAL_FOCAL_LENGTH);
        }
        if (!principalPointAtOrigin) {
            positions.add(HORIZONTAL_PRINCIPAL_POINT);
            positions.add(VERTICAL_PRINCIPAL_POINT);
        }
        for (var i = 0; i < distortionParameters; i++) {
            positions.add(INTRINSIC_PARAMETERS + i);
        }

        final var size = INTRINSIC_PARAMETERS + distortionParameters;
        final var jacobian = new Matrix(size, n);
        for (var k = 0; k < n; k++) {
            jacobian.setElementAt(positions.get(k), k, 1.0);
        }
        if (zeroSkewness && aspectRatioKnown) {
            jacobian.setElementAt(VERTICAL_FOCAL_LENGTH, HORIZONTAL_FOCAL_LENGTH, ASPECT_RATIO);
        }

        assertNotNull(result);
        assertEquals(size, result.getRows());
        assertEquals(size, result.getColumns());
        for (var i = 0; i < size; i++) {
            for (var j = 0; j < size; j++) {
                var expected = 0.0;
                for (var k = 0; k < n; k++) {
                    for (var l = 0; l < n; l++) {
                        expected += jacobian.getElementAt(i, k) * free.getElementAt(k, l)
                                * jacobian.getElementAt(j, l);
                    }
                }
                assertEquals(expected, result.getElementAt(i, j), RELATIVE_ERROR * Math.abs(expected));
                assertEquals(result.getElementAt(i, j), result.getElementAt(j, i), 0.0);
            }
        }
    }

    /**
     * Checks that a slightly asymmetric input still produces an exactly symmetric result.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void expand_whenAsymmetricInput_returnsSymmetricCovariance() throws WrongSizeException {
        final var free = covariance(INTRINSIC_PARAMETERS);
        free.setElementAt(0, 1, Math.nextUp(free.getElementAt(0, 1)));

        final var result = CalibrationCovariance.expand(free, false, false, false, ASPECT_RATIO, 0);

        assertNotNull(result);
        assertEquals(result.getElementAt(0, 1), result.getElementAt(1, 0), 0.0);
    }

    /**
     * Checks that no covariance is returned when none is provided.
     */
    @Test
    void expand_whenNullCovariance_returnsNull() {
        assertNull(CalibrationCovariance.expand(null, false, false, false, ASPECT_RATIO, DISTORTION_PARAMETERS));
    }

    /**
     * Checks that no covariance is returned when the provided one is not finite.
     *
     * @param value non-finite value.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void expand_whenNotFiniteCovariance_returnsNull(final double value) throws WrongSizeException {
        final var free = covariance(INTRINSIC_PARAMETERS);
        free.setElementAt(INTRINSIC_PARAMETERS - 1, 0, value);

        assertNull(CalibrationCovariance.expand(free, false, false, false, ASPECT_RATIO, 0));
    }

    /**
     * Creates a symmetric matrix having different values on each pair of elements.
     *
     * @param size number of rows and columns.
     * @return a symmetric matrix.
     * @throws WrongSizeException if size is not positive.
     */
    private static Matrix covariance(final int size) throws WrongSizeException {
        final var result = new Matrix(size, size);
        for (var i = 0; i < size; i++) {
            for (var j = 0; j < size; j++) {
                result.setElementAt(i, j, 1.0 + Math.min(i, j) + size * Math.max(i, j));
            }
        }
        return result;
    }
}
