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

import java.util.Arrays;

/**
 * Maps the covariance of the parameters that are estimated during a calibration to the covariance of all the
 * intrinsic and distortion parameters.
 * <p>
 * The estimated (free) parameters are sorted as follows: horizontal focal length, vertical focal length and
 * skewness when skewness is estimated, otherwise the horizontal focal length and, unless the aspect ratio is known,
 * the vertical one; then the principal point, unless it is at the origin of coordinates; and finally the distortion
 * parameters.
 * <p>
 * The expanded covariance is sorted as follows: horizontal focal length, vertical focal length, horizontal
 * principal point, vertical principal point, skewness and distortion parameters.
 */
final class CalibrationCovariance {

    /**
     * Number of intrinsic parameters in the expanded covariance.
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
     * Marks a parameter of the expanded covariance that is fixed, and so has no free parameter.
     */
    private static final int FIXED = -1;

    /**
     * Number of parameters estimated for both focal lengths and the skewness, when the latter is estimated.
     */
    private static final int FOCAL_LENGTHS_AND_SKEWNESS = 3;

    /**
     * Constructor. Prevents instantiation.
     */
    private CalibrationCovariance() {
    }

    /**
     * Computes the number of parameters that are estimated during a calibration.
     *
     * @param zeroSkewness           true if skewness is assumed to be zero.
     * @param principalPointAtOrigin true if the principal point is assumed to be at the origin of coordinates.
     * @param aspectRatioKnown       true if the focal length aspect ratio is known. Ignored when skewness is
     *                               estimated.
     * @param distortionParameters   number of estimated distortion parameters.
     * @return number of estimated parameters.
     */
    static int freeParameters(
            final boolean zeroSkewness, final boolean principalPointAtOrigin, final boolean aspectRatioKnown,
            final int distortionParameters) {
        // focal lengths and skewness
        var result = FOCAL_LENGTHS_AND_SKEWNESS;
        if (zeroSkewness) {
            result = aspectRatioKnown ? 1 : 2;
        }
        if (!principalPointAtOrigin) {
            result += 2;
        }
        return result + distortionParameters;
    }

    /**
     * Expands the covariance of the estimated parameters into the covariance of all the intrinsic and distortion
     * parameters. Rows and columns of fixed parameters are zero. When the vertical focal length is tied to the
     * horizontal one through a known aspect ratio, its row and column are the ones of the horizontal focal length
     * multiplied by the aspect ratio. The result is exactly symmetric.
     *
     * @param freeCovariance         covariance of the estimated parameters. It must be a square matrix having the
     *                               size returned by {@link #freeParameters(boolean, boolean, boolean, int)}. Can be
     *                               null.
     * @param zeroSkewness           true if skewness is assumed to be zero.
     * @param principalPointAtOrigin true if the principal point is assumed to be at the origin of coordinates.
     * @param aspectRatioKnown       true if the focal length aspect ratio is known. Ignored when skewness is
     *                               estimated.
     * @param aspectRatio            vertical focal length divided by the horizontal one. Only used when it is known
     *                               and skewness is zero.
     * @param distortionParameters   number of estimated distortion parameters.
     * @return covariance of all the intrinsic and distortion parameters, or null if the provided covariance is null
     * or the result is not finite.
     */
    static Matrix expand(
            final Matrix freeCovariance, final boolean zeroSkewness, final boolean principalPointAtOrigin,
            final boolean aspectRatioKnown, final double aspectRatio, final int distortionParameters) {
        if (freeCovariance == null) {
            return null;
        }

        final var size = INTRINSIC_PARAMETERS + distortionParameters;

        // free parameter that each expanded parameter depends on, and its derivative respect to it
        final var sources = new int[size];
        final var factors = new double[size];
        Arrays.fill(sources, FIXED);
        Arrays.fill(factors, 1.0);

        var pos = 0;
        sources[HORIZONTAL_FOCAL_LENGTH] = pos++;
        if (!zeroSkewness) {
            sources[VERTICAL_FOCAL_LENGTH] = pos++;
            sources[SKEWNESS] = pos++;
        } else if (!aspectRatioKnown) {
            sources[VERTICAL_FOCAL_LENGTH] = pos++;
        } else {
            sources[VERTICAL_FOCAL_LENGTH] = sources[HORIZONTAL_FOCAL_LENGTH];
            factors[VERTICAL_FOCAL_LENGTH] = aspectRatio;
        }
        if (!principalPointAtOrigin) {
            sources[HORIZONTAL_PRINCIPAL_POINT] = pos++;
            sources[VERTICAL_PRINCIPAL_POINT] = pos++;
        }
        for (var i = INTRINSIC_PARAMETERS; i < size; i++) {
            sources[i] = pos++;
        }

        try {
            final var result = new Matrix(size, size);
            for (var i = 0; i < size; i++) {
                for (var j = i; j < size; j++) {
                    if (sources[i] == FIXED || sources[j] == FIXED) {
                        continue;
                    }

                    final var covariance = 0.5 * (freeCovariance.getElementAt(sources[i], sources[j])
                            + freeCovariance.getElementAt(sources[j], sources[i]));
                    final var value = factors[i] * factors[j] * covariance;
                    if (!Double.isFinite(value)) {
                        return null;
                    }
                    result.setElementAt(i, j, value);
                    result.setElementAt(j, i, value);
                }
            }
            return result;
        } catch (final WrongSizeException e) {
            // never happens, since size is positive
            return null;
        }
    }
}
