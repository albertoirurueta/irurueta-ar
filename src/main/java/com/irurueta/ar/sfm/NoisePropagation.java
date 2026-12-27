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
import com.irurueta.algebra.SingularValueDecomposer;

import java.util.Arrays;

/**
 * Propagates the noise of 2D samples to the {@code n} parameters estimated from them without weighting samples.
 * <p>
 * For every sample, the derivatives J of its two coordinates respect to the parameters are accumulated into the
 * normal matrix {@code N = sum J' J + sum weight g g'}, where the second term comes from constraints, such as
 * suggested values, which restrict the parameters but have no noise. The covariance of the parameters is then
 * {@code N^-1 (sum J' S J) N^-1}, where S is the covariance of each sample. When all samples have the same
 * variance, S is that variance times the identity, and without constraints the result is that variance times
 * {@code N^-1}.
 * <p>
 * Covariances are exactly symmetric, and are null when they cannot be computed because of the data.
 * Instances are not thread-safe.
 */
final class NoisePropagation {

    /**
     * Number of coordinates of a sample.
     */
    private static final int COORDINATES = 2;

    /**
     * Smallest reciprocal condition number of the normal matrix, once scaled to a unit diagonal, for the parameters
     * to be considered determined.
     */
    private static final double MIN_RECIPROCAL_CONDITION_NUMBER = 1e-12;

    /**
     * Half.
     */
    private static final double HALF = 0.5;

    /**
     * Number of parameters.
     */
    private final int parameters;

    /**
     * Sum of J' J over all samples, by rows.
     */
    private final double[] samplesNormal;

    /**
     * Sum of weight g g' over all constraints, by rows.
     */
    private final double[] constraintsNormal;

    /**
     * Sum of J' S J over all samples, by rows. Only meaningful while all samples have a covariance.
     */
    private final double[] samplesNoise;

    /**
     * Number of added samples.
     */
    private int samples;

    /**
     * Sum of squared residuals of all samples.
     */
    private double sumOfSquares;

    /**
     * Indicates whether all added samples had a finite 2 x 2 covariance.
     */
    private boolean sampleCovarianceAvailable = true;

    /**
     * Constructor.
     *
     * @param parameters number of parameters, which must be positive.
     */
    NoisePropagation(final int parameters) {
        this.parameters = parameters;
        samplesNormal = new double[parameters * parameters];
        constraintsNormal = new double[parameters * parameters];
        samplesNoise = new double[parameters * parameters];
    }

    /**
     * Adds a sample.
     *
     * @param jacobian         derivatives of both coordinates of the sample respect to the parameters, as a 2 x n
     *                         matrix stored by rows. It is not kept.
     * @param residualX        residual of the horizontal coordinate.
     * @param residualY        residual of the vertical coordinate.
     * @param sampleCovariance 2 x 2 covariance of the sample, or null if unknown. A covariance which has another
     *                         size or is not finite is considered unknown.
     */
    void addSample(final double[] jacobian, final double residualX, final double residualY,
                   final Matrix sampleCovariance) {
        samples++;
        sumOfSquares += residualX * residualX + residualY * residualY;
        sampleCovarianceAvailable = sampleCovarianceAvailable && isValidSampleCovariance(sampleCovariance);

        for (var row = 0; row < parameters; row++) {
            for (var column = 0; column < parameters; column++) {
                samplesNormal[row * parameters + column] += jacobian[row] * jacobian[column]
                        + jacobian[parameters + row] * jacobian[parameters + column];
            }
        }

        if (sampleCovarianceAvailable) {
            addNoise(jacobian, sampleCovariance);
        }
    }

    /**
     * Adds a constraint on the parameters which has no noise, such as a suggested value. It increases the normal
     * matrix, but it does not count as a sample.
     *
     * @param gradient derivatives of the residual of the constraint respect to the parameters. It is not kept.
     * @param weight   weight of the squared residual of the constraint.
     */
    void addConstraint(final double[] gradient, final double weight) {
        for (var row = 0; row < parameters; row++) {
            for (var column = 0; column < parameters; column++) {
                constraintsNormal[row * parameters + column] += weight * gradient[row] * gradient[column];
            }
        }
    }

    /**
     * Indicates whether every added sample had a finite 2 x 2 covariance.
     *
     * @return true if covariances of all samples are known or there are no samples, false otherwise.
     */
    boolean isSampleCovarianceAvailable() {
        return sampleCovarianceAvailable;
    }

    /**
     * Gets the sum of squared residuals of all samples.
     *
     * @return sum of squared residuals.
     */
    double getSumOfSquares() {
        return sumOfSquares;
    }

    /**
     * Gets the degrees of freedom of the residuals, which are two per sample minus the number of parameters.
     *
     * @return degrees of freedom. It is not positive when there are not enough samples.
     */
    int getDegreesOfFreedom() {
        return COORDINATES * samples - parameters;
    }

    /**
     * Indicates whether samples and constraints determine all parameters.
     *
     * @return true if the normal matrix is finite and is not singular, false otherwise.
     */
    boolean isDetermined() {
        return invertNormal() != null;
    }

    /**
     * Computes the covariance of the parameters from the covariances of the samples.
     *
     * @return an n x n covariance, or null if any sample has no covariance, the parameters are not determined or the
     * result is not finite.
     */
    Matrix covarianceFromSamples() {
        return sampleCovarianceAvailable ? propagate(samplesNoise, 1.0) : null;
    }

    /**
     * Computes the covariance of the parameters when both coordinates of all samples are independent and have the
     * same variance.
     *
     * @param variance variance of each coordinate of the samples.
     * @return an n x n covariance, or null if the variance is negative or not finite, the parameters are not
     * determined or the result is not finite.
     */
    Matrix covariance(final double variance) {
        return Double.isFinite(variance) && variance >= 0.0 ? propagate(samplesNormal, variance) : null;
    }

    /**
     * Accumulates the noise that a sample contributes to the parameters.
     *
     * @param jacobian         derivatives of both coordinates of the sample, as a 2 x n matrix stored by rows.
     * @param sampleCovariance 2 x 2 covariance of the sample.
     */
    private void addNoise(final double[] jacobian, final Matrix sampleCovariance) {
        final var xx = sampleCovariance.getElementAt(0, 0);
        final var xy = sampleCovariance.getElementAt(0, 1);
        final var yx = sampleCovariance.getElementAt(1, 0);
        final var yy = sampleCovariance.getElementAt(1, 1);
        for (var column = 0; column < parameters; column++) {
            final var x = xx * jacobian[column] + xy * jacobian[parameters + column];
            final var y = yx * jacobian[column] + yy * jacobian[parameters + column];
            for (var row = 0; row < parameters; row++) {
                samplesNoise[row * parameters + column] += jacobian[row] * x + jacobian[parameters + row] * y;
            }
        }
    }

    /**
     * Computes {@code factor N^-1 M N^-1}.
     *
     * @param middle matrix M, stored by rows.
     * @param factor factor by which the result is multiplied.
     * @return an exactly symmetric n x n matrix, or null if N cannot be inverted or the result is not finite.
     */
    private Matrix propagate(final double[] middle, final double factor) {
        final var inverse = invertNormal();
        if (inverse == null) {
            return null;
        }

        try {
            final var product = inverse.multiplyAndReturnNew(toMatrix(middle))
                    .multiplyAndReturnNew(inverse);
            final var result = product.addAndReturnNew(product.transposeAndReturnNew());
            result.multiplyByScalar(HALF * factor);
            return Arrays.stream(result.getBuffer()).allMatch(Double::isFinite) ? result : null;
        } catch (final AlgebraException e) {
            // never happens, because sizes are consistent
            throw new IllegalStateException(e);
        }
    }

    /**
     * Inverts the normal matrix. It is first scaled to a unit diagonal, so that parameters expressed in very
     * different units are not mistaken for undetermined ones.
     *
     * @return the inverse of the normal matrix, or null if it is not finite or is singular.
     */
    private Matrix invertNormal() {
        final var scale = new double[parameters];
        for (var i = 0; i < parameters; i++) {
            final var position = i * parameters + i;
            // not finite or zero when the parameter has no usable information
            scale[i] = 1.0 / Math.sqrt(samplesNormal[position] + constraintsNormal[position]);
        }

        final var scaled = new double[parameters * parameters];
        for (var row = 0; row < parameters; row++) {
            for (var column = 0; column < parameters; column++) {
                final var position = row * parameters + column;
                scaled[position] = scale[row] * (samplesNormal[position] + constraintsNormal[position])
                        * scale[column];
            }
        }
        if (!Arrays.stream(scaled).allMatch(Double::isFinite)) {
            return null;
        }

        try {
            final var decomposer = new SingularValueDecomposer(toMatrix(scaled));
            decomposer.decompose();
            if (decomposer.getReciprocalConditionNumber() < MIN_RECIPROCAL_CONDITION_NUMBER) {
                return null;
            }

            final var inverse = decomposer.solve(Matrix.identity(parameters, parameters));
            for (var row = 0; row < parameters; row++) {
                for (var column = 0; column < parameters; column++) {
                    inverse.setElementAt(row, column, scale[row] * inverse.getElementAt(row, column) * scale[column]);
                }
            }
            return inverse;
        } catch (final AlgebraException e) {
            // the decomposition did not converge
            return null;
        }
    }

    /**
     * Creates a matrix from the values of a square matrix.
     *
     * @param values n x n values stored by rows.
     * @return a new matrix containing the values.
     * @throws AlgebraException never, because the number of parameters is positive.
     */
    private Matrix toMatrix(final double[] values) throws AlgebraException {
        final var result = new Matrix(parameters, parameters);
        for (var row = 0; row < parameters; row++) {
            for (var column = 0; column < parameters; column++) {
                result.setElementAt(row, column, values[row * parameters + column]);
            }
        }
        return result;
    }

    /**
     * Indicates whether a sample covariance can be used.
     *
     * @param covariance covariance of a sample, which can be null.
     * @return true if it is a finite 2 x 2 matrix, false otherwise.
     */
    private static boolean isValidSampleCovariance(final Matrix covariance) {
        return covariance != null && covariance.getRows() == COORDINATES && covariance.getColumns() == COORDINATES
                && Arrays.stream(covariance.getBuffer()).allMatch(Double::isFinite);
    }
}
