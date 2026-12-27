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
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link NoisePropagation}.
 */
class NoisePropagationTest {

    /**
     * Number of parameters of the estimated problems.
     */
    private static final int PARAMETERS = 2;

    /**
     * Times at which the samples of the linear problem are taken.
     */
    private static final double[] TIMES = {0.0, 1.0, 2.0, 3.0};

    /**
     * Variance of the coordinates of the samples.
     */
    private static final double VARIANCE = 0.25;

    /**
     * Weight of the constraint.
     */
    private static final double WEIGHT = 2.0;

    /**
     * Factor between the units of the parameters in the badly scaled problem.
     */
    private static final double UNITS = 1e8;

    /**
     * Residual of the horizontal coordinate of each sample.
     */
    private static final double RESIDUAL_X = 3.0;

    /**
     * Residual of the vertical coordinate of each sample.
     */
    private static final double RESIDUAL_Y = 4.0;

    /**
     * Sum of squared residuals of one sample.
     */
    private static final double SQUARED_RESIDUAL = 25.0;

    /**
     * Allowed error.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Element (0, 0) of the inverse of the normal matrix of the linear problem.
     */
    private static final double INVERSE_FIRST = 14.0 / 40.0;

    /**
     * Elements outside the diagonal of the inverse of the normal matrix of the linear problem.
     */
    private static final double INVERSE_OFF_DIAGONAL = -6.0 / 40.0;

    /**
     * Element (1, 1) of the inverse of the normal matrix of the linear problem.
     */
    private static final double INVERSE_SECOND = 4.0 / 40.0;

    /**
     * Fraction of the isotropic noise when only one of the two coordinates of each sample has noise.
     */
    private static final double ONE_COORDINATE_FRACTION = 0.5;

    /**
     * A line {@code y = a + b t} sampled at known times in both coordinates has the covariance of a linear least
     * squares fit divided by the two coordinates.
     *
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @Test
    void covariance_whenLinearProblem_returnsKnownCovariance() throws AlgebraException {
        final var propagation = createLinearProblem(1.0, createIsotropicCovariance(VARIANCE));

        // N = 2 [[4, 6], [6, 14]], whose inverse is [[14, -6], [-6, 4]] / 40
        assertCovariance(propagation.covariance(VARIANCE), VARIANCE * INVERSE_FIRST, VARIANCE * INVERSE_OFF_DIAGONAL,
                VARIANCE * INVERSE_SECOND, ABSOLUTE_ERROR);
    }

    /**
     * Sample covariances which only have noise on the horizontal coordinate give half the covariance of the isotropic
     * noise, because both coordinates have the same derivatives.
     *
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @Test
    void covarianceFromSamples_whenAnisotropicCovariances_propagatesThem() throws AlgebraException {
        final var sampleCovariance = new Matrix(PARAMETERS, PARAMETERS);
        sampleCovariance.setElementAt(0, 0, VARIANCE);
        final var propagation = createLinearProblem(1.0, sampleCovariance);

        // half of the noise sum J' S J of the isotropic case
        final var variance = ONE_COORDINATE_FRACTION * VARIANCE;
        assertCovariance(propagation.covarianceFromSamples(), variance * INVERSE_FIRST,
                variance * INVERSE_OFF_DIAGONAL, variance * INVERSE_SECOND, ABSOLUTE_ERROR);
    }

    /**
     * Sample covariances equal to the variance times the identity give the same result as that variance.
     *
     * @param units factor between the units of both parameters.
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @ParameterizedTest
    @ValueSource(doubles = {1.0, UNITS})
    void covarianceFromSamples_whenIsotropicCovariances_equalsCovarianceOfVariance(final double units)
            throws AlgebraException {
        final var propagation = createLinearProblem(units, createIsotropicCovariance(VARIANCE));

        final var expected = propagation.covariance(VARIANCE);
        final var result = propagation.covarianceFromSamples();

        assertTrue(propagation.isDetermined());
        assertNotNull(expected);
        assertNotNull(result);
        assertTrue(result.equals(expected, ABSOLUTE_ERROR));
    }

    /**
     * Parameters expressed in very different units are still determined, and their covariance is expressed in those
     * units.
     *
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @Test
    void covariance_whenParametersHaveVeryDifferentUnits_returnsScaledCovariance() throws AlgebraException {
        final var propagation = createLinearProblem(UNITS, createIsotropicCovariance(VARIANCE));

        final var result = propagation.covariance(VARIANCE);

        assertNotNull(result);
        assertEquals(VARIANCE * INVERSE_FIRST, result.getElementAt(0, 0), ABSOLUTE_ERROR);
        assertEquals(VARIANCE * INVERSE_OFF_DIAGONAL, result.getElementAt(0, 1) * UNITS, ABSOLUTE_ERROR);
        assertEquals(VARIANCE * INVERSE_SECOND, result.getElementAt(1, 1) * UNITS * UNITS, ABSOLUTE_ERROR);
        assertEquals(result.getElementAt(0, 1), result.getElementAt(1, 0), 0.0);
    }

    /**
     * A constraint lowers the covariance of the constrained parameter, and has no noise of its own.
     *
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @Test
    void addConstraint_whenConstraintAdded_lowersCovariance() throws AlgebraException {
        final var propagation = createIdentityProblem(createIsotropicCovariance(VARIANCE));
        final var degreesOfFreedom = propagation.getDegreesOfFreedom();

        propagation.addConstraint(new double[]{1.0, 0.0}, WEIGHT);

        // N = diag(1 + weight, 1), and sum J' J over samples is the identity
        final var constrained = VARIANCE / ((1.0 + WEIGHT) * (1.0 + WEIGHT));
        assertCovariance(propagation.covariance(VARIANCE), constrained, 0.0, VARIANCE, ABSOLUTE_ERROR);
        assertCovariance(propagation.covarianceFromSamples(), constrained, 0.0, VARIANCE, ABSOLUTE_ERROR);
        assertEquals(degreesOfFreedom, propagation.getDegreesOfFreedom());
    }

    /**
     * A constraint determines a parameter which samples do not depend on.
     */
    @Test
    void isDetermined_whenConstraintDeterminesRemainingParameter_returnsTrue() {
        final var propagation = new NoisePropagation(PARAMETERS);
        propagation.addSample(new double[]{1.0, 0.0, 1.0, 0.0}, 0.0, 0.0, null);
        assertFalse(propagation.isDetermined());

        propagation.addConstraint(new double[]{0.0, 1.0}, WEIGHT);

        assertTrue(propagation.isDetermined());
    }

    /**
     * Residuals of all samples are accumulated, and degrees of freedom are two per sample minus the parameters.
     */
    @Test
    void addSample_whenSeveralSamples_accumulatesResidualsAndDegreesOfFreedom() {
        final var propagation = new NoisePropagation(PARAMETERS);
        assertEquals(0.0, propagation.getSumOfSquares(), 0.0);
        assertEquals(-PARAMETERS, propagation.getDegreesOfFreedom());

        for (var i = 0; i < TIMES.length; i++) {
            propagation.addSample(new double[]{1.0, 0.0, 0.0, 1.0}, RESIDUAL_X, RESIDUAL_Y, null);
        }

        assertEquals(TIMES.length * SQUARED_RESIDUAL, propagation.getSumOfSquares(), ABSOLUTE_ERROR);
        assertEquals(PARAMETERS * TIMES.length - PARAMETERS, propagation.getDegreesOfFreedom());
    }

    /**
     * Samples which only depend on the sum of both parameters give no covariance.
     *
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @Test
    void covariance_whenNormalMatrixIsSingular_returnsNull() throws AlgebraException {
        final var propagation = new NoisePropagation(PARAMETERS);
        propagation.addSample(new double[]{1.0, 1.0, 1.0, 1.0}, 0.0, 0.0, createIsotropicCovariance(VARIANCE));

        assertFalse(propagation.isDetermined());
        assertNull(propagation.covariance(VARIANCE));
        assertNull(propagation.covarianceFromSamples());
    }

    /**
     * A parameter which no sample depends on gives no covariance.
     */
    @Test
    void covariance_whenParameterHasNoInformation_returnsNull() {
        final var propagation = new NoisePropagation(PARAMETERS);
        propagation.addSample(new double[]{1.0, 0.0, 1.0, 0.0}, 0.0, 0.0, null);

        assertFalse(propagation.isDetermined());
        assertNull(propagation.covariance(VARIANCE));
    }

    /**
     * Derivatives which are not finite give no covariance.
     *
     * @param derivative non-finite derivative.
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY})
    void covariance_whenDerivativesAreNotFinite_returnsNull(final double derivative) throws AlgebraException {
        final var propagation = createIdentityProblem(createIsotropicCovariance(VARIANCE));
        propagation.addSample(new double[]{derivative, 0.0, 0.0, 1.0}, 0.0, 0.0,
                createIsotropicCovariance(VARIANCE));

        assertFalse(propagation.isDetermined());
        assertNull(propagation.covariance(VARIANCE));
        assertNull(propagation.covarianceFromSamples());
    }

    /**
     * A variance which is negative or not finite gives no covariance.
     *
     * @param variance invalid variance.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-VARIANCE, Double.NaN, Double.POSITIVE_INFINITY})
    void covariance_whenVarianceIsInvalid_returnsNull(final double variance) {
        final var propagation = createIdentityProblem(null);

        assertNull(propagation.covariance(variance));
    }

    /**
     * A result which overflows gives no covariance.
     */
    @Test
    void covariance_whenResultIsNotFinite_returnsNull() {
        final var propagation = new NoisePropagation(PARAMETERS);
        final var derivative = 1.0 / UNITS;
        propagation.addSample(new double[]{derivative, 0.0, 0.0, derivative}, 0.0, 0.0, null);

        assertNull(propagation.covariance(Double.MAX_VALUE));
    }

    /**
     * Sample covariances are available before adding any sample and while all of them are finite 2 x 2 matrices.
     *
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @Test
    void isSampleCovarianceAvailable_whenAllSamplesHaveCovariance_returnsTrue() throws AlgebraException {
        assertTrue(new NoisePropagation(PARAMETERS).isSampleCovarianceAvailable());

        assertTrue(createIdentityProblem(createIsotropicCovariance(VARIANCE)).isSampleCovarianceAvailable());
    }

    /**
     * One missing, wrongly sized or non-finite sample covariance makes sample covariances not available, even if
     * later samples have one, while the variance can still be used.
     *
     * @param sampleCovariance unusable covariance.
     * @throws AlgebraException if the covariance of samples cannot be created.
     */
    @ParameterizedTest
    @MethodSource("unusableCovariances")
    void isSampleCovarianceAvailable_whenOneSampleHasNoUsableCovariance_returnsFalse(final Matrix sampleCovariance)
            throws AlgebraException {
        final var propagation = createIdentityProblem(sampleCovariance);

        propagation.addSample(new double[]{1.0, 0.0, 0.0, 1.0}, 0.0, 0.0, createIsotropicCovariance(VARIANCE));

        assertFalse(propagation.isSampleCovarianceAvailable());
        assertNull(propagation.covarianceFromSamples());
        assertNotNull(propagation.covariance(VARIANCE));
    }

    /**
     * Gets covariances of samples which cannot be used.
     *
     * @return a missing covariance, covariances of wrong sizes and non-finite ones.
     * @throws AlgebraException if a matrix cannot be created.
     */
    private static Stream<Matrix> unusableCovariances() throws AlgebraException {
        return Stream.of(null, new Matrix(1, PARAMETERS), new Matrix(PARAMETERS, 1),
                createIsotropicCovariance(Double.NaN), createIsotropicCovariance(Double.POSITIVE_INFINITY));
    }

    /**
     * Creates a covariance whose coordinates are independent and have the same variance.
     *
     * @param variance variance of each coordinate.
     * @return 2 x 2 covariance.
     * @throws AlgebraException if the matrix cannot be created.
     */
    private static Matrix createIsotropicCovariance(final double variance) throws AlgebraException {
        final var result = new Matrix(PARAMETERS, PARAMETERS);
        result.setElementAt(0, 0, variance);
        result.setElementAt(1, 1, variance);
        return result;
    }

    /**
     * Creates the problem of fitting a line {@code a + b t} to samples whose two coordinates have the same
     * derivatives.
     *
     * @param units            factor by which the derivatives respect to the slope are multiplied.
     * @param sampleCovariance covariance of all samples.
     * @return the problem.
     */
    private static NoisePropagation createLinearProblem(final double units, final Matrix sampleCovariance) {
        final var result = new NoisePropagation(PARAMETERS);
        for (final var time : TIMES) {
            result.addSample(new double[]{1.0, units * time, 1.0, units * time}, 0.0, 0.0, sampleCovariance);
        }
        return result;
    }

    /**
     * Creates a problem with one sample whose normal matrix is the identity.
     *
     * @param sampleCovariance covariance of the sample, which can be null.
     * @return the problem.
     */
    private static NoisePropagation createIdentityProblem(final Matrix sampleCovariance) {
        final var result = new NoisePropagation(PARAMETERS);
        result.addSample(new double[]{1.0, 0.0, 0.0, 1.0}, 0.0, 0.0, sampleCovariance);
        return result;
    }

    /**
     * Checks a 2 x 2 covariance, which must be exactly symmetric.
     *
     * @param covariance covariance to check.
     * @param first      expected variance of the first parameter.
     * @param cross      expected covariance of both parameters.
     * @param second     expected variance of the second parameter.
     * @param error      allowed error.
     */
    private static void assertCovariance(final Matrix covariance, final double first, final double cross,
                                         final double second, final double error) {
        assertNotNull(covariance);
        assertEquals(PARAMETERS, covariance.getRows());
        assertEquals(PARAMETERS, covariance.getColumns());
        assertEquals(first, covariance.getElementAt(0, 0), error);
        assertEquals(cross, covariance.getElementAt(0, 1), error);
        assertEquals(covariance.getElementAt(0, 1), covariance.getElementAt(1, 0), 0.0);
        assertEquals(second, covariance.getElementAt(1, 1), error);
    }
}
