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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.Accuracy3D;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests {@link CovarianceAccuracy}.
 */
class CovarianceAccuracyTest {

    /** Size of the covariance of a position. */
    private static final int SIZE = 3;

    /** Confidence used by the tests. */
    private static final double CONFIDENCE = 0.95;

    /** Standard deviation factor of a 3D ellipsoid at the confidence used by the tests. */
    private static final double FACTOR = 2.795483482915108;

    /** Maximum confidence. */
    private static final double FULL_CONFIDENCE = 1.0;

    /** Negative confidence. */
    private static final double NEGATIVE_CONFIDENCE = -0.1;

    /** Confidence above the maximum one. */
    private static final double EXCESSIVE_CONFIDENCE = 1.1;

    /** Relative error of the scale used by the tests. */
    private static final double SCALE_ERROR = 0.01;

    /** Tolerance of the comparisons. */
    private static final double TOLERANCE = 1e-9;

    /** Smallest variance of the test covariances. */
    private static final double SMALL_VARIANCE = 1e-4;

    /** Middle variance of the test covariances. */
    private static final double MEDIUM_VARIANCE = 4e-4;

    /** Largest variance of the test covariances. */
    private static final double LARGE_VARIANCE = 9e-4;

    /** Negative variance caused by rounding errors. */
    private static final double ROUNDING_VARIANCE = -1e-20;

    /** Size of a covariance having parameters before and after the ones being read. */
    private static final int LARGE_SIZE = 5;

    /** First parameter read from the large covariance. */
    private static final int START = 1;

    /** Coordinates of the test position. */
    private static final double[] COORDINATES = {1.0, -2.0, 3.0};

    /**
     * Checks that valid errors are accepted.
     *
     * @param error relative error of the scale.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, SCALE_ERROR, 2.0})
    void checkRelativeScaleError_whenFiniteAndNotNegative_doesNotThrow(final double error) {
        assertDoesNotThrow(() -> CovarianceAccuracy.checkRelativeScaleError(error));
    }

    /**
     * Checks that invalid errors are rejected.
     *
     * @param error relative error of the scale.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-SCALE_ERROR, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void checkRelativeScaleError_whenInvalid_throwsIllegalArgumentException(final double error) {
        assertThrows(IllegalArgumentException.class, () -> CovarianceAccuracy.checkRelativeScaleError(error));
    }

    /**
     * Checks the ellipsoid of a correlated covariance.
     *
     * @throws WrongSizeException             never.
     * @throws InvalidRotationMatrixException never.
     */
    @Test
    void accuracy_whenCorrelatedCovariance_returnsExpectedEllipsoid()
            throws WrongSizeException, InvalidRotationMatrixException {
        // eigenvalues are 1e-4, 4e-4 and 9e-4, with the largest two mixed in the x-y plane
        final var mean = (MEDIUM_VARIANCE + LARGE_VARIANCE) / 2.0;
        final var halfDifference = (LARGE_VARIANCE - MEDIUM_VARIANCE) / 2.0;
        final var covariance = diagonal(mean, mean, SMALL_VARIANCE);
        covariance.setElementAt(0, 1, halfDifference);
        covariance.setElementAt(1, 0, halfDifference);

        final var accuracy = CovarianceAccuracy.accuracy(covariance, CONFIDENCE, 0.0, null);

        assertNotNull(accuracy);
        assertEquals(CONFIDENCE, accuracy.getConfidence(), 0.0);
        assertEquals(covariance, accuracy.getCovarianceMatrix());
        assertSemiAxes(accuracy, SMALL_VARIANCE, MEDIUM_VARIANCE, LARGE_VARIANCE);
    }

    /**
     * Checks that a zero covariance gives an ellipsoid with semi-axes of length zero.
     *
     * @throws WrongSizeException             never.
     * @throws InvalidRotationMatrixException never.
     */
    @Test
    void accuracy_whenZeroCovariance_returnsZeroSemiAxes()
            throws WrongSizeException, InvalidRotationMatrixException {
        final var accuracy = CovarianceAccuracy.accuracy(diagonal(0.0, 0.0, 0.0), CONFIDENCE, 0.0, null);

        assertNotNull(accuracy);
        assertSemiAxes(accuracy, 0.0, 0.0, 0.0);
    }

    /**
     * Checks that a covariance of rank 1 gives two semi-axes of length zero.
     *
     * @throws WrongSizeException             never.
     * @throws InvalidRotationMatrixException never.
     */
    @Test
    void accuracy_whenRankOneCovariance_returnsTwoZeroSemiAxes()
            throws WrongSizeException, InvalidRotationMatrixException {
        final var accuracy = CovarianceAccuracy.accuracy(
                diagonal(0.0, MEDIUM_VARIANCE, 0.0), CONFIDENCE, 0.0, null);

        assertNotNull(accuracy);
        assertSemiAxes(accuracy, 0.0, 0.0, MEDIUM_VARIANCE);
    }

    /**
     * Checks that a covariance of rank 2 gives one semi-axis of length zero.
     *
     * @throws WrongSizeException             never.
     * @throws InvalidRotationMatrixException never.
     */
    @Test
    void accuracy_whenRankTwoCovariance_returnsOneZeroSemiAxis()
            throws WrongSizeException, InvalidRotationMatrixException {
        final var accuracy = CovarianceAccuracy.accuracy(
                diagonal(LARGE_VARIANCE, 0.0, SMALL_VARIANCE), CONFIDENCE, 0.0, null);

        assertNotNull(accuracy);
        assertSemiAxes(accuracy, 0.0, SMALL_VARIANCE, LARGE_VARIANCE);
    }

    /**
     * Checks that the maximum confidence gives an infinite ellipsoid.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void accuracy_whenFullConfidence_returnsInfiniteAccuracy() throws WrongSizeException {
        final var accuracy = CovarianceAccuracy.accuracy(
                diagonal(SMALL_VARIANCE, MEDIUM_VARIANCE, LARGE_VARIANCE), FULL_CONFIDENCE, 0.0, null);

        assertNotNull(accuracy);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getSmallestAccuracy(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY, accuracy.getLargestAccuracy(), 0.0);
    }

    /**
     * Checks that an invalid confidence is rejected even without covariance.
     *
     * @param confidence invalid confidence.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, NEGATIVE_CONFIDENCE, EXCESSIVE_CONFIDENCE, Double.NaN})
    void accuracy_whenInvalidConfidence_throwsIllegalArgumentException(final double confidence) {
        assertThrows(IllegalArgumentException.class,
                () -> CovarianceAccuracy.accuracy(null, confidence, 0.0, null));
    }

    /**
     * Checks that an invalid scale error is rejected even without covariance.
     *
     * @param error invalid relative error of the scale.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-SCALE_ERROR, Double.NaN, Double.POSITIVE_INFINITY})
    void accuracy_whenInvalidScaleError_throwsIllegalArgumentException(final double error) {
        assertThrows(IllegalArgumentException.class,
                () -> CovarianceAccuracy.accuracy(null, CONFIDENCE, error, null));
    }

    /**
     * Checks that there is no accuracy without covariance.
     */
    @Test
    void accuracy_whenNoCovariance_returnsNull() {
        assertNull(CovarianceAccuracy.accuracy(null, CONFIDENCE, SCALE_ERROR, new InhomogeneousPoint3D()));
    }

    /**
     * Checks that there is no accuracy when the covariance has elements that are not finite.
     *
     * @param value value that is not finite.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY})
    void accuracy_whenCovarianceNotFinite_returnsNull(final double value) throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, value, LARGE_VARIANCE);

        assertNull(CovarianceAccuracy.accuracy(covariance, CONFIDENCE, 0.0, null));
    }

    /**
     * Checks that the coordinates are not needed without scale error.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void accuracy_whenPositionAtInfinityWithoutScaleError_returnsAccuracy() throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, MEDIUM_VARIANCE, LARGE_VARIANCE);

        final var accuracy = CovarianceAccuracy.accuracy(covariance, CONFIDENCE, 0.0, pointAtInfinity());

        assertNotNull(accuracy);
        assertEquals(covariance, accuracy.getCovarianceMatrix());
    }

    /**
     * Checks that there is no accuracy with a scale error and no position.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void accuracy_whenNoPositionWithScaleError_returnsNull() throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, MEDIUM_VARIANCE, LARGE_VARIANCE);

        assertNull(CovarianceAccuracy.accuracy(covariance, CONFIDENCE, SCALE_ERROR, null));
    }

    /**
     * Checks that there is no accuracy with a scale error and a position at infinity.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void accuracy_whenPositionAtInfinityWithScaleError_returnsNull() throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, MEDIUM_VARIANCE, LARGE_VARIANCE);

        assertNull(CovarianceAccuracy.accuracy(covariance, CONFIDENCE, SCALE_ERROR, pointAtInfinity()));
    }

    /**
     * Checks that the scale error adds the outer product of the scaled coordinates to the covariance.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void accuracy_whenScaleError_addsOuterProductOfScaledCoordinates() throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, MEDIUM_VARIANCE, LARGE_VARIANCE);
        final var position = new InhomogeneousPoint3D(COORDINATES[0], COORDINATES[1], COORDINATES[2]);

        final var accuracy = CovarianceAccuracy.accuracy(covariance, CONFIDENCE, SCALE_ERROR, position);

        assertNotNull(accuracy);
        final var result = accuracy.getCovarianceMatrix();
        for (var row = 0; row < SIZE; row++) {
            for (var column = 0; column < SIZE; column++) {
                final var expected = covariance.getElementAt(row, column)
                        + SCALE_ERROR * SCALE_ERROR * COORDINATES[row] * COORDINATES[column];
                assertEquals(expected, result.getElementAt(row, column), TOLERANCE);
            }
        }
    }

    /**
     * Checks that the provided covariance is neither modified nor shared with the result.
     *
     * @param error relative error of the scale.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, SCALE_ERROR})
    void accuracy_whenCalled_doesNotModifyNorShareCovariance(final double error) throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, MEDIUM_VARIANCE, LARGE_VARIANCE);
        final var original = new Matrix(covariance);
        final var position = new InhomogeneousPoint3D(COORDINATES[0], COORDINATES[1], COORDINATES[2]);

        final var accuracy = CovarianceAccuracy.accuracy(covariance, CONFIDENCE, error, position);

        assertNotNull(accuracy);
        assertNotSame(covariance, accuracy.getCovarianceMatrix());
        assertEquals(original, covariance);
    }

    /**
     * Checks that the standard deviations are the square roots of the requested part of the diagonal.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void standardDeviations_whenDiagonalRange_returnsSquareRoots() throws WrongSizeException {
        final var covariance = new Matrix(LARGE_SIZE, LARGE_SIZE);
        covariance.setElementAt(START, START, SMALL_VARIANCE);
        covariance.setElementAt(START + 1, START + 1, MEDIUM_VARIANCE);
        covariance.setElementAt(START + 2, START + 2, LARGE_VARIANCE);
        // elements outside the range are ignored
        covariance.setElementAt(0, 0, Double.NaN);
        covariance.setElementAt(LARGE_SIZE - 1, LARGE_SIZE - 1, Double.NaN);

        final var result = CovarianceAccuracy.standardDeviations(covariance, START, SIZE);

        assertArrayEquals(new double[]{
                Math.sqrt(SMALL_VARIANCE), Math.sqrt(MEDIUM_VARIANCE), Math.sqrt(LARGE_VARIANCE)}, result, TOLERANCE);
    }

    /**
     * Checks that a negative variance caused by rounding gives a standard deviation of zero.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void standardDeviations_whenNegativeVariance_returnsZero() throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, ROUNDING_VARIANCE, LARGE_VARIANCE);

        final var result = CovarianceAccuracy.standardDeviations(covariance, 0, SIZE);

        assertNotNull(result);
        assertEquals(0.0, result[1], 0.0);
    }

    /**
     * Checks that there are no standard deviations when a variance is not finite.
     *
     * @param value value that is not finite.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void standardDeviations_whenVarianceNotFinite_returnsNull(final double value) throws WrongSizeException {
        final var covariance = diagonal(SMALL_VARIANCE, value, LARGE_VARIANCE);

        assertNull(CovarianceAccuracy.standardDeviations(covariance, 0, SIZE));
    }

    /**
     * Creates a diagonal covariance of a position.
     *
     * @param x variance of the x coordinate.
     * @param y variance of the y coordinate.
     * @param z variance of the z coordinate.
     * @return covariance.
     * @throws WrongSizeException never.
     */
    private static Matrix diagonal(final double x, final double y, final double z) throws WrongSizeException {
        final var result = new Matrix(SIZE, SIZE);
        result.setElementAt(0, 0, x);
        result.setElementAt(1, 1, y);
        result.setElementAt(2, 2, z);
        return result;
    }

    /**
     * Creates a point at infinity.
     *
     * @return point at infinity.
     */
    private static Point3D pointAtInfinity() {
        return new HomogeneousPoint3D(COORDINATES[0], COORDINATES[1], COORDINATES[2], 0.0);
    }

    /**
     * Checks the semi-axes of the ellipsoid of an accuracy.
     *
     * @param accuracy  accuracy to be checked.
     * @param variances expected eigenvalues of the covariance, from smallest to largest.
     * @throws InvalidRotationMatrixException never.
     */
    private static void assertSemiAxes(final Accuracy3D accuracy, final double... variances)
            throws InvalidRotationMatrixException {
        final var lengths = accuracy.toEllipsoid().getSemiAxesLengths().clone();
        Arrays.sort(lengths);
        final var expected = Arrays.stream(variances).map(variance -> FACTOR * Math.sqrt(variance)).toArray();

        assertArrayEquals(expected, lengths, TOLERANCE);
    }
}
