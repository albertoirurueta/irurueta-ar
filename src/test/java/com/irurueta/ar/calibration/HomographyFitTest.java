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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link HomographyFit}.
 */
class HomographyFitTest {

    /**
     * Elements of the true homography, in row order, mapping a pattern in meters to pixels.
     */
    private static final double[] TRUE_ELEMENTS = {700.0, 40.0, 210.0, -30.0, 680.0, 130.0, 0.15, -0.2, 1.0};

    /**
     * Elements of the initial guess, in row order, with an arbitrary scale.
     */
    private static final double[] INITIAL_ELEMENTS = {1430.0, 70.0, 428.0, -54.0, 1340.0, 268.0, 0.34, -0.36, 2.0};

    /**
     * Number of rows and columns of a homography.
     */
    private static final int SIZE = 3;

    /**
     * Number of elements of a homography.
     */
    private static final int ELEMENTS = 9;

    /**
     * Number of free parameters of a homography.
     */
    private static final int PARAMETERS = 8;

    /**
     * Number of points along each side of the pattern.
     */
    private static final int GRID = 5;

    /**
     * Distance between consecutive points of the pattern, in meters.
     */
    private static final double SPACING = 0.08;

    /**
     * Number of Gauss-Newton iterations.
     */
    private static final int ITERATIONS = 10;

    /**
     * Standard deviation of the noise of the markers, in pixels.
     */
    private static final double NOISE_STD = 0.5;

    /**
     * Seed of the noise.
     */
    private static final long SEED = 7L;

    /**
     * Number of repetitions used to measure the spread of the elements.
     */
    private static final int REPETITIONS = 1000;

    /**
     * Minimum ratio between predicted and observed standard deviations.
     */
    private static final double MIN_RATIO = 0.9;

    /**
     * Maximum ratio between predicted and observed standard deviations.
     */
    private static final double MAX_RATIO = 1.1;

    /**
     * Tolerance of exact results.
     */
    private static final double ABSOLUTE_ERROR = 1e-8;

    /**
     * Index of a point being modified or excluded.
     */
    private static final int OUTLIER = 3;

    /**
     * Exact correspondences give back the homography, with its last element equal to 1.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenExactPoints_returnsSameHomography() throws Exception {
        final var ideal = idealPoints();
        final var markers = markers(ideal, 0.0, new Random(SEED));

        final var result = HomographyFit.fit(homography(INITIAL_ELEMENTS), ideal, markers, null, ITERATIONS);

        assertNotNull(result);
        final var t = result.getHomography().asMatrix();
        for (var i = 0; i < ELEMENTS; i++) {
            assertEquals(TRUE_ELEMENTS[i], t.getElementAt(i / SIZE, i % SIZE), ABSOLUTE_ERROR);
        }
        assertEquals(0.0, result.getSumOfSquares(), ABSOLUTE_ERROR);
        assertEquals(2 * ideal.size() - PARAMETERS, result.getDegreesOfFreedom());
    }

    /**
     * The covariance is a symmetric 9 x 9 matrix with zeros for the last element.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void getUnscaledCovariance_whenFitted_isSymmetricWithZerosForLastElement() throws Exception {
        final var ideal = idealPoints();
        final var markers = markers(ideal, NOISE_STD, new Random(SEED));

        final var result = HomographyFit.fit(homography(INITIAL_ELEMENTS), ideal, markers, null, ITERATIONS);

        assertNotNull(result);
        final var covariance = result.getUnscaledCovariance();
        assertEquals(ELEMENTS, covariance.getRows());
        assertEquals(ELEMENTS, covariance.getColumns());
        for (var i = 0; i < ELEMENTS; i++) {
            assertEquals(0.0, covariance.getElementAt(i, PARAMETERS), 0.0);
            assertEquals(0.0, covariance.getElementAt(PARAMETERS, i), 0.0);
            for (var j = 0; j < ELEMENTS; j++) {
                assertEquals(covariance.getElementAt(i, j), covariance.getElementAt(j, i), 0.0);
            }
        }
    }

    /**
     * With noisy points the fit has a lower sum of squares than the initial homography.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenNoisyPoints_lowersSumOfSquares() throws Exception {
        final var ideal = idealPoints();
        final var markers = markers(ideal, NOISE_STD, new Random(SEED));
        final var initial = homography(INITIAL_ELEMENTS);

        final var start = HomographyFit.fit(initial, ideal, markers, null, 0);
        final var result = HomographyFit.fit(initial, ideal, markers, null, ITERATIONS);

        assertNotNull(start);
        assertNotNull(result);
        assertTrue(result.getSumOfSquares() < start.getSumOfSquares());
    }

    /**
     * The unscaled covariance times the noise variance matches the spread of the elements.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void getUnscaledCovariance_whenRepeatedNoise_matchesSpreadOfElements() throws Exception {
        final var ideal = idealPoints();
        final var random = new Random(SEED);
        final var initial = homography(TRUE_ELEMENTS);
        final var sum = new double[PARAMETERS];
        final var sumOfSquared = new double[PARAMETERS];
        final var predicted = new double[PARAMETERS];

        for (var r = 0; r < REPETITIONS; r++) {
            final var result = HomographyFit.fit(initial, ideal, markers(ideal, NOISE_STD, random), null,
                    ITERATIONS);
            assertNotNull(result);
            final var t = result.getHomography().asMatrix();
            for (var i = 0; i < PARAMETERS; i++) {
                final var value = t.getElementAt(i / SIZE, i % SIZE);
                sum[i] += value;
                sumOfSquared[i] += value * value;
                predicted[i] += result.getUnscaledCovariance().getElementAt(i, i) * NOISE_STD * NOISE_STD;
            }
        }

        for (var i = 0; i < PARAMETERS; i++) {
            final var mean = sum[i] / REPETITIONS;
            final var observed = Math.sqrt(sumOfSquared[i] / REPETITIONS - mean * mean);
            final var ratio = Math.sqrt(predicted[i] / REPETITIONS) / observed;
            assertTrue(ratio > MIN_RATIO && ratio < MAX_RATIO, "element " + i + " ratio " + ratio);
        }
    }

    /**
     * Correspondences which are not selected do not change the result.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenPointsNotUsed_ignoresThem() throws Exception {
        final var ideal = idealPoints();
        final var markers = markers(ideal, NOISE_STD, new Random(SEED));
        final var used = new BitSet();
        used.set(0, ideal.size());
        used.clear(OUTLIER);
        final var reducedIdeal = new ArrayList<>(ideal);
        reducedIdeal.remove(OUTLIER);
        final var reducedMarkers = new ArrayList<>(markers);
        reducedMarkers.remove(OUTLIER);
        markers.set(OUTLIER, new InhomogeneousPoint2D(0.0, 0.0));

        final var result = HomographyFit.fit(homography(INITIAL_ELEMENTS), ideal, markers, used, ITERATIONS);
        final var expected = HomographyFit.fit(homography(INITIAL_ELEMENTS), reducedIdeal, reducedMarkers, null,
                ITERATIONS);

        assertSameFit(expected, result);
    }

    /**
     * Correspondences having a point which is not finite do not change the result.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenPointNotFinite_ignoresIt() throws Exception {
        final var ideal = idealPoints();
        final var markers = markers(ideal, NOISE_STD, new Random(SEED));
        final var reducedIdeal = new ArrayList<>(ideal);
        reducedIdeal.remove(OUTLIER);
        final var reducedMarkers = new ArrayList<>(markers);
        reducedMarkers.remove(OUTLIER);
        markers.set(OUTLIER, new InhomogeneousPoint2D(Double.NaN, 0.0));

        final var result = HomographyFit.fit(homography(INITIAL_ELEMENTS), ideal, markers, null, ITERATIONS);
        final var expected = HomographyFit.fit(homography(INITIAL_ELEMENTS), reducedIdeal, reducedMarkers, null,
                ITERATIONS);

        assertSameFit(expected, result);
    }

    /**
     * Fewer than 4 used points give no fit.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenFewerThanFourPoints_returnsNull() throws Exception {
        final var ideal = idealPoints();
        final var used = new BitSet();
        used.set(0);
        used.set(1);
        used.set(GRID);

        assertNull(HomographyFit.fit(homography(INITIAL_ELEMENTS), ideal, markers(ideal, 0.0, new Random(SEED)),
                used, ITERATIONS));
    }

    /**
     * Collinear points do not determine a homography.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenCollinearPoints_returnsNull() throws Exception {
        final var ideal = idealPoints();
        final var used = new BitSet();
        used.set(0, GRID);

        assertNull(HomographyFit.fit(homography(INITIAL_ELEMENTS), ideal, markers(ideal, 0.0, new Random(SEED)),
                used, ITERATIONS));
    }

    /**
     * An initial homography whose last element is zero gives no fit.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenLastElementOfInitialIsZero_returnsNull() throws Exception {
        final var ideal = idealPoints();
        final var elements = INITIAL_ELEMENTS.clone();
        elements[PARAMETERS] = 0.0;

        assertNull(HomographyFit.fit(homography(elements), ideal, markers(ideal, 0.0, new Random(SEED)), null,
                ITERATIONS));
    }

    /**
     * Huge markers, whose residuals overflow, give no fit.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenResultNotFinite_returnsNull() throws Exception {
        final var ideal = idealPoints();
        final var markers = markers(ideal, 0.0, new Random(SEED));
        markers.set(OUTLIER, new InhomogeneousPoint2D(Double.MAX_VALUE, Double.MAX_VALUE));

        assertNull(HomographyFit.fit(homography(INITIAL_ELEMENTS), ideal, markers, null, ITERATIONS));
    }

    /**
     * Lists of points of different sizes are rejected.
     *
     * @throws Exception if the test cannot be set up.
     */
    @Test
    void fit_whenDifferentSizes_throwsIllegalArgumentException() throws Exception {
        final var ideal = idealPoints();
        final var initial = homography(INITIAL_ELEMENTS);
        final var markers = List.<Point2D>of();

        assertThrows(IllegalArgumentException.class,
                () -> HomographyFit.fit(initial, ideal, markers, null, ITERATIONS));
    }

    /**
     * Checks that two fits are equal.
     *
     * @param expected expected fit.
     * @param result   obtained fit.
     */
    private static void assertSameFit(final HomographyFit expected, final HomographyFit result) {
        assertNotNull(expected);
        assertNotNull(result);
        assertEquals(expected.getHomography().asMatrix(), result.getHomography().asMatrix());
        assertEquals(expected.getUnscaledCovariance(), result.getUnscaledCovariance());
        assertEquals(expected.getSumOfSquares(), result.getSumOfSquares(), 0.0);
        assertEquals(expected.getDegreesOfFreedom(), result.getDegreesOfFreedom());
    }

    /**
     * Creates a homography keeping the scale of its elements.
     *
     * @param elements elements in row order.
     * @return the homography.
     * @throws WrongSizeException never happens.
     */
    private static ProjectiveTransformation2D homography(final double[] elements) throws WrongSizeException {
        final var matrix = new Matrix(SIZE, SIZE);
        for (var i = 0; i < ELEMENTS; i++) {
            matrix.setElementAt(i / SIZE, i % SIZE, elements[i]);
        }
        final var result = new ProjectiveTransformation2D();
        result.setT(matrix);
        return result;
    }

    /**
     * Creates the points of a square grid.
     *
     * @return points of the pattern.
     */
    private static List<Point2D> idealPoints() {
        final var result = new ArrayList<Point2D>();
        for (var row = 0; row < GRID; row++) {
            for (var column = 0; column < GRID; column++) {
                result.add(new InhomogeneousPoint2D(column * SPACING, row * SPACING));
            }
        }
        return result;
    }

    /**
     * Transforms points with the true homography and adds gaussian noise.
     *
     * @param ideal    points to be transformed.
     * @param noiseStd standard deviation of the noise of each coordinate.
     * @param random   random generator of the noise.
     * @return the markers.
     */
    private static List<Point2D> markers(final List<Point2D> ideal, final double noiseStd, final Random random) {
        final var h = TRUE_ELEMENTS;
        final var result = new ArrayList<Point2D>();
        for (final var point : ideal) {
            final var x = point.getInhomX();
            final var y = point.getInhomY();
            final var w = h[6] * x + h[7] * y + h[8];
            result.add(new InhomogeneousPoint2D((h[0] * x + h[1] * y + h[2]) / w + random.nextGaussian() * noiseStd,
                    (h[3] * x + h[4] * y + h[5]) / w + random.nextGaussian() * noiseStd));
        }
        return result;
    }
}
