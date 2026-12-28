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
import com.irurueta.algebra.Utils;
import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidPinholeCameraIntrinsicParametersException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Quaternion;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Function;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Fixed scene of noisy projective cameras used to test the covariance of the intrinsic parameters estimated by Dual
 * Absolute Quadric estimators.
 * <p>
 * The cameras are expressed in a projective frame where a reference camera with the same intrinsic parameters is
 * {@code [I|0]}, so that the upper 3 x 3 block of the Dual Absolute Quadric is the dual image of the absolute conic.
 */
final class QuadricCovarianceSimulation {

    /**
     * Number of cameras of the scene.
     */
    static final int CAMERAS = 6;

    /**
     * Standard deviation of the noise of every element of a camera matrix of unit norm, small enough for the linear
     * propagation to hold.
     */
    static final double SIGMA = 1e-5;

    /**
     * Horizontal focal length of the cameras.
     */
    private static final double FOCAL_LENGTH = 1.5;

    /**
     * Number of noisy estimations.
     */
    private static final int REPETITIONS = 50;

    /**
     * Minimum ratio between the predicted and the observed standard deviations.
     */
    private static final double MIN_RATIO = 0.7;

    /**
     * Maximum ratio between the predicted and the observed standard deviations.
     */
    private static final double MAX_RATIO = 1.4;

    /**
     * Maximum difference between the focal lengths of two estimations from the same cameras.
     */
    private static final double SAME_SOLUTION_ERROR = 1e-8;

    /**
     * Maximum difference between two covariances of the same solution, relative to their norm.
     */
    private static final double RELATIVE_COVARIANCE_ERROR = 1e-4;

    /**
     * Seed of the scene.
     */
    private static final long SCENE_SEED = 1L;

    /**
     * Range of the random angles (radians) and, scaled by {@link #CENTER_SCALE}, of the camera centers.
     */
    private static final double RANGE = 1.0;

    /**
     * Scale of the camera centers.
     */
    private static final double CENTER_SCALE = 4.0;

    /**
     * Vector defining the plane at infinity of the projective frame.
     */
    private static final double[] PLANE_AT_INFINITY = {0.2, -0.1, 0.3};

    /**
     * Number of inhomogeneous coordinates, which is the size of the intrinsic parameters matrix.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Number of elements of a camera matrix.
     */
    private static final int ELEMENTS = 12;

    /**
     * Constructor.
     * Prevents instantiation of this utility class.
     */
    private QuadricCovarianceSimulation() {
    }

    /**
     * Creates the noiseless cameras of the scene.
     *
     * @param aspectRatio ratio between vertical and horizontal focal lengths.
     * @return elements of each camera matrix, of unit norm and in row order.
     * @throws Exception if the scene cannot be created.
     */
    static List<double[]> scene(final double aspectRatio) throws Exception {
        final var random = new Random(SCENE_SEED);
        final var k = new Matrix(DIMENSIONS, DIMENSIONS);
        k.setElementAt(0, 0, FOCAL_LENGTH);
        k.setElementAt(1, 1, FOCAL_LENGTH * aspectRatio);
        k.setElementAt(2, 2, 1.0);
        final var invK = Utils.inverse(k);

        // transformation from the projective frame to the metric one
        final var h = Matrix.identity(4, 4);
        h.setSubmatrix(0, 0, 2, 2, invK);
        for (var column = 0; column < DIMENSIONS; column++) {
            var value = 0.0;
            for (var row = 0; row < DIMENSIONS; row++) {
                value -= PLANE_AT_INFINITY[row] * invK.getElementAt(row, column);
            }
            h.setElementAt(3, column, value);
        }

        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH * aspectRatio,
                0.0, 0.0, 0.0);
        final var result = new ArrayList<double[]>();
        for (var i = 0; i < CAMERAS; i++) {
            final var rotation = new Quaternion(angle(random), angle(random), angle(random));
            final var center = new InhomogeneousPoint3D(CENTER_SCALE * angle(random), CENTER_SCALE * angle(random),
                    CENTER_SCALE * angle(random));
            final var matrix = new PinholeCamera(intrinsic, rotation, center).getInternalMatrix()
                    .multiplyAndReturnNew(h);
            matrix.multiplyByScalar(1.0 / Utils.normF(matrix));
            result.add(matrix.toArray(false));
        }
        return result;
    }

    /**
     * Creates cameras adding Gaussian noise to the elements of the scene.
     *
     * @param scene elements of each camera matrix.
     * @param seed  seed of the noise.
     * @return noisy cameras.
     * @throws AlgebraException if a camera cannot be created.
     */
    static List<PinholeCamera> noisyCameras(final List<double[]> scene, final long seed) throws AlgebraException {
        final var random = new Random(seed);
        final var result = new ArrayList<PinholeCamera>();
        for (final var elements : scene) {
            final var noisy = elements.clone();
            for (var i = 0; i < noisy.length; i++) {
                noisy[i] += SIGMA * random.nextGaussian();
            }
            final var matrix = new Matrix(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                    PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);
            matrix.fromArray(noisy, false);
            result.add(new PinholeCamera(matrix));
        }
        return result;
    }

    /**
     * Creates the covariances of the noise of the cameras.
     *
     * @return one covariance for each camera.
     * @throws AlgebraException never happens.
     */
    static List<Matrix> covariances() throws AlgebraException {
        final var covariance = Matrix.identity(ELEMENTS, ELEMENTS);
        covariance.multiplyByScalar(SIGMA * SIGMA);
        return Collections.nCopies(CAMERAS, covariance);
    }

    /**
     * Gets the intrinsic parameters of a Dual Absolute Quadric.
     *
     * @param daq Dual Absolute Quadric.
     * @return intrinsic parameters of its dual image of the absolute conic.
     * @throws InvalidPinholeCameraIntrinsicParametersException if they cannot be obtained.
     */
    static PinholeCameraIntrinsicParameters intrinsics(final DualAbsoluteQuadric daq)
            throws InvalidPinholeCameraIntrinsicParametersException {
        final var diac = daq.getDualImageOfAbsoluteConic();
        if (diac.getF() < 0.0) {
            diac.setParameters(-diac.getA(), -diac.getB(), -diac.getC(), -diac.getD(), -diac.getE(), -diac.getF());
        }
        return diac.getIntrinsicParameters();
    }

    /**
     * Checks that the standard deviations of both focal lengths predicted by the covariance match the ones observed
     * over repeated estimations.
     *
     * @param factory creates a configured estimator for the provided cameras.
     * @throws Exception if the scene cannot be estimated.
     */
    static void assertSpreadMatches(final Function<List<PinholeCamera>, DualAbsoluteQuadricEstimator> factory)
            throws Exception {
        assertSpread(cameras -> {
            final var estimator = factory.apply(cameras);
            estimator.setCovariances(covariances());
            final var daq = estimator.estimate();
            return new Outcome(daq, estimator.getIntrinsicParametersCovariance());
        });
    }

    /**
     * Checks that the standard deviations of both focal lengths predicted by the covariance of a robust estimator
     * match the ones observed over repeated estimations.
     *
     * @param factory creates a configured robust estimator, with a fixed seed, for the provided cameras.
     * @throws Exception if the scene cannot be estimated.
     */
    static void assertRobustSpreadMatches(
            final Function<List<PinholeCamera>, DualAbsoluteQuadricRobustEstimator> factory) throws Exception {
        assertSpread(cameras -> {
            final var estimator = factory.apply(cameras);
            estimator.setCovariances(covariances());
            final var daq = estimator.estimate();
            return new Outcome(daq, estimator.getIntrinsicParametersCovariance());
        });
    }

    /**
     * Checks that a robust estimator gives the covariance of the solution of its winning subset of cameras, and that
     * providing covariances does not change its estimation.
     *
     * @param factory          creates a configured robust estimator, with a fixed seed, for the provided cameras.
     * @param referenceFactory creates a non robust estimator, configured as the robust one, for a minimal subset of
     *                         cameras.
     * @throws Exception if the scene cannot be estimated.
     */
    static void assertCovarianceOfWinningSubset(
            final Function<List<PinholeCamera>, DualAbsoluteQuadricRobustEstimator> factory,
            final Function<List<PinholeCamera>, DualAbsoluteQuadricEstimator> referenceFactory) throws Exception {
        final var scene = scene(1.0);
        final var expected = factory.apply(noisyCameras(scene, 0)).estimate();

        final var estimator = factory.apply(noisyCameras(scene, 0));
        estimator.setCovariances(covariances());
        final var result = estimator.estimate();

        assertEquals(0.0, Utils.normF(expected.asMatrix().subtractAndReturnNew(result.asMatrix())), 0.0);
        final var covariance = estimator.getIntrinsicParametersCovariance();
        assertNotNull(covariance);

        final var subsetSize = estimator.getMinNumberOfRequiredCameras();
        final var focalLength = intrinsics(result).getHorizontalFocalLength();
        var matches = 0;
        for (var mask = 0; mask < 1 << CAMERAS; mask++) {
            if (Integer.bitCount(mask) != subsetSize) {
                continue;
            }
            final var cameras = noisyCameras(scene, 0);
            final var subset = new ArrayList<PinholeCamera>();
            for (var i = 0; i < CAMERAS; i++) {
                if ((mask & 1 << i) != 0) {
                    subset.add(cameras.get(i));
                }
            }

            final var reference = referenceFactory.apply(subset);
            reference.setCovariances(covariances().subList(0, subsetSize));
            if (Math.abs(intrinsics(reference.estimate()).getHorizontalFocalLength() - focalLength)
                    < SAME_SOLUTION_ERROR) {
                matches++;
                final var referenceCovariance = reference.getIntrinsicParametersCovariance();
                assertNotNull(referenceCovariance);
                assertEquals(0.0, Utils.normF(referenceCovariance.subtractAndReturnNew(covariance)),
                        RELATIVE_COVARIANCE_ERROR * Utils.normF(referenceCovariance));
            }
        }
        assertEquals(1, matches);
    }

    /**
     * Checks that the standard deviations of both focal lengths predicted by the covariances match the ones observed
     * over repeated estimations.
     *
     * @param estimation estimates a noisy scene.
     * @throws Exception if the scene cannot be estimated.
     */
    private static void assertSpread(final NoisyEstimation estimation) throws Exception {
        final var scene = scene(1.0);
        final var horizontal = new double[REPETITIONS];
        final var vertical = new double[REPETITIONS];
        var horizontalVariance = 0.0;
        var verticalVariance = 0.0;
        for (var seed = 0; seed < REPETITIONS; seed++) {
            final var outcome = estimation.estimate(noisyCameras(scene, seed));

            final var intrinsic = intrinsics(outcome.daq());
            horizontal[seed] = intrinsic.getHorizontalFocalLength();
            vertical[seed] = intrinsic.getVerticalFocalLength();

            final var covariance = outcome.covariance();
            assertNotNull(covariance);
            horizontalVariance += covariance.getElementAt(0, 0) / REPETITIONS;
            verticalVariance += covariance.getElementAt(1, 1) / REPETITIONS;
        }

        assertRatio(Math.sqrt(horizontalVariance) / standardDeviation(horizontal));
        assertRatio(Math.sqrt(verticalVariance) / standardDeviation(vertical));
    }

    /**
     * Estimates the same noisy scene with and without covariances and checks that the estimation is the same.
     *
     * @param factory creates a configured estimator for the provided cameras.
     * @throws Exception if the scene cannot be estimated.
     */
    static void assertSameEstimate(final Function<List<PinholeCamera>, DualAbsoluteQuadricEstimator> factory)
            throws Exception {
        final var scene = scene(1.0);
        final var expected = factory.apply(noisyCameras(scene, 0)).estimate();

        final var estimator = factory.apply(noisyCameras(scene, 0));
        estimator.setCovariances(covariances());
        final var result = estimator.estimate();

        assertNotNull(estimator.getIntrinsicParametersCovariance());
        assertEquals(0.0, Utils.normF(expected.asMatrix().subtractAndReturnNew(result.asMatrix())), 0.0);
    }

    /**
     * Gets a random value within {@link #RANGE}, centered at zero.
     *
     * @param random source of randomness.
     * @return random value.
     */
    private static double angle(final Random random) {
        return RANGE * (random.nextDouble() - 0.5);
    }

    /**
     * Checks that a ratio between predicted and observed standard deviations is acceptable.
     *
     * @param ratio ratio to be checked.
     */
    private static void assertRatio(final double ratio) {
        assertTrue(ratio >= MIN_RATIO && ratio <= MAX_RATIO, "ratio: " + ratio);
    }

    /**
     * Computes the sample standard deviation.
     *
     * @param values values.
     * @return standard deviation.
     */
    private static double standardDeviation(final double[] values) {
        var mean = 0.0;
        for (final var value : values) {
            mean += value / values.length;
        }
        var sum = 0.0;
        for (final var value : values) {
            sum += (value - mean) * (value - mean);
        }
        return Math.sqrt(sum / (values.length - 1));
    }

    /**
     * Estimates a noisy scene.
     */
    @FunctionalInterface
    private interface NoisyEstimation {
        /**
         * Estimates the DAQ of the provided cameras.
         *
         * @param cameras noisy cameras.
         * @return estimated DAQ and covariance of its intrinsic parameters.
         * @throws Exception if the DAQ cannot be estimated.
         */
        Outcome estimate(List<PinholeCamera> cameras) throws Exception;
    }

    /**
     * Result of an estimation.
     *
     * @param daq        estimated Dual Absolute Quadric.
     * @param covariance covariance of its intrinsic parameters.
     */
    private record Outcome(DualAbsoluteQuadric daq, Matrix covariance) {
    }
}
