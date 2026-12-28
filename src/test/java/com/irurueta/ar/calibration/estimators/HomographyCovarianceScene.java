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
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.estimators.LockedException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

/**
 * Creates the data used to check the covariances of the robust IAC estimators: homographies of a fixed scene, seen
 * by a camera having the principal point at the origin, no skewness and the aspect ratio {@link #ASPECT_RATIO}, the
 * noise added to them and its covariance.
 */
final class HomographyCovarianceScene {

    /** Horizontal focal length of the camera. */
    static final double FOCAL_LENGTH = 5.0;

    /** Aspect ratio of the focal distances of the camera. */
    static final double ASPECT_RATIO = 1.2;

    /** Number of rows and columns of the covariance of a homography. */
    static final int COVARIANCE_SIZE = 9;

    /** Standard deviation of the noise added to each element of a homography. */
    private static final double NOISE = 1e-4;

    /** Maximum tilt of the views, in degrees. */
    private static final double TILT_DEGREES = 35.0;

    /** Maximum turn of the views, in degrees. */
    private static final double TURN_DEGREES = 60.0;

    /** Maximum lateral displacement of the pattern. */
    private static final double LATERAL_DISPLACEMENT = 0.5;

    /** Distance to the pattern. */
    private static final double PATTERN_DISTANCE = 4.0;

    /** Seed of the scene. */
    private static final long SCENE_SEED = 1234L;

    /** Constructor. Prevents instantiation of this utility class. */
    private HomographyCovarianceScene() {
    }

    /**
     * Creates an estimator of a robust method assuming no constraints.
     *
     * @param estimator    estimator to be configured.
     * @param homographies homographies of the estimator.
     * @throws LockedException never expected.
     */
    static void configure(final ImageOfAbsoluteConicRobustEstimator estimator,
                          final List<Transformation2D> homographies) throws LockedException {
        estimator.setHomographies(homographies);
        estimator.setZeroSkewness(false);
        estimator.setPrincipalPointAtOrigin(false);
    }

    /**
     * Creates the exact homographies of the scene.
     *
     * @param views number of homographies.
     * @return the homographies.
     * @throws AlgebraException never expected.
     */
    static List<Transformation2D> createHomographies(final int views) throws AlgebraException {
        final var random = new Random(SCENE_SEED);
        final var homographies = new ArrayList<Transformation2D>();
        for (var v = 0; v < views; v++) {
            homographies.add(createHomography(random, FOCAL_LENGTH, FOCAL_LENGTH * ASPECT_RATIO));
        }
        return homographies;
    }

    /**
     * Creates the homography of a random view of the pattern.
     *
     * @param random                random generator.
     * @param horizontalFocalLength horizontal focal length of the camera.
     * @param verticalFocalLength   vertical focal length of the camera.
     * @return the homography.
     * @throws AlgebraException never expected.
     */
    static Transformation2D createHomography(final Random random, final double horizontalFocalLength,
                                             final double verticalFocalLength) throws AlgebraException {
        final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                0.0, 0.0, 0.0).getInternalMatrix();
        final var rotation = new MatrixRotation3D(Math.toRadians(uniform(random, TILT_DEGREES)),
                Math.toRadians(uniform(random, TILT_DEGREES)), Math.toRadians(uniform(random, TURN_DEGREES)))
                .asInhomogeneousMatrix();
        final var translation = new double[]{uniform(random, LATERAL_DISPLACEMENT),
                uniform(random, LATERAL_DISPLACEMENT), PATTERN_DISTANCE};
        final var extrinsic = new Matrix(ProjectiveTransformation2D.HOM_COORDS,
                ProjectiveTransformation2D.HOM_COORDS);
        for (var i = 0; i < ProjectiveTransformation2D.HOM_COORDS; i++) {
            extrinsic.setElementAt(i, 0, rotation.getElementAt(i, 0));
            extrinsic.setElementAt(i, 1, rotation.getElementAt(i, 1));
            extrinsic.setElementAt(i, 2, translation[i]);
        }
        return new ProjectiveTransformation2D(intrinsic.multiplyAndReturnNew(extrinsic));
    }

    /**
     * Adds independent gaussian noise to each element of the homographies.
     *
     * @param homographies exact homographies.
     * @param seed         seed of the noise.
     * @return noisy copies of the homographies.
     */
    static List<Transformation2D> addNoise(final List<Transformation2D> homographies, final long seed) {
        final var random = new Random(seed);
        final var result = new ArrayList<Transformation2D>();
        for (final var homography : homographies) {
            final var matrix = homography.asMatrix();
            final var buffer = matrix.getBuffer();
            for (var i = 0; i < buffer.length; i++) {
                buffer[i] += NOISE * random.nextGaussian();
            }
            final var noisy = new ProjectiveTransformation2D();
            noisy.setT(matrix);
            result.add(noisy);
        }
        return result;
    }

    /**
     * Creates the covariances of the noise added to the homographies.
     *
     * @param size number of covariances.
     * @return a modifiable list of covariances.
     * @throws AlgebraException never expected.
     */
    static List<Matrix> createCovariances(final int size) throws AlgebraException {
        final var result = new ArrayList<Matrix>();
        for (var i = 0; i < size; i++) {
            final var covariance = Matrix.identity(COVARIANCE_SIZE, COVARIANCE_SIZE);
            covariance.multiplyByScalar(NOISE * NOISE);
            result.add(covariance);
        }
        return result;
    }

    /**
     * Computes the sample standard deviation.
     *
     * @param values values.
     * @return standard deviation of the values.
     */
    static double standardDeviation(final double[] values) {
        final var mean = Arrays.stream(values).average().orElseThrow();
        final var sum = Arrays.stream(values).map(value -> (value - mean) * (value - mean)).sum();
        return Math.sqrt(sum / (values.length - 1));
    }

    /**
     * Draws a value uniformly distributed around zero.
     *
     * @param random    random generator.
     * @param amplitude maximum absolute value.
     * @return the drawn value.
     */
    private static double uniform(final Random random, final double amplitude) {
        return amplitude * (2.0 * random.nextDouble() - 1.0);
    }
}
