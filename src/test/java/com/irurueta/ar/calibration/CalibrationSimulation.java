/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.*;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.UniformRandomizer;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Simulates a pattern (circles by default) observed from several views with known intrinsic parameters and distortion.
 */
class CalibrationSimulation {

    /**
     * Focal length of the simulated camera, in pixels.
     */
    static final double FOCAL_LENGTH = 800.0;

    /**
     * Horizontal principal point of the simulated camera, in pixels.
     */
    static final double PRINCIPAL_POINT_X = 320.0;

    /**
     * Vertical principal point of the simulated camera, in pixels.
     */
    static final double PRINCIPAL_POINT_Y = 240.0;

    /**
     * First radial distortion coefficient.
     */
    static final double K1 = -0.2;

    /**
     * Second radial distortion coefficient.
     */
    static final double K2 = 0.05;

    /**
     * Seed of the poses of the scene of the acceptance tests.
     */
    private static final long ACCEPTANCE_POSE_SEED = 5L;

    /**
     * Minimum distance between the camera and the centre of the pattern in the scene of the acceptance tests.
     */
    private static final double MIN_ACCEPTANCE_DISTANCE = 0.45;

    /**
     * Maximum distance between the camera and the centre of the pattern in the scene of the acceptance tests.
     */
    private static final double MAX_ACCEPTANCE_DISTANCE = 0.65;

    /**
     * Maximum rotation angle, in degrees, of each axis in the scene of the acceptance tests.
     */
    private static final double MAX_ACCEPTANCE_ANGLE_DEGREES = 45.0;

    /**
     * Threshold of the image of absolute conic estimator.
     */
    private static final double IAC_ESTIMATOR_THRESHOLD = 1e-6;

    /**
     * Minimum focal length of the camera of the distant scene.
     */
    private static final double MIN_DISTANT_FOCAL_LENGTH = 3.0;

    /**
     * Maximum focal length of the camera of the distant scene.
     */
    private static final double MAX_DISTANT_FOCAL_LENGTH = 10.0;

    /**
     * Maximum absolute value of the distortion coefficients drawn for the distant scene. The second one is squared
     * afterwards, keeping its sign.
     */
    private static final double MAX_DISTANT_DISTORTION = 1e-3;

    /**
     * Minimum number of views of the distant scene.
     */
    private static final int MIN_DISTANT_VIEWS = 20;

    /**
     * Maximum number of views of the distant scene (exclusive).
     */
    private static final int MAX_DISTANT_VIEWS = 30;

    /**
     * Maximum rotation angle, in degrees, of each axis in the distant scene.
     */
    private static final double MAX_DISTANT_ANGLE_DEGREES = 10.0;

    /**
     * Minimum value of each coordinate of the camera centre in the distant scene.
     */
    private static final double MIN_DISTANT_CENTER = -50.0;

    /**
     * Maximum value of each coordinate of the camera centre in the distant scene.
     */
    private static final double MAX_DISTANT_CENTER = -10.0;

    /**
     * Pattern observed by all the views.
     */
    final Pattern2D pattern;

    /**
     * Noisy samples, one per view.
     */
    final List<CameraCalibratorSample> samples = new ArrayList<>();

    /**
     * Horizontal (and vertical) focal length of the simulated camera, in pixels.
     */
    final double focalLength;

    /**
     * Intrinsic parameters of the calibrator right before fitting.
     */
    PinholeCameraIntrinsicParameters initialIntrinsic;

    /**
     * First distortion coefficient of the calibrator right before fitting.
     */
    double initialK1;

    /**
     * Creates a simulation of the circles pattern.
     *
     * @param seed     seed of the random generator, so that the simulation is reproducible.
     * @param numViews number of views of the pattern.
     * @param noiseStd standard deviation of the gaussian noise added to each marker, in pixels.
     * @throws Exception if the simulation cannot be built.
     */
    CalibrationSimulation(final long seed, final int numViews, final double noiseStd) throws Exception {
        this(seed, numViews, noiseStd, Pattern2D.create(Pattern2DType.CIRCLES));
    }

    /**
     * Creates a simulation.
     *
     * @param seed     seed of the random generator, so that the simulation is reproducible.
     * @param numViews number of views of the pattern.
     * @param noiseStd standard deviation of the gaussian noise added to each marker, in pixels.
     * @param pattern  pattern observed by all the views.
     * @throws Exception if the simulation cannot be built.
     */
    CalibrationSimulation(final long seed, final int numViews, final double noiseStd, final Pattern2D pattern)
            throws Exception {
        this.pattern = pattern;
        focalLength = FOCAL_LENGTH;
        final var random = new Random(seed);
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH,
                PRINCIPAL_POINT_X, PRINCIPAL_POINT_Y, 0.0);
        final var distortion = new RadialDistortion(K1, K2);
        distortion.setIntrinsic(intrinsic);

        final var points3D = new ArrayList<Point3D>();
        for (final var marker : pattern.getIdealPoints()) {
            points3D.add(new HomogeneousPoint3D(marker.getInhomX(), marker.getInhomY(), 0.0, 1.0));
        }

        for (var v = 0; v < numViews; v++) {
            final var rotation = new MatrixRotation3D(Math.toRadians(random.nextDouble() * 30.0 - 15.0),
                    Math.toRadians(random.nextDouble() * 30.0 - 15.0),
                    Math.toRadians(random.nextDouble() * 30.0 - 15.0));
            final var center = new InhomogeneousPoint3D(0.15 + random.nextDouble() * 0.1 - 0.05,
                    0.2 + random.nextDouble() * 0.1 - 0.05, -(1.0 + random.nextDouble() * 0.5));
            final var camera = new PinholeCamera(intrinsic, rotation, center);
            camera.normalize();

            final var distorted = distortion.distort(camera.project(points3D));
            final var noisy = new ArrayList<Point2D>();
            for (final var point : distorted) {
                noisy.add(new InhomogeneousPoint2D(point.getInhomX() + random.nextGaussian() * noiseStd,
                        point.getInhomY() + random.nextGaussian() * noiseStd));
            }
            samples.add(new CameraCalibratorSample(noisy));
        }
    }

    /**
     * Creates the simulation of the circles pattern used by the acceptance tests. The poses are the same for every
     * seed, each view looks at the centre of the pattern from 0.45 to 0.65 away with rotations of up to 45 degrees,
     * and only the noise depends on the seed.
     *
     * @param seed        seed of the noise.
     * @param numViews    number of views of the pattern.
     * @param noiseStd    standard deviation of the gaussian noise added to each marker, in pixels.
     * @param aspectRatio ratio between the vertical and horizontal focal lengths.
     * @param k1          first radial distortion coefficient.
     * @param k2          second radial distortion coefficient.
     * @throws Exception if the simulation cannot be built.
     */
    CalibrationSimulation(final long seed, final int numViews, final double noiseStd, final double aspectRatio,
                          final double k1, final double k2) throws Exception {
        pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        focalLength = FOCAL_LENGTH;
        final var poseRandom = new Random(ACCEPTANCE_POSE_SEED);
        final var noiseRandom = new Random(seed);
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, aspectRatio * FOCAL_LENGTH,
                PRINCIPAL_POINT_X, PRINCIPAL_POINT_Y, 0.0);
        final var distortion = new RadialDistortion(k1, k2);
        distortion.setIntrinsic(intrinsic);

        final var points3D = new ArrayList<Point3D>();
        var centreX = 0.0;
        var centreY = 0.0;
        final var markers = pattern.getIdealPoints();
        for (final var marker : markers) {
            points3D.add(new HomogeneousPoint3D(marker.getInhomX(), marker.getInhomY(), 0.0, 1.0));
            centreX += marker.getInhomX() / markers.size();
            centreY += marker.getInhomY() / markers.size();
        }

        for (var v = 0; v < numViews; v++) {
            final var rotation = new MatrixRotation3D(randomAcceptanceAngle(poseRandom),
                    randomAcceptanceAngle(poseRandom), randomAcceptanceAngle(poseRandom));
            final var distance = MIN_ACCEPTANCE_DISTANCE
                    + poseRandom.nextDouble() * (MAX_ACCEPTANCE_DISTANCE - MIN_ACCEPTANCE_DISTANCE);
            // the third row of the rotation is the direction of the optical axis
            final var axis = rotation.asInhomogeneousMatrix();
            final var center = new InhomogeneousPoint3D(centreX - distance * axis.getElementAt(2, 0),
                    centreY - distance * axis.getElementAt(2, 1), -distance * axis.getElementAt(2, 2));
            final var camera = new PinholeCamera(intrinsic, rotation, center);
            camera.normalize();

            final var distorted = distortion.distort(camera.project(points3D));
            final var noisy = new ArrayList<Point2D>();
            for (final var point : distorted) {
                noisy.add(new InhomogeneousPoint2D(point.getInhomX() + noiseRandom.nextGaussian() * noiseStd,
                        point.getInhomY() + noiseRandom.nextGaussian() * noiseStd));
            }
            samples.add(new CameraCalibratorSample(noisy));
        }
    }

    /**
     * Creates the empty simulation of a scene built by a factory method.
     *
     * @param pattern     pattern observed by all the views.
     * @param focalLength focal length of the simulated camera.
     */
    private CalibrationSimulation(final Pattern2D pattern, final double focalLength) {
        this.pattern = pattern;
        this.focalLength = focalLength;
    }

    /**
     * Creates the simulation of the circles pattern seen from very far without noise (issue #94): 20 to 29 views with
     * rotations of up to 10 degrees, camera centres having each coordinate between -50 and -10, a focal length between
     * 3 and 10, the principal point at the origin and a slight radial distortion.
     *
     * @param seed seed of the random generator, so that the simulation is reproducible.
     * @return a simulation.
     * @throws Exception if the simulation cannot be built.
     */
    static CalibrationSimulation distant(final long seed) throws Exception {
        // the order in which values are drawn determines the scene of each seed
        final var randomizer = new UniformRandomizer(new Random(seed));
        final var focalLength = randomizer.nextDouble(MIN_DISTANT_FOCAL_LENGTH, MAX_DISTANT_FOCAL_LENGTH);
        final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, 0.0, 0.0, 0.0);
        final var k1 = randomizer.nextDouble(-MAX_DISTANT_DISTORTION, MAX_DISTANT_DISTORTION);
        var k2 = randomizer.nextDouble(-MAX_DISTANT_DISTORTION, MAX_DISTANT_DISTORTION);
        k2 = Math.signum(k2) * k2 * k2;
        final var distortion = new RadialDistortion(k1, k2);
        distortion.setIntrinsic(intrinsic);

        final var simulation = new CalibrationSimulation(Pattern2D.create(Pattern2DType.CIRCLES), focalLength);
        final var points3D = new ArrayList<Point3D>();
        for (final var marker : simulation.pattern.getIdealPoints()) {
            points3D.add(new HomogeneousPoint3D(marker.getInhomX(), marker.getInhomY(), 0.0, 1.0));
        }

        final var numViews = randomizer.nextInt(MIN_DISTANT_VIEWS, MAX_DISTANT_VIEWS);
        for (var v = 0; v < numViews; v++) {
            final var rotation = new MatrixRotation3D(randomDistantAngle(randomizer), randomDistantAngle(randomizer),
                    randomDistantAngle(randomizer));
            final var center = new double[Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH];
            randomizer.fill(center, MIN_DISTANT_CENTER, MAX_DISTANT_CENTER);
            final var camera = new PinholeCamera(intrinsic, rotation, new InhomogeneousPoint3D(center));
            camera.normalize();

            simulation.samples.add(new CameraCalibratorSample(distortion.distort(camera.project(points3D))));
        }
        return simulation;
    }

    /**
     * Gets the number of markers (points) of all the views.
     *
     * @return number of markers.
     */
    int numMarkers() {
        return pattern.getIdealPoints().size() * samples.size();
    }

    /**
     * Creates a calibrator for the simulated samples, which records its initial estimate.
     *
     * @return configured calibrator.
     * @throws Exception if the calibrator cannot be configured.
     */
    ErrorOptimizationCameraCalibrator createCalibrator() throws Exception {
        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples) {
            /**
             * Records the initial estimate before notifying progress.
             */
            @Override
            protected void notifyProgress() {
                if (initialIntrinsic == null && getDistortion() != null) {
                    // first notification once the initial estimate is available
                    initialIntrinsic = new PinholeCameraIntrinsicParameters(getEstimatedIntrinsicParameters());
                    initialK1 = getDistortion().getK1();
                }
                super.notifyProgress();
            }
        };
        calibrator.setZeroSkewness(true);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setFocalDistanceAspectRatioKnown(true);
        calibrator.setFocalDistanceAspectRatio(1.0);
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setIACEstimatorThreshold(IAC_ESTIMATOR_THRESHOLD);
        return calibrator;
    }

    /**
     * Creates a calibrator for the distant scene, with the default constraints.
     *
     * @param seed seed of the robust estimators.
     * @return configured calibrator.
     * @throws Exception if the calibrator cannot be configured.
     */
    ErrorOptimizationCameraCalibrator createDistantCalibrator(final long seed) throws Exception {
        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples);
        calibrator.setEstimateRadialDistortion(true);
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setIACEstimatorThreshold(IAC_ESTIMATOR_THRESHOLD);
        calibrator.setSeed(seed);
        return calibrator;
    }

    /**
     * Picks a rotation angle of the distant scene.
     *
     * @param randomizer random generator of the scene.
     * @return angle in radians.
     */
    private static double randomDistantAngle(final UniformRandomizer randomizer) {
        return Math.toRadians(randomizer.nextDouble(-MAX_DISTANT_ANGLE_DEGREES, MAX_DISTANT_ANGLE_DEGREES));
    }

    /**
     * Picks a rotation angle of the scene of the acceptance tests.
     *
     * @param random random generator of the poses.
     * @return angle in radians.
     */
    private static double randomAcceptanceAngle(final Random random) {
        return Math.toRadians((2.0 * random.nextDouble() - 1.0) * MAX_ACCEPTANCE_ANGLE_DEGREES);
    }
}
