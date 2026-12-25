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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

/**
 * Seeded synthetic scene for the tests of bundle adjustment.
 *
 * <p>A cloud of points around the origin is observed by cameras placed on an arc around it, all looking towards the
 * origin (unless targets are scattered) from different directions and with different roll angles. The scene keeps the exact cameras and points (the
 * ground truth), the initial ones (perturbed, except the pose of the first two cameras) and the samples, obtained by
 * projecting the exact points with the exact cameras, optionally with noise and with some of them displaced.
 *
 * <p>{@link #createInput()} returns new instances on every call, so that a test can compare the input it has adjusted
 * with an untouched one. Cameras and points are identified by their position in the input. Single cameras, points and
 * samples can be added after the scene has been built.
 *
 * <p>The same parameters always give the same scene. Geometry, perturbation, noise and displacement of samples use
 * separate random sequences, so that, for instance, adding noise does not change the cameras or the points.
 */
final class BundleAdjustmentScene {

    /**
     * Width of the images, in pixels.
     */
    static final double IMAGE_WIDTH = 1280.0;

    /**
     * Height of the images, in pixels.
     */
    static final double IMAGE_HEIGHT = 960.0;

    /**
     * Exact focal length of all cameras, in pixels.
     */
    static final double FOCAL_LENGTH = 1000.0;

    /**
     * Horizontal coordinate of the principal point of all cameras.
     */
    static final double PRINCIPAL_POINT_X = IMAGE_WIDTH / 2.0;

    /**
     * Vertical coordinate of the principal point of all cameras.
     */
    static final double PRINCIPAL_POINT_Y = IMAGE_HEIGHT / 2.0;

    /**
     * View id of the first camera. The following cameras have consecutive ids, so that ids differ from positions.
     */
    private static final int FIRST_VIEW_ID = 100;

    /**
     * Number of cameras whose initial pose is exact.
     */
    private static final int NUMBER_OF_EXACT_POSES = 2;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Half of the side of the cube, centred at the origin, that contains the points.
     */
    private static final double CLOUD_HALF_SIDE = 1.5;

    /**
     * Distance from the camera centres to the origin.
     */
    private static final double CAMERA_DISTANCE = 10.0;

    /**
     * Angle, in radians, covered by the azimuths of the cameras.
     */
    private static final double AZIMUTH_ARC = Math.toRadians(150.0);

    /**
     * Elevations, in radians, taken in turns by consecutive cameras.
     */
    private static final double[] ELEVATIONS = {Math.toRadians(-25.0), Math.toRadians(10.0), Math.toRadians(30.0)};

    /**
     * Increment of the roll angle between consecutive cameras (golden angle), so that no two rolls are equal.
     */
    private static final double ROLL_STEP = Math.PI * (3.0 - Math.sqrt(5.0));

    /**
     * Roll angle added to the one of a camera that shares its centre with another one.
     */
    private static final double SHARED_CENTRE_ROLL_OFFSET = Math.toRadians(40.0);

    /**
     * Horizontal and vertical offsets of the point looked at by a camera that shares its centre with another one.
     */
    private static final double[] SHARED_CENTRE_TARGET = {0.5, 0.3, 0.0};

    /**
     * Maximum offset from the origin, on each coordinate, of the point looked at by a camera of a scene with scattered
     * targets.
     */
    private static final double SCATTERED_TARGET_HALF_SIDE = 1.5;

    /**
     * Maximum error added to each coordinate of the initial points.
     */
    private static final double POINT_PERTURBATION = 0.1;

    /**
     * Maximum error added to each coordinate of the initial camera centres.
     */
    private static final double CENTRE_PERTURBATION = 0.1;

    /**
     * Maximum value of each component of the rotation vector that perturbs the initial camera orientations.
     */
    private static final double ROTATION_PERTURBATION = 0.01;

    /**
     * Standard deviation of the noise of each coordinate of the samples, in pixels.
     */
    private final double noise;

    /**
     * Factor applied to the focal lengths of the initial cameras.
     */
    private final double focalLengthFactor;

    /**
     * Skewness of the exact cameras.
     */
    private final double skewness;

    /**
     * Skewness of the initial cameras.
     */
    private final double initialSkewness;

    /**
     * Sequence that places the points.
     */
    private final UniformRandomizer geometryRandomizer;

    /**
     * Sequence that perturbs the initial cameras and points.
     */
    private final UniformRandomizer perturbationRandomizer;

    /**
     * Sequence that generates the noise of the samples.
     */
    private final GaussianRandomizer noiseRandomizer;

    /**
     * Sequence that chooses and displaces samples.
     */
    private final UniformRandomizer displacementRandomizer;

    /**
     * Sequence that chooses the points looked at by the cameras of a scene with scattered targets.
     */
    private final UniformRandomizer targetRandomizer;

    /**
     * Cameras of the scene.
     */
    private final List<SceneCamera> cameras = new ArrayList<>();

    /**
     * Points of the scene.
     */
    private final List<ScenePoint> points = new ArrayList<>();

    /**
     * Samples of the scene.
     */
    private final List<SceneSample> samples = new ArrayList<>();

    /**
     * Builds a scene.
     *
     * @param parameters parameters of the scene.
     */
    private BundleAdjustmentScene(final Builder parameters) {
        noise = parameters.noise;
        focalLengthFactor = parameters.focalLengthFactor;
        skewness = parameters.skewness;
        initialSkewness = parameters.initialSkewness;

        final var seeds = new Random(parameters.seed);
        geometryRandomizer = new UniformRandomizer(new Random(seeds.nextLong()));
        perturbationRandomizer = new UniformRandomizer(new Random(seeds.nextLong()));
        noiseRandomizer = new GaussianRandomizer(new Random(seeds.nextLong()));
        displacementRandomizer = new UniformRandomizer(new Random(seeds.nextLong()));
        targetRandomizer = new UniformRandomizer(new Random(seeds.nextLong()));

        createCameras(parameters.views, parameters.sharedReferenceCentre, parameters.scatteredTargets);
        createPoints(parameters.points,
                parameters.viewsPerPoint == 0 ? parameters.views : parameters.viewsPerPoint);
        displaceSamples(parameters.displacedFraction, parameters.displacement);
    }

    /**
     * Creates a builder of scenes with the default parameters: 5 views, 200 points seen by all views, seed 1, no noise,
     * no displaced samples and exact initial intrinsics.
     *
     * @return a new builder.
     */
    static Builder builder() {
        return new Builder();
    }

    /**
     * Gets the view id of a camera.
     *
     * @param camera position of the camera.
     * @return its view id.
     */
    static int viewId(final int camera) {
        return FIRST_VIEW_ID + camera;
    }

    /**
     * Gets the exact cameras.
     *
     * @return copies of the exact cameras, in the order of the input.
     */
    List<PinholeCamera> getTrueCameras() {
        return cameras.stream().map(camera -> camera.truth().copy()).toList();
    }

    /**
     * Gets the exact camera centres.
     *
     * @return the exact camera centres, in the order of the input.
     */
    List<Point3D> getTrueCentres() {
        return cameras.stream().<Point3D>map(camera -> point(camera.centre())).toList();
    }

    /**
     * Gets the exact points.
     *
     * @return copies of the exact points, in the order of the input.
     */
    List<Point3D> getTruePoints() {
        return points.stream().<Point3D>map(scenePoint -> point(scenePoint.truth())).toList();
    }

    /**
     * Creates the input of the adjustment. Every call returns new instances with the same values.
     *
     * @return the initial cameras, the initial points, the samples and the displaced samples.
     */
    SceneInput createInput() {
        final var inputCameras = new ArrayList<EstimatedCamera>(cameras.size());
        for (var i = 0; i < cameras.size(); i++) {
            final var camera = new EstimatedCamera();
            camera.setId("camera-" + i);
            camera.setViewId(viewId(i));
            camera.setCamera(cameras.get(i).initial().copy());
            inputCameras.add(camera);
        }

        final var inputPoints = new ArrayList<ReconstructedPoint3D>(points.size());
        for (var i = 0; i < points.size(); i++) {
            final var reconstructed = new ReconstructedPoint3D();
            reconstructed.setId("point-" + i);
            reconstructed.setPoint(point(points.get(i).initial()));
            reconstructed.setInlier(true);
            inputPoints.add(reconstructed);
        }

        final var inputSamples = new ArrayList<Sample2D>(samples.size());
        final var displaced = new ArrayList<Sample2D>();
        for (var i = 0; i < samples.size(); i++) {
            final var sceneSample = samples.get(i);
            final var sample = new Sample2D();
            sample.setId("sample-" + i);
            sample.setViewId(viewId(sceneSample.camera()));
            sample.setPoint(new InhomogeneousPoint2D(sceneSample.x(), sceneSample.y()));
            sample.setReconstructedPoint(inputPoints.get(sceneSample.point()));
            inputSamples.add(sample);
            if (sceneSample.displaced()) {
                displaced.add(sample);
            }
        }

        return new SceneInput(inputCameras, inputPoints, inputSamples, displaced);
    }

    /**
     * Adds a camera without samples, looking towards the origin. Its initial value is exact except for the initial
     * focal length factor and skewness.
     *
     * @param azimuth   azimuth of the camera centre around the origin, in radians.
     * @param elevation elevation of the camera centre, in radians.
     * @param roll      roll angle of the camera, in radians.
     * @return the position of the new camera.
     */
    int addCamera(final double azimuth, final double elevation, final double roll) {
        return addExactCamera(centre(azimuth, elevation), new double[DIMENSIONS], roll);
    }

    /**
     * Adds a camera without samples with the same centre as another one, but with a different orientation. Its initial
     * value is exact except for the initial focal length factor and skewness.
     *
     * @param camera position of the camera whose exact centre is shared.
     * @return the position of the new camera.
     */
    int addCameraWithCentreOf(final int camera) {
        final var other = cameras.get(camera);
        return addExactCamera(other.centre(), SHARED_CENTRE_TARGET, other.roll() + SHARED_CENTRE_ROLL_OFFSET);
    }

    /**
     * Adds a point at a random position of the cloud, with a perturbed initial value and one sample in each of the
     * given cameras.
     *
     * @param observers positions of the cameras that observe the point. It can be empty.
     * @return the position of the new point.
     */
    int addPoint(final int... observers) {
        final var truth = new double[DIMENSIONS];
        final var initial = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            truth[i] = geometryRandomizer.nextDouble(-CLOUD_HALF_SIDE, CLOUD_HALF_SIDE);
            initial[i] = truth[i] + perturbationRandomizer.nextDouble(-POINT_PERTURBATION, POINT_PERTURBATION);
        }
        points.add(new ScenePoint(truth, initial));

        final var position = points.size() - 1;
        for (final var camera : observers) {
            addSample(camera, position);
        }
        return position;
    }

    /**
     * Adds the sample of a point in a camera, with the noise of the scene.
     *
     * @param camera position of the camera.
     * @param point  position of the point.
     */
    void addSample(final int camera, final int point) {
        final var projection = new InhomogeneousPoint2D();
        cameras.get(camera).truth().copy().project(point(points.get(point).truth()), projection);

        var x = projection.getInhomX();
        var y = projection.getInhomY();
        if (noise > 0.0) {
            x += noise * noiseRandomizer.nextDouble();
            y += noise * noiseRandomizer.nextDouble();
        }
        samples.add(new SceneSample(camera, point, x, y, false));
    }

    /**
     * Creates a new point from its coordinates.
     *
     * @param coordinates inhomogeneous coordinates.
     * @return the point.
     */
    private static InhomogeneousPoint3D point(final double[] coordinates) {
        return new InhomogeneousPoint3D(coordinates[0], coordinates[1], coordinates[2]);
    }

    /**
     * Computes a camera centre on the sphere of the cameras.
     *
     * @param azimuth   azimuth around the origin, in radians.
     * @param elevation elevation, in radians.
     * @return the coordinates of the centre.
     */
    private static double[] centre(final double azimuth, final double elevation) {
        final var horizontal = CAMERA_DISTANCE * Math.cos(elevation);
        return new double[]{horizontal * Math.sin(azimuth), CAMERA_DISTANCE * Math.sin(elevation),
                -horizontal * Math.cos(azimuth)};
    }

    /**
     * Computes the rotation, from world to camera coordinates, of a camera that looks towards a target.
     *
     * @param centre centre of the camera. It must not be on the vertical line of the target.
     * @param target point projected onto the principal point.
     * @param roll   rotation around the principal axis, in radians.
     * @return a 3x3 rotation matrix.
     */
    private static Matrix lookAt(final double[] centre, final double[] target, final double roll) {
        final var forward = normalize(new double[]{target[0] - centre[0], target[1] - centre[1],
                target[2] - centre[2]});
        // cross product of forward with the vertical axis (0, 1, 0)
        final var right = normalize(new double[]{-forward[2], 0.0, forward[0]});
        // cross product of forward with right, which points downwards in the image
        final var down = new double[]{forward[1] * right[2] - forward[2] * right[1],
                forward[2] * right[0] - forward[0] * right[2], forward[0] * right[1] - forward[1] * right[0]};

        final var cos = Math.cos(roll);
        final var sin = Math.sin(roll);
        try {
            final var result = new Matrix(DIMENSIONS, DIMENSIONS);
            for (var i = 0; i < DIMENSIONS; i++) {
                result.setElementAt(0, i, cos * right[i] + sin * down[i]);
                result.setElementAt(1, i, cos * down[i] - sin * right[i]);
                result.setElementAt(2, i, forward[i]);
            }
            return result;
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Normalizes a vector in place.
     *
     * @param vector a non-null vector.
     * @return the same array, with unit norm.
     */
    private static double[] normalize(final double[] vector) {
        final var norm = Math.sqrt(Arrays.stream(vector).map(value -> value * value).sum());
        Arrays.setAll(vector, i -> vector[i] / norm);
        return vector;
    }

    /**
     * Creates the cameras of the scene.
     *
     * @param numberOfViews         number of cameras.
     * @param sharedReferenceCentre whether the second camera has the same centre as the first one.
     * @param scatteredTargets      whether each camera looks at a different point instead of at the origin.
     */
    private void createCameras(
            final int numberOfViews, final boolean sharedReferenceCentre, final boolean scatteredTargets) {
        for (var i = 0; i < numberOfViews; i++) {
            final var azimuth = AZIMUTH_ARC * ((double) i / (numberOfViews - 1) - 1.0 / 2.0);
            var centre = centre(azimuth, ELEVATIONS[i % ELEVATIONS.length]);
            var target = new double[DIMENSIONS];
            if (scatteredTargets) {
                Arrays.setAll(target, j -> targetRandomizer.nextDouble(
                        -SCATTERED_TARGET_HALF_SIDE, SCATTERED_TARGET_HALF_SIDE));
            }
            var roll = ROLL_STEP * i;
            if (i == 1 && sharedReferenceCentre) {
                centre = cameras.getFirst().centre();
                target = SHARED_CENTRE_TARGET;
                roll = cameras.getFirst().roll() + SHARED_CENTRE_ROLL_OFFSET;
            }

            if (i < NUMBER_OF_EXACT_POSES) {
                addExactCamera(centre, target, roll);
            } else {
                addPerturbedCamera(centre, target, roll);
            }
        }
    }

    /**
     * Adds a camera whose initial pose is exact.
     *
     * @param centre exact centre.
     * @param target point the camera looks at.
     * @param roll   roll angle, in radians.
     * @return the position of the new camera.
     */
    private int addExactCamera(final double[] centre, final double[] target, final double roll) {
        final var rotation = lookAt(centre, target, roll);
        return storeCamera(centre, roll, rotation, rotation, centre);
    }

    /**
     * Adds a camera whose initial pose is perturbed.
     *
     * @param centre exact centre.
     * @param target point the camera looks at.
     * @param roll   roll angle, in radians.
     */
    private void addPerturbedCamera(final double[] centre, final double[] target, final double roll) {
        final var rotation = lookAt(centre, target, roll);

        final var rotationVector = new double[DIMENSIONS];
        final var initialCentre = new double[DIMENSIONS];
        for (var i = 0; i < DIMENSIONS; i++) {
            rotationVector[i] = perturbationRandomizer.nextDouble(-ROTATION_PERTURBATION, ROTATION_PERTURBATION);
            initialCentre[i] = centre[i]
                    + perturbationRandomizer.nextDouble(-CENTRE_PERTURBATION, CENTRE_PERTURBATION);
        }
        final var increment = new Quaternion();
        increment.setFromRotationVector(rotationVector);

        try {
            final var initialRotation = increment.asInhomogeneousMatrix().multiplyAndReturnNew(rotation);
            storeCamera(centre, roll, rotation, initialRotation, initialCentre);
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Stores a camera from its exact and initial poses.
     *
     * @param centre          exact centre.
     * @param roll            roll angle, in radians.
     * @param rotation        exact rotation matrix.
     * @param initialRotation initial rotation matrix.
     * @param initialCentre   initial centre.
     * @return the position of the new camera.
     */
    private int storeCamera(final double[] centre, final double roll, final Matrix rotation,
                            final Matrix initialRotation, final double[] initialCentre) {
        final var focalLength = FOCAL_LENGTH * focalLengthFactor;
        try {
            final var truth = new PinholeCamera(
                    new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, PRINCIPAL_POINT_X,
                            PRINCIPAL_POINT_Y, skewness),
                    new MatrixRotation3D(rotation), point(centre));
            final var initial = new PinholeCamera(
                    new PinholeCameraIntrinsicParameters(focalLength, focalLength, PRINCIPAL_POINT_X,
                            PRINCIPAL_POINT_Y, initialSkewness),
                    new MatrixRotation3D(initialRotation), point(initialCentre));
            cameras.add(new SceneCamera(centre, roll, truth, initial));
        } catch (final InvalidRotationMatrixException e) {
            throw new IllegalStateException(e);
        }
        return cameras.size() - 1;
    }

    /**
     * Creates the points of the scene and their samples.
     *
     * @param numberOfPoints number of points.
     * @param viewsPerPoint  number of cameras that observe each point.
     */
    private void createPoints(final int numberOfPoints, final int viewsPerPoint) {
        final var views = new int[cameras.size()];
        Arrays.setAll(views, i -> i);
        for (var i = 0; i < numberOfPoints; i++) {
            // partial shuffle: the first positions get a random choice of different views
            for (var j = 0; j < viewsPerPoint; j++) {
                final var other = j + geometryRandomizer.nextInt(views.length - j);
                final var swap = views[j];
                views[j] = views[other];
                views[other] = swap;
            }
            final var observers = Arrays.copyOf(views, viewsPerPoint);
            Arrays.sort(observers);
            addPoint(observers);
        }
    }

    /**
     * Displaces a fraction of the samples, each in a random direction.
     *
     * @param displacedFraction fraction of the samples to displace.
     * @param displacement      distance they are moved, in pixels.
     */
    private void displaceSamples(final double displacedFraction, final double displacement) {
        final var count = Math.round(displacedFraction * samples.size());
        var done = 0;
        while (done < count) {
            final var position = displacementRandomizer.nextInt(samples.size());
            final var sample = samples.get(position);
            if (!sample.displaced()) {
                final var angle = displacementRandomizer.nextDouble(0.0, 2.0 * Math.PI);
                samples.set(position, new SceneSample(sample.camera(), sample.point(),
                        sample.x() + displacement * Math.cos(angle),
                        sample.y() + displacement * Math.sin(angle), true));
                done++;
            }
        }
    }

    /**
     * Input of an adjustment. Its lists cannot be modified; its elements are the mutable beans of the library.
     *
     * @param cameras          initial cameras.
     * @param points           initial points.
     * @param samples          samples, ordered by point; their points are instances of {@code points}.
     * @param displacedSamples samples of {@code samples} that have been displaced.
     */
    record SceneInput(List<EstimatedCamera> cameras, List<ReconstructedPoint3D> points, List<Sample2D> samples,
                      List<Sample2D> displacedSamples) {

        /**
         * Copies the lists.
         */
        SceneInput {
            cameras = List.copyOf(cameras);
            points = List.copyOf(points);
            samples = List.copyOf(samples);
            displacedSamples = List.copyOf(displacedSamples);
        }

        /**
         * Creates an in-memory input with these cameras, points and samples.
         *
         * @return the input of the adjuster.
         */
        InMemoryBundleAdjusterInput toInput() {
            return new InMemoryBundleAdjusterInput(cameras, points, samples);
        }
    }

    /**
     * Builder of scenes.
     */
    static final class Builder {

        /**
         * Default number of views.
         */
        private static final int DEFAULT_VIEWS = 5;

        /**
         * Default number of points.
         */
        private static final int DEFAULT_POINTS = 200;

        /**
         * Default displacement of the displaced samples, in pixels.
         */
        private static final double DEFAULT_DISPLACEMENT = 50.0;

        /**
         * Number of views.
         */
        private int views = DEFAULT_VIEWS;

        /**
         * Number of points.
         */
        private int points = DEFAULT_POINTS;

        /**
         * Number of views that observe each point, or 0 for all of them.
         */
        private int viewsPerPoint;

        /**
         * Seed of the random sequences.
         */
        private long seed = 1L;

        /**
         * Standard deviation of the noise of each coordinate of the samples, in pixels.
         */
        private double noise;

        /**
         * Fraction of the samples that are displaced.
         */
        private double displacedFraction;

        /**
         * Distance the displaced samples are moved, in pixels.
         */
        private double displacement = DEFAULT_DISPLACEMENT;

        /**
         * Factor applied to the focal lengths of the initial cameras.
         */
        private double focalLengthFactor = 1.0;

        /**
         * Skewness of the exact cameras.
         */
        private double skewness;

        /**
         * Skewness of the initial cameras.
         */
        private double initialSkewness;

        /**
         * Whether the second camera has the same centre as the first one.
         */
        private boolean sharedReferenceCentre;

        /**
         * Whether each camera looks at a different point.
         */
        private boolean scatteredTargets;

        /**
         * Constructor.
         */
        private Builder() {
        }

        /**
         * Sets the number of views.
         *
         * @param views at least 2.
         * @return this builder.
         */
        Builder views(final int views) {
            this.views = views;
            return this;
        }

        /**
         * Sets the number of points.
         *
         * @param points zero or more.
         * @return this builder.
         */
        Builder points(final int points) {
            this.points = points;
            return this;
        }

        /**
         * Sets the number of views, chosen at random, that observe each point. By default all views observe it.
         *
         * @param viewsPerPoint between 1 and the number of views.
         * @return this builder.
         */
        Builder viewsPerPoint(final int viewsPerPoint) {
            this.viewsPerPoint = viewsPerPoint;
            return this;
        }

        /**
         * Sets the seed of the random sequences.
         *
         * @param seed any value.
         * @return this builder.
         */
        Builder seed(final long seed) {
            this.seed = seed;
            return this;
        }

        /**
         * Sets the standard deviation of the noise added to each coordinate of the samples.
         *
         * @param noise standard deviation in pixels, zero for no noise.
         * @return this builder.
         */
        Builder noise(final double noise) {
            this.noise = noise;
            return this;
        }

        /**
         * Sets the fraction of the samples that are displaced.
         *
         * @param displacedFraction between 0 and 1.
         * @return this builder.
         */
        Builder displacedFraction(final double displacedFraction) {
            this.displacedFraction = displacedFraction;
            return this;
        }

        /**
         * Sets the distance the displaced samples are moved.
         *
         * @param displacement distance in pixels.
         * @return this builder.
         */
        Builder displacement(final double displacement) {
            this.displacement = displacement;
            return this;
        }

        /**
         * Sets the factor applied to the focal lengths of all initial cameras.
         *
         * @param focalLengthFactor 1 for exact focal lengths.
         * @return this builder.
         */
        Builder focalLengthFactor(final double focalLengthFactor) {
            this.focalLengthFactor = focalLengthFactor;
            return this;
        }

        /**
         * Sets the skewness of the exact cameras.
         *
         * @param skewness skewness, 0 by default.
         * @return this builder.
         */
        Builder skewness(final double skewness) {
            this.skewness = skewness;
            return this;
        }

        /**
         * Sets the skewness of the initial cameras.
         *
         * @param initialSkewness skewness, 0 by default.
         * @return this builder.
         */
        Builder initialSkewness(final double initialSkewness) {
            this.initialSkewness = initialSkewness;
            return this;
        }

        /**
         * Gives the second camera the same centre as the first one.
         *
         * @return this builder.
         */
        Builder sharedReferenceCentre() {
            sharedReferenceCentre = true;
            return this;
        }

        /**
         * Makes each camera look at a different random point of the cloud instead of at the origin, so that the
         * principal axes do not meet at one point. When they do, intrinsic parameters refined per view cannot be
         * determined from the samples.
         *
         * @return this builder.
         */
        Builder scatteredTargets() {
            scatteredTargets = true;
            return this;
        }

        /**
         * Builds the scene.
         *
         * @return a new scene.
         * @throws IllegalStateException if the number of views is lower than 2 or the number of views per point is not
         *                               between 0 (all views) and the number of views.
         */
        BundleAdjustmentScene build() {
            if (views < NUMBER_OF_EXACT_POSES || viewsPerPoint < 0 || viewsPerPoint > views) {
                throw new IllegalStateException("invalid number of views or views per point");
            }
            return new BundleAdjustmentScene(this);
        }
    }

    /**
     * A camera of the scene.
     *
     * @param centre  exact centre.
     * @param roll    roll angle, in radians.
     * @param truth   exact camera.
     * @param initial initial camera.
     */
    private record SceneCamera(double[] centre, double roll, PinholeCamera truth, PinholeCamera initial) {
    }

    /**
     * A point of the scene.
     *
     * @param truth   exact coordinates.
     * @param initial initial coordinates.
     */
    private record ScenePoint(double[] truth, double[] initial) {
    }

    /**
     * A sample of the scene.
     *
     * @param camera    position of the camera.
     * @param point     position of the point.
     * @param x         horizontal coordinate.
     * @param y         vertical coordinate.
     * @param displaced whether the sample has been displaced.
     */
    private record SceneSample(int camera, int point, double x, double y, boolean displaced) {
    }
}
