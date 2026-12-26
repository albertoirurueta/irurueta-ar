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
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.MetricTransformation3DEstimator;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import java.util.stream.IntStream;

/**
 * Seeded synthetic sequence of views for the tests of the sparse reconstructors.
 *
 * <p>A camera with known intrinsic parameters moves along a path around a cloud of points, changing its distance,
 * elevation and orientation on every view. Views are identified by their position in the sequence, starting at 0, and
 * points by their position, starting at 0. Every point is seen by the same number of consecutive views, and the first
 * view of the points is spread evenly along the sequence, so that every view shares points with the previous one. The
 * whole scene is scaled so that the distance between the centres of the first two cameras is the requested baseline,
 * which does not change the images.
 *
 * <p>The samples of a view have as id the index of their point as text. Every call returns new instances, so a test can
 * discard or modify them. Noise and displacement of samples are decided when the scene is built.
 *
 * <p>The same parameters always give the same scene. Geometry, noise and displacement of samples use separate random
 * sequences, so that, for instance, adding noise does not change the cameras or the points.
 */
final class SequenceScene {

    /**
     * Minimum number of points that are first seen by each view where points appear.
     */
    private static final int MINIMUM_SHARED_POINTS = 8;

    /**
     * Minimum number of cameras needed to align estimated cameras with the true ones.
     */
    private static final int MINIMUM_ALIGNED_CAMERAS = 3;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Half of the side of the cube, centred at the origin, that contains the points before scaling the scene.
     */
    private static final double CLOUD_HALF_SIDE = 1.5;

    /**
     * Mean distance from the camera centres to the origin before scaling the scene.
     */
    private static final double CAMERA_DISTANCE = 10.0;

    /**
     * Amplitude of the variation of the distance from the camera centres to the origin.
     */
    private static final double DISTANCE_AMPLITUDE = 1.0;

    /**
     * Increment, in radians, of the phase of the distance variation between consecutive views.
     */
    private static final double DISTANCE_FREQUENCY = 0.7;

    /**
     * Maximum random offset of the distance from a camera centre to the origin.
     */
    private static final double DISTANCE_JITTER = 0.2;

    /**
     * Angle, in radians, between the azimuths of consecutive cameras.
     */
    private static final double AZIMUTH_STEP = Math.toRadians(8.0);

    /**
     * Amplitude, in radians, of the variation of the elevation of the cameras.
     */
    private static final double ELEVATION_AMPLITUDE = Math.toRadians(15.0);

    /**
     * Increment, in radians, of the phase of the elevation variation between consecutive views.
     */
    private static final double ELEVATION_FREQUENCY = 0.9;

    /**
     * Maximum random offset, in radians, of the elevation of a camera.
     */
    private static final double ELEVATION_JITTER = Math.toRadians(2.0);

    /**
     * Maximum offset from the origin, on each coordinate, of the point looked at by a camera. Cameras look at different
     * points so that their principal axes do not meet, which would be a critical motion for self-calibration.
     */
    private static final double TARGET_HALF_SIDE = 0.8;

    /**
     * Maximum roll angle of the cameras, in radians.
     */
    private static final double MAXIMUM_ROLL = Math.toRadians(20.0);

    /**
     * Intrinsic parameters of all cameras.
     */
    private final PinholeCameraIntrinsicParameters intrinsics;

    /**
     * Number of consecutive views that see each point.
     */
    private final int viewsPerPoint;

    /**
     * Exact cameras, one per view.
     */
    private final List<PinholeCamera> cameras = new ArrayList<>();

    /**
     * Exact points.
     */
    private final List<Point3D> points = new ArrayList<>();

    /**
     * Observations of each view, sorted by point index.
     */
    private final List<List<Observation>> observations = new ArrayList<>();

    /**
     * Builds a scene.
     *
     * @param parameters parameters of the scene.
     */
    private SequenceScene(final Builder parameters) {
        intrinsics = parameters.intrinsics.copy();
        viewsPerPoint = parameters.resolvedViewsPerPoint();

        final var seeds = new Random(parameters.seed);
        final var geometryRandomizer = new UniformRandomizer(new Random(seeds.nextLong()));
        final var noiseRandomizer = new GaussianRandomizer(new Random(seeds.nextLong()));
        final var displacementRandomizer = new UniformRandomizer(new Random(seeds.nextLong()));

        createGeometry(parameters, geometryRandomizer);
        createObservations(parameters.noise, noiseRandomizer);
        displaceObservations(parameters.displacedFraction, parameters.displacement, displacementRandomizer);
    }

    /**
     * Creates a builder of scenes with the default parameters: 10 views, 200 points seen by 6 consecutive views (or all
     * of them in shorter sequences), seed 1, no noise, no displaced samples, a baseline of 1 and cameras with a focal
     * length of 1000 pixels, no skewness and the principal point at the origin of the image.
     *
     * @return a new builder.
     */
    static Builder builder() {
        return new Builder();
    }

    /**
     * Gets the number of views.
     *
     * @return the number of views.
     */
    int getNumberOfViews() {
        return cameras.size();
    }

    /**
     * Gets the number of points.
     *
     * @return the number of points.
     */
    int getNumberOfPoints() {
        return points.size();
    }

    /**
     * Gets the number of consecutive views that see each point.
     *
     * @return the number of views per point.
     */
    int getViewsPerPoint() {
        return viewsPerPoint;
    }

    /**
     * Gets the intrinsic parameters of all cameras.
     *
     * @return a copy of the intrinsic parameters.
     */
    PinholeCameraIntrinsicParameters getIntrinsics() {
        return intrinsics.copy();
    }

    /**
     * Gets the exact cameras.
     *
     * @return copies of the exact cameras, ordered by view.
     */
    List<PinholeCamera> getTrueCameras() {
        return cameras.stream().map(PinholeCamera::copy).toList();
    }

    /**
     * Gets the exact points.
     *
     * @return copies of the exact points, ordered by point index.
     */
    List<Point3D> getTruePoints() {
        return points.stream().<Point3D>map(InhomogeneousPoint3D::new).toList();
    }

    /**
     * Gets the indices of the points seen by a view.
     *
     * @param view view.
     * @return indices of the points, in ascending order.
     */
    List<Integer> getPointIndices(final int view) {
        return observations.get(view).stream().map(Observation::point).toList();
    }

    /**
     * Creates the samples of a view. Every call returns new instances with the same values.
     *
     * @param view view, which is also set as view id of the samples.
     * @return the samples, ordered by point index, with the point index as id.
     */
    List<Sample2D> createViewSamples(final int view) {
        return observations.get(view).stream().map(observation -> createSample(view, observation)).toList();
    }

    /**
     * Creates the matches of a view with all the previous ones. There is one match for each point of the view that is
     * also seen by an earlier view. Its samples are ordered by view: the earlier ones only have id and view id, and the
     * last one is the sample of this view. All instances are new and no camera or reconstructed point is set.
     *
     * @param view view, 0 gives no matches.
     * @return the matches, ordered by point index.
     */
    List<MatchedSamples> createMatches(final int view) {
        final var result = new ArrayList<MatchedSamples>();
        for (final var observation : observations.get(view)) {
            final var firstView = firstView(observation.point());
            if (firstView == view) {
                continue;
            }

            final var viewIds = IntStream.rangeClosed(firstView, view).toArray();
            final var samples = new Sample2D[viewIds.length];
            for (var i = 0; i < viewIds.length - 1; i++) {
                samples[i] = new Sample2D();
                samples[i].setId(String.valueOf(observation.point()));
                samples[i].setViewId(viewIds[i]);
            }
            samples[viewIds.length - 1] = createSample(view, observation);

            final var match = new MatchedSamples();
            match.setSamples(samples);
            match.setViewIds(viewIds);
            result.add(match);
        }
        return result;
    }

    /**
     * Indicates whether the sample of a point in a view has been displaced.
     *
     * @param view  view.
     * @param point point index.
     * @return true if displaced, false if not or if the view does not see the point.
     */
    boolean isDisplaced(final int view, final int point) {
        return observations.get(view).stream()
                .anyMatch(observation -> observation.point() == point && observation.displaced());
    }

    /**
     * Indicates whether a sample has been displaced.
     *
     * @param sample a sample of this scene, identified by its view id and id.
     * @return true if displaced.
     */
    boolean isDisplaced(final Sample2D sample) {
        return isDisplaced(sample.getViewId(), Integer.parseInt(sample.getId()));
    }

    /**
     * Computes the root mean square distance between the centres of estimated cameras and the true ones, after aligning
     * the estimated centres with the true ones with a metric transformation (rotation, translation and scale).
     *
     * @param estimatedCameras at least 3 cameras, whose view ids are the views of this scene.
     * @return the root mean square distance, in the units of the scene.
     * @throws IllegalArgumentException if fewer than 3 cameras are given.
     * @throws IllegalStateException    if the cameras cannot be aligned.
     */
    double centreError(final List<EstimatedCamera> estimatedCameras) {
        if (estimatedCameras.size() < MINIMUM_ALIGNED_CAMERAS) {
            throw new IllegalArgumentException("at least 3 cameras are required");
        }

        try {
            final var estimatedCentres = new ArrayList<Point3D>(estimatedCameras.size());
            final var trueCentres = new ArrayList<Point3D>(estimatedCameras.size());
            for (final var camera : estimatedCameras) {
                estimatedCentres.add(centre(camera.getCamera()));
                trueCentres.add(centre(cameras.get(camera.getViewId())));
            }

            // weak minimum size also accepts coplanar centres
            final var transformation = new MetricTransformation3DEstimator(estimatedCentres, trueCentres, true)
                    .estimate();

            var sum = 0.0;
            for (var i = 0; i < estimatedCentres.size(); i++) {
                final var aligned = new InhomogeneousPoint3D();
                transformation.transform(estimatedCentres.get(i), aligned);
                final var distance = aligned.distanceTo(trueCentres.get(i));
                sum += distance * distance;
            }
            return Math.sqrt(sum / estimatedCentres.size());
        } catch (final CameraException | NotAvailableException | LockedException | NotReadyException
                       | CoincidentPointsException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Gets the centre of a camera.
     *
     * @param camera a camera.
     * @return its centre.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the centre cannot be computed.
     */
    private static Point3D centre(final PinholeCamera camera) throws CameraException, NotAvailableException {
        final var copy = camera.copy();
        copy.decompose(false, true);
        return copy.getCameraCenter();
    }

    /**
     * Computes the rotation, from world to camera coordinates, of a camera that looks towards a target.
     *
     * @param centre centre of the camera. It must not be on the vertical line of the target.
     * @param target point projected onto the principal point.
     * @param roll   rotation around the principal axis, in radians.
     * @return a 3x3 rotation matrix.
     * @throws AlgebraException never thrown.
     */
    private static Matrix lookAt(final double[] centre, final double[] target, final double roll)
            throws AlgebraException {
        final var forward = normalize(new double[]{target[0] - centre[0], target[1] - centre[1],
                target[2] - centre[2]});
        // cross product of forward with the vertical axis (0, 1, 0)
        final var right = normalize(new double[]{-forward[2], 0.0, forward[0]});
        // cross product of forward with right, which points downwards in the image
        final var down = new double[]{forward[1] * right[2] - forward[2] * right[1],
                forward[2] * right[0] - forward[0] * right[2], forward[0] * right[1] - forward[1] * right[0]};

        final var cos = Math.cos(roll);
        final var sin = Math.sin(roll);
        final var result = new Matrix(DIMENSIONS, DIMENSIONS);
        for (var i = 0; i < DIMENSIONS; i++) {
            result.setElementAt(0, i, cos * right[i] + sin * down[i]);
            result.setElementAt(1, i, cos * down[i] - sin * right[i]);
            result.setElementAt(2, i, forward[i]);
        }
        return result;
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
     * Creates a new sample of an observation.
     *
     * @param view        view of the observation.
     * @param observation observation.
     * @return the sample.
     */
    private static Sample2D createSample(final int view, final Observation observation) {
        final var sample = new Sample2D();
        sample.setId(String.valueOf(observation.point()));
        sample.setViewId(view);
        sample.setPoint(new InhomogeneousPoint2D(observation.x(), observation.y()));
        return sample;
    }

    /**
     * Gets the first view that sees a point.
     *
     * @param point point index.
     * @return the first view.
     */
    private int firstView(final int point) {
        return point % (cameras.size() - viewsPerPoint + 1);
    }

    /**
     * Creates the exact cameras and points, scaled so that the first two cameras are separated by the baseline.
     *
     * @param parameters parameters of the scene.
     * @param randomizer sequence of the geometry.
     */
    private void createGeometry(final Builder parameters, final UniformRandomizer randomizer) {
        final var centres = new double[parameters.views][];
        final var targets = new double[parameters.views][DIMENSIONS];
        final var rolls = new double[parameters.views];
        for (var i = 0; i < parameters.views; i++) {
            final var azimuth = AZIMUTH_STEP * i;
            final var elevation = ELEVATION_AMPLITUDE * Math.sin(ELEVATION_FREQUENCY * i)
                    + randomizer.nextDouble(-ELEVATION_JITTER, ELEVATION_JITTER);
            final var distance = CAMERA_DISTANCE + DISTANCE_AMPLITUDE * Math.cos(DISTANCE_FREQUENCY * i)
                    + randomizer.nextDouble(-DISTANCE_JITTER, DISTANCE_JITTER);
            final var horizontal = distance * Math.cos(elevation);
            centres[i] = new double[]{horizontal * Math.sin(azimuth), distance * Math.sin(elevation),
                    -horizontal * Math.cos(azimuth)};
            Arrays.setAll(targets[i], j -> randomizer.nextDouble(-TARGET_HALF_SIDE, TARGET_HALF_SIDE));
            rolls[i] = randomizer.nextDouble(-MAXIMUM_ROLL, MAXIMUM_ROLL);
        }

        final var scale = parameters.baseline / new InhomogeneousPoint3D(centres[0][0], centres[0][1], centres[0][2])
                .distanceTo(new InhomogeneousPoint3D(centres[1][0], centres[1][1], centres[1][2]));

        try {
            for (var i = 0; i < parameters.views; i++) {
                final var rotation = new MatrixRotation3D(lookAt(centres[i], targets[i], rolls[i]));
                final var centre = new InhomogeneousPoint3D(scale * centres[i][0], scale * centres[i][1],
                        scale * centres[i][2]);
                cameras.add(new PinholeCamera(intrinsics, rotation, centre));
            }
        } catch (final AlgebraException | InvalidRotationMatrixException e) {
            throw new IllegalStateException(e);
        }

        final var halfSide = scale * CLOUD_HALF_SIDE;
        for (var i = 0; i < parameters.points; i++) {
            points.add(new InhomogeneousPoint3D(randomizer.nextDouble(-halfSide, halfSide),
                    randomizer.nextDouble(-halfSide, halfSide), randomizer.nextDouble(-halfSide, halfSide)));
        }
    }

    /**
     * Projects every point on the views that see it, adding noise.
     *
     * @param noise      standard deviation of the noise of each coordinate, in pixels.
     * @param randomizer sequence of the noise.
     */
    private void createObservations(final double noise, final GaussianRandomizer randomizer) {
        for (var view = 0; view < cameras.size(); view++) {
            observations.add(new ArrayList<>());
        }

        final var projection = new InhomogeneousPoint2D();
        for (var point = 0; point < points.size(); point++) {
            final var firstView = firstView(point);
            for (var view = firstView; view < firstView + viewsPerPoint; view++) {
                cameras.get(view).project(points.get(point), projection);
                final var x = projection.getInhomX() + noise * randomizer.nextDouble();
                final var y = projection.getInhomY() + noise * randomizer.nextDouble();
                observations.get(view).add(new Observation(point, x, y, false));
            }
        }
    }

    /**
     * Displaces a fraction of all the observations, each in a random direction.
     *
     * @param displacedFraction fraction of the observations to displace.
     * @param displacement      distance they are moved, in pixels.
     * @param randomizer        sequence of the displacement.
     */
    private void displaceObservations(
            final double displacedFraction, final double displacement, final UniformRandomizer randomizer) {
        final var total = observations.stream().mapToInt(List::size).sum();
        final var count = Math.round(displacedFraction * total);
        var done = 0;
        while (done < count) {
            final var view = observations.get(randomizer.nextInt(observations.size()));
            final var position = randomizer.nextInt(view.size());
            final var observation = view.get(position);
            if (!observation.displaced()) {
                final var angle = randomizer.nextDouble(0.0, 2.0 * Math.PI);
                view.set(position, new Observation(observation.point(),
                        observation.x() + displacement * Math.cos(angle),
                        observation.y() + displacement * Math.sin(angle), true));
                done++;
            }
        }
    }

    /**
     * Builder of scenes.
     */
    static final class Builder {

        /**
         * Default number of views.
         */
        private static final int DEFAULT_VIEWS = 10;

        /**
         * Default number of points.
         */
        private static final int DEFAULT_POINTS = 200;

        /**
         * Default number of consecutive views that see each point.
         */
        private static final int DEFAULT_VIEWS_PER_POINT = 6;

        /**
         * Default distance between the centres of the first two cameras.
         */
        private static final double DEFAULT_BASELINE = 1.0;

        /**
         * Default displacement of the displaced samples, in pixels.
         */
        private static final double DEFAULT_DISPLACEMENT = 50.0;

        /**
         * Default focal length of the cameras, in pixels.
         */
        private static final double DEFAULT_FOCAL_LENGTH = 1000.0;

        /**
         * Number of views.
         */
        private int views = DEFAULT_VIEWS;

        /**
         * Number of points.
         */
        private int points = DEFAULT_POINTS;

        /**
         * Number of consecutive views that see each point, or null for the default.
         */
        private Integer viewsPerPoint;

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
         * Distance between the centres of the first two cameras.
         */
        private double baseline = DEFAULT_BASELINE;

        /**
         * Intrinsic parameters of all cameras.
         */
        private PinholeCameraIntrinsicParameters intrinsics = new PinholeCameraIntrinsicParameters(
                DEFAULT_FOCAL_LENGTH, DEFAULT_FOCAL_LENGTH, 0.0, 0.0, 0.0);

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
         * @param points at least 8 for each view where points appear for the first time, that is,
         *               {@code 8 * (views - viewsPerPoint + 1)}.
         * @return this builder.
         */
        Builder points(final int points) {
            this.points = points;
            return this;
        }

        /**
         * Sets the number of consecutive views that see each point. A reconstructor needs at least 3, so that a new view
         * sees points already reconstructed.
         *
         * @param viewsPerPoint between 2 and the number of views.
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
         * Sets the distance between the centres of the first two cameras, which sets the scale of the whole scene.
         *
         * @param baseline a positive distance.
         * @return this builder.
         */
        Builder baseline(final double baseline) {
            this.baseline = baseline;
            return this;
        }

        /**
         * Sets the intrinsic parameters of all cameras.
         *
         * @param intrinsics non-null intrinsic parameters.
         * @return this builder.
         */
        Builder intrinsics(final PinholeCameraIntrinsicParameters intrinsics) {
            this.intrinsics = intrinsics.copy();
            return this;
        }

        /**
         * Builds the scene.
         *
         * @return a new scene.
         * @throws IllegalStateException if the parameters are not valid.
         */
        SequenceScene build() {
            final var perPoint = resolvedViewsPerPoint();
            if (views < 2 || perPoint < 2 || perPoint > views
                    || points < MINIMUM_SHARED_POINTS * (views - perPoint + 1)) {
                throw new IllegalStateException("invalid number of views, points or views per point");
            }
            if (noise < 0.0 || displacedFraction < 0.0 || displacedFraction > 1.0 || baseline <= 0.0) {
                throw new IllegalStateException("invalid noise, displaced fraction or baseline");
            }
            return new SequenceScene(this);
        }

        /**
         * Gets the number of views per point to be used.
         *
         * @return the value that has been set, or the default limited to the number of views.
         */
        private int resolvedViewsPerPoint() {
            return viewsPerPoint != null ? viewsPerPoint : Math.min(DEFAULT_VIEWS_PER_POINT, views);
        }
    }

    /**
     * The observation of a point in a view.
     *
     * @param point     point index.
     * @param x         horizontal coordinate.
     * @param y         vertical coordinate.
     * @param displaced whether the observation has been displaced.
     */
    private record Observation(int point, double x, double y, boolean displaced) {
    }
}
