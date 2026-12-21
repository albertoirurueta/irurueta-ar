/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.ar.SerializationHelper;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.io.IOException;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.function.Function;
import java.util.stream.LongStream;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Checks that the seed of the configuration reaches the robust estimators created by the re-constructors.
 * The scene is always the same and has noise and outliers, so the sampling of the robust estimators is the only source
 * of randomness, and results change when the sampling does.
 */
class SeededReconstructionTest {

    private static final long SCENE_SEED = 1234L;

    private static final long SEED = 5678L;

    /**
     * Number of other seeds tried to check that sampling matters.
     */
    private static final int NUM_OTHER_SEEDS = 10;

    private static final int NUM_POINTS = 60;

    private static final int NUM_VIEWS = 3;

    private static final double FOCAL_LENGTH = 1000.0;

    private static final double BASELINE = 400.0;

    private static final double NOISE = 0.3;

    private static final double OUTLIER_NOISE = 50.0;

    private static final int OUTLIER_PERIOD = 8;

    private static final double THRESHOLD = 1.5;

    private enum AdditionalCameraMethod {
        EPNP,
        UPNP,
        DLT
    }

    @Test
    void testGetSetSeed() throws IOException, ClassNotFoundException {
        checkSeed(new SparseReconstructorConfiguration());
        checkSeed(new KnownBaselineSparseReconstructorConfiguration());
        checkSeed(new TwoViewsSparseReconstructorConfiguration());
        checkSeed(new KnownBaselineTwoViewsSparseReconstructorConfiguration());
        checkSeed(new PairedViewsSparseReconstructorConfiguration());
    }

    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void testTwoViewsWithSeed(final boolean planar) {
        final var scene = new Scene(planar);
        checkReproducible(seed -> reconstructTwoViews(scene, seed));
    }

    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void testPairedViewsWithSeed(final boolean planar) {
        final var scene = new Scene(planar);
        checkReproducible(seed -> reconstructPairedViews(scene, seed));
    }

    @ParameterizedTest
    @EnumSource(AdditionalCameraMethod.class)
    void testMultipleViewsWithSeed(final AdditionalCameraMethod method) {
        final var scene = new Scene(false);
        checkReproducible(seed -> reconstructMultipleViews(scene, method, seed).fundamentalMatrix);
        checkReproducible(seed -> reconstructMultipleViews(scene, method, seed).cameras);
        checkReproducible(seed -> reconstructMultipleViews(scene, method, seed).points);
    }

    private static <T extends CommonReconstructorConfiguration<T>> void checkSeed(final T configuration)
            throws IOException, ClassNotFoundException {
        // check default value
        assertNull(configuration.getSeed());

        // set new value
        assertSame(configuration, configuration.setSeed(SEED));

        // check correctness
        assertEquals(SEED, configuration.getSeed());

        // check that it is serialized
        final var copy = SerializationHelper.<T>deserialize(SerializationHelper.serialize(configuration));
        assertEquals(SEED, copy.getSeed());

        // set null value
        assertSame(configuration, configuration.setSeed(null));
        assertNull(configuration.getSeed());
    }

    /**
     * Checks that a seed always gives exactly the same result, and that sampling matters for this scene: otherwise the
     * test would also pass if the seed was ignored.
     */
    private static void checkReproducible(final Function<Long, List<Double>> reconstruction) {
        final var expected = reconstruction.apply(SEED);
        assertFalse(expected.isEmpty());
        assertEquals(expected, reconstruction.apply(SEED));
        assertTrue(LongStream.range(0, NUM_OTHER_SEEDS)
                .anyMatch(seed -> !expected.equals(reconstruction.apply(seed))));
    }

    private static <T extends CommonReconstructorConfiguration<T>> void configure(
            final T configuration, final Scene scene, final Long seed) {
        configuration.setGeneralSceneAllowed(!scene.planar)
                .setPlanarSceneAllowed(scene.planar)
                .setRobustFundamentalMatrixEstimatorMethod(RobustEstimatorMethod.RANSAC)
                .setFundamentalMatrixThreshold(THRESHOLD)
                .setRobustPlanarHomographyEstimatorMethod(RobustEstimatorMethod.RANSAC)
                .setPlanarHomographyThreshold(THRESHOLD)
                .setSeed(seed);
    }

    private static List<Double> reconstructTwoViews(final Scene scene, final Long seed) {
        final var configuration = new TwoViewsSparseReconstructorConfiguration();
        configure(configuration, scene, seed);
        configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);
        configuration.setInitialIntrinsic1(scene.intrinsic);
        configuration.setInitialIntrinsic2(scene.intrinsic);

        final var result = new ArrayList<Double>();
        final var listener = listener(TwoViewsSparseReconstructorListener.class, (method, args) -> {
            switch (method) {
                case "hasMoreViewsAvailable":
                    return ((TwoViewsSparseReconstructor) args[0]).getViewCount() < 2;
                case "onRequestSamplesForCurrentView":
                    Scene.<List<Sample2D>>cast(args[2]).addAll(scene.samples((int) args[1], (int) args[1]));
                    break;
                case "onRequestMatches":
                    addMatches(Scene.cast(args[1]), Scene.cast(args[2]), (int) args[3], (int) args[4],
                            Scene.cast(args[5]));
                    break;
                case "onReconstructedPointsEstimated":
                    addPoints(result, Scene.cast(args[2]));
                    break;
                default:
                    break;
            }
            return null;
        });
        new TwoViewsSparseReconstructor(configuration, listener).start();
        return result;
    }

    private static List<Double> reconstructPairedViews(final Scene scene, final Long seed) {
        final var configuration = new PairedViewsSparseReconstructorConfiguration();
        configure(configuration, scene, seed);
        configuration.setPairedCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);
        configuration.setIntrinsicParametersKnown(true);

        final var result = new ArrayList<Double>();
        final var requested = new boolean[1];
        final var listener = listener(PairedViewsSparseReconstructorListener.class, (method, args) -> {
            switch (method) {
                case "hasMoreViewsAvailable":
                    return !requested[0];
                case "onRequestSamplesForCurrentViewPair":
                    requested[0] = true;
                    Scene.<List<Sample2D>>cast(args[3]).addAll(scene.samples(0, (int) args[1]));
                    Scene.<List<Sample2D>>cast(args[4]).addAll(scene.samples(1, (int) args[2]));
                    break;
                case "onRequestMatches":
                    addMatches(Scene.cast(args[3]), Scene.cast(args[4]), (int) args[1], (int) args[2],
                            Scene.cast(args[5]));
                    break;
                case "onEuclideanReconstructedPointsEstimated":
                    addPoints(result, Scene.cast(args[4]));
                    break;
                case "onIntrinsicParametersRequested":
                    return scene.intrinsic;
                case "onBaselineRequested":
                    return BASELINE;
                default:
                    break;
            }
            return null;
        });
        new PairedViewsSparseReconstructor(configuration, listener).start();
        return result;
    }

    /**
     * Reconstructs three views. The camera of the third one is estimated with the provided method, and points are
     * triangulated again using all of them.
     */
    private static MultipleViewsResult reconstructMultipleViews(
            final Scene scene, final AdditionalCameraMethod cameraMethod, final Long seed) {
        final var configuration = new SparseReconstructorConfiguration();
        configure(configuration, scene, seed);
        configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);
        configuration.setInitialIntrinsic1(scene.intrinsic);
        configuration.setInitialIntrinsic2(scene.intrinsic);
        configuration.setAdditionalCamerasIntrinsics(scene.intrinsic);
        configuration.setUseEPnPForAdditionalCamerasEstimation(cameraMethod == AdditionalCameraMethod.EPNP);
        configuration.setUseUPnPForAdditionalCamerasEstimation(cameraMethod == AdditionalCameraMethod.UPNP);
        configuration.setUseDAQForAdditionalCamerasIntrinics(false);
        configuration.setUseDIACForAdditionalCamerasIntrinsics(false);
        configuration.setAdditionalCamerasRobustEstimationMethod(RobustEstimatorMethod.RANSAC);
        configuration.setAdditionalCamerasThreshold(THRESHOLD);
        configuration.setPointTriangulatorThreshold(THRESHOLD);

        final var result = new MultipleViewsResult();
        final var cameras = new HashMap<Integer, EstimatedCamera>();
        final var samples = new HashMap<Integer, List<Sample2D>>();
        final var listener = listener(SparseReconstructorListener.class, (method, args) -> {
            switch (method) {
                case "hasMoreViewsAvailable":
                    return samples.size() < NUM_VIEWS;
                case "onRequestSamples":
                    final var currentViewId = (int) args[2];
                    if (!samples.isEmpty()) {
                        Scene.<List<Sample2D>>cast(args[3]).addAll(samples.get((int) args[1]));
                    }
                    samples.put(currentViewId, scene.samples(currentViewId, currentViewId));
                    Scene.<List<Sample2D>>cast(args[4]).addAll(samples.get(currentViewId));
                    break;
                case "onRequestMatches":
                    addTracks(samples, cameras, (int) args[5], Scene.cast(args[6]));
                    break;
                case "onFundamentalMatrixEstimated":
                    addAll(result.fundamentalMatrix, ((EstimatedFundamentalMatrix) args[1]).getFundamentalMatrix()
                            .getInternalMatrix().getBuffer());
                    break;
                case "onMetricCameraEstimated":
                    cameras.put((int) args[1], (EstimatedCamera) args[3]);
                    cameras.put((int) args[2], (EstimatedCamera) args[4]);
                    addAll(result.cameras, ((EstimatedCamera) args[4]).getCamera().getInternalMatrix().getBuffer());
                    break;
                case "onMetricReconstructedPointsEstimated":
                    addPoints(result.points, Scene.cast(args[2]));
                    break;
                default:
                    break;
            }
            return null;
        });
        new SparseReconstructor(configuration, listener).start();
        assertEquals(NUM_VIEWS, cameras.size());
        return result;
    }

    @SuppressWarnings("unchecked")
    private static <L> L listener(final Class<L> type, final Handler handler) {
        return (L) Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type},
                (proxy, method, args) -> handler.handle(method.getName(), args));
    }

    private static void addMatches(
            final List<Sample2D> samples1, final List<Sample2D> samples2, final int viewId1, final int viewId2,
            final List<MatchedSamples> matches) {
        for (var i = 0; i < samples1.size(); i++) {
            final var match = new MatchedSamples();
            match.setSamples(new Sample2D[]{samples1.get(i), samples2.get(i)});
            match.setViewIds(new int[]{viewId1, viewId2});
            matches.add(match);
        }
    }

    /**
     * Matches the samples of all the views up to the current one.
     */
    private static void addTracks(
            final Map<Integer, List<Sample2D>> samples, final Map<Integer, EstimatedCamera> cameras,
            final int currentViewId, final List<MatchedSamples> matches) {
        for (var i = 0; i < NUM_POINTS; i++) {
            final var track = new Sample2D[currentViewId + 1];
            final var viewIds = new int[currentViewId + 1];
            for (var viewId = 0; viewId <= currentViewId; viewId++) {
                track[viewId] = samples.get(viewId).get(i);
                viewIds[viewId] = viewId;
            }

            final var match = new MatchedSamples();
            match.setSamples(track);
            match.setViewIds(viewIds);
            if (!cameras.isEmpty()) {
                final var estimatedCameras = new EstimatedCamera[currentViewId];
                for (var viewId = 0; viewId < currentViewId; viewId++) {
                    estimatedCameras[viewId] = cameras.get(viewId);
                }
                match.setCameras(estimatedCameras);
                match.setReconstructedPoint(track[currentViewId - 1].getReconstructedPoint());
            }
            matches.add(match);
        }
    }

    private static void addPoints(final List<Double> result, final List<ReconstructedPoint3D> points) {
        for (final var point : points) {
            final var p = point.getPoint();
            addAll(result, p.getInhomX(), p.getInhomY(), p.getInhomZ());
        }
    }

    private static void addAll(final List<Double> result, final double... values) {
        for (final var value : values) {
            result.add(value);
        }
    }

    @FunctionalInterface
    private interface Handler {
        Object handle(String method, Object[] args) throws Exception;
    }

    private static final class MultipleViewsResult {
        private final List<Double> fundamentalMatrix = new ArrayList<>();
        private final List<Double> cameras = new ArrayList<>();
        private final List<Double> points = new ArrayList<>();
    }

    /**
     * Projections in three views of random points, with noise and outliers.
     */
    private static final class Scene {
        private final boolean planar;

        private final PinholeCameraIntrinsicParameters intrinsic = new PinholeCameraIntrinsicParameters(
                FOCAL_LENGTH, FOCAL_LENGTH, 0.0, 0.0, 0.0);

        private final List<List<Point2D>> views = new ArrayList<>();

        private Scene(final boolean planar) {
            this.planar = planar;

            final var random = new Random(SCENE_SEED);
            final var randomizer = new UniformRandomizer(random);
            final var noise = new GaussianRandomizer(random, 0.0, NOISE);
            final var outlierNoise = new GaussianRandomizer(random, 0.0, OUTLIER_NOISE);

            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < NUM_POINTS; i++) {
                final var x = randomizer.nextDouble(-1000.0, 1000.0);
                final var y = randomizer.nextDouble(-1000.0, 1000.0);
                final var z = planar ? 4000.0 + 0.3 * x + 0.2 * y : randomizer.nextDouble(3000.0, 5000.0);
                points3D.add(new InhomogeneousPoint3D(x, y, z));
            }

            for (var view = 0; view < NUM_VIEWS; view++) {
                final var camera = new PinholeCamera(intrinsic,
                        new MatrixRotation3D(0.02 * view, -0.05 * view, 0.03 * view),
                        new InhomogeneousPoint3D(400.0 * view, 150.0 * view * view, 100.0 * view));
                final var points2D = new ArrayList<Point2D>();
                for (var i = 0; i < NUM_POINTS; i++) {
                    final var point = camera.project(points3D.get(i));
                    final var error = view > 0 && i % OUTLIER_PERIOD == view ? outlierNoise : noise;
                    points2D.add(new InhomogeneousPoint2D(point.getInhomX() + error.nextDouble(),
                            point.getInhomY() + error.nextDouble()));
                }
                views.add(points2D);
            }
        }

        private List<Sample2D> samples(final int view, final int viewId) {
            final var result = new ArrayList<Sample2D>();
            for (final var point : views.get(view)) {
                final var sample = new Sample2D();
                sample.setPoint(point);
                sample.setViewId(viewId);
                result.add(sample);
            }
            return result;
        }

        @SuppressWarnings("unchecked")
        private static <T> T cast(final Object value) {
            return (T) value;
        }
    }
}
