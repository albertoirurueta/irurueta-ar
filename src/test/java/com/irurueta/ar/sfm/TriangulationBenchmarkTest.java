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

import com.irurueta.ar.BenchmarkHelper;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Measures the time taken to triangulate a point, depending on the number of views of its track and on the
 * triangulator. It only runs on request:
 * <pre>mvn test -Djacoco.skip -Dtest=TriangulationBenchmarkTest -Dbenchmark=true -P '!extras'</pre>
 * Results are logged and written as a Markdown table to {@code target/benchmark/triangulation.md}. Nothing about the
 * times is asserted, they are meant to be read (and pasted into the documentation).
 */
@EnabledIfSystemProperty(named = "benchmark", matches = "true")
class TriangulationBenchmarkTest {

    /**
     * Name of the file where results are written.
     */
    private static final String OUTPUT_FILE = "triangulation.md";

    /**
     * Number of points triangulated on each run.
     */
    private static final int POINTS = 1000;

    /**
     * Numbers of views of the measured tracks, in ascending order.
     */
    private static final List<Integer> TRACK_LENGTHS = List.of(2, 3, 10);

    /**
     * Noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Seed of the robust triangulator.
     */
    private static final long SEED = 1L;

    /**
     * Quality score of every view, so that none is preferred by the robust triangulator.
     */
    private static final double QUALITY_SCORE = 1.0;

    /**
     * Microseconds in a second.
     */
    private static final double MICROS_PER_SECOND = 1e6;

    /**
     * Measures the time per point of every triangulator for every track length, and writes the results. Every point
     * must be triangulated.
     *
     * @throws IOException     if the results cannot be written.
     * @throws CameraException if a camera cannot be normalized.
     * @throws LockedException never thrown, since triangulators are configured before being used.
     */
    @Test
    void triangulate_whenTrackLengthAndTriangulatorChange_recordsTime()
            throws IOException, CameraException, LockedException {
        // every point is seen by all views, and a shorter track uses the first ones
        final var views = TRACK_LENGTHS.getLast();
        final var scene = SequenceScene.builder().views(views).points(POINTS).viewsPerPoint(views).noise(NOISE)
                .build();
        final var samples = IntStream.range(0, views).mapToObj(scene::createViewSamples).toList();
        final var cameras = scene.getTrueCameras();
        for (final var camera : cameras) {
            // triangulators do this on first use, which must not be timed
            camera.normalize();
            camera.fixCameraSign();
        }

        final var markdown = new StringBuilder("# Time of the triangulation of a point\n\n")
                .append(POINTS).append(" points, ").append(NOISE).append(" px of noise. LMSE triangulators use all ")
                .append("the views of the track, the robust one is PROMedS with equal quality scores. Median of ")
                .append(BenchmarkHelper.MEASURED_RUNS).append(" runs after ").append(BenchmarkHelper.WARM_UP_RUNS)
                .append(" warm-up runs, ").append(BenchmarkHelper.environment()).append(".\n\n")
                .append("| Views of the track | Triangulator | Median time per point (µs) |\n")
                .append("|---|---|---|\n");

        final var variants = new ArrayList<Variant>();
        for (final var length : TRACK_LENGTHS) {
            final var tracks = IntStream.range(0, POINTS)
                    .mapToObj(point -> IntStream.range(0, length)
                            .mapToObj(view -> samples.get(view).get(point).getPoint())
                            .toList())
                    .toList();
            final var trackCameras = cameras.subList(0, length);

            for (final var method : Method.values()) {
                variants.add(new Variant(length, method, createTriangulation(method, trackCameras), tracks));
            }
        }

        final var results = new Point3D[POINTS];
        // all the variants share code, which must be compiled before the first one is measured
        for (var i = 0; i < BenchmarkHelper.WARM_UP_RUNS; i++) {
            for (final var variant : variants) {
                triangulate(variant.triangulation(), variant.tracks(), results);
            }
        }

        for (final var variant : variants) {
            Arrays.fill(results, null);

            final var seconds = BenchmarkHelper.medianSeconds(
                    () -> triangulate(variant.triangulation(), variant.tracks(), results));

            assertTrue(Arrays.stream(results).allMatch(Objects::nonNull));
            markdown.append(String.format(Locale.ROOT, "| %d | %s | %.2f |\n", variant.length(),
                    variant.method().title, seconds * MICROS_PER_SECOND / POINTS));
        }

        BenchmarkHelper.write(OUTPUT_FILE, markdown.toString());
    }

    /**
     * Creates a triangulator of the tracks seen by some cameras.
     *
     * @param method  kind of triangulator.
     * @param cameras camera of each view of the tracks.
     * @return the triangulation of a track.
     * @throws LockedException never thrown, since the triangulator has just been created.
     */
    private static Triangulation createTriangulation(final Method method, final List<PinholeCamera> cameras)
            throws LockedException {
        return switch (method) {
            case HOMOGENEOUS -> createLinear(new LMSEHomogeneousSinglePoint3DTriangulator(), cameras);
            case INHOMOGENEOUS -> createLinear(new LMSEInhomogeneousSinglePoint3DTriangulator(), cameras);
            case ROBUST -> createRobust(cameras);
        };
    }

    /**
     * Creates the triangulation made by a linear triangulator using all the views.
     *
     * @param triangulator a new triangulator.
     * @param cameras      camera of each view of the tracks.
     * @return the triangulation of a track.
     * @throws LockedException never thrown, since the triangulator has just been created.
     */
    private static Triangulation createLinear(
            final LMSESinglePoint3DTriangulator triangulator, final List<PinholeCamera> cameras)
            throws LockedException {
        // without it, only the first 2 views are used
        triangulator.setLMSESolutionAllowed(true);
        return points -> {
            triangulator.setPointsAndCameras(points, cameras);
            return triangulator.triangulate();
        };
    }

    /**
     * Creates the triangulation made by the default robust triangulator.
     *
     * @param cameras camera of each view of the tracks.
     * @return the triangulation of a track.
     * @throws LockedException never thrown, since the triangulator has just been created.
     */
    private static Triangulation createRobust(final List<PinholeCamera> cameras) throws LockedException {
        final var triangulator = RobustSinglePoint3DTriangulator.create();
        triangulator.setSeed(SEED);
        final var qualityScores = new double[cameras.size()];
        Arrays.fill(qualityScores, QUALITY_SCORE);
        triangulator.setQualityScores(qualityScores);
        return points -> {
            triangulator.setPointsAndCameras(points, cameras);
            return triangulator.triangulate();
        };
    }

    /**
     * Triangulates all the tracks, which is what a run of the benchmark does.
     *
     * @param triangulation triangulation of a track.
     * @param tracks        samples of every point, one per view.
     * @param results       where the triangulated points are stored.
     * @throws IllegalStateException if a point cannot be triangulated.
     */
    private static void triangulate(
            final Triangulation triangulation, final List<List<Point2D>> tracks, final Point3D[] results) {
        try {
            for (var i = 0; i < results.length; i++) {
                results[i] = triangulation.triangulate(tracks.get(i));
            }
        } catch (final LockedException | NotReadyException | Point3DTriangulationException
                       | RobustEstimatorException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Kinds of triangulator that are measured.
     */
    private enum Method {

        /**
         * Linear solution of the homogeneous equations.
         */
        HOMOGENEOUS("LMSE homogeneous"),

        /**
         * Linear solution of the inhomogeneous equations.
         */
        INHOMOGENEOUS("LMSE inhomogeneous"),

        /**
         * Default robust triangulator.
         */
        ROBUST("Robust (PROMedS)");

        /**
         * Name shown in the results.
         */
        private final String title;

        /**
         * Constructor.
         *
         * @param title name shown in the results.
         */
        Method(final String title) {
            this.title = title;
        }
    }

    /**
     * One measured combination of track length and triangulator.
     *
     * @param length        number of views of the tracks.
     * @param method        kind of triangulator.
     * @param triangulation triangulation of a track.
     * @param tracks        samples of every point, one per view.
     */
    private record Variant(int length, Method method, Triangulation triangulation, List<List<Point2D>> tracks) {
    }

    /**
     * Triangulation of the track of a point.
     */
    private interface Triangulation {

        /**
         * Triangulates a point.
         *
         * @param points samples of the point, one per view.
         * @return the triangulated point.
         * @throws LockedException               if the triangulator is locked.
         * @throws NotReadyException             if the triangulator is not ready.
         * @throws Point3DTriangulationException if a linear triangulation fails.
         * @throws RobustEstimatorException      if a robust triangulation fails.
         */
        Point3D triangulate(List<Point2D> points)
                throws LockedException, NotReadyException, Point3DTriangulationException, RobustEstimatorException;
    }
}
