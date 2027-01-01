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
import jdk.jfr.Configuration;
import jdk.jfr.Recording;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.text.ParseException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.Executors;
import java.util.function.ToDoubleFunction;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Measures the time, peak heap and disk use of a many-view reconstruction with a {@link SparseReconstructor}, for every
 * combination of storage, covariance settings and adjustment settings, and profiles it with Java Flight Recorder. It
 * only runs on request:
 * <pre>mvn test -Djacoco.skip -Dtest=SparseReconstructionBenchmarkTest -Dbenchmark=true -P '!extras'</pre>
 * The size of the sequence can be changed with the {@code benchmark.views} and {@code benchmark.points} properties:
 * <pre>
 * mvn test -Djacoco.skip -Dtest=SparseReconstructionBenchmarkTest -Dbenchmark=true -Dbenchmark.views=20 \
 *     -Dbenchmark.points=500 -P '!extras'
 * </pre>
 * Results are logged and written as a Markdown table to {@code target/benchmark/sparse-reconstruction.md}, and the
 * profiles to {@code target/benchmark/sparse-reconstruction-memory.jfr} and
 * {@code target/benchmark/sparse-reconstruction-files.jfr}. Times include supplying the samples of the views. The
 * default size takes about half an hour and needs an idle machine.
 */
@EnabledIfSystemProperty(named = "benchmark", matches = "true")
class SparseReconstructionBenchmarkTest {

    /**
     * System property with the number of views of the sequence.
     */
    private static final String VIEWS_PROPERTY = "benchmark.views";

    /**
     * System property with the number of points of the sequence.
     */
    private static final String POINTS_PROPERTY = "benchmark.points";

    /**
     * Default number of views of the sequence.
     */
    private static final int DEFAULT_VIEWS = 200;

    /**
     * Minimum number of views of the sequence, needed for the initial pair.
     */
    private static final int MINIMUM_VIEWS = 2;

    /**
     * Default number of points of the sequence.
     */
    private static final int DEFAULT_POINTS = 5000;

    /**
     * Minimum number of points that {@link SequenceScene} needs for each view where points are first seen.
     */
    private static final int MINIMUM_NEW_POINTS = 8;

    /**
     * Largest number of consecutive views that see each point.
     */
    private static final int MAXIMUM_VIEWS_PER_POINT = 6;

    /**
     * Noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * File where the table of results is written.
     */
    private static final String RESULTS_FILE = "sparse-reconstruction.md";

    /**
     * Directory where the profiles are written.
     */
    private static final Path PROFILE_DIRECTORY = Path.of("target", "benchmark");

    /**
     * Profile of the reconstruction keeping the data in memory.
     */
    private static final String MEMORY_PROFILE_FILE = "sparse-reconstruction-memory.jfr";

    /**
     * Profile of the reconstruction keeping the data in temporary files.
     */
    private static final String FILES_PROFILE_FILE = "sparse-reconstruction-files.jfr";

    /**
     * Predefined settings of Java Flight Recorder used to profile.
     */
    private static final String PROFILE_SETTINGS = "profile";

    /**
     * Nanoseconds in a second.
     */
    private static final double NANOS_PER_SECOND = 1e9;

    /**
     * Milliseconds in a second.
     */
    private static final double MILLIS_PER_SECOND = 1e3;

    /**
     * Bytes in a megabyte.
     */
    private static final double BYTES_PER_MEGABYTE = 1e6;

    /**
     * Directory of the temporary files of the storage.
     */
    @TempDir
    private Path directory;

    /**
     * Reconstructs the sequence with every variant, and writes the median time, time per view, peak heap and size of
     * the temporary files of each one.
     *
     * @throws IOException if files cannot be read or written.
     */
    @Test
    void processOneView_whenVariantsChange_recordsTimeHeapAndDiskUse() throws IOException {
        final var scene = createScene();
        final var variants = variants();

        for (var i = 0; i < BenchmarkHelper.WARM_UP_RUNS; i++) {
            for (final var variant : variants) {
                reconstruct(scene, variant, false);
            }
        }

        // variants are measured in turns, so that a change of the load of the machine affects all of them
        final var runs = variants.stream().map(variant -> new ArrayList<Run>()).toList();
        for (var i = 0; i < BenchmarkHelper.MEASURED_RUNS; i++) {
            for (var j = 0; j < variants.size(); j++) {
                runs.get(j).add(reconstruct(scene, variants.get(j), true));
            }
        }

        final var markdown = new StringBuilder("# Sparse reconstruction\n\n")
                .append(scene.getNumberOfViews()).append(" views, ")
                .append(scene.getNumberOfPoints()).append(" points seen by ")
                .append(scene.getViewsPerPoint()).append(" views each, ")
                .append(NOISE).append(" px of noise, ESSENTIAL_MATRIX, EPnP. Median of ")
                .append(BenchmarkHelper.MEASURED_RUNS).append(" measured runs after ")
                .append(BenchmarkHelper.WARM_UP_RUNS).append(" warm-up runs, ")
                .append(BenchmarkHelper.environment()).append(".\n\n")
                .append("| Storage | Covariances | Local adjustment | Final adjustment | Total time (s) ")
                .append("| Median time per view (ms) | Maximum time per view (ms) | Peak heap (MB) ")
                .append("| Retained heap (MB) | Temporary files (MB) |\n")
                .append("|---|---|---|---|---|---|---|---|---|---|\n");
        for (var i = 0; i < variants.size(); i++) {
            markdown.append(row(variants.get(i), runs.get(i)));
        }

        BenchmarkHelper.write(RESULTS_FILE, markdown.toString());
    }

    /**
     * Profiles the reconstruction with covariances and no adjustment, keeping the data in memory and in temporary
     * files.
     *
     * @throws IOException          if files cannot be read or written.
     * @throws ParseException       if the settings of the profile cannot be read.
     * @throws ExecutionException   if a recorded reconstruction fails.
     * @throws InterruptedException if interrupted while waiting for the recorded reconstructions.
     */
    @Test
    void processOneView_whenProfiled_recordsFlight()
            throws IOException, ParseException, ExecutionException, InterruptedException {
        final var scene = createScene();

        profile(scene, new Variant(false, true, false, false), PROFILE_DIRECTORY.resolve(MEMORY_PROFILE_FILE));
        profile(scene, new Variant(true, true, false, false), PROFILE_DIRECTORY.resolve(FILES_PROFILE_FILE));
    }

    /**
     * Creates the sequence to be reconstructed, with the size given by the system properties.
     *
     * @return the sequence.
     * @throws IllegalArgumentException if a property is not valid.
     */
    private static SequenceScene createScene() {
        final var views = BenchmarkHelper.intProperty(VIEWS_PROPERTY, DEFAULT_VIEWS, MINIMUM_VIEWS, "views");
        final var viewsPerPoint = Math.min(MAXIMUM_VIEWS_PER_POINT, views);
        // points are first seen by every view that still has enough later views to complete their track
        final var minimumPoints = MINIMUM_NEW_POINTS * (views - viewsPerPoint + 1);
        final var points = BenchmarkHelper.intProperty(POINTS_PROPERTY, Math.max(DEFAULT_POINTS, minimumPoints),
                minimumPoints, "points for " + views + " views");
        return SequenceScene.builder().views(views).points(points).viewsPerPoint(viewsPerPoint).noise(NOISE).build();
    }

    /**
     * Creates every combination of storage, covariance settings, local adjustment and final adjustment.
     *
     * @return the variants.
     */
    private static List<Variant> variants() {
        final var values = List.of(false, true);
        final var result = new ArrayList<Variant>();
        for (final boolean files : values) {
            for (final boolean covariances : values) {
                for (final boolean local : values) {
                    for (final boolean last : values) {
                        result.add(new Variant(files, covariances, local, last));
                    }
                }
            }
        }
        return result;
    }

    /**
     * Formats the row of a variant, with the median of each figure of its runs.
     *
     * @param variant variant of the row.
     * @param runs    measured runs of the variant.
     * @return the row.
     */
    private static String row(final Variant variant, final List<Run> runs) {
        return String.format(Locale.ROOT, "| %s | %s | %s | %s | %.2f | %.2f | %.2f | %.1f | %.1f | %.2f |\n",
                variant.files() ? "files" : "memory", yesOrNo(variant.covariances()), yesOrNo(variant.local()),
                yesOrNo(variant.last()), median(runs, Run::seconds),
                median(runs, Run::medianViewSeconds) * MILLIS_PER_SECOND,
                median(runs, Run::maximumViewSeconds) * MILLIS_PER_SECOND,
                median(runs, run -> run.peakHeapBytes() / BYTES_PER_MEGABYTE),
                median(runs, run -> run.retainedHeapBytes() / BYTES_PER_MEGABYTE),
                median(runs, run -> run.fileBytes() / BYTES_PER_MEGABYTE));
    }

    /**
     * Formats a setting.
     *
     * @param value whether the setting is enabled.
     * @return "yes" or "no".
     */
    private static String yesOrNo(final boolean value) {
        return value ? "yes" : "no";
    }

    /**
     * Gets the median of a figure of some runs.
     *
     * @param runs   the runs.
     * @param figure gets the figure of a run.
     * @return the median.
     */
    private static double median(final List<Run> runs, final ToDoubleFunction<Run> figure) {
        return BenchmarkHelper.median(runs.stream().mapToDouble(figure).toArray());
    }

    /**
     * Records some reconstructions with Java Flight Recorder, after warming up.
     *
     * @param scene   scene to be reconstructed.
     * @param variant variant of the reconstructions.
     * @param output  file where the recording is written.
     * @throws IOException          if files cannot be read or written.
     * @throws ParseException       if the settings of the profile cannot be read.
     * @throws ExecutionException   if a recorded reconstruction fails.
     * @throws InterruptedException if interrupted while waiting for the recorded reconstructions.
     */
    private void profile(final SequenceScene scene, final Variant variant, final Path output)
            throws IOException, ParseException, ExecutionException, InterruptedException {
        for (var i = 0; i < BenchmarkHelper.WARM_UP_RUNS; i++) {
            reconstruct(scene, variant, false);
        }

        Files.createDirectories(output.getParent());
        // The first allocation sample of a thread weighs everything that the thread has allocated since it started, so
        // the recorded reconstructions run in a new thread. Otherwise, the allocations of the warm-up would all be
        // attributed to whichever site gets that sample
        try (final var recording = new Recording(Configuration.getConfiguration(PROFILE_SETTINGS));
             final var executor = Executors.newSingleThreadExecutor()) {
            recording.start();
            executor.submit(() -> {
                for (var i = 0; i < BenchmarkHelper.MEASURED_RUNS; i++) {
                    reconstruct(scene, variant, false);
                }
                return null;
            }).get();
            recording.stop();
            recording.dump(output);
        }

        assertTrue(Files.size(output) > 0L);
    }

    /**
     * Reconstructs a scene one view at a time.
     *
     * @param scene   scene to be reconstructed.
     * @param variant storage and settings of the reconstruction.
     * @param heap    whether the heap is measured, which collects garbage before and after the reconstruction.
     * @return times, peak and retained heap (zero unless measured) and size of the temporary files of the
     * reconstruction.
     * @throws IOException if the size of the files cannot be read.
     */
    private Run reconstruct(final SequenceScene scene, final Variant variant, final boolean heap)
            throws IOException {
        final var configuration = SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                .setPointsCovarianceKept(variant.covariances())
                .setInitialCamerasCovarianceKept(variant.covariances())
                .setAdditionalCamerasCovarianceKept(variant.covariances())
                .setLocalAdjustmentEnabled(variant.local())
                .setFinalAdjustmentEnabled(variant.last());
        // a stub-only mock does not record its invocations
        final var listener = mock(SparseReconstructorListener.class, withSettings().stubOnly());
        SequenceViews.supply(listener, scene);

        try (final var storage = createStorage(variant.files())) {
            final var reconstructor = new SparseReconstructor(configuration, listener, storage);
            var usedHeapBytes = 0L;
            if (heap) {
                BenchmarkHelper.resetPeakHeap();
                usedHeapBytes = BenchmarkHelper.usedHeapBytes();
            }
            final var viewSeconds = new double[scene.getNumberOfViews()];
            var views = 0;
            var more = true;
            final var start = System.nanoTime();
            while (more) {
                final var viewStart = System.nanoTime();
                more = reconstructor.processOneView();
                // the last call finds no more views, so it only counts in the total time
                if (more) {
                    viewSeconds[views] = (System.nanoTime() - viewStart) / NANOS_PER_SECOND;
                    views++;
                }
            }
            final var seconds = (System.nanoTime() - start) / NANOS_PER_SECOND;
            final var peakHeapBytes = heap ? BenchmarkHelper.peakHeapBytes() : 0L;
            // the storage and the re-constructor are still referenced, so their data remains after the collection
            final var retainedHeapBytes = heap
                    ? Math.max(0L, BenchmarkHelper.retainedHeapBytes() - usedHeapBytes) : 0L;
            final var fileBytes = directorySize();

            assertTrue(reconstructor.isFinished());
            assertEquals(scene.getNumberOfViews(), views);
            assertEquals(scene.getNumberOfViews(), storage.getViewIds().size());
            assertEquals(heap, peakHeapBytes > 0L);
            assertEquals(variant.files(), fileBytes > 0L);

            final var maximumViewSeconds = Arrays.stream(viewSeconds).max().orElseThrow();
            return new Run(seconds, BenchmarkHelper.median(viewSeconds), maximumViewSeconds, peakHeapBytes,
                    retainedHeapBytes, fileBytes);
        }
    }

    /**
     * Creates an empty storage.
     *
     * @param files true to keep cameras, points and samples in temporary files, false to keep them in memory.
     * @return the storage.
     */
    private ReconstructionStorage createStorage(final boolean files) {
        if (!files) {
            return new InMemoryReconstructionStorage();
        }
        return new TemporaryFileReconstructionStorage(TemporaryFileReconstructionStorageConfiguration.make()
                .setDirectory(directory)
                .setCamerasOnDisk(true)
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true));
    }

    /**
     * Gets the size of the temporary files of the storage.
     *
     * @return sum of the sizes of the files, in bytes.
     * @throws IOException if the directory cannot be read.
     */
    private long directorySize() throws IOException {
        try (final var files = Files.list(directory)) {
            return files.mapToLong(file -> file.toFile().length()).sum();
        }
    }

    /**
     * Storage and settings of a reconstruction.
     *
     * @param files       whether data is kept in temporary files instead of memory.
     * @param covariances whether the covariances of points and cameras are kept.
     * @param local       whether the local adjustment is enabled.
     * @param last        whether the final adjustment is enabled.
     */
    private record Variant(boolean files, boolean covariances, boolean local, boolean last) {
    }

    /**
     * Figures of one reconstruction.
     *
     * @param seconds            total time.
     * @param medianViewSeconds  median time of the views.
     * @param maximumViewSeconds longest time of a view.
     * @param peakHeapBytes      peak use of the heap, garbage included.
     * @param retainedHeapBytes  heap that the reconstruction still uses after a collection, once it has finished.
     * @param fileBytes          size of the temporary files.
     */
    private record Run(double seconds, double medianViewSeconds, double maximumViewSeconds, long peakHeapBytes,
                       long retainedHeapBytes, long fileBytes) {
    }
}
