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

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Locale;
import java.util.logging.Logger;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Measures the time and disk cost of the covariances of a {@link SparseReconstructor}, with the three covariance
 * settings enabled and disabled, keeping the data in memory and in temporary files. It only runs on request:
 * <pre>mvn test -Dtest=SparseReconstructionUncertaintyBenchmarkTest -Dbenchmark=true</pre>
 * Results are logged and written as a Markdown table to {@code target/benchmark/sparse-reconstruction-uncertainty.md}.
 * Times include supplying the samples of the views. Nothing about them is asserted, they are meant to be read (and
 * pasted into the documentation).
 */
@EnabledIfSystemProperty(named = "benchmark", matches = "true")
class SparseReconstructionUncertaintyBenchmarkTest {

    /**
     * Logger of the benchmark results.
     */
    private static final Logger LOGGER =
            Logger.getLogger(SparseReconstructionUncertaintyBenchmarkTest.class.getName());

    /**
     * File where results are written.
     */
    private static final Path OUTPUT = Path.of("target", "benchmark", "sparse-reconstruction-uncertainty.md");

    /**
     * Number of views of the sequence.
     */
    private static final int VIEWS = 20;

    /**
     * Number of points of the sequence.
     */
    private static final int POINTS = 2000;

    /**
     * Number of consecutive views that see each point.
     */
    private static final int VIEWS_PER_POINT = 6;

    /**
     * Noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Number of reconstructions of each kind made before measuring, so that the virtual machine compiles the code.
     */
    private static final int WARM_UP_RUNS = 5;

    /**
     * Number of measured reconstructions of each kind, whose median time is reported.
     */
    private static final int MEASURED_RUNS = 9;

    /**
     * Nanoseconds in a second.
     */
    private static final double NANOS_PER_SECOND = 1e9;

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
     * Measures the time of reconstructions and the size of their temporary files, and writes the results.
     *
     * @throws IOException if files cannot be read or written.
     */
    @Test
    void start_whenCovariancesEnabledOrDisabled_recordsTimeAndDiskUse() throws IOException {
        final var scene = SequenceScene.builder().views(VIEWS).points(POINTS).viewsPerPoint(VIEWS_PER_POINT)
                .noise(NOISE).build();

        for (var i = 0; i < WARM_UP_RUNS; i++) {
            for (final var kept : new boolean[]{true, false}) {
                reconstructInMemory(scene, kept);
                reconstructInFiles(scene, kept);
            }
        }

        // kinds are measured in turns, so that a change of the load of the machine affects all of them
        final var memoryEnabled = new double[MEASURED_RUNS];
        final var memoryDisabled = new double[MEASURED_RUNS];
        final var filesEnabled = new double[MEASURED_RUNS];
        final var filesDisabled = new double[MEASURED_RUNS];
        var sizeEnabled = 0L;
        var sizeDisabled = 0L;
        for (var i = 0; i < MEASURED_RUNS; i++) {
            memoryEnabled[i] = reconstructInMemory(scene, true);
            memoryDisabled[i] = reconstructInMemory(scene, false);
            final var enabled = reconstructInFiles(scene, true);
            final var disabled = reconstructInFiles(scene, false);
            filesEnabled[i] = enabled.seconds();
            filesDisabled[i] = disabled.seconds();
            sizeEnabled = enabled.bytes();
            sizeDisabled = disabled.bytes();
        }

        final var markdown = "# Cost of the covariances of a sparse reconstruction\n\n"
                + VIEWS + " views, " + POINTS + " points seen by " + VIEWS_PER_POINT + " views each, " + NOISE
                + " px of noise, ESSENTIAL_MATRIX, EPnP, no adjustment. Median of " + MEASURED_RUNS + " runs, "
                + System.getProperty("os.arch") + ", Java " + System.getProperty("java.version") + ".\n\n"
                + "| | All three settings enabled | All three disabled |\n"
                + "|---|---|---|\n"
                + row("Time, data in memory (s)", median(memoryEnabled), median(memoryDisabled))
                + row("Time, data in temporary files (s)", median(filesEnabled), median(filesDisabled))
                + row("Size of the temporary files (MB)", sizeEnabled / BYTES_PER_MEGABYTE,
                sizeDisabled / BYTES_PER_MEGABYTE);

        Files.createDirectories(OUTPUT.getParent());
        Files.writeString(OUTPUT, markdown, StandardCharsets.UTF_8);
        LOGGER.info("\n" + markdown);
    }

    /**
     * Reconstructs a scene keeping the data in memory.
     *
     * @param scene scene to be reconstructed.
     * @param kept  whether covariances are kept.
     * @return time of the reconstruction, in seconds.
     */
    private static double reconstructInMemory(final SequenceScene scene, final boolean kept) {
        return reconstruct(scene, kept, new InMemoryReconstructionStorage());
    }

    /**
     * Reconstructs a scene keeping the data in temporary files.
     *
     * @param scene scene to be reconstructed.
     * @param kept  whether covariances are kept.
     * @return time of the reconstruction and size of the files once it has finished.
     * @throws IOException if the size of the files cannot be read.
     */
    private Measurement reconstructInFiles(final SequenceScene scene, final boolean kept) throws IOException {
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make()
                .setDirectory(directory)
                .setCamerasOnDisk(true)
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true);
        try (final var storage = new TemporaryFileReconstructionStorage(configuration)) {
            final var seconds = reconstruct(scene, kept, storage);
            try (final var files = Files.list(directory)) {
                final var bytes = files.mapToLong(file -> file.toFile().length()).sum();
                assertTrue(bytes > 0L);
                return new Measurement(seconds, bytes);
            }
        }
    }

    /**
     * Reconstructs a scene.
     *
     * @param scene   scene to be reconstructed.
     * @param kept    whether covariances are kept.
     * @param storage storage of the reconstruction.
     * @return time of the reconstruction, in seconds.
     */
    private static double reconstruct(
            final SequenceScene scene, final boolean kept, final ReconstructionStorage storage) {
        final var configuration = SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                .setPointsCovarianceKept(kept)
                .setInitialCamerasCovarianceKept(kept)
                .setAdditionalCamerasCovarianceKept(kept);
        // a stub-only mock does not record its invocations
        final var listener = mock(SparseReconstructorListener.class, withSettings().stubOnly());
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(configuration, listener, storage);

        final var start = System.nanoTime();
        reconstructor.start();
        final var seconds = (System.nanoTime() - start) / NANOS_PER_SECOND;

        assertTrue(reconstructor.isFinished());
        assertEquals(VIEWS, storage.getViewIds().size());
        return seconds;
    }

    /**
     * Gets the median of some times.
     *
     * @param values times, which are sorted by this method.
     * @return the median.
     */
    private static double median(final double[] values) {
        Arrays.sort(values);
        return values[values.length / 2];
    }

    /**
     * Formats a row of the table.
     *
     * @param title    what is measured.
     * @param enabled  value with covariances.
     * @param disabled value without covariances.
     * @return the row.
     */
    private static String row(final String title, final double enabled, final double disabled) {
        return String.format(Locale.ROOT, "| %s | %.2f | %.2f |\n", title, enabled, disabled);
    }

    /**
     * Result of a reconstruction whose data is kept in files.
     *
     * @param seconds time of the reconstruction.
     * @param bytes   size of the files.
     */
    private record Measurement(double seconds, long bytes) {
    }
}
