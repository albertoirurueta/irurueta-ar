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
import com.irurueta.ar.BenchmarkHelper;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.UUID;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

/**
 * Measures the time needed to write and read points and samples kept in temporary files by a
 * {@link TemporaryFileReconstructionStorage}, both in the order they were written and in a random order.
 * <p>
 * It is disabled unless the {@code benchmark} system property is set, so that the default build does not run it. It is
 * run with {@code mvn test -Djacoco.skip -Dtest=FileStorageBenchmarkTest -Dbenchmark=true -P '!extras'} and the
 * results are written to {@code target/benchmark/file-storage.md}.
 * <p>
 * Before each run of a read, other points or samples are written, as many as the cache holds, so that none of the data
 * that is read is in the cache of the storage. The page cache of the operating system is not emptied.
 */
@EnabledIfSystemProperty(named = "benchmark", matches = "true")
class FileStorageBenchmarkTest {

    /**
     * Number of points.
     */
    private static final int POINTS = 10_000;

    /**
     * Number of views, each having one sample of every point.
     */
    private static final int VIEWS = 10;

    /**
     * Number of samples.
     */
    private static final int SAMPLES = POINTS * VIEWS;

    /**
     * Number of points requested at once by an ordered read.
     */
    private static final int BLOCK_SIZE = 1_000;

    /**
     * Number of rows and columns of the covariance of a point.
     */
    private static final int COVARIANCE_SIZE = 3;

    /**
     * Variance of each coordinate of a point.
     */
    private static final double VARIANCE = 1e-4;

    /**
     * Largest value of a coordinate of a point or of a sample.
     */
    private static final double MAX_COORDINATE = 1_000.0;

    /**
     * Seed of the generated data and of the random orders, so that all runs use the same ones.
     */
    private static final long SEED = 20_261_231L;

    /**
     * Milliseconds in a second.
     */
    private static final double MILLIS_PER_SECOND = 1e3;

    /**
     * Microseconds in a second.
     */
    private static final double MICROS_PER_SECOND = 1e6;

    /**
     * Name of the file with the results.
     */
    private static final String FILE_NAME = "file-storage.md";

    /**
     * Directory of the temporary files of the storages.
     */
    @TempDir
    private Path directory;

    /**
     * Writes and reads points and samples, sequentially and randomly, and records the median time of each operation.
     *
     * @throws AlgebraException if a covariance cannot be created.
     * @throws IOException      if the results cannot be written.
     */
    @Test
    void putAndGet_whenOrderChanges_recordsTime() throws AlgebraException, IOException {
        final var configuration = new TemporaryFileReconstructionStorageConfiguration()
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true)
                .setDirectory(directory);
        final var random = new Random(SEED);

        final var points = createPoints(POINTS, random);
        final var samples = createViews(points, random);
        final var otherPoints = createPoints(configuration.getMaxPointsInMemory(), random);
        final var otherSamples = createSamples(VIEWS, otherPoints.subList(0, configuration.getMaxSamplesInMemory()),
                random);

        // operations share code, which must be compiled before the first one is measured, so a first pass is discarded
        measure(configuration, random, points, samples, otherPoints, otherSamples);
        final var rows = measure(configuration, random, points, samples, otherPoints, otherSamples);

        BenchmarkHelper.write(FILE_NAME, report(configuration, rows));
    }

    /**
     * Measures every operation once.
     *
     * @param configuration configuration of the storages.
     * @param random        shuffles the elements read in random order.
     * @param points        points to be written and read.
     * @param samples       samples of each view to be written and read.
     * @param otherPoints   points that fill the cache of points.
     * @param otherSamples  samples that fill the cache of samples.
     * @return result of each operation.
     */
    private static List<Row> measure(
            final TemporaryFileReconstructionStorageConfiguration configuration, final Random random,
            final List<ReconstructedPoint3D> points, final List<List<Sample2D>> samples,
            final List<ReconstructedPoint3D> otherPoints, final List<Sample2D> otherSamples) {
        final var writePoints = medianWriteSeconds(configuration, storage -> storage.putPoints(points));
        final var writeSamples = medianWriteSeconds(configuration, storage -> samples.forEach(storage::putSamples));

        final var rows = new ArrayList<Row>();
        rows.add(new Row("write points", writePoints, POINTS));
        rows.add(new Row("write samples", writeSamples, SAMPLES));

        try (final var storage = new TemporaryFileReconstructionStorage(configuration)) {
            storage.putPoints(points);
            samples.forEach(storage::putSamples);

            final var blocks = createBlocks(points);
            final var shuffledIds = new ArrayList<>(points.stream().map(ReconstructedPoint3D::getId).toList());
            Collections.shuffle(shuffledIds, random);
            final var shuffledSamples = new ArrayList<>(samples.stream().flatMap(List::stream).toList());
            Collections.shuffle(shuffledSamples, random);

            // writing as many other elements as a cache holds removes from it all the elements that are read
            final Runnable emptyPointCache = () -> storage.putPoints(otherPoints);
            final Runnable emptySampleCache = () -> storage.putSamples(otherSamples);

            rows.add(new Row("ordered read of points", medianReadSeconds(emptyPointCache,
                    () -> readBlocks(storage, blocks)), POINTS));
            rows.add(new Row("ordered read of samples", medianReadSeconds(emptySampleCache,
                    () -> readViews(storage)), SAMPLES));
            rows.add(new Row("random read of points", medianReadSeconds(emptyPointCache,
                    () -> readPoints(storage, shuffledIds)), POINTS));
            rows.add(new Row("random read of samples", medianReadSeconds(emptySampleCache,
                    () -> readSamples(storage, shuffledSamples)), SAMPLES));
        }

        return rows;
    }

    /**
     * Measures the time needed to write data into a storage that is new in every run.
     *
     * @param configuration configuration of the storages.
     * @param write         writes the data.
     * @return median time, in seconds.
     */
    private static double medianWriteSeconds(final TemporaryFileReconstructionStorageConfiguration configuration,
                                             final Consumer<TemporaryFileReconstructionStorage> write) {
        final var current = new AtomicReference<>(new TemporaryFileReconstructionStorage(configuration));
        try {
            return BenchmarkHelper.medianSeconds(() -> {
                current.get().close();
                current.set(new TemporaryFileReconstructionStorage(configuration));
                return current.get();
            }, write);
        } finally {
            current.get().close();
        }
    }

    /**
     * Measures the time needed to read data that is not in the cache.
     *
     * @param emptyCache removes from the cache the data to be read. It is run before every run and it is not timed.
     * @param read       reads the data.
     * @return median time, in seconds.
     */
    private static double medianReadSeconds(final Runnable emptyCache, final Runnable read) {
        return BenchmarkHelper.medianSeconds(() -> {
            emptyCache.run();
            return read;
        }, Runnable::run);
    }

    /**
     * Reads points in blocks, in the order they were written.
     *
     * @param storage storage of the points.
     * @param blocks  ids of the points of each block.
     */
    private static void readBlocks(final ReconstructionStorage storage, final List<List<String>> blocks) {
        for (final var block : blocks) {
            assertNotNull(storage.getPoints(block).getLast());
        }
    }

    /**
     * Reads the samples of every view, in the order they were written.
     *
     * @param storage storage of the samples.
     */
    private static void readViews(final ReconstructionStorage storage) {
        for (var viewId = 0; viewId < VIEWS; viewId++) {
            assertEquals(POINTS, storage.getViewSamples(viewId).size());
        }
    }

    /**
     * Reads points one by one.
     *
     * @param storage storage of the points.
     * @param ids     ids of the points, in the order they are read.
     */
    private static void readPoints(final ReconstructionStorage storage, final List<String> ids) {
        for (final var id : ids) {
            assertNotNull(storage.getPoints(List.of(id)).getFirst());
        }
    }

    /**
     * Reads samples one by one.
     *
     * @param storage storage of the samples.
     * @param samples samples to be read, in the order they are read.
     */
    private static void readSamples(final ReconstructionStorage storage, final List<Sample2D> samples) {
        for (final var sample : samples) {
            assertNotNull(storage.getSample(sample.getViewId(), sample.getId()));
        }
    }

    /**
     * Creates points with a covariance.
     *
     * @param count  number of points.
     * @param random generates ids and coordinates.
     * @return the points.
     * @throws AlgebraException if a covariance cannot be created.
     */
    private static List<ReconstructedPoint3D> createPoints(final int count, final Random random)
            throws AlgebraException {
        final var result = new ArrayList<ReconstructedPoint3D>(count);
        for (var i = 0; i < count; i++) {
            final var covariance = Matrix.identity(COVARIANCE_SIZE, COVARIANCE_SIZE);
            covariance.multiplyByScalar(VARIANCE);

            final var point = new ReconstructedPoint3D();
            point.setId(createId(random));
            point.setPoint(new InhomogeneousPoint3D(random.nextDouble(MAX_COORDINATE),
                    random.nextDouble(MAX_COORDINATE), random.nextDouble(MAX_COORDINATE)));
            point.setCovariance(covariance);
            result.add(point);
        }
        return result;
    }

    /**
     * Creates the samples of the points in every view.
     *
     * @param points points.
     * @param random generates ids and coordinates.
     * @return the samples of each view.
     */
    private static List<List<Sample2D>> createViews(final List<ReconstructedPoint3D> points, final Random random) {
        final var result = new ArrayList<List<Sample2D>>(VIEWS);
        for (var viewId = 0; viewId < VIEWS; viewId++) {
            result.add(createSamples(viewId, points, random));
        }
        return result;
    }

    /**
     * Creates one sample of each point in a view.
     *
     * @param viewId id of the view.
     * @param points points.
     * @param random generates ids and coordinates.
     * @return the samples.
     */
    private static List<Sample2D> createSamples(final int viewId, final List<ReconstructedPoint3D> points,
                                                final Random random) {
        return points.stream().map(point -> {
            final var sample = new Sample2D();
            sample.setId(createId(random));
            sample.setViewId(viewId);
            sample.setPointId(point.getId());
            sample.setPoint(new InhomogeneousPoint2D(random.nextDouble(MAX_COORDINATE),
                    random.nextDouble(MAX_COORDINATE)));
            return sample;
        }).toList();
    }

    /**
     * Creates an id with the length of a universally unique identifier.
     *
     * @param random generates the id.
     * @return the id.
     */
    private static String createId(final Random random) {
        return new UUID(random.nextLong(), random.nextLong()).toString();
    }

    /**
     * Splits the ids of the points into blocks.
     *
     * @param points points.
     * @return ids of the points of each block, in the order of the points.
     */
    private static List<List<String>> createBlocks(final List<ReconstructedPoint3D> points) {
        final var ids = points.stream().map(ReconstructedPoint3D::getId).toList();
        final var result = new ArrayList<List<String>>();
        for (var start = 0; start < ids.size(); start += BLOCK_SIZE) {
            result.add(ids.subList(start, Math.min(start + BLOCK_SIZE, ids.size())));
        }
        return result;
    }

    /**
     * Formats the results.
     *
     * @param configuration configuration of the storage.
     * @param rows          result of each operation.
     * @return the results in Markdown.
     */
    private static String report(final TemporaryFileReconstructionStorageConfiguration configuration,
                                 final List<Row> rows) {
        final var result = new StringBuilder(String.format(Locale.ROOT, """
                        # File storage

                        %d points with covariance and %d samples in %d views, one sample per point and view. \
                        Points and samples are kept in temporary files, with at most %d points and %d samples in \
                        memory. Ordered reads of points request blocks of %d, ordered reads of samples request one \
                        view at a time and random reads request one element at a time. Reading one sample by its id \
                        reads its record from the file twice, to check the id and to get the sample. %d warm-up and \
                        %d measured runs, median reported.

                        Cache of the storage: cold for every read, as other points or samples, as many as the cache \
                        holds, are written before each run. Every write run uses a new storage. The page cache of the \
                        operating system is not emptied, so reads do not measure the disk.

                        %s

                        | Operation | Median time (ms) | Time per element (µs) |
                        |---|---|---|
                        """, POINTS, SAMPLES, VIEWS, configuration.getMaxPointsInMemory(),
                configuration.getMaxSamplesInMemory(), BLOCK_SIZE, BenchmarkHelper.WARM_UP_RUNS,
                BenchmarkHelper.MEASURED_RUNS, BenchmarkHelper.environment()));
        for (final var row : rows) {
            result.append(String.format(Locale.ROOT, "| %s | %.2f | %.3f |\n", row.operation(),
                    row.seconds() * MILLIS_PER_SECOND, row.seconds() * MICROS_PER_SECOND / row.elements()));
        }
        return result.toString();
    }

    /**
     * Result of an operation.
     *
     * @param operation name of the operation.
     * @param seconds   median time, in seconds.
     * @param elements  number of points or samples written or read by the operation.
     */
    private record Row(String operation, double seconds, int elements) {
    }
}
