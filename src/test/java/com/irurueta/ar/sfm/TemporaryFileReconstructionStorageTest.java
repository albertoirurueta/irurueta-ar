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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.InOrder;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.channels.FileChannel;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Duration;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CyclicBarrier;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.regex.Pattern;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.AdditionalAnswers.delegatesTo;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.ArgumentMatchers.anyLong;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.inOrder;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockingDetails;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link TemporaryFileReconstructionStorage}, keeping all data on disk with the default maximums.
 */
class TemporaryFileReconstructionStorageTest extends BaseReconstructionStorageTest {

    /**
     * Id of a sample.
     */
    private static final String SAMPLE_ID = "a";

    /**
     * Id of a point.
     */
    private static final String POINT_ID = "1";

    /**
     * Maximum number of elements kept in memory.
     */
    private static final int MAXIMUM = 3;

    /**
     * Number of elements of a long block.
     */
    private static final int BLOCK = 20;

    /**
     * Number of files of a camera, a point and a sample without color.
     */
    private static final int FILES = 3;

    /**
     * Number of views of the sequences.
     */
    private static final int VIEWS = 10;

    /**
     * Standard deviation, in pixels, of the noise of the samples of the sequences.
     */
    private static final double NOISE = 0.5;

    /**
     * Seed of a second sequence.
     */
    private static final long OTHER_SEED = 2L;

    /**
     * Maximum number of cameras in memory while reconstructing, so that data is evicted.
     */
    private static final int SMALL_CAMERAS = 2;

    /**
     * Maximum number of points in memory while reconstructing, so that data is evicted.
     */
    private static final int SMALL_POINTS = 10;

    /**
     * Maximum number of samples in memory while reconstructing, so that data is evicted.
     */
    private static final int SMALL_SAMPLES = 20;

    /**
     * Relative tolerance of the results with the final adjustment.
     */
    private static final double RELATIVE_TOLERANCE = 1e-6;

    /**
     * Number of points written to check the maximum.
     */
    private static final int MANY_POINTS = 1000;

    /**
     * Number of samples written to check the maximum.
     */
    private static final int MANY_SAMPLES = 1000;

    /**
     * Number of cameras written to check the maximum.
     */
    private static final int MANY_CAMERAS = 150;

    /**
     * Maximum number of elements of each kind in memory when the maximum is checked.
     */
    private static final int LIMIT = 100;

    /**
     * Number of views of the samples written to check the maximum.
     */
    private static final int SAMPLE_VIEWS = 10;

    /**
     * Number of rows of a camera matrix.
     */
    private static final int CAMERA_ROWS = 3;

    /**
     * Number of columns of a camera matrix.
     */
    private static final int CAMERA_COLUMNS = 4;

    /**
     * Size of the covariance of a camera.
     */
    private static final int CAMERA_PARAMETERS = 12;

    /**
     * Size of the covariance of a point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Size of the covariance of a sample.
     */
    private static final int SAMPLE_SIZE = 2;

    /**
     * View at which a reconstruction is cancelled or made to fail.
     */
    private static final int ENDING_VIEW = 4;

    /**
     * Maximum duration of another process.
     */
    private static final Duration PROCESS_TIME_LIMIT = Duration.ofMinutes(2);

    /**
     * Maximum time, in seconds, that concurrent reconstructions wait for each other.
     */
    private static final long WAIT_SECONDS = 60L;

    /**
     * Number of parts in which the reads of the final adjustment are divided.
     */
    private static final int QUARTERS = 4;

    /**
     * Last part of the reads of the final adjustment.
     */
    private static final int LAST_QUARTER = 3;

    /**
     * Directory of the files.
     */
    @TempDir
    private Path directory;

    /**
     * A storage with the default configuration keeps everything in memory and is not limited.
     */
    @Test
    void constructor_whenNoArguments_isNotLimited() {
        try (var storage = new TemporaryFileReconstructionStorage()) {
            assertEquals(Integer.MAX_VALUE, storage.getMaxPointsInMemory());
            assertEquals(Integer.MAX_VALUE, storage.getMaxSamplesInMemory());
            storage.putPoints(List.of(point()));
            assertEquals(0, storage.getHighestCachedCameras());
            assertEquals(0, storage.getHighestCachedPoints());
            assertEquals(0, storage.getHighestCachedSamples());
        }
    }

    /**
     * A null configuration or factory is rejected.
     */
    @Test
    void constructor_whenNull_throwsNullPointerException() {
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make();

        assertThrows(NullPointerException.class, () -> new TemporaryFileReconstructionStorage(null));
        assertThrows(NullPointerException.class,
                () -> new TemporaryFileReconstructionStorage(configuration, null));
    }

    /**
     * Only the kinds of data kept on disk create files and are limited, and changing the configuration afterwards has
     * no effect.
     *
     * @throws IOException if the directory cannot be listed.
     */
    @Test
    void putPoints_whenOnlyPointsOnDisk_createsOneFile() throws IOException {
        final var configuration = configuration().setCamerasOnDisk(false).setSamplesOnDisk(false)
                .setMaxPointsInMemory(MAXIMUM);
        try (var storage = new TemporaryFileReconstructionStorage(configuration)) {
            configuration.setMaxPointsInMemory(1).setSamplesOnDisk(true);

            fill(storage);

            assertEquals(1, countFiles());
            assertEquals(MAXIMUM, storage.getMaxPointsInMemory());
            assertEquals(Integer.MAX_VALUE, storage.getMaxSamplesInMemory());
        }
        assertEquals(0, countFiles());
    }

    /**
     * Files are created with the first data, deleted when the storage is cleared and created again afterwards.
     *
     * @throws IOException if the directory cannot be listed.
     */
    @Test
    void clear_whenDataStored_deletesFiles() throws IOException {
        try (var storage = new TemporaryFileReconstructionStorage(configuration())) {
            assertEquals(0, countFiles());
            fill(storage);
            assertEquals(FILES, countFiles());

            storage.clear();

            assertEquals(0, countFiles());
            fill(storage);
            assertEquals(FILES, countFiles());
            assertEquals(POINT_ID, storage.getPoints(List.of(POINT_ID)).getFirst().getId());
        }
    }

    /**
     * Closing deletes the files, and closing again does nothing.
     *
     * @throws IOException if the directory cannot be listed.
     */
    @Test
    void close_whenCalledTwice_deletesFiles() throws IOException {
        final var storage = new TemporaryFileReconstructionStorage(configuration());
        fill(storage);

        storage.close();
        storage.close();

        assertEquals(0, countFiles());
    }

    /**
     * Every method but close fails on a closed storage.
     */
    @Test
    void close_whenUsedAfterwards_throwsReconstructionStorageException() {
        final var storage = new TemporaryFileReconstructionStorage(configuration());
        storage.close();
        final var camera = new EstimatedCamera();
        final var points = List.of(point());
        final var samples = List.of(sample(0));
        final var ids = List.of(POINT_ID);

        assertThrows(ReconstructionStorageException.class, () -> storage.putCamera(camera));
        assertThrows(ReconstructionStorageException.class, () -> storage.getCamera(0));
        assertThrows(ReconstructionStorageException.class, storage::getViewIds);
        assertThrows(ReconstructionStorageException.class, () -> storage.putPoints(points));
        assertThrows(ReconstructionStorageException.class, () -> storage.removePoint(POINT_ID));
        assertThrows(ReconstructionStorageException.class, storage::getPointIds);
        assertThrows(ReconstructionStorageException.class, () -> storage.getPoints(ids));
        assertThrows(ReconstructionStorageException.class, storage::getMaxPointsInMemory);
        assertThrows(ReconstructionStorageException.class, () -> storage.putSamples(samples));
        assertThrows(ReconstructionStorageException.class, () -> storage.getSample(0, SAMPLE_ID));
        assertThrows(ReconstructionStorageException.class, () -> storage.getViewSamples(0));
        assertThrows(ReconstructionStorageException.class, () -> storage.getPointSamples(ids));
        assertThrows(ReconstructionStorageException.class, storage::getMaxSamplesInMemory);
        assertThrows(ReconstructionStorageException.class, storage::clear);
        assertThrows(ReconstructionStorageException.class, () -> storage.removeCamera(0));
        assertThrows(ReconstructionStorageException.class, () -> storage.removeViewSamples(0));
    }

    /**
     * The records of removed cameras and samples are reused, so that removing and adding views many times does not make
     * the files grow.
     *
     * @throws IOException if the files cannot be read.
     */
    @Test
    void removeViewSamples_whenViewsAddedAgainRepeatedly_doesNotGrowFiles() throws IOException {
        try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration())) {
            for (var view = 0; view < VIEWS; view++) {
                putView(storage, view);
            }
            final var size = sizeOfFiles();

            for (var i = 0; i < BLOCK * VIEWS; i++) {
                final var view = i % VIEWS;
                storage.removeCamera(view);
                storage.removeViewSamples(view);
                putView(storage, view);
            }

            assertEquals(size, sizeOfFiles());
            assertEquals(VIEWS, storage.getViewIds().size());
            assertEquals(VIEWS, storage.getPointSamples(List.of(POINT_ID)).getFirst().size());
        }
    }

    /**
     * A color that cannot be serialized is rejected, and the point is not stored.
     */
    @Test
    void putPoints_whenColorIsNotSerializable_throwsReconstructionStorageException() {
        try (var storage = new TemporaryFileReconstructionStorage(configuration())) {
            final var point = point();
            point.setColorData(new NotSerializableColorData());
            final var points = List.of(point);

            assertThrows(ReconstructionStorageException.class, () -> storage.putPoints(points));
            assertEquals(List.of(), storage.getPointIds());
        }
    }

    /**
     * A sample with a color that cannot be serialized is rejected and not stored.
     */
    @Test
    void putSamples_whenColorIsNotSerializable_throwsReconstructionStorageException() {
        try (var storage = new TemporaryFileReconstructionStorage(configuration())) {
            final var sample = sample(0);
            sample.setColorData(new NotSerializableColorData());
            final var samples = List.of(sample);

            assertThrows(ReconstructionStorageException.class, () -> storage.putSamples(samples));
            assertNull(storage.getSample(0, SAMPLE_ID));
        }
    }

    /**
     * Writing into a directory that does not exist fails.
     */
    @Test
    void putPoints_whenDirectoryIsMissing_throwsReconstructionStorageException() {
        final var configuration = configuration().setDirectory(directory.resolve("missing"));
        try (var storage = new TemporaryFileReconstructionStorage(configuration)) {
            final var points = List.of(point());

            assertThrows(ReconstructionStorageException.class, () -> storage.putPoints(points));
        }
    }

    /**
     * Blocks longer than the maximum are put and read complete, while no more than the maximum is ever cached.
     */
    @Test
    void getPoints_whenBlockIsLongerThanMaximum_keepsLimit() {
        final var configuration = configuration().setMaxCamerasInMemory(MAXIMUM).setMaxPointsInMemory(MAXIMUM)
                .setMaxSamplesInMemory(MAXIMUM);
        try (var storage = new TemporaryFileReconstructionStorage(configuration)) {
            final var points = IntStream.range(0, BLOCK).mapToObj(i -> {
                final var point = point();
                point.setId(Integer.toString(i));
                return point;
            }).toList();
            storage.putPoints(points);
            storage.putSamples(IntStream.range(0, BLOCK)
                    .mapToObj(TemporaryFileReconstructionStorageTest::sample).toList());
            for (var i = 0; i < BLOCK; i++) {
                final var camera = new EstimatedCamera();
                camera.setViewId(i);
                storage.putCamera(camera);
            }

            final var ids = storage.getPointIds();
            assertEquals(ids, storage.getPoints(ids).stream().map(ReconstructedPoint3D::getId).toList());
            assertEquals(BLOCK, storage.getPointSamples(List.of(POINT_ID)).getFirst().size());
            assertEquals(1, storage.getCamera(1).getViewId());

            assertEquals(MAXIMUM, storage.getHighestCachedCameras());
            assertEquals(MAXIMUM, storage.getHighestCachedPoints());
            assertEquals(MAXIMUM, storage.getHighestCachedSamples());
            assertEquals(MAXIMUM, storage.getMaxPointsInMemory());
            assertEquals(MAXIMUM, storage.getMaxSamplesInMemory());
        }
    }

    /**
     * A sequence gives the same cameras and points with every combination of memory and disk as with everything in
     * memory: identical without adjustments and within a relative tolerance with the final one.
     *
     * @param camerasOnDisk whether cameras are kept on disk.
     * @param pointsOnDisk  whether points are kept on disk.
     * @param samplesOnDisk whether samples are kept on disk.
     * @throws IOException if the directory cannot be listed.
     */
    @ParameterizedTest
    @CsvSource({"false,false,false", "false,false,true", "false,true,false", "false,true,true",
            "true,false,false", "true,false,true", "true,true,false", "true,true,true"})
    void start_whenStoredOnDisk_givesSameResult(
            final boolean camerasOnDisk, final boolean pointsOnDisk, final boolean samplesOnDisk)
            throws IOException {
        final var scene = scene();
        for (final var adjusted : new boolean[]{false, true}) {
            final var expected = reconstructInMemory(scene, adjusted);
            try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration()
                    .setCamerasOnDisk(camerasOnDisk)
                    .setPointsOnDisk(pointsOnDisk)
                    .setSamplesOnDisk(samplesOnDisk))) {
                final var actual = reconstruct(scene, adjusted, storage);

                assertSameResult(expected, actual, adjusted);
                assertEquals(camerasOnDisk ? SMALL_CAMERAS : 0, storage.getHighestCachedCameras());
                assertEquals(pointsOnDisk ? SMALL_POINTS : 0, storage.getHighestCachedPoints());
                assertEquals(samplesOnDisk ? SMALL_SAMPLES : 0, storage.getHighestCachedSamples());
            }
            assertEquals(0, countFiles());
        }
    }

    /**
     * With the default configuration no file is created, at any accepted view or afterwards.
     *
     * @throws IOException if the directory cannot be listed.
     */
    @Test
    void start_whenDefault_createsNoFiles() throws IOException {
        final var scene = scene();
        final var listener = listener(scene);
        final var counts = new ArrayList<Long>();
        doAnswer(invocation -> counts.add(countFiles()))
                .when(listener).onSamplesAccepted(any(), anyInt(), anyList(), anyList());
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make().setDirectory(directory);
        try (var storage = new TemporaryFileReconstructionStorage(configuration)) {
            final var reconstructor = new SparseReconstructor(
                    reconstructorConfiguration(scene).setFinalAdjustmentEnabled(true), listener, storage);

            reconstructor.start();

            verify(listener).onFinish(reconstructor);
            assertEquals(IntStream.range(0, VIEWS).mapToObj(i -> 0L).toList(), counts);
            assertEquals(0, countFiles());
        }
    }

    /**
     * Many cameras, points and samples are read back equal, in blocks and one by one, while no more than the maximum
     * of each kind is ever in memory.
     */
    @Test
    void read_whenMoreThanMaximum_keepsLimit() {
        final var cameras = IntStream.range(0, MANY_CAMERAS)
                .mapToObj(TemporaryFileReconstructionStorageTest::numberedCamera).toList();
        final var points = IntStream.range(0, MANY_POINTS)
                .mapToObj(TemporaryFileReconstructionStorageTest::numberedPoint).toList();
        final var samples = IntStream.range(0, MANY_SAMPLES)
                .mapToObj(TemporaryFileReconstructionStorageTest::numberedSample).toList();
        final var ids = points.stream().map(ReconstructedPoint3D::getId).toList();
        final var configuration = configuration()
                .setMaxCamerasInMemory(LIMIT)
                .setMaxPointsInMemory(LIMIT)
                .setMaxSamplesInMemory(LIMIT);
        try (var storage = new TemporaryFileReconstructionStorage(configuration)) {
            cameras.forEach(storage::putCamera);
            storage.putPoints(points);
            storage.putSamples(samples);

            for (var i = 0; i < MANY_CAMERAS; i++) {
                assertEquals(describe(cameras.get(i)), describe(storage.getCamera(i)));
            }
            assertEquals(ids, storage.getPointIds());
            for (var start = 0; start < MANY_POINTS; start += LIMIT) {
                final var block = storage.getPoints(ids.subList(start, start + LIMIT));
                final var sampleBlock = storage.getPointSamples(ids.subList(start, start + LIMIT));
                for (var i = 0; i < LIMIT; i++) {
                    assertEquals(describe(points.get(start + i)), describe(block.get(i)));
                    assertEquals(List.of(describe(samples.get(start + i))),
                            sampleBlock.get(i).stream().map(TemporaryFileReconstructionStorageTest::describe)
                                    .toList());
                }
            }
            for (var i = 0; i < MANY_POINTS; i++) {
                assertEquals(describe(points.get(i)),
                        describe(storage.getPoints(List.of(ids.get(i))).getFirst()));
            }
            for (var i = 0; i < MANY_SAMPLES; i++) {
                final var sample = samples.get(i);
                assertEquals(describe(sample), describe(storage.getSample(sample.getViewId(), sample.getId())));
            }
            for (var view = 0; view < SAMPLE_VIEWS; view++) {
                final var viewId = view;
                assertEquals(samples.stream().filter(sample -> sample.getViewId() == viewId)
                                .map(TemporaryFileReconstructionStorageTest::describe).toList(),
                        storage.getViewSamples(view).stream()
                                .map(TemporaryFileReconstructionStorageTest::describe).toList());
            }

            assertEquals(LIMIT, storage.getHighestCachedCameras());
            assertEquals(LIMIT, storage.getHighestCachedPoints());
            assertEquals(LIMIT, storage.getHighestCachedSamples());
        }
    }

    /**
     * The files of a finished, cancelled or failed reconstruction exist while it runs and are deleted when the storage
     * is closed.
     *
     * @param ending how the reconstruction ends.
     * @throws IOException if the directory cannot be listed.
     */
    @ParameterizedTest
    @EnumSource(Ending.class)
    void close_whenEnded_deletesFiles(final Ending ending) throws IOException {
        final var scene = scene();
        final var listener = listener(scene);
        final var counts = new ArrayList<Long>();
        doAnswer(invocation -> {
            counts.add(countFiles());
            if (ending == Ending.CANCELLED && invocation.<Integer>getArgument(1) == ENDING_VIEW) {
                invocation.<SparseReconstructor>getArgument(0).cancel();
            }
            if (ending == Ending.FAILED && invocation.<Integer>getArgument(1) == ENDING_VIEW) {
                throw new IllegalStateException("failure of the listener");
            }
            return null;
        }).when(listener).onSamplesAccepted(any(), anyInt(), anyList(), anyList());
        final var storage = new TemporaryFileReconstructionStorage(smallConfiguration());
        final var reconstructor = new SparseReconstructor(reconstructorConfiguration(scene), listener, storage);
        try (storage) {
            reconstructor.start();

            // the first view is only kept by the re-constructor until the second one is accepted
            assertTrue(counts.size() > 1);
            assertTrue(counts.stream().skip(1).allMatch(count -> count > 0));
            assertTrue(countFiles() > 0);
        }

        assertEquals(0, countFiles());
        verify(listener, times(ending == Ending.FINISHED ? 1 : 0)).onFinish(reconstructor);
        verify(listener, times(ending == Ending.CANCELLED ? 1 : 0)).onCancel(reconstructor);
        verify(listener, times(ending == Ending.FAILED ? 1 : 0)).onFail(reconstructor);
    }

    /**
     * A process that ends normally without closing its storage leaves no file.
     *
     * @param ending how the process ends.
     * @throws IOException          if the process cannot be run or the directory cannot be listed.
     * @throws InterruptedException if the thread is interrupted while waiting for the process.
     */
    @ParameterizedTest
    @ValueSource(strings = {TemporaryFileStorageProcess.RETURN, TemporaryFileStorageProcess.EXIT})
    void exit_whenNotClosed_deletesFiles(final String ending) throws IOException, InterruptedException {
        final var result = JavaProcess.run(TemporaryFileStorageProcess.class, List.of("-Xmx256m"),
                List.of(directory.toString(), ending), PROCESS_TIME_LIMIT);

        assertEquals(0, result.exitCode(), result.output());
        final var matcher = Pattern.compile(TemporaryFileStorageProcess.FILES_PREFIX + "(\\d+)")
                .matcher(result.output());
        assertTrue(matcher.find(), result.output());
        assertTrue(Integer.parseInt(matcher.group(1)) > 0, result.output());
        assertEquals(0, countFiles(), result.output());
    }

    /**
     * Two reconstructions running at the same time in the same directory give the same results as when they run one
     * after the other. Each one waits for the other on every accepted view, so that they overlap.
     *
     * @throws Exception if a reconstruction fails.
     */
    @Test
    void start_whenConcurrent_doesNotInterfere() throws Exception {
        final var scenes = List.of(scene(), SequenceScene.builder().views(VIEWS).noise(NOISE).seed(OTHER_SEED).build());
        final var expected = new ArrayList<Reconstruction>();
        for (final var scene : scenes) {
            try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration())) {
                expected.add(reconstruct(scene, true, storage));
            }
        }

        final var barrier = new CyclicBarrier(scenes.size());
        final var actual = new ArrayList<Reconstruction>();
        try (var executor = Executors.newFixedThreadPool(scenes.size())) {
            final var futures = scenes.stream().map(scene -> {
                final var listener = listener(scene);
                doAnswer(invocation -> barrier.await(WAIT_SECONDS, TimeUnit.SECONDS))
                        .when(listener).onSamplesAccepted(any(), anyInt(), anyList(), anyList());
                return executor.submit(() -> {
                    try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration())) {
                        return reconstruct(scene, listener, true, storage);
                    }
                });
            }).toList();
            for (final var future : futures) {
                actual.add(future.get());
            }
        }

        for (var i = 0; i < scenes.size(); i++) {
            assertSameResult(expected.get(i), actual.get(i), false);
        }
        assertEquals(0, countFiles());
    }

    /**
     * A directory that does not exist makes the reconstruction fail once, without requesting more views and without
     * creating any file.
     *
     * @param camerasOnDisk  whether cameras are kept on disk.
     * @param pointsOnDisk   whether points are kept on disk.
     * @param samplesOnDisk  whether samples are kept on disk.
     * @param requestedViews number of views requested until the first data of that kind is stored.
     * @throws IOException if the directory cannot be listed.
     */
    @ParameterizedTest
    @CsvSource({"true,false,false,2", "false,true,false,2", "false,false,true,1"})
    void start_whenDiskFails_notifiesFailureOfMissingDirectory(
            final boolean camerasOnDisk, final boolean pointsOnDisk, final boolean samplesOnDisk,
            final int requestedViews) throws IOException {
        final var scene = scene();
        final var listener = listener(scene);
        final var missing = directory.resolve("missing");
        try (var storage = new TemporaryFileReconstructionStorage(configuration()
                .setCamerasOnDisk(camerasOnDisk)
                .setPointsOnDisk(pointsOnDisk)
                .setSamplesOnDisk(samplesOnDisk)
                .setDirectory(missing))) {
            final var reconstructor = new SparseReconstructor(reconstructorConfiguration(scene), listener, storage);

            reconstructor.start();

            assertFailed(reconstructor, listener);
            assertEquals(requestedViews, requestedViews(listener));
        }
        assertFalse(Files.exists(missing));
        assertEquals(0, countFiles());
    }

    /**
     * A write that fails in the middle of the process makes the reconstruction fail once, without requesting more
     * views, and no file is left after closing the storage.
     *
     * @throws IOException if the directory cannot be listed.
     */
    @Test
    void start_whenDiskFails_notifiesFailureOfWrite() throws IOException {
        final var scene = scene();
        final var writes = new AtomicInteger();
        try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration(),
                countingFactory(writes, 0, () -> { }))) {
            reconstruct(scene, false, storage);
        }
        final var failingWrite = writes.get() / 2;

        writes.set(0);
        final var listener = listener(scene);
        final var requestedAtFailure = new AtomicInteger();
        try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration(),
                countingFactory(writes, failingWrite, () -> requestedAtFailure.set(requestedViews(listener))))) {
            final var reconstructor = new SparseReconstructor(reconstructorConfiguration(scene), listener, storage);

            reconstructor.start();

            assertFailed(reconstructor, listener);
            assertTrue(requestedAtFailure.get() > 1 && requestedAtFailure.get() < VIEWS);
            assertEquals(requestedAtFailure.get(), requestedViews(listener));
        }
        assertEquals(0, countFiles());
    }

    /**
     * A read that fails during the final adjustment, at its start, in its middle or near its end, makes the
     * reconstruction fail once, and no file is left after closing the storage.
     *
     * @param quarter quarter of the reads of the final adjustment at which the failure happens.
     * @throws IOException if the directory cannot be listed.
     */
    @ParameterizedTest
    @ValueSource(ints = {0, 1, 2, LAST_QUARTER})
    void start_whenDiskFails_notifiesFailureOfReadInFinalAdjustment(final int quarter) throws IOException {
        final var scene = scene();
        // reads are only counted once there are no more views, which is when the final adjustment starts
        final var reads = new AtomicInteger();
        final var adjusting = new AtomicBoolean();
        try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration(),
                readingFactory(adjusting, reads, 0))) {
            final var listener = listener(scene);
            watchEnd(listener, scene, adjusting);
            final var reconstructor = new SparseReconstructor(
                    reconstructorConfiguration(scene).setFinalAdjustmentEnabled(true), listener, storage);
            reconstructor.start();
            verify(listener).onReconstructionAdjusted(any(), eq(true), anyList(),
                    anyList());
        }
        final var failingRead = 1 + quarter * reads.get() / QUARTERS;

        reads.set(0);
        adjusting.set(false);
        final var listener = listener(scene);
        watchEnd(listener, scene, adjusting);
        try (var storage = new TemporaryFileReconstructionStorage(smallConfiguration(),
                readingFactory(adjusting, reads, failingRead))) {
            final var reconstructor = new SparseReconstructor(
                    reconstructorConfiguration(scene).setFinalAdjustmentEnabled(true), listener, storage);

            reconstructor.start();

            assertTrue(reads.get() >= failingRead);
            assertFailed(reconstructor, listener);
            assertEquals(VIEWS, requestedViews(listener));
        }
        assertEquals(0, countFiles());
    }

    /**
     * A storage of points of the caller combined with samples on disk gives the same result as everything in memory.
     *
     * @param adjusted whether the final adjustment is run.
     * @throws IOException if the directory cannot be listed.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void start_whenCustomPointStorage_isCombined(final boolean adjusted) throws IOException {
        final var scene = scene();
        final var expected = reconstructInMemory(scene, adjusted);
        final var points = new MapPointStorage();
        final var samples = new TemporaryFileReconstructionStorage(smallConfiguration()
                .setCamerasOnDisk(false)
                .setPointsOnDisk(false));
        try (var storage = new CompositeReconstructionStorage(new InMemoryReconstructionStorage(), points, samples)) {
            final var actual = reconstruct(scene, adjusted, storage);

            assertSameResult(expected, actual, adjusted);
            assertEquals(scene.getNumberOfPoints(), points.getPointIds().size());
            assertEquals(SMALL_SAMPLES, samples.getHighestCachedSamples());
        }
        assertEquals(0, countFiles());
    }

    /**
     * Creates the temporary file storage under test, with the test configuration.
     */
    @Override
    ReconstructionStorage createStorage() {
        return new TemporaryFileReconstructionStorage(configuration());
    }

    /**
     * Creates a configuration keeping all data on disk.
     *
     * @return a new configuration.
     */
    private TemporaryFileReconstructionStorageConfiguration configuration() {
        return TemporaryFileReconstructionStorageConfiguration.make()
                .setCamerasOnDisk(true)
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true)
                .setDirectory(directory);
    }

    /**
     * Creates a configuration keeping all data on disk with small maximums, so that data is evicted.
     *
     * @return a new configuration.
     */
    private TemporaryFileReconstructionStorageConfiguration smallConfiguration() {
        return configuration()
                .setMaxCamerasInMemory(SMALL_CAMERAS)
                .setMaxPointsInMemory(SMALL_POINTS)
                .setMaxSamplesInMemory(SMALL_SAMPLES);
    }

    /**
     * Counts the files of the directory.
     *
     * @return number of files.
     * @throws IOException if the directory cannot be listed.
     */
    private long countFiles() throws IOException {
        try (var files = Files.list(directory)) {
            return files.count();
        }
    }

    /**
     * Gets the number of bytes of all files of the directory.
     *
     * @return size of the files.
     * @throws IOException if the files cannot be read.
     */
    private long sizeOfFiles() throws IOException {
        var result = 0L;
        try (var files = Files.list(directory)) {
            for (final var file : files.toList()) {
                result += Files.size(file);
            }
        }
        return result;
    }

    /**
     * Stores the camera and the sample of a view.
     *
     * @param storage storage where data is stored.
     * @param viewId  id of the view.
     */
    private static void putView(final ReconstructionStorage storage, final int viewId) {
        final var camera = new EstimatedCamera();
        camera.setViewId(viewId);
        storage.putCamera(camera);
        storage.putSamples(List.of(sample(viewId)));
    }

    /**
     * Stores a camera, a point and a sample without color.
     *
     * @param storage storage to fill.
     */
    private static void fill(final ReconstructionStorage storage) {
        storage.putCamera(new EstimatedCamera());
        storage.putPoints(List.of(point()));
        storage.putSamples(List.of(sample(0)));
    }

    /**
     * Creates a point.
     *
     * @return a new point.
     */
    private static ReconstructedPoint3D point() {
        final var point = new ReconstructedPoint3D();
        point.setId(POINT_ID);
        return point;
    }

    /**
     * Creates a sample of the point.
     *
     * @param viewId id of the view.
     * @return a new sample.
     */
    private static Sample2D sample(final int viewId) {
        final var sample = new Sample2D();
        sample.setViewId(viewId);
        sample.setId(SAMPLE_ID);
        sample.setPointId(POINT_ID);
        return sample;
    }

    /**
     * Creates the default sequence of the tests of reconstructions.
     *
     * @return the scene.
     */
    private static SequenceScene scene() {
        return SequenceScene.builder().views(VIEWS).noise(NOISE).build();
    }

    /**
     * Creates a mocked listener supplying the views of a scene.
     *
     * @param scene scene to be reconstructed.
     * @return the listener.
     */
    private static SparseReconstructorListener listener(final SequenceScene scene) {
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        return listener;
    }

    /**
     * Creates the configuration to reconstruct a scene.
     *
     * @param scene scene to be reconstructed.
     * @return the configuration.
     */
    private static SparseReconstructorConfiguration reconstructorConfiguration(final SequenceScene scene) {
        return SequenceViews.configure(new SparseReconstructorConfiguration(), scene);
    }

    /**
     * Reconstructs a scene with everything in memory.
     *
     * @param scene    scene to be reconstructed.
     * @param adjusted whether the final adjustment is run.
     * @return the result.
     */
    private static Reconstruction reconstructInMemory(final SequenceScene scene, final boolean adjusted) {
        return reconstruct(scene, adjusted, new InMemoryReconstructionStorage());
    }

    /**
     * Reconstructs a scene with a storage, choosing the adjuster from the storage.
     *
     * @param scene    scene to be reconstructed.
     * @param adjusted whether the final adjustment is run.
     * @param storage  storage of the reconstruction.
     * @return the result.
     */
    private static Reconstruction reconstruct(
            final SequenceScene scene, final boolean adjusted, final ReconstructionStorage storage) {
        return reconstruct(scene, listener(scene), adjusted, storage);
    }

    /**
     * Reconstructs a scene with a listener and a storage, and checks that it finishes with all views and, when
     * adjusting, that the adjustment changes it.
     *
     * @param scene    scene to be reconstructed.
     * @param listener listener supplying the views of the scene.
     * @param adjusted whether the final adjustment is run.
     * @param storage  storage of the reconstruction.
     * @return the result.
     */
    private static Reconstruction reconstruct(
            final SequenceScene scene, final SparseReconstructorListener listener, final boolean adjusted,
            final ReconstructionStorage storage) {
        final var reconstructor = new SparseReconstructor(
                reconstructorConfiguration(scene).setFinalAdjustmentEnabled(adjusted), listener, storage);

        reconstructor.start();

        verify(listener).onFinish(reconstructor);
        verify(listener, times(adjusted ? 1 : 0)).onReconstructionAdjusted(any(),
                eq(true), anyList(), anyList());
        final var cameras = reconstructor.getMetricCameras();
        final var points = reconstructor.getMetricPoints();
        assertEquals(VIEWS, cameras.size());
        assertEquals(scene.getNumberOfPoints(), points.size());

        final var cameraValues = new LinkedHashMap<Integer, double[]>();
        cameras.forEach(camera -> cameraValues.put(camera.getViewId(),
                camera.getCamera().getInternalMatrix().getBuffer()));
        final var pointValues = new LinkedHashMap<String, double[]>();
        points.forEach(point -> pointValues.put(point.getId(), point.getPoint().asArray()));
        final var others = new ArrayList<>();
        cameras.forEach(camera -> others.add(Arrays.asList(camera.getQualityScore(), camera.getCovariance())));
        points.forEach(point -> others.add(Arrays.asList(point.isInlier(), point.getQualityScore(),
                point.getCovariance())));
        return new Reconstruction(cameraValues, pointValues, others);
    }

    /**
     * Checks that two reconstructions are the same.
     *
     * @param expected expected result.
     * @param actual   actual result.
     * @param adjusted if false, results must be identical. If true, each element of the camera matrices and of the point
     *                 coordinates must be within a relative tolerance, and each element of the covariances computed from
     *                 them must be within that tolerance of the largest absolute element of its expected matrix.
     *                 Qualities and inlier marks must be identical in both cases.
     */
    private static void assertSameResult(
            final Reconstruction expected, final Reconstruction actual, final boolean adjusted) {
        assertSameValues(expected.cameras(), actual.cameras(), adjusted);
        assertSameValues(expected.points(), actual.points(), adjusted);
        if (!adjusted) {
            assertEquals(expected.others(), actual.others());
            return;
        }

        assertEquals(expected.others().size(), actual.others().size());
        for (var i = 0; i < expected.others().size(); i++) {
            final var values = (List<?>) expected.others().get(i);
            final var others = (List<?>) actual.others().get(i);
            assertEquals(values.subList(0, values.size() - 1), others.subList(0, others.size() - 1));
            assertSameCovariance((Matrix) values.getLast(), (Matrix) others.getLast());
        }
    }

    /**
     * Checks that two covariances computed from values that are within a relative tolerance are the same. Both must be
     * null or have the same size, and each element must differ by at most the relative tolerance of the largest absolute
     * element of the expected matrix, because elements close to zero do not have a meaningful relative error.
     *
     * @param expected expected covariance, or null.
     * @param actual   actual covariance, or null.
     */
    private static void assertSameCovariance(final Matrix expected, final Matrix actual) {
        if (expected == null) {
            assertNull(actual);
            return;
        }

        assertEquals(expected.getRows(), actual.getRows());
        assertEquals(expected.getColumns(), actual.getColumns());

        final var values = expected.getBuffer();
        final var others = actual.getBuffer();
        final var largest = Arrays.stream(values).map(Math::abs).max().orElse(0.0);
        for (var i = 0; i < values.length; i++) {
            assertEquals(values[i], others[i], RELATIVE_TOLERANCE * largest);
        }
    }

    /**
     * Checks that two maps of values are the same.
     *
     * @param <K>      type of key.
     * @param expected expected values.
     * @param actual   actual values.
     * @param adjusted if false, values must be identical, otherwise within a relative tolerance.
     */
    private static <K> void assertSameValues(
            final Map<K, double[]> expected, final Map<K, double[]> actual, final boolean adjusted) {
        assertEquals(List.copyOf(expected.keySet()), List.copyOf(actual.keySet()));
        expected.forEach((key, values) -> {
            final var other = actual.get(key);
            if (adjusted) {
                assertEquals(values.length, other.length);
                for (var i = 0; i < values.length; i++) {
                    assertEquals(values[i], other[i], RELATIVE_TOLERANCE * Math.abs(values[i]), "element of " + key);
                }
            } else {
                assertArrayEquals(values, other, "values of " + key);
            }
        });
    }

    /**
     * Gets the number of views that a mocked listener has been asked for.
     *
     * @param listener a mock of a listener.
     * @return number of requests of samples.
     */
    private static int requestedViews(final SparseReconstructorListener listener) {
        return (int) mockingDetails(listener).getInvocations().stream()
                .filter(invocation -> "onRequestSamples".equals(invocation.getMethod().getName()))
                .count();
    }

    /**
     * Checks that a reconstruction has failed because of the disk, notifying it once and requesting no more views
     * afterwards.
     *
     * @param reconstructor re-constructor that has failed.
     * @param listener      mock of its listener.
     */
    private static void assertFailed(
            final SparseReconstructor reconstructor, final SparseReconstructorListener listener) {
        final var requested = requestedViews(listener);

        assertFalse(reconstructor.processOneView());

        assertEquals(requested, requestedViews(listener));
        verify(listener, times(1)).onFail(reconstructor);
        verify(listener, never()).onFinish(any());
        verify(listener, never()).onCancel(any());
        final InOrder order = inOrder(listener);
        order.verify(listener).onFail(reconstructor);
        order.verify(listener, never()).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        final var cause = assertInstanceOf(ReconstructionStorageException.class, reconstructor.getFailureCause());
        assertInstanceOf(IOException.class, cause.getCause());
    }

    /**
     * Raises a flag when a mocked listener says that there are no more views.
     *
     * @param listener a mock of a listener.
     * @param scene    scene supplied by the listener.
     * @param ended    flag to be raised.
     */
    private static void watchEnd(
            final SparseReconstructorListener listener, final SequenceScene scene, final AtomicBoolean ended) {
        doAnswer(invocation -> {
            final var more = invocation.<SparseReconstructor>getArgument(0).getViewCount() < scene.getNumberOfViews();
            ended.set(!more);
            return more;
        }).when(listener).hasMoreViewsAvailable(any());
    }

    /**
     * Creates a factory whose channels count their writes and make one of them fail.
     *
     * @param writes       counter of writes of all channels.
     * @param failingWrite number of the write that fails, starting at 1, or 0 if none fails.
     * @param onFailure    executed before failing.
     * @return the factory.
     * @throws IOException never, it is only declared by the stubbed methods.
     */
    private static TemporaryFileFactory countingFactory(
            final AtomicInteger writes, final int failingWrite, final Runnable onFailure) throws IOException {
        final var factory = mock(TemporaryFileFactory.class, CALLS_REAL_METHODS);
        doAnswer(invocation -> {
            final var real = (FileChannel) invocation.callRealMethod();
            final var channel = mock(FileChannel.class, withSettings().stubOnly().defaultAnswer(delegatesTo(real)));
            doAnswer(write -> {
                if (writes.incrementAndGet() == failingWrite) {
                    onFailure.run();
                    throw new IOException("write failure");
                }
                return real.write(write.<ByteBuffer>getArgument(0), write.<Long>getArgument(1));
            }).when(channel).write(any(ByteBuffer.class), anyLong());
            return channel;
        }).when(factory).open(any());
        return factory;
    }

    /**
     * Creates a factory whose channels count their reads while a flag is raised and make one of them fail.
     *
     * @param counting    reads are only counted while this flag is raised.
     * @param reads       counter of reads of all channels.
     * @param failingRead number of the read that fails, starting at 1, or 0 if none fails.
     * @return the factory.
     * @throws IOException never, it is only declared by the stubbed methods.
     */
    private static TemporaryFileFactory readingFactory(
            final AtomicBoolean counting, final AtomicInteger reads, final int failingRead) throws IOException {
        final var factory = mock(TemporaryFileFactory.class, CALLS_REAL_METHODS);
        doAnswer(invocation -> {
            final var real = (FileChannel) invocation.callRealMethod();
            final var channel = mock(FileChannel.class, withSettings().stubOnly().defaultAnswer(delegatesTo(real)));
            doAnswer(read -> {
                if (counting.get() && reads.incrementAndGet() == failingRead) {
                    throw new IOException("read failure");
                }
                return real.read(read.<ByteBuffer>getArgument(0), read.<Long>getArgument(1));
            }).when(channel).read(any(ByteBuffer.class), anyLong());
            return channel;
        }).when(factory).open(any());
        return factory;
    }

    /**
     * Creates a matrix whose values depend on a number.
     *
     * @param rows    number of rows.
     * @param columns number of columns.
     * @param number  number.
     * @return the matrix.
     */
    private static Matrix numberedMatrix(final int rows, final int columns, final int number) {
        try {
            final var result = new Matrix(rows, columns);
            for (var i = 0; i < rows * columns; i++) {
                result.setElementAtIndex(i, number + 1.0 / (i + 1));
            }
            return result;
        } catch (final WrongSizeException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates a camera with covariance whose values depend on its view id.
     *
     * @param viewId id of the view.
     * @return the camera.
     */
    private static EstimatedCamera numberedCamera(final int viewId) {
        final var camera = new EstimatedCamera();
        camera.setId("camera" + viewId);
        camera.setViewId(viewId);
        camera.setQualityScore(viewId);
        camera.setCovariance(numberedMatrix(CAMERA_PARAMETERS, CAMERA_PARAMETERS, viewId));
        try {
            camera.setCamera(new PinholeCamera(numberedMatrix(CAMERA_ROWS, CAMERA_COLUMNS, viewId)));
        } catch (final WrongSizeException e) {
            throw new IllegalStateException(e);
        }
        return camera;
    }

    /**
     * Creates a point with covariance and color whose values depend on its number.
     *
     * @param number number of the point, which is also its id.
     * @return the point.
     */
    private static ReconstructedPoint3D numberedPoint(final int number) {
        final var point = new ReconstructedPoint3D();
        point.setId(Integer.toString(number));
        point.setPoint(new InhomogeneousPoint3D(number, number + 1.0 / POINT_SIZE, -number));
        point.setInlier(number % 2 == 0);
        point.setQualityScore(number);
        point.setCovariance(numberedMatrix(POINT_SIZE, POINT_SIZE, number));
        point.setColorData(new NumberedColorData(number));
        return point;
    }

    /**
     * Creates the sample of a numbered point, with covariance and color.
     *
     * @param number number of the sample and of its point.
     * @return the sample.
     */
    private static Sample2D numberedSample(final int number) {
        final var sample = new Sample2D();
        sample.setId("sample" + number);
        sample.setViewId(number % SAMPLE_VIEWS);
        sample.setPointId(Integer.toString(number));
        sample.setPoint(new InhomogeneousPoint2D(number, -number));
        sample.setInlier(number % 2 == 0);
        sample.setQualityScore(number);
        sample.setCovariance(numberedMatrix(SAMPLE_SIZE, SAMPLE_SIZE, number));
        sample.setColorData(new NumberedColorData(number));
        return sample;
    }

    /**
     * Gets the values of a camera, so that cameras can be compared.
     *
     * @param camera a camera.
     * @return its values.
     */
    private static List<Object> describe(final EstimatedCamera camera) {
        return Arrays.asList(camera.getId(), camera.getViewId(), camera.getQualityScore(), camera.getCovariance(),
                camera.getCamera().getInternalMatrix());
    }

    /**
     * Gets the values of a point, so that points can be compared.
     *
     * @param point a point.
     * @return its values.
     */
    private static List<Object> describe(final ReconstructedPoint3D point) {
        return Arrays.asList(point.getId(), Arrays.toString(point.getPoint().asArray()), point.isInlier(),
                point.getQualityScore(), point.getCovariance(), describe(point.getColorData()));
    }

    /**
     * Gets the values of a sample, so that samples can be compared.
     *
     * @param sample a sample.
     * @return its values.
     */
    private static List<Object> describe(final Sample2D sample) {
        return Arrays.asList(sample.getId(), sample.getViewId(), sample.getPointId(),
                Arrays.toString(sample.getPoint().asArray()), sample.isInlier(), sample.getQualityScore(),
                sample.getCovariance(), describe(sample.getColorData()));
    }

    /**
     * Gets the values of a color.
     *
     * @param color a numbered color.
     * @return its values.
     */
    private static List<Object> describe(final PointColorData color) {
        final var numbered = assertInstanceOf(NumberedColorData.class, color);
        return List.of(numbered.getId(), numbered.getQualityScore(), numbered.number);
    }

    /**
     * How a reconstruction ends.
     */
    private enum Ending {

        /**
         * All views are processed.
         */
        FINISHED,

        /**
         * It is cancelled.
         */
        CANCELLED,

        /**
         * It fails.
         */
        FAILED
    }

    /**
     * Result of a reconstruction.
     *
     * @param cameras elements of the camera matrices by view id.
     * @param points  homogeneous coordinates of the points by id.
     * @param others  qualities, covariances and inlier marks of cameras and points.
     */
    private record Reconstruction(Map<Integer, double[]> cameras, Map<String, double[]> points, List<Object> others) {
    }

    /**
     * Serializable color with a value of its own.
     */
    private static final class NumberedColorData extends PointColorData {

        /**
         * Value of the color.
         */
        private int number;

        /**
         * Constructor.
         *
         * @param number value of the color.
         */
        private NumberedColorData(final int number) {
            this.number = number;
            setId("color" + number);
            setQualityScore(number);
        }

        /**
         * Does nothing, as colors are never averaged by a storage.
         *
         * @param other  other color data.
         * @param result result of the average.
         */
        @Override
        public void average(final PointColorData other, final PointColorData result) {
            // colors are never averaged by a storage
        }

        /**
         * Creates a copy of this color.
         *
         * @return a new instance containing the same data.
         */
        @Override
        public NumberedColorData copy() {
            final var result = new NumberedColorData(number);
            result.copyFrom(this);
            return result;
        }

        /**
         * Copies the data of another color into this one.
         *
         * @param other color to copy data from.
         */
        @Override
        public void copyFrom(final PointColorData other) {
            super.copyFrom(other);
            number = ((NumberedColorData) other).number;
        }
    }

    /**
     * Storage of points of a caller, which keeps copies of them in a map, as a database would.
     */
    private static final class MapPointStorage implements PointStorage {

        /**
         * Points by id, in the order they were first put.
         */
        private final Map<String, ReconstructedPoint3D> points = new LinkedHashMap<>();

        /**
         * Keeps copies of the points by their ids.
         *
         * @param newPoints points to put.
         */
        @Override
        public void putPoints(final List<ReconstructedPoint3D> newPoints) {
            newPoints.forEach(point -> points.put(point.getId(), SparseReconstruction.copy(point)));
        }

        /**
         * Removes a point.
         *
         * @param pointId id of the point to remove.
         */
        @Override
        public void removePoint(final String pointId) {
            points.remove(pointId);
        }

        /**
         * Gets the ids of the stored points.
         *
         * @return ids of the stored points.
         */
        @Override
        public List<String> getPointIds() {
            return List.copyOf(points.keySet());
        }

        /**
         * Gets copies of the points with the given ids.
         *
         * @param pointIds ids of the points.
         * @return copies of the points, with null for unknown ids.
         */
        @Override
        public List<ReconstructedPoint3D> getPoints(final List<String> pointIds) {
            return pointIds.stream()
                    .map(id -> points.containsKey(id) ? SparseReconstruction.copy(points.get(id)) : null)
                    .toList();
        }

        /**
         * Removes all the stored points.
         */
        @Override
        public void clear() {
            points.clear();
        }

        /**
         * Closes the storage, removing all the stored points.
         */
        @Override
        public void close() {
            clear();
        }
    }

    /**
     * Color data that cannot be serialized.
     */
    private static final class NotSerializableColorData extends PointColorData {

        /**
         * Field that prevents serialization.
         */
        @SuppressWarnings("unused")
        private final Object value = new Object();

        /**
         * Does nothing, as colors are never averaged by a storage.
         *
         * @param other  other color data.
         * @param result result of the average.
         */
        @Override
        public void average(final PointColorData other, final PointColorData result) {
            // colors are never averaged by a storage
        }

        /**
         * Creates a copy of this color data.
         *
         * @return a new instance containing the same data.
         */
        @Override
        public NotSerializableColorData copy() {
            final var result = new NotSerializableColorData();
            result.copyFrom(this);
            return result;
        }
    }
}
