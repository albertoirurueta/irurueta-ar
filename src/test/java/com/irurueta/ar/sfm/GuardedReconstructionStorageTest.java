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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.MethodSource;
import java.util.List;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.ArgumentMatchers.anyString;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link GuardedReconstructionStorage}.
 */
class GuardedReconstructionStorageTest {

    /**
     * Id of a view.
     */
    private static final int VIEW_ID = 2;

    /**
     * Id of a point.
     */
    private static final String POINT_ID = "3";

    /**
     * Id of a sample.
     */
    private static final String SAMPLE_ID = "4";

    /**
     * Id of another view.
     */
    private static final int OTHER_VIEW_ID = 3;

    /**
     * Id of a view added while recording.
     */
    private static final int NEW_VIEW_ID = 4;

    /**
     * Id of a view without data.
     */
    private static final int UNKNOWN_VIEW_ID = 5;

    /**
     * Id of another point.
     */
    private static final String OTHER_POINT_ID = "5";

    /**
     * Id of a point added while recording.
     */
    private static final String NEW_POINT_ID = "6";

    /**
     * Id of a point that does not exist.
     */
    private static final String UNKNOWN_POINT_ID = "7";

    /**
     * Id of another sample.
     */
    private static final String OTHER_SAMPLE_ID = "5";

    /**
     * Id of a sample added while recording.
     */
    private static final String NEW_SAMPLE_ID = "6";

    /**
     * Quality score of cameras and points before recording.
     */
    private static final double QUALITY_SCORE = 0.5;

    /**
     * Quality score of cameras and points changed while recording.
     */
    private static final double OTHER_QUALITY_SCORE = 0.25;

    /**
     * Maximum number of points in memory.
     */
    private static final int MAX_POINTS = 5;

    /**
     * Maximum number of samples in memory.
     */
    private static final int MAX_SAMPLES = 6;

    /**
     * Wrapped storage.
     */
    private ReconstructionStorage storage;

    /**
     * Storage under test.
     */
    private GuardedReconstructionStorage guarded;

    /**
     * Creates the storage under test.
     */
    @BeforeEach
    void setUp() {
        storage = mock(ReconstructionStorage.class);
        guarded = new GuardedReconstructionStorage(storage);
    }

    /**
     * Operations without result are delegated.
     */
    @Test
    void putCamera_whenCalled_delegates() {
        final var camera = new EstimatedCamera();
        final var points = List.of(new ReconstructedPoint3D());
        final var samples = List.of(new Sample2D());

        guarded.putCamera(camera);
        guarded.putPoints(points);
        guarded.removePoint(POINT_ID);
        guarded.putSamples(samples);
        guarded.clear();
        guarded.close();

        verify(storage).putCamera(camera);
        verify(storage).putPoints(points);
        verify(storage).removePoint(POINT_ID);
        verify(storage).putSamples(samples);
        verify(storage).clear();
        verify(storage).close();
        assertNull(guarded.getFailure());
    }

    /**
     * Removal of the camera of a view is delegated.
     */
    @Test
    void removeCamera_whenCalled_delegates() {
        guarded.removeCamera(VIEW_ID);

        verify(storage).removeCamera(VIEW_ID);
        assertNull(guarded.getFailure());
    }

    /**
     * Removal of the samples of a view is delegated.
     */
    @Test
    void removeViewSamples_whenCalled_delegates() {
        guarded.removeViewSamples(VIEW_ID);

        verify(storage).removeViewSamples(VIEW_ID);
        assertNull(guarded.getFailure());
    }

    /**
     * Operations with result return the result of the wrapped storage.
     */
    @Test
    void getCamera_whenCalled_returnsWrappedResult() {
        final var camera = new EstimatedCamera();
        final var viewIds = List.of(VIEW_ID);
        final var pointIds = List.of(POINT_ID);
        final var points = List.of(new ReconstructedPoint3D());
        final var sample = new Sample2D();
        final var samples = List.of(sample);
        final var pointSamples = List.of(samples);
        when(storage.getCamera(VIEW_ID)).thenReturn(camera);
        when(storage.getViewIds()).thenReturn(viewIds);
        when(storage.getPointIds()).thenReturn(pointIds);
        when(storage.getPoints(pointIds)).thenReturn(points);
        when(storage.getSample(VIEW_ID, SAMPLE_ID)).thenReturn(sample);
        when(storage.getViewSamples(VIEW_ID)).thenReturn(samples);
        when(storage.getPointSamples(pointIds)).thenReturn(pointSamples);

        assertSame(camera, guarded.getCamera(VIEW_ID));
        assertSame(viewIds, guarded.getViewIds());
        assertSame(pointIds, guarded.getPointIds());
        assertSame(points, guarded.getPoints(pointIds));
        assertSame(sample, guarded.getSample(VIEW_ID, SAMPLE_ID));
        assertSame(samples, guarded.getViewSamples(VIEW_ID));
        assertSame(pointSamples, guarded.getPointSamples(pointIds));
    }

    /**
     * The limits of the wrapped storage are returned.
     */
    @Test
    void getMaxPointsInMemory_whenCalled_returnsWrappedLimits() {
        when(storage.getMaxPointsInMemory()).thenReturn(MAX_POINTS);
        when(storage.getMaxSamplesInMemory()).thenReturn(MAX_SAMPLES);

        assertEquals(MAX_POINTS, guarded.getMaxPointsInMemory());
        assertEquals(MAX_SAMPLES, guarded.getMaxSamplesInMemory());
    }

    /**
     * The size of a block respects both limits of the wrapped storage, and has at least one point.
     *
     * @param maxPoints  maximum number of points in memory.
     * @param maxSamples maximum number of samples in memory.
     * @param views      number of views.
     * @param expected   expected number of points of a block.
     */
    @ParameterizedTest
    @CsvSource({
            "2147483647, 2147483647, 10, 1000",
            "5000, 2147483647, 3, 1000",
            "100, 2147483647, 10, 100",
            "2147483647, 500, 5, 100",
            "100, 500, 10, 50",
            "2147483647, 100, 0, 100",
            "2147483647, 3, 10, 1",
            "1, 1, 1, 1"
    })
    void getPointsPerBlock_whenLimits_returnsSizeWithinThem(
            final int maxPoints, final int maxSamples, final int views, final int expected) {
        when(storage.getMaxPointsInMemory()).thenReturn(maxPoints);
        when(storage.getMaxSamplesInMemory()).thenReturn(maxSamples);

        assertEquals(expected, guarded.getPointsPerBlock(views));
    }

    /**
     * A runtime exception of any operation becomes a storage exception, which is remembered.
     *
     * @param operation operation of the storage.
     */
    @ParameterizedTest
    @MethodSource("operations")
    void getFailure_whenOperationFails_returnsFailure(final Consumer<ReconstructionStorage> operation) {
        final var cause = new IllegalStateException();
        final var failing = mock(ReconstructionStorage.class, invocation -> {
            throw cause;
        });
        final var guardedFailing = new GuardedReconstructionStorage(failing);

        final var exception = assertThrows(ReconstructionStorageException.class,
                () -> operation.accept(guardedFailing));

        assertSame(cause, exception.getCause());
        assertSame(exception, guardedFailing.getFailure());
    }

    /**
     * A storage exception is not wrapped.
     */
    @Test
    void getViewIds_whenStorageException_throwsSameInstance() {
        final var failure = new ReconstructionStorageException();
        when(storage.getViewIds()).thenThrow(failure);

        assertSame(failure, assertThrows(ReconstructionStorageException.class, guarded::getViewIds));
        assertSame(failure, guarded.getFailure());
    }

    /**
     * Only the first failure is remembered.
     */
    @Test
    void getFailure_whenSeveralFailures_returnsFirst() {
        final var first = new ReconstructionStorageException();
        when(storage.getViewIds()).thenThrow(first);
        when(storage.getPointIds()).thenThrow(new ReconstructionStorageException());
        assertThrows(ReconstructionStorageException.class, guarded::getViewIds);
        assertThrows(ReconstructionStorageException.class, guarded::getPointIds);

        assertSame(first, guarded.getFailure());
    }

    /**
     * Clearing forgets the failure.
     */
    @Test
    void clear_whenFailed_forgetsFailure() {
        when(storage.getViewIds()).thenThrow(new ReconstructionStorageException());
        assertThrows(ReconstructionStorageException.class, guarded::getViewIds);

        guarded.clear();

        assertNull(guarded.getFailure());
    }

    /**
     * A failure while clearing is remembered.
     */
    @Test
    void clear_whenItFails_remembersFailure() {
        final var failure = new ReconstructionStorageException();
        doThrow(failure).when(storage).clear();

        assertThrows(ReconstructionStorageException.class, guarded::clear);

        assertEquals(failure, guarded.getFailure());
    }

    /**
     * Rolling back restores the replaced and removed cameras and removes the new ones.
     *
     * @param factory creates the wrapped storage.
     */
    @ParameterizedTest
    @MethodSource("storages")
    void rollback_whenCamerasChanged_restoresThem(final Supplier<ReconstructionStorage> factory) {
        try (var target = factory.get()) {
            final var recorded = new GuardedReconstructionStorage(target);
            recorded.putCamera(camera(VIEW_ID, QUALITY_SCORE));
            recorded.putCamera(camera(OTHER_VIEW_ID, QUALITY_SCORE));
            recorded.startRecording();
            recorded.putCamera(camera(VIEW_ID, OTHER_QUALITY_SCORE));
            recorded.putCamera(camera(VIEW_ID, 0.0));
            recorded.removeCamera(OTHER_VIEW_ID);
            recorded.putCamera(camera(NEW_VIEW_ID, QUALITY_SCORE));

            recorded.rollback();

            assertEquals(List.of(VIEW_ID, OTHER_VIEW_ID), recorded.getViewIds());
            assertEquals(QUALITY_SCORE, recorded.getCamera(VIEW_ID).getQualityScore(), 0.0);
            assertEquals(QUALITY_SCORE, recorded.getCamera(OTHER_VIEW_ID).getQualityScore(), 0.0);
        }
    }

    /**
     * Rolling back restores the replaced and removed points and removes the new ones.
     *
     * @param factory creates the wrapped storage.
     */
    @ParameterizedTest
    @MethodSource("storages")
    void rollback_whenPointsChanged_restoresThem(final Supplier<ReconstructionStorage> factory) {
        try (var target = factory.get()) {
            final var recorded = new GuardedReconstructionStorage(target);
            recorded.putPoints(List.of(point(POINT_ID, QUALITY_SCORE), point(OTHER_POINT_ID, QUALITY_SCORE)));
            recorded.startRecording();
            recorded.putPoints(List.of(point(POINT_ID, OTHER_QUALITY_SCORE), point(NEW_POINT_ID, QUALITY_SCORE)));
            recorded.removePoint(OTHER_POINT_ID);
            recorded.removePoint(UNKNOWN_POINT_ID);

            recorded.rollback();

            assertEquals(Set.of(POINT_ID, OTHER_POINT_ID), Set.copyOf(recorded.getPointIds()));
            recorded.getPoints(List.of(POINT_ID, OTHER_POINT_ID))
                    .forEach(point -> assertEquals(QUALITY_SCORE, point.getQualityScore(), 0.0));
        }
    }

    /**
     * Rolling back restores the samples of existing views, removes the new samples and the new views, and restores the
     * samples of a removed view.
     *
     * @param factory creates the wrapped storage.
     */
    @ParameterizedTest
    @MethodSource("storages")
    void rollback_whenSamplesChanged_restoresThem(final Supplier<ReconstructionStorage> factory) {
        try (var target = factory.get()) {
            final var recorded = new GuardedReconstructionStorage(target);
            recorded.putSamples(List.of(sample(VIEW_ID, SAMPLE_ID, POINT_ID),
                    sample(VIEW_ID, OTHER_SAMPLE_ID, null),
                    sample(OTHER_VIEW_ID, SAMPLE_ID, POINT_ID)));
            recorded.startRecording();
            recorded.putSamples(List.of(sample(VIEW_ID, SAMPLE_ID, OTHER_POINT_ID),
                    sample(VIEW_ID, NEW_SAMPLE_ID, POINT_ID)));
            recorded.removeViewSamples(OTHER_VIEW_ID);
            recorded.putSamples(List.of(sample(NEW_VIEW_ID, SAMPLE_ID, POINT_ID)));
            recorded.removeViewSamples(UNKNOWN_VIEW_ID);

            recorded.rollback();

            assertEquals(List.of(SAMPLE_ID, OTHER_SAMPLE_ID),
                    recorded.getViewSamples(VIEW_ID).stream().map(Sample2D::getId).toList());
            assertEquals(POINT_ID, recorded.getSample(VIEW_ID, SAMPLE_ID).getPointId());
            assertNull(recorded.getSample(VIEW_ID, OTHER_SAMPLE_ID).getPointId());
            assertEquals(POINT_ID, recorded.getSample(OTHER_VIEW_ID, SAMPLE_ID).getPointId());
            assertTrue(recorded.getViewSamples(NEW_VIEW_ID).isEmpty());
            assertEquals(List.of(VIEW_ID, OTHER_VIEW_ID), recorded.getPointSamples(List.of(POINT_ID)).getFirst()
                    .stream().map(Sample2D::getViewId).toList());
            assertTrue(recorded.getPointSamples(List.of(OTHER_POINT_ID)).getFirst().isEmpty());
        }
    }

    /**
     * Points are restored in blocks that respect the maximum number of points in memory.
     */
    @Test
    void rollback_whenStorageIsLimited_restoresPointsByBlocks() {
        when(storage.getMaxPointsInMemory()).thenReturn(1);
        final var points = List.of(point(POINT_ID, QUALITY_SCORE), point(OTHER_POINT_ID, QUALITY_SCORE));
        when(storage.getPoints(List.of(POINT_ID, OTHER_POINT_ID))).thenReturn(points);
        guarded.startRecording();
        guarded.putPoints(points);
        clearInvocations(storage);

        guarded.rollback();

        verify(storage).putPoints(points.subList(0, 1));
        verify(storage).putPoints(points.subList(1, 2));
    }

    /**
     * Nothing is read when it is not recording, neither before recording nor after stopping it.
     */
    @Test
    void putAndRemove_whenNotRecording_readNothing() {
        guarded.startRecording();
        guarded.stopRecording();

        guarded.putCamera(camera(VIEW_ID, QUALITY_SCORE));
        guarded.removeCamera(VIEW_ID);
        guarded.putPoints(List.of(point(POINT_ID, QUALITY_SCORE)));
        guarded.removePoint(POINT_ID);
        guarded.putSamples(List.of(sample(VIEW_ID, SAMPLE_ID, null)));
        guarded.removeViewSamples(VIEW_ID);
        guarded.rollback();

        verify(storage, never()).getCamera(anyInt());
        verify(storage, never()).getPoints(anyList());
        verify(storage, never()).getSample(anyInt(), anyString());
        verify(storage, never()).getViewSamples(anyInt());
    }

    /**
     * Clearing forgets the record.
     */
    @Test
    void rollback_whenCleared_doesNothing() {
        guarded.startRecording();
        guarded.putCamera(camera(VIEW_ID, QUALITY_SCORE));
        guarded.clear();

        guarded.rollback();

        verify(storage, never()).removeCamera(anyInt());
    }

    /**
     * Rolling back stops recording.
     */
    @Test
    void rollback_whenCalledTwice_restoresOnce() {
        guarded.startRecording();
        guarded.putCamera(camera(VIEW_ID, QUALITY_SCORE));

        guarded.rollback();
        guarded.rollback();

        verify(storage).removeCamera(VIEW_ID);
    }

    /**
     * A failure while rolling back is thrown and remembered.
     */
    @Test
    void rollback_whenStorageFails_throwsReconstructionStorageException() {
        final var failure = new ReconstructionStorageException();
        guarded.startRecording();
        guarded.putCamera(camera(VIEW_ID, QUALITY_SCORE));
        doThrow(failure).when(storage).removeCamera(VIEW_ID);

        assertThrows(ReconstructionStorageException.class, guarded::rollback);

        assertSame(failure, guarded.getFailure());
    }

    /**
     * Creates a camera.
     *
     * @param viewId       id of the view.
     * @param qualityScore quality score, which tells cameras apart.
     * @return the camera.
     */
    private static EstimatedCamera camera(final int viewId, final double qualityScore) {
        final var result = new EstimatedCamera();
        result.setViewId(viewId);
        result.setCamera(new PinholeCamera());
        result.setQualityScore(qualityScore);
        return result;
    }

    /**
     * Creates a point.
     *
     * @param id           id of the point.
     * @param qualityScore quality score, which tells points apart.
     * @return the point.
     */
    private static ReconstructedPoint3D point(final String id, final double qualityScore) {
        final var result = new ReconstructedPoint3D();
        result.setId(id);
        result.setPoint(new InhomogeneousPoint3D());
        result.setQualityScore(qualityScore);
        return result;
    }

    /**
     * Creates a sample.
     *
     * @param viewId  id of the view.
     * @param id      id of the sample.
     * @param pointId id of its point, or null.
     * @return the sample.
     */
    private static Sample2D sample(final int viewId, final String id, final String pointId) {
        final var result = new Sample2D();
        result.setViewId(viewId);
        result.setId(id);
        result.setPoint(new InhomogeneousPoint2D());
        result.setPointId(pointId);
        return result;
    }

    /**
     * Provides storages that keep data in memory and in temporary files.
     *
     * @return factories of storages.
     */
    private static Stream<Supplier<ReconstructionStorage>> storages() {
        return Stream.of(InMemoryReconstructionStorage::new, TemporaryFileReconstructionStorage::new);
    }

    /**
     * Provides all the operations of a storage.
     *
     * @return operations.
     */
    private static Stream<Consumer<ReconstructionStorage>> operations() {
        return Stream.of(
                s -> s.putCamera(null),
                s -> s.getCamera(VIEW_ID),
                ReconstructionStorage::getViewIds,
                s -> s.removeCamera(VIEW_ID),
                s -> s.removeViewSamples(VIEW_ID),
                s -> s.putPoints(List.of()),
                s -> s.removePoint(POINT_ID),
                ReconstructionStorage::getPointIds,
                s -> s.getPoints(List.of()),
                s -> s.putSamples(List.of()),
                s -> s.getSample(VIEW_ID, SAMPLE_ID),
                s -> s.getViewSamples(VIEW_ID),
                s -> s.getPointSamples(List.of()),
                ReconstructionStorage::getMaxPointsInMemory,
                ReconstructionStorage::getMaxSamplesInMemory,
                ReconstructionStorage::clear,
                ReconstructionStorage::close);
    }
}
