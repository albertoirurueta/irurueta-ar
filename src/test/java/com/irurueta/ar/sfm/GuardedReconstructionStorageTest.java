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

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.List;
import java.util.function.Consumer;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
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
     * Provides all the operations of a storage.
     *
     * @return operations.
     */
    private static Stream<Consumer<ReconstructionStorage>> operations() {
        return Stream.of(
                s -> s.putCamera(null),
                s -> s.getCamera(VIEW_ID),
                ReconstructionStorage::getViewIds,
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
