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

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link CompositeReconstructionStorage}.
 */
class CompositeReconstructionStorageTest {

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
     * Storage of cameras.
     */
    private CameraStorage cameraStorage;

    /**
     * Storage of points.
     */
    private PointStorage pointStorage;

    /**
     * Storage of samples.
     */
    private SampleStorage sampleStorage;

    /**
     * Storage under test.
     */
    private CompositeReconstructionStorage storage;

    /**
     * Creates the storage under test.
     */
    @BeforeEach
    void setUp() {
        cameraStorage = mock(CameraStorage.class);
        pointStorage = mock(PointStorage.class);
        sampleStorage = mock(SampleStorage.class);
        storage = new CompositeReconstructionStorage(cameraStorage, pointStorage, sampleStorage);
    }

    /**
     * Any missing storage is rejected.
     */
    @Test
    void constructor_whenStorageIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class,
                () -> new CompositeReconstructionStorage(null, pointStorage, sampleStorage));
        assertThrows(NullPointerException.class,
                () -> new CompositeReconstructionStorage(cameraStorage, null, sampleStorage));
        assertThrows(NullPointerException.class,
                () -> new CompositeReconstructionStorage(cameraStorage, pointStorage, null));
    }

    /**
     * Camera operations are delegated to the storage of cameras only.
     */
    @Test
    void getCamera_whenCalled_delegatesToCameraStorage() {
        final var camera = new EstimatedCamera();
        final var viewIds = List.of(VIEW_ID);
        when(cameraStorage.getCamera(VIEW_ID)).thenReturn(camera);
        when(cameraStorage.getViewIds()).thenReturn(viewIds);

        storage.putCamera(camera);

        assertSame(camera, storage.getCamera(VIEW_ID));
        assertSame(viewIds, storage.getViewIds());
        verify(cameraStorage).putCamera(camera);
        verifyNoInteractions(pointStorage, sampleStorage);
    }

    /**
     * Point operations are delegated to the storage of points only.
     */
    @Test
    void getPoints_whenCalled_delegatesToPointStorage() {
        final var pointIds = List.of(POINT_ID);
        final var points = List.of(new ReconstructedPoint3D());
        when(pointStorage.getPointIds()).thenReturn(pointIds);
        when(pointStorage.getPoints(pointIds)).thenReturn(points);
        when(pointStorage.getMaxPointsInMemory()).thenReturn(MAX_POINTS);

        storage.putPoints(points);
        storage.removePoint(POINT_ID);

        assertSame(pointIds, storage.getPointIds());
        assertSame(points, storage.getPoints(pointIds));
        assertEquals(MAX_POINTS, storage.getMaxPointsInMemory());
        verify(pointStorage).putPoints(points);
        verify(pointStorage).removePoint(POINT_ID);
        verifyNoInteractions(cameraStorage, sampleStorage);
    }

    /**
     * Sample operations are delegated to the storage of samples only.
     */
    @Test
    void getSample_whenCalled_delegatesToSampleStorage() {
        final var sample = new Sample2D();
        final var samples = List.of(sample);
        final var pointIds = List.of(POINT_ID);
        final var pointSamples = List.of(samples);
        when(sampleStorage.getSample(VIEW_ID, SAMPLE_ID)).thenReturn(sample);
        when(sampleStorage.getViewSamples(VIEW_ID)).thenReturn(samples);
        when(sampleStorage.getPointSamples(pointIds)).thenReturn(pointSamples);
        when(sampleStorage.getMaxSamplesInMemory()).thenReturn(MAX_SAMPLES);

        storage.putSamples(samples);

        assertSame(sample, storage.getSample(VIEW_ID, SAMPLE_ID));
        assertSame(samples, storage.getViewSamples(VIEW_ID));
        assertSame(pointSamples, storage.getPointSamples(pointIds));
        assertEquals(MAX_SAMPLES, storage.getMaxSamplesInMemory());
        verify(sampleStorage).putSamples(samples);
        verifyNoInteractions(cameraStorage, pointStorage);
    }

    /**
     * A camera is removed from the storage of cameras only.
     */
    @Test
    void removeCamera_whenCalled_delegatesToCameraStorage() {
        storage.removeCamera(VIEW_ID);

        verify(cameraStorage).removeCamera(VIEW_ID);
        verifyNoInteractions(pointStorage, sampleStorage);
    }

    /**
     * Samples of a view are removed from the storage of samples only.
     */
    @Test
    void removeViewSamples_whenCalled_delegatesToSampleStorage() {
        storage.removeViewSamples(VIEW_ID);

        verify(sampleStorage).removeViewSamples(VIEW_ID);
        verifyNoInteractions(cameraStorage, pointStorage);
    }

    /**
     * Storages that do not override the limits are not limited.
     */
    @Test
    void getMaxPointsInMemory_whenNotOverridden_returnsMaximumInteger() {
        final var unlimited = new CompositeReconstructionStorage(cameraStorage,
                mock(PointStorage.class, CALLS_REAL_METHODS), mock(SampleStorage.class, CALLS_REAL_METHODS));

        assertEquals(Integer.MAX_VALUE, unlimited.getMaxPointsInMemory());
        assertEquals(Integer.MAX_VALUE, unlimited.getMaxSamplesInMemory());
    }

    /**
     * Every storage is cleared.
     */
    @Test
    void clear_whenDifferentStorages_clearsAll() {
        storage.clear();

        verify(cameraStorage).clear();
        verify(pointStorage).clear();
        verify(sampleStorage).clear();
    }

    /**
     * Every storage is closed.
     */
    @Test
    void close_whenDifferentStorages_closesAll() {
        storage.close();

        verify(cameraStorage).close();
        verify(pointStorage).close();
        verify(sampleStorage).close();
    }

    /**
     * A storage given for every kind of data is cleared once.
     */
    @Test
    void clear_whenSameInstance_clearsOnce() {
        final var single = mock(ReconstructionStorage.class);

        new CompositeReconstructionStorage(single, single, single).clear();

        verify(single).clear();
    }

    /**
     * A storage given for two kinds of data is closed once, whichever the two kinds are.
     */
    @Test
    void close_whenSameInstanceTwice_closesOnce() {
        final var first = mock(ReconstructionStorage.class);
        final var second = mock(ReconstructionStorage.class);
        final var third = mock(ReconstructionStorage.class);

        new CompositeReconstructionStorage(first, first, sampleStorage).close();
        new CompositeReconstructionStorage(second, pointStorage, second).close();
        new CompositeReconstructionStorage(cameraStorage, third, third).close();

        verify(first).close();
        verify(second).close();
        verify(third).close();
    }

    /**
     * A failure does not prevent the other storages from being closed.
     */
    @Test
    void close_whenOneFails_closesOthersAndThrowsFailure() {
        final var failure = new ReconstructionStorageException();
        doThrow(failure).when(cameraStorage).close();

        assertSame(failure, assertThrows(ReconstructionStorageException.class, storage::close));

        verify(pointStorage).close();
        verify(sampleStorage).close();
        assertEquals(0, failure.getSuppressed().length);
    }

    /**
     * The first of several failures is thrown, with the others suppressed.
     */
    @Test
    void clear_whenSeveralFail_throwsFirstWithOthersSuppressed() {
        final var first = new ReconstructionStorageException();
        final var second = new IllegalStateException();
        final var third = new IllegalArgumentException();
        doThrow(first).when(cameraStorage).clear();
        doThrow(second).when(pointStorage).clear();
        doThrow(third).when(sampleStorage).clear();

        assertSame(first, assertThrows(ReconstructionStorageException.class, storage::clear));

        assertArrayEquals(new Throwable[]{second, third}, first.getSuppressed());
    }

    /**
     * The same failure thrown by several storages is not suppressed by itself.
     */
    @Test
    void close_whenSameFailureThrownTwice_throwsIt() {
        final var failure = new ReconstructionStorageException();
        doThrow(failure).when(cameraStorage).close();
        doThrow(failure).when(pointStorage).close();

        assertSame(failure, assertThrows(ReconstructionStorageException.class, storage::close));
        assertEquals(0, failure.getSuppressed().length);
    }
}
