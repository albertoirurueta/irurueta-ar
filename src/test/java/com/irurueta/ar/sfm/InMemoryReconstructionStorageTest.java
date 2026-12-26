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

import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link InMemoryReconstructionStorage}.
 */
class InMemoryReconstructionStorageTest {

    /**
     * Id of the first view.
     */
    private static final int VIEW_0 = 0;

    /**
     * Id of the second view.
     */
    private static final int VIEW_1 = 1;

    /**
     * Id of the third view.
     */
    private static final int VIEW_2 = 2;

    /**
     * Id of a sample.
     */
    private static final String SAMPLE_A = "a";

    /**
     * Id of another sample.
     */
    private static final String SAMPLE_B = "b";

    /**
     * Id of a point.
     */
    private static final String POINT_1 = "1";

    /**
     * Id of another point.
     */
    private static final String POINT_2 = "2";

    /**
     * Id that is never stored.
     */
    private static final String UNKNOWN = "unknown";

    /**
     * Storage under test.
     */
    private final InMemoryReconstructionStorage storage = new InMemoryReconstructionStorage();

    /**
     * A new storage contains nothing.
     */
    @Test
    void constructor_whenCalled_createsEmptyStorage() {
        assertEmpty();
    }

    /**
     * A camera that is put is retrieved by its view id.
     */
    @Test
    void putCamera_whenNewView_storesCamera() {
        final var camera = camera(VIEW_1);

        storage.putCamera(camera);

        assertSame(camera, storage.getCamera(VIEW_1));
    }

    /**
     * A camera of a view that already has one replaces it.
     */
    @Test
    void putCamera_whenViewHasCamera_replacesIt() {
        storage.putCamera(camera(VIEW_1));
        final var camera = camera(VIEW_1);

        storage.putCamera(camera);

        assertSame(camera, storage.getCamera(VIEW_1));
        assertEquals(List.of(VIEW_1), storage.getViewIds());
    }

    /**
     * An unknown view has no camera.
     */
    @Test
    void getCamera_whenViewIsUnknown_returnsNull() {
        storage.putCamera(camera(VIEW_0));

        assertNull(storage.getCamera(VIEW_1));
    }

    /**
     * View ids are given in ascending order.
     */
    @Test
    void getViewIds_whenCamerasPutUnordered_returnsAscendingIds() {
        storage.putCamera(camera(VIEW_2));
        storage.putCamera(camera(VIEW_0));
        storage.putCamera(camera(VIEW_1));

        assertEquals(List.of(VIEW_0, VIEW_1, VIEW_2), storage.getViewIds());
    }

    /**
     * Points are given in the order they were first put, also after being replaced.
     */
    @Test
    void putPoints_whenPointIsReplaced_keepsItsPosition() {
        storage.putPoints(List.of(point(POINT_2), point(POINT_1)));
        final var point = point(POINT_2);

        storage.putPoints(List.of(point));

        assertEquals(List.of(POINT_2, POINT_1), storage.getPointIds());
        assertSame(point, storage.getPoints(List.of(POINT_2)).getFirst());
    }

    /**
     * A point without id is rejected and nothing of its block is stored.
     */
    @Test
    void putPoints_whenPointHasNoId_throwsAndStoresNothing() {
        final var points = List.of(point(POINT_1), new ReconstructedPoint3D());

        assertThrows(ReconstructionStorageException.class, () -> storage.putPoints(points));
        assertEmpty();
    }

    /**
     * A removed point is forgotten, while its samples are kept.
     */
    @Test
    void removePoint_whenPointExists_removesItAndKeepsSamples() {
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_1);
        storage.putPoints(List.of(point(POINT_1), point(POINT_2)));
        storage.putSamples(List.of(sample));

        storage.removePoint(POINT_1);

        assertEquals(List.of(POINT_2), storage.getPointIds());
        assertNull(storage.getPoints(List.of(POINT_1)).getFirst());
        assertEquals(List.of(List.of(sample)), storage.getPointSamples(List.of(POINT_1)));
    }

    /**
     * Removing an unknown point changes nothing.
     */
    @Test
    void removePoint_whenPointIsUnknown_doesNothing() {
        storage.putPoints(List.of(point(POINT_1)));

        storage.removePoint(UNKNOWN);

        assertEquals(List.of(POINT_1), storage.getPointIds());
    }

    /**
     * A point that is removed and put again goes to the end.
     */
    @Test
    void getPointIds_whenPointIsRemovedAndPutAgain_returnsItLast() {
        storage.putPoints(List.of(point(POINT_1), point(POINT_2)));
        storage.removePoint(POINT_1);

        storage.putPoints(List.of(point(POINT_1)));

        assertEquals(List.of(POINT_2, POINT_1), storage.getPointIds());
    }

    /**
     * A block of points is given in the requested order, with null elements for unknown ids.
     */
    @Test
    void getPoints_whenSomeIdsAreUnknown_returnsNullElements() {
        final var point1 = point(POINT_1);
        final var point2 = point(POINT_2);
        storage.putPoints(List.of(point1, point2));

        final var result = storage.getPoints(List.of(POINT_2, UNKNOWN, POINT_1));

        assertEquals(Arrays.asList(point2, null, point1), result);
    }

    /**
     * A sample that is put is retrieved by its view id and id.
     */
    @Test
    void putSamples_whenNewSamples_storesThem() {
        final var sample0 = sample(VIEW_0, SAMPLE_A, null);
        final var sample1 = sample(VIEW_1, SAMPLE_A, null);

        storage.putSamples(List.of(sample0, sample1));

        assertSame(sample0, storage.getSample(VIEW_0, SAMPLE_A));
        assertSame(sample1, storage.getSample(VIEW_1, SAMPLE_A));
    }

    /**
     * A sample with the view id and id of a stored one replaces it, keeping its position.
     */
    @Test
    void putSamples_whenSampleExists_replacesIt() {
        final var other = sample(VIEW_0, SAMPLE_B, POINT_2);
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, POINT_1), other));
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_1);

        storage.putSamples(List.of(sample));

        assertEquals(List.of(sample, other), storage.getViewSamples(VIEW_0));
        assertEquals(List.of(List.of(sample)), storage.getPointSamples(List.of(POINT_1)));
    }

    /**
     * A sample put again with another point id moves to that point.
     */
    @Test
    void putSamples_whenPointChanges_movesSample() {
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, POINT_1)));
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_2);

        storage.putSamples(List.of(sample));

        assertEquals(List.of(List.of(), List.of(sample)), storage.getPointSamples(List.of(POINT_1, POINT_2)));
    }

    /**
     * A stored instance that is modified and put again with another point id moves to that point.
     */
    @Test
    void putSamples_whenStoredInstanceChangesPoint_movesSample() {
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_1);
        final var other = sample(VIEW_1, SAMPLE_A, POINT_1);
        storage.putSamples(List.of(sample, other));
        sample.setPointId(POINT_2);

        storage.putSamples(List.of(sample));

        assertEquals(List.of(List.of(other), List.of(sample)), storage.getPointSamples(List.of(POINT_1, POINT_2)));
    }

    /**
     * A sample put again without point id no longer belongs to any point.
     */
    @Test
    void putSamples_whenPointIsUnset_removesSampleFromPoint() {
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_1);
        storage.putSamples(List.of(sample));
        sample.setPointId(null);

        storage.putSamples(List.of(sample));

        assertEquals(List.of(List.of()), storage.getPointSamples(List.of(POINT_1)));
        assertSame(sample, storage.getSample(VIEW_0, SAMPLE_A));
    }

    /**
     * A sample without id is rejected and nothing of its block is stored.
     */
    @Test
    void putSamples_whenSampleHasNoId_throwsAndStoresNothing() {
        final var samples = List.of(sample(VIEW_0, SAMPLE_A, POINT_1), sample(VIEW_0, null, POINT_1));

        assertThrows(ReconstructionStorageException.class, () -> storage.putSamples(samples));
        assertTrue(storage.getViewSamples(VIEW_0).isEmpty());
        assertEquals(List.of(List.of()), storage.getPointSamples(List.of(POINT_1)));
    }

    /**
     * An unknown view or sample id gives no sample.
     */
    @Test
    void getSample_whenUnknown_returnsNull() {
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, null)));

        assertNull(storage.getSample(VIEW_1, SAMPLE_A));
        assertNull(storage.getSample(VIEW_0, UNKNOWN));
    }

    /**
     * Samples of a view are given in the order they were first put.
     */
    @Test
    void getViewSamples_whenSeveralSamples_returnsThemInOrder() {
        final var sampleB = sample(VIEW_0, SAMPLE_B, null);
        final var sampleA = sample(VIEW_0, SAMPLE_A, null);
        storage.putSamples(List.of(sampleB, sample(VIEW_1, SAMPLE_A, null)));
        storage.putSamples(List.of(sampleA));

        assertEquals(List.of(sampleB, sampleA), storage.getViewSamples(VIEW_0));
    }

    /**
     * An unknown view has no samples.
     */
    @Test
    void getViewSamples_whenViewIsUnknown_returnsEmptyList() {
        assertTrue(storage.getViewSamples(VIEW_0).isEmpty());
    }

    /**
     * Samples of each point are given in ascending order of view id.
     */
    @Test
    void getPointSamples_whenSeveralPoints_returnsSamplesByAscendingView() {
        final var sample2 = sample(VIEW_2, SAMPLE_A, POINT_1);
        final var sample0 = sample(VIEW_0, SAMPLE_A, POINT_1);
        final var sample1 = sample(VIEW_1, SAMPLE_A, POINT_1);
        final var other = sample(VIEW_1, SAMPLE_B, POINT_2);

        storage.putSamples(List.of(sample2, other, sample0, sample1));

        assertEquals(List.of(List.of(other), List.of(), List.of(sample0, sample1, sample2)),
                storage.getPointSamples(List.of(POINT_2, UNKNOWN, POINT_1)));
    }

    /**
     * Clearing removes all cameras, points and samples.
     */
    @Test
    void clear_whenDataStored_removesEverything() {
        fill();

        storage.clear();

        assertEmpty();
    }

    /**
     * A sample put after clearing is indexed again.
     */
    @Test
    void clear_whenSamplePutAgain_indexesIt() {
        fill();
        storage.clear();
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_1);

        storage.putSamples(List.of(sample));

        assertEquals(List.of(List.of(sample)), storage.getPointSamples(List.of(POINT_1)));
    }

    /**
     * Closing removes all data.
     */
    @Test
    void close_whenDataStored_removesEverything() {
        fill();

        storage.close();

        assertEmpty();
    }

    /**
     * Creates a camera of a view.
     *
     * @param viewId id of the view.
     * @return a new camera.
     */
    private static EstimatedCamera camera(final int viewId) {
        final var camera = new EstimatedCamera();
        camera.setViewId(viewId);
        return camera;
    }

    /**
     * Creates a point.
     *
     * @param id id of the point.
     * @return a new point.
     */
    private static ReconstructedPoint3D point(final String id) {
        final var point = new ReconstructedPoint3D();
        point.setId(id);
        return point;
    }

    /**
     * Creates a sample.
     *
     * @param viewId  id of the view.
     * @param id      id of the sample.
     * @param pointId id of the point of the sample.
     * @return a new sample.
     */
    private static Sample2D sample(final int viewId, final String id, final String pointId) {
        final var sample = new Sample2D();
        sample.setViewId(viewId);
        sample.setId(id);
        sample.setPointId(pointId);
        return sample;
    }

    /**
     * Stores a camera, a point and a sample.
     */
    private void fill() {
        storage.putCamera(camera(VIEW_0));
        storage.putPoints(List.of(point(POINT_1)));
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, POINT_1)));
    }

    /**
     * Checks that the storage contains no camera, point nor sample.
     */
    private void assertEmpty() {
        assertTrue(storage.getViewIds().isEmpty());
        assertNull(storage.getCamera(VIEW_0));
        assertTrue(storage.getPointIds().isEmpty());
        assertNull(storage.getSample(VIEW_0, SAMPLE_A));
        assertTrue(storage.getViewSamples(VIEW_0).isEmpty());
        assertEquals(List.of(List.of()), storage.getPointSamples(List.of(POINT_1)));
    }
}
