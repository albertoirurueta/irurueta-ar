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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.stream.IntStream;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests the contract of {@link ReconstructionStorage}, comparing data by value. Subclasses provide the storage.
 */
abstract class BaseReconstructionStorageTest {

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
     * Sample id with the same hash value as the next one.
     */
    private static final String HASH_ID_1 = "Aa";

    /**
     * Sample id with the same hash value as the previous one.
     */
    private static final String HASH_ID_2 = "BB";

    /**
     * Number of samples of each view when many are stored.
     */
    private static final int MANY = 100;

    /**
     * Id that is never stored.
     */
    private static final String UNKNOWN = "unknown";

    /**
     * Name of a color.
     */
    private static final String COLOR_ID = "color";

    /**
     * Name of another color, longer than the first one.
     */
    private static final String LONG_COLOR_ID = "a color with a much longer id than the previous one, so that it grows";

    /**
     * Quality score different from the default one.
     */
    private static final double QUALITY = 0.5;

    /**
     * Coordinate of a point.
     */
    private static final double X = 1.25;

    /**
     * Another coordinate of a point.
     */
    private static final double Y = -2.5;

    /**
     * Last coordinate of a 3D point.
     */
    private static final double Z = 3.75;

    /**
     * Storage under test.
     */
    private ReconstructionStorage storage;

    /**
     * Creates the storage under test.
     */
    @BeforeEach
    void setUp() {
        storage = createStorage();
    }

    /**
     * Closes the storage under test.
     */
    @AfterEach
    void tearDown() {
        storage.close();
    }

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

        assertEquals(describe(camera), describe(storage.getCamera(VIEW_1)));
    }

    /**
     * A camera of a view that already has one replaces it.
     */
    @Test
    void putCamera_whenViewHasCamera_replacesIt() {
        storage.putCamera(camera(VIEW_1));
        final var camera = camera(VIEW_1);

        storage.putCamera(camera);

        assertEquals(describe(camera), describe(storage.getCamera(VIEW_1)));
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
        assertEquals(describe(point), describe(storage.getPoints(List.of(POINT_2)).getFirst()));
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
        assertEquals(describeGroups(List.of(List.of(sample))),
                describeGroups(storage.getPointSamples(List.of(POINT_1))));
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

        assertEquals(Arrays.asList(describe(point2), null, describe(point1)),
                result.stream().map(BaseReconstructionStorageTest::describe).toList());
    }

    /**
     * A sample that is put is retrieved by its view id and id.
     */
    @Test
    void putSamples_whenNewSamples_storesThem() {
        final var sample0 = sample(VIEW_0, SAMPLE_A, null);
        final var sample1 = sample(VIEW_1, SAMPLE_A, null);

        storage.putSamples(List.of(sample0, sample1));

        assertEquals(describe(sample0), describe(storage.getSample(VIEW_0, SAMPLE_A)));
        assertEquals(describe(sample1), describe(storage.getSample(VIEW_1, SAMPLE_A)));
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

        assertEquals(describe(List.of(sample, other)), describe(storage.getViewSamples(VIEW_0)));
        assertEquals(describeGroups(List.of(List.of(sample))),
                describeGroups(storage.getPointSamples(List.of(POINT_1))));
    }

    /**
     * A sample put again with another point id moves to that point.
     */
    @Test
    void putSamples_whenPointChanges_movesSample() {
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, POINT_1)));
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_2);

        storage.putSamples(List.of(sample));

        assertEquals(describeGroups(List.of(List.of(), List.of(sample))),
                describeGroups(storage.getPointSamples(List.of(POINT_1, POINT_2))));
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

        assertEquals(describeGroups(List.of(List.of(other), List.of(sample))),
                describeGroups(storage.getPointSamples(List.of(POINT_1, POINT_2))));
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
        assertEquals(describe(sample), describe(storage.getSample(VIEW_0, SAMPLE_A)));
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
        assertNull(storage.getSample(VIEW_0, null));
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

        assertEquals(describe(List.of(sampleB, sampleA)), describe(storage.getViewSamples(VIEW_0)));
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

        assertEquals(describeGroups(List.of(List.of(other), List.of(), List.of(sample0, sample1, sample2))),
                describeGroups(storage.getPointSamples(List.of(POINT_2, UNKNOWN, POINT_1))));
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

        assertEquals(describeGroups(List.of(List.of(sample))),
                describeGroups(storage.getPointSamples(List.of(POINT_1))));
    }

    /**
     * Every field of a camera is kept.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void getCamera_whenCameraHasAllFields_returnsSameValues() throws AlgebraException {
        final var camera = camera(VIEW_1);
        camera.setId(POINT_1);
        camera.setCamera(new PinholeCamera(Matrix.identity(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS)));
        camera.setQualityScore(QUALITY);
        camera.setCovariance(Matrix.identity(VIEW_2, VIEW_2));

        storage.putCamera(camera);
        final var result = storage.getCamera(VIEW_1);

        assertEquals(describe(camera), describe(result));
        assertEquals(camera.getCamera().getInternalMatrix(), result.getCamera().getInternalMatrix());
    }

    /**
     * Every field of a point, including its color, is kept.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void getPoints_whenPointHasAllFields_returnsSameValues() throws AlgebraException {
        final var point = fullPoint(POINT_1, COLOR_ID);

        storage.putPoints(List.of(point));
        storage.putPoints(List.of(point(POINT_2)));

        assertEquals(describe(point), describe(storage.getPoints(List.of(POINT_1)).getFirst()));
    }

    /**
     * Every field of a sample, including its color, is kept.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void getSample_whenSampleHasAllFields_returnsSameValues() throws AlgebraException {
        final var sample = fullSample(COLOR_ID);

        storage.putSamples(List.of(sample));
        storage.putSamples(List.of(sample(VIEW_1, SAMPLE_B, null)));

        assertEquals(describe(sample), describe(storage.getSample(VIEW_0, SAMPLE_A)));
    }

    /**
     * The color of a point can be added, made longer, removed and added again.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void putPoints_whenColorChanges_keepsLastColor() throws AlgebraException {
        storage.putPoints(List.of(point(POINT_1), point(POINT_2)));

        for (final var colorId : Arrays.asList(COLOR_ID, LONG_COLOR_ID, null, COLOR_ID)) {
            final var point = fullPoint(POINT_1, colorId);
            storage.putPoints(List.of(point));
            storage.getPoints(List.of(POINT_2));

            assertEquals(describe(point), describe(storage.getPoints(List.of(POINT_1)).getFirst()));
        }
    }

    /**
     * The color of a sample can be added, made longer, removed and added again.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void putSamples_whenColorChanges_keepsLastColor() throws AlgebraException {
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, null)));

        for (final var colorId : Arrays.asList(COLOR_ID, LONG_COLOR_ID, null, COLOR_ID)) {
            final var sample = fullSample(colorId);
            storage.putSamples(List.of(sample));
            storage.getSample(VIEW_1, SAMPLE_A);

            assertEquals(describe(List.of(sample)), describe(storage.getViewSamples(VIEW_0)));
        }
    }

    /**
     * A new point put after removing one does not get the data of the removed one.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void putPoints_whenPointWasRemoved_storesNewPoint() throws AlgebraException {
        storage.putPoints(List.of(fullPoint(POINT_1, COLOR_ID)));
        storage.removePoint(POINT_1);
        final var point = point(POINT_2);

        storage.putPoints(List.of(point));

        assertEquals(Arrays.asList(null, describe(point)), storage.getPoints(List.of(POINT_1, POINT_2)).stream()
                .map(BaseReconstructionStorageTest::describe).toList());
    }

    /**
     * New points put after removing many get their own data.
     */
    @Test
    void putPoints_whenManyPointsWereRemoved_storesNewPoints() {
        final var ids = IntStream.range(0, MANY).mapToObj(Integer::toString).toList();
        storage.putPoints(ids.stream().map(BaseReconstructionStorageTest::point).toList());
        ids.forEach(storage::removePoint);
        final var newIds = ids.stream().map(UNKNOWN::concat).toList();

        storage.putPoints(newIds.stream().map(BaseReconstructionStorageTest::point).toList());

        assertEquals(newIds, storage.getPointIds());
        assertEquals(newIds, storage.getPoints(newIds).stream().map(ReconstructedPoint3D::getId).toList());
    }

    /**
     * Sample ids with the same hash value identify different samples.
     */
    @Test
    void getSample_whenIdsHaveSameHash_returnsEachSample() {
        final var first = sample(VIEW_0, HASH_ID_1, POINT_1);
        final var second = sample(VIEW_0, HASH_ID_2, POINT_2);
        assertEquals(HASH_ID_1.hashCode(), HASH_ID_2.hashCode());

        storage.putSamples(List.of(first));

        assertNull(storage.getSample(VIEW_0, HASH_ID_2));

        storage.putSamples(List.of(second));

        assertEquals(describe(first), describe(storage.getSample(VIEW_0, HASH_ID_1)));
        assertEquals(describe(second), describe(storage.getSample(VIEW_0, HASH_ID_2)));
        assertEquals(describe(List.of(first, second)), describe(storage.getViewSamples(VIEW_0)));
    }

    /**
     * Many samples of several views and points stay indexed, also after moving some of them to other points.
     */
    @Test
    void putSamples_whenManySamples_keepsIndex() {
        final var samples = new ArrayList<Sample2D>();
        for (var view = VIEW_2; view >= VIEW_0; view--) {
            for (var i = 0; i < MANY; i++) {
                samples.add(sample(view, Integer.toString(i), Integer.toString(i)));
            }
        }
        storage.putSamples(samples);
        // the sample in the middle, the first one and the last one of the chain of a point leave it
        final var moved = List.of(sample(VIEW_1, "0", POINT_1), sample(VIEW_0, "2", null),
                sample(VIEW_2, "3", POINT_1));

        storage.putSamples(moved);

        final var groups = storage.getPointSamples(List.of("0", "2", "3", POINT_1));
        assertEquals(List.of(VIEW_0, VIEW_2), views(groups.getFirst()));
        assertEquals(List.of(VIEW_1, VIEW_2), views(groups.get(1)));
        assertEquals(List.of(VIEW_0, VIEW_1), views(groups.get(2)));
        // the two moved samples and the one that already belonged to the point, by view
        assertEquals(List.of(VIEW_0, VIEW_1, VIEW_1, VIEW_2, VIEW_2), views(groups.getLast()));
        assertEquals(MANY, storage.getViewSamples(VIEW_1).size());
        assertEquals("1", storage.getSample(VIEW_2, "1").getPointId());
    }

    /**
     * A point without samples has an empty list.
     */
    @Test
    void getPointSamples_whenPointHasNoSamples_returnsEmptyList() {
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, null)));

        assertEquals(List.of(List.of()), storage.getPointSamples(List.of(UNKNOWN)));
    }

    /**
     * A removed camera is forgotten, while the cameras of other views, samples and points are kept.
     */
    @Test
    void removeCamera_whenViewHasCamera_removesOnlyThatCamera() {
        fill();
        final var other = camera(VIEW_1);
        storage.putCamera(other);

        storage.removeCamera(VIEW_0);

        assertNull(storage.getCamera(VIEW_0));
        assertEquals(List.of(VIEW_1), storage.getViewIds());
        assertEquals(describe(other), describe(storage.getCamera(VIEW_1)));
        assertEquals(List.of(POINT_1), storage.getPointIds());
        assertEquals(1, storage.getViewSamples(VIEW_0).size());
    }

    /**
     * Removing the camera of a view that has none changes nothing.
     */
    @Test
    void removeCamera_whenViewIsUnknown_doesNothing() {
        storage.putCamera(camera(VIEW_0));

        storage.removeCamera(VIEW_1);

        assertEquals(List.of(VIEW_0), storage.getViewIds());
    }

    /**
     * A camera of a view whose camera was removed can be put again, without affecting the other ones.
     */
    @Test
    void removeCamera_whenViewIsAddedAgain_storesNewCamera() {
        storage.putCamera(camera(VIEW_0));
        storage.putCamera(camera(VIEW_1));
        storage.removeCamera(VIEW_0);
        final var camera = camera(VIEW_0);
        camera.setQualityScore(QUALITY);
        final var other = camera(VIEW_2);

        storage.putCamera(camera);
        storage.putCamera(other);

        assertEquals(List.of(VIEW_0, VIEW_1, VIEW_2), storage.getViewIds());
        assertEquals(describe(camera), describe(storage.getCamera(VIEW_0)));
        assertEquals(describe(camera(VIEW_1)), describe(storage.getCamera(VIEW_1)));
        assertEquals(describe(other), describe(storage.getCamera(VIEW_2)));
    }

    /**
     * The samples of a removed view are forgotten, also by their points, while the ones of other views, cameras and
     * points are kept.
     */
    @Test
    void removeViewSamples_whenViewHasSamples_removesThemAlsoFromTheirPoints() {
        final var first = sample(VIEW_0, SAMPLE_A, POINT_1);
        final var last = sample(VIEW_2, SAMPLE_A, POINT_1);
        storage.putCamera(camera(VIEW_1));
        storage.putPoints(List.of(point(POINT_1), point(POINT_2)));
        storage.putSamples(List.of(first, sample(VIEW_1, SAMPLE_A, POINT_1), sample(VIEW_1, SAMPLE_B, POINT_2), last));

        storage.removeViewSamples(VIEW_1);

        assertTrue(storage.getViewSamples(VIEW_1).isEmpty());
        assertNull(storage.getSample(VIEW_1, SAMPLE_A));
        assertNull(storage.getSample(VIEW_1, SAMPLE_B));
        assertEquals(describeGroups(List.of(List.of(first, last), List.of())),
                describeGroups(storage.getPointSamples(List.of(POINT_1, POINT_2))));
        assertEquals(describe(first), describe(storage.getSample(VIEW_0, SAMPLE_A)));
        assertEquals(List.of(VIEW_1), storage.getViewIds());
        assertEquals(List.of(POINT_1, POINT_2), storage.getPointIds());
    }

    /**
     * Removing the samples of a view that has none changes nothing.
     */
    @Test
    void removeViewSamples_whenViewIsUnknown_doesNothing() {
        storage.putSamples(List.of(sample(VIEW_0, SAMPLE_A, POINT_1)));

        storage.removeViewSamples(VIEW_1);

        assertEquals(1, storage.getViewSamples(VIEW_0).size());
        assertEquals(1, storage.getPointSamples(List.of(POINT_1)).getFirst().size());
    }

    /**
     * Samples of a removed view can be put again, belonging to other points.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void removeViewSamples_whenViewIsAddedAgain_storesNewSamples() throws AlgebraException {
        storage.putSamples(List.of(fullSample(COLOR_ID), sample(VIEW_0, SAMPLE_B, POINT_1)));
        storage.removeViewSamples(VIEW_0);
        final var first = sample(VIEW_0, SAMPLE_B, POINT_2);
        final var second = fullSample(LONG_COLOR_ID);
        final var third = sample(VIEW_1, SAMPLE_A, POINT_2);

        storage.putSamples(List.of(first, second, third));

        assertEquals(describe(List.of(first, second)), describe(storage.getViewSamples(VIEW_0)));
        assertEquals(describe(third), describe(storage.getSample(VIEW_1, SAMPLE_A)));
        assertEquals(describeGroups(List.of(List.of(second), List.of(first, third))),
                describeGroups(storage.getPointSamples(List.of(POINT_1, POINT_2))));
    }

    /**
     * Samples stay indexed after removing and adding views many times, having many of them the same hash value.
     */
    @Test
    void removeViewSamples_whenManyRemovalsWithCollidingHashes_keepsIndex() {
        final var ids = Stream.concat(Stream.of(HASH_ID_1, HASH_ID_2),
                IntStream.range(0, MANY).mapToObj(Integer::toString)).toList();
        final var views = List.of(VIEW_0, VIEW_1, VIEW_2);
        views.forEach(view -> storage.putSamples(ids.stream().map(id -> sample(view, id, id)).toList()));

        for (var i = 0; i < MANY; i++) {
            final int view = views.get(i % views.size());
            storage.removeViewSamples(view);

            assertNull(storage.getSample(view, HASH_ID_1));
            assertNull(storage.getSample(view, HASH_ID_2));

            storage.putSamples(ids.stream().map(id -> sample(view, id, id)).toList());
        }
        storage.removeViewSamples(VIEW_1);

        for (final var id : ids) {
            assertEquals(id, storage.getSample(VIEW_0, id).getPointId());
            assertNull(storage.getSample(VIEW_1, id));
            assertEquals(id, storage.getSample(VIEW_2, id).getPointId());
            assertEquals(List.of(VIEW_0, VIEW_2), views(storage.getPointSamples(List.of(id)).getFirst()));
        }
        assertEquals(ids, storage.getViewSamples(VIEW_0).stream().map(Sample2D::getId).toList());
    }

    /**
     * Creates the storage to be tested.
     *
     * @return a new empty storage.
     */
    abstract ReconstructionStorage createStorage();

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
     * Creates a point having every field.
     *
     * @param id      id of the point.
     * @param colorId id of its color, or null for no color.
     * @return a new point.
     * @throws AlgebraException if the covariance cannot be created.
     */
    private static ReconstructedPoint3D fullPoint(final String id, final String colorId) throws AlgebraException {
        final var point = point(id);
        point.setPoint(new InhomogeneousPoint3D(X, Y, Z));
        point.setInlier(true);
        point.setQualityScore(QUALITY);
        point.setCovariance(Matrix.identity(VIEW_2, VIEW_2));
        point.setColorData(color(colorId));
        return point;
    }

    /**
     * Creates a sample of the first view having every field.
     *
     * @param colorId id of its color, or null for no color.
     * @return a new sample.
     * @throws AlgebraException if the covariance cannot be created.
     */
    private static Sample2D fullSample(final String colorId) throws AlgebraException {
        final var sample = sample(VIEW_0, SAMPLE_A, POINT_1);
        sample.setPoint(new InhomogeneousPoint2D(X, Y));
        sample.setInlier(false);
        sample.setQualityScore(QUALITY);
        sample.setCovariance(Matrix.identity(VIEW_2, VIEW_2));
        sample.setColorData(color(colorId));
        return sample;
    }

    /**
     * Creates a color.
     *
     * @param id id of the color, or null.
     * @return the color, or null if the id is null.
     */
    private static PointColorData color(final String id) {
        if (id == null) {
            return null;
        }
        final var color = new ColorData();
        color.setId(id);
        return color;
    }

    /**
     * Gets the views of some samples.
     *
     * @param samples samples.
     * @return view id of each sample.
     */
    private static List<Integer> views(final List<Sample2D> samples) {
        return samples.stream().map(Sample2D::getViewId).toList();
    }

    /**
     * Describes the values of a camera, so that cameras can be compared.
     *
     * @param camera a camera.
     * @return its values.
     */
    private static List<Object> describe(final EstimatedCamera camera) {
        return Arrays.asList(camera.getId(), camera.getViewId(), camera.getQualityScore(), camera.getCovariance());
    }

    /**
     * Describes the values of a point, so that points can be compared.
     *
     * @param point a point, or null.
     * @return its values, or null if there is no point.
     */
    private static List<Object> describe(final ReconstructedPoint3D point) {
        if (point == null) {
            return null;
        }
        final var coordinates = point.getPoint();
        final var color = point.getColorData();
        return Arrays.asList(point.getId(), coordinates != null ? coordinates.asArray() : null, point.isInlier(),
                point.getQualityScore(), point.getCovariance(), color != null ? color.getId() : null)
                .stream().map(BaseReconstructionStorageTest::comparable).toList();
    }

    /**
     * Describes the values of a sample, so that samples can be compared.
     *
     * @param sample a sample.
     * @return its values.
     */
    private static List<Object> describe(final Sample2D sample) {
        final var coordinates = sample.getPoint();
        final var color = sample.getColorData();
        return Arrays.asList(sample.getViewId(), sample.getId(), sample.getPointId(),
                coordinates != null ? coordinates.asArray() : null, sample.isInlier(), sample.getQualityScore(),
                sample.getCovariance(), color != null ? color.getId() : null)
                .stream().map(BaseReconstructionStorageTest::comparable).toList();
    }

    /**
     * Describes the values of several samples.
     *
     * @param samples samples.
     * @return the values of each sample.
     */
    private static List<List<Object>> describe(final List<Sample2D> samples) {
        return samples.stream().map(BaseReconstructionStorageTest::describe).toList();
    }

    /**
     * Describes the values of several groups of samples.
     *
     * @param groups groups of samples.
     * @return the values of each sample of each group.
     */
    private static List<List<List<Object>>> describeGroups(final List<List<Sample2D>> groups) {
        return groups.stream().map(BaseReconstructionStorageTest::describe).toList();
    }

    /**
     * Turns arrays into text, so that they are compared by value.
     *
     * @param value a value.
     * @return the value, or its text if it is an array of numbers.
     */
    private static Object comparable(final Object value) {
        if (value instanceof double[] array) {
            return Arrays.toString(array);
        }
        return value == null ? "null" : value;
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

    /**
     * Serializable color data.
     */
    private static final class ColorData extends PointColorData {

        @Override
        public void average(final PointColorData other, final PointColorData result) {
            // colors are never averaged by a storage
        }

        @Override
        public ColorData copy() {
            final var result = new ColorData();
            result.copyFrom(this);
            return result;
        }
    }
}
