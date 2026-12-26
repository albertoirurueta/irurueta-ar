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

import com.irurueta.geometry.InhomogeneousPoint3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import java.util.ArrayList;
import java.util.List;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;

/**
 * Tests {@link StorageBundleAdjusterInput}.
 */
class StorageBundleAdjusterInputTest {

    /**
     * Number of views of the scene.
     */
    private static final int VIEWS = 4;

    /**
     * Number of points of the scene, which needs three groups.
     */
    private static final int POINTS = 2500;

    /**
     * Number of groups of the points of the scene.
     */
    private static final int GROUPS = 3;

    /**
     * Number of points of the last group.
     */
    private static final int LAST_GROUP_POINTS = 500;

    /**
     * Number of views that see each point.
     */
    private static final int VIEWS_PER_POINT = 3;

    /**
     * Standard deviation of the noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Seed of the scene.
     */
    private static final long SEED = 7L;

    /**
     * Allowed difference between the values of two adjustments of the same data.
     */
    private static final double TOLERANCE = 1e-9;

    /**
     * Ids of all views.
     */
    private static final List<Integer> VIEW_IDS = IntStream.range(0, VIEWS).boxed().toList();

    /**
     * Ids of all points.
     */
    private static final List<String> POINT_IDS = IntStream.range(0, POINTS).mapToObj(String::valueOf).toList();

    /**
     * Checks that points are split into consecutive groups of 1000.
     *
     * @throws ReconstructionException if a group cannot be read.
     */
    @Test
    void read_whenSeveralGroups_givesConsecutivePointsAndCounts() throws ReconstructionException {
        final var input = createInput(createStorage(createData()), VIEW_IDS);

        assertEquals(GROUPS, input.getNumberOfGroups());
        final var ids = new ArrayList<String>();
        var samples = 0;
        for (var group = 0; group < GROUPS; group++) {
            final var data = input.read(group);
            final var expectedPoints = group < GROUPS - 1
                    ? GuardedReconstructionStorage.MAX_POINTS_PER_BLOCK : LAST_GROUP_POINTS;
            assertEquals(expectedPoints, input.getNumberOfPoints(group));
            assertEquals(expectedPoints, data.points().size());
            assertEquals(input.getNumberOfSamples(group), data.samples().stream().mapToInt(List::size).sum());
            data.points().forEach(point -> ids.add(point.getId()));
            samples += input.getNumberOfSamples(group);
        }
        assertEquals(POINT_IDS, ids);
        assertEquals(POINTS * VIEWS_PER_POINT, samples);
    }

    /**
     * Checks that groups have the size allowed by the limits of the storage.
     *
     * @param maxPoints      maximum number of points in memory.
     * @param maxSamples     maximum number of samples in memory.
     * @param pointsPerGroup expected number of points of a full group.
     * @throws ReconstructionException if a group cannot be read.
     */
    @ParameterizedTest
    @CsvSource({"100, 2147483647, 100", "2147483647, 1000, 250", "300, 1000, 250"})
    void read_whenStorageIsLimited_givesGroupsWithinLimits(
            final int maxPoints, final int maxSamples, final int pointsPerGroup) throws ReconstructionException {
        final var delegate = CopyingStorage.create();
        final var storage = createStorage(delegate, createData());
        doReturn(maxPoints).when(delegate).getMaxPointsInMemory();
        doReturn(maxSamples).when(delegate).getMaxSamplesInMemory();

        final var input = createInput(storage, VIEW_IDS);

        assertEquals(POINTS / pointsPerGroup, input.getNumberOfGroups());
        for (var group = 0; group < input.getNumberOfGroups(); group++) {
            assertEquals(pointsPerGroup, input.getNumberOfPoints(group));
            assertEquals(pointsPerGroup, input.read(group).points().size());
        }
    }

    /**
     * Checks that there are no groups without points.
     */
    @Test
    void getNumberOfGroups_whenNoPoints_returnsZero() {
        final var input = new StorageBundleAdjusterInput(
                createStorage(createData()), VIEW_IDS, List.of(), () -> false);

        assertEquals(0, input.getNumberOfGroups());
    }

    /**
     * Checks that a group that does not exist is rejected by all methods.
     */
    @Test
    void read_whenUnknownGroup_throwsIndexOutOfBoundsException() {
        final var input = createInput(createStorage(createData()), VIEW_IDS);

        assertThrows(IndexOutOfBoundsException.class, () -> input.read(GROUPS));
        assertThrows(IndexOutOfBoundsException.class, () -> input.read(-1));
        assertThrows(IndexOutOfBoundsException.class, () -> input.getNumberOfPoints(GROUPS));
        assertThrows(IndexOutOfBoundsException.class, () -> input.getNumberOfSamples(GROUPS));
    }

    /**
     * Checks that samples are counted only once, when the input is created.
     */
    @Test
    void getNumberOfSamples_whenCalledTwice_readsSamplesOnlyOnCreation() {
        final var delegate = CopyingStorage.create();
        final var input = createInput(createStorage(delegate, createData()), VIEW_IDS);
        verify(delegate, times(GROUPS)).getPointSamples(anyList());
        clearInvocations(delegate);

        input.getNumberOfSamples(0);
        input.getNumberOfSamples(0);

        verify(delegate, never()).getPointSamples(anyList());
    }

    /**
     * Checks that a group gives the same data each time it is read.
     *
     * @throws ReconstructionException if a group cannot be read.
     */
    @Test
    void read_whenReadTwice_givesSameData() throws ReconstructionException {
        final var input = createInput(createStorage(createData()), VIEW_IDS);

        final var first = input.read(1);
        final var second = input.read(1);

        assertEquals(first.points().size(), second.points().size());
        for (var i = 0; i < first.points().size(); i++) {
            assertEquals(first.points().get(i).getId(), second.points().get(i).getId());
            assertEquals(first.points().get(i).getPoint(), second.points().get(i).getPoint());
            final var samples = first.samples().get(i);
            assertEquals(samples.size(), second.samples().get(i).size());
            for (var j = 0; j < samples.size(); j++) {
                assertEquals(samples.get(j).getViewId(), second.samples().get(i).get(j).getViewId());
                assertEquals(samples.get(j).getPoint(), second.samples().get(i).get(j).getPoint());
            }
        }
    }

    /**
     * Checks that outlier samples and samples of views that do not take part are left out.
     *
     * @throws ReconstructionException if a group cannot be read.
     */
    @Test
    void read_whenOutliersAndOtherViews_leavesThemOut() throws ReconstructionException {
        final var data = createData();
        final var outlier = data.samples().getFirst();
        outlier.setInlier(false);
        final var viewIds = VIEW_IDS.subList(0, VIEWS - 1);
        final var expected = data.samples().stream()
                .filter(sample -> sample.isInlier() && viewIds.contains(sample.getViewId()))
                .count();
        final var input = createInput(createStorage(data), viewIds);

        var total = 0;
        for (var group = 0; group < GROUPS; group++) {
            final var samples = input.read(group).samples().stream().flatMap(List::stream).toList();
            assertEquals(samples.size(), input.getNumberOfSamples(group));
            assertTrue(samples.stream().allMatch(
                    sample -> sample.isInlier() && viewIds.contains(sample.getViewId())));
            assertTrue(samples.stream().noneMatch(sample -> sample.getViewId() == outlier.getViewId()
                    && sample.getId().equals(outlier.getId())));
            total += samples.size();
        }
        assertEquals(expected, total);
    }

    /**
     * Checks that cameras are those of the given views, in order.
     */
    @Test
    void getCameras_whenSomeViews_givesTheirCamerasInOrder() {
        final var viewIds = List.of(2, 0);
        final var input = createInput(createStorage(createData()), viewIds);

        assertArrayEquals(viewIds.toArray(), input.getCameras().stream().map(EstimatedCamera::getViewId).toArray());
    }

    /**
     * Checks that cameras can be obtained after a cancellation, so that reading a group can report it.
     */
    @Test
    void getCameras_whenCancelled_givesCameras() {
        final var input = new StorageBundleAdjusterInput(
                createStorage(createData()), VIEW_IDS, POINT_IDS, () -> true);

        assertEquals(VIEWS, input.getCameras().size());
    }

    /**
     * Checks that no group is read after a cancellation.
     */
    @Test
    void read_whenCancelled_throwsCancelledReconstructionException() {
        final var input = new StorageBundleAdjusterInput(
                createStorage(createData()), VIEW_IDS, POINT_IDS, () -> true);

        assertThrows(CancelledReconstructionException.class, () -> input.read(0));
    }

    /**
     * Checks that a cancellation requested before the adjuster is locked stops the adjustment.
     */
    @Test
    void read_whenCancelledBeforeAdjusting_stopsAdjuster() {
        final var input = new StorageBundleAdjusterInput(
                createStorage(createData()), VIEW_IDS, POINT_IDS, () -> true);
        final var adjuster = new InMemoryBundleAdjuster();

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));
    }

    /**
     * Checks that a failure of the storage while counting samples is reported.
     */
    @Test
    void constructor_whenStorageFails_throwsReconstructionStorageException() {
        final var delegate = CopyingStorage.create();
        final var storage = createStorage(delegate, createData());
        doThrow(new IllegalStateException()).when(delegate).getPointSamples(anyList());

        assertThrows(ReconstructionStorageException.class, () -> createInput(storage, VIEW_IDS));
        assertNotNull(storage.getFailure());
    }

    /**
     * Checks that a failure of the storage while reading a group goes through the adjuster.
     */
    @Test
    void read_whenStorageFails_throwsReconstructionStorageException() {
        final var delegate = CopyingStorage.create();
        final var storage = createStorage(delegate, createData());
        final var input = createInput(storage, VIEW_IDS);
        doThrow(new IllegalStateException()).when(delegate).getPoints(anyList());
        final var adjuster = new InMemoryBundleAdjuster();

        final var exception = assertThrows(ReconstructionStorageException.class, () -> adjuster.adjust(input));
        assertSame(exception, storage.getFailure());
    }

    /**
     * Checks that adjusting the data of a storage gives the same result as adjusting it from memory.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void read_whenAdjusted_givesSameResultAsInMemoryInput() throws Exception {
        final var data = createData();
        final var expected = new InMemoryBundleAdjuster().adjust(
                new InMemoryBundleAdjusterInput(data.cameras(), data.points(), data.samples()));

        final var result = new InMemoryBundleAdjuster().adjust(createInput(createStorage(data), VIEW_IDS));

        assertEquals(expected.getInitialError(), result.getInitialError(), TOLERANCE);
        assertEquals(expected.getFinalError(), result.getFinalError(), TOLERANCE);
        assertTrue(result.getFinalError() < result.getInitialError());
        for (var i = 0; i < VIEWS; i++) {
            final var expectedCamera = expected.getCameras().get(i).getCamera().getInternalMatrix();
            assertArrayEquals(expectedCamera.getBuffer(),
                    result.getCameras().get(i).getCamera().getInternalMatrix().getBuffer(), TOLERANCE);
        }
        for (var i = 0; i < POINTS; i++) {
            assertTrue(expected.getPoints().get(i).getPoint().distanceTo(result.getPoints().get(i).getPoint())
                    <= TOLERANCE);
        }
    }

    /**
     * Creates the data of a noisy scene, with the true cameras and points as initial values.
     *
     * @return the data.
     */
    private static Data createData() {
        final var scene = SequenceScene.builder().views(VIEWS).points(POINTS).viewsPerPoint(VIEWS_PER_POINT)
                .noise(NOISE).seed(SEED).build();
        final var trueCameras = scene.getTrueCameras();
        final var cameras = VIEW_IDS.stream().map(view -> {
            final var camera = new EstimatedCamera();
            camera.setViewId(view);
            camera.setCamera(trueCameras.get(view));
            return camera;
        }).toList();
        final var points = scene.getTruePoints().stream().map(truePoint -> {
            final var point = new ReconstructedPoint3D();
            point.setPoint(new InhomogeneousPoint3D(truePoint));
            point.setInlier(true);
            return point;
        }).toList();
        IntStream.range(0, POINTS).forEach(i -> points.get(i).setId(POINT_IDS.get(i)));
        final var samples = VIEW_IDS.stream()
                .flatMap(view -> scene.createViewSamples(view).stream())
                .toList();
        samples.forEach(sample -> {
            sample.setPointId(sample.getId());
            sample.setReconstructedPoint(points.get(Integer.parseInt(sample.getId())));
        });
        return new Data(cameras, points, samples);
    }

    /**
     * Creates a guarded storage that copies data, containing the given one.
     *
     * @param data data to be stored.
     * @return the storage.
     */
    private static GuardedReconstructionStorage createStorage(final Data data) {
        return createStorage(CopyingStorage.create(), data);
    }

    /**
     * Guards a storage and fills it.
     *
     * @param delegate storage to be guarded.
     * @param data     data to be stored.
     * @return the guarded storage.
     */
    private static GuardedReconstructionStorage createStorage(final ReconstructionStorage delegate, final Data data) {
        final var storage = new GuardedReconstructionStorage(delegate);
        data.cameras().forEach(storage::putCamera);
        storage.putPoints(data.points());
        storage.putSamples(data.samples());
        return storage;
    }

    /**
     * Creates an input with all points that is not cancelled.
     *
     * @param storage storage having the data.
     * @param viewIds views taking part.
     * @return the input.
     */
    private static StorageBundleAdjusterInput createInput(
            final GuardedReconstructionStorage storage, final List<Integer> viewIds) {
        return new StorageBundleAdjusterInput(storage, viewIds, POINT_IDS, () -> false);
    }

    /**
     * Data of a reconstruction.
     *
     * @param cameras cameras of all views.
     * @param points  points.
     * @param samples samples of all views, ordered by view.
     */
    private record Data(List<EstimatedCamera> cameras, List<ReconstructedPoint3D> points, List<Sample2D> samples) {
    }
}
