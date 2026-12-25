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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests {@link InMemoryBundleAdjusterInput}.
 */
class InMemoryBundleAdjusterInputTest {

    /**
     * Position of the only group.
     */
    private static final int GROUP = 0;

    /**
     * Number of samples used to check the total count.
     */
    private static final int NUMBER_OF_SAMPLES = 3;

    /**
     * Id shared by several elements.
     */
    private static final String REPEATED_ID = "id";

    /**
     * All the data is in a single group.
     */
    @Test
    void getNumberOfGroups_whenCreated_returnsOne() {
        final var input = new InMemoryBundleAdjusterInput(List.of(), List.of(), List.of());

        assertEquals(1, input.getNumberOfGroups());
    }

    /**
     * Cameras are returned in the given order.
     */
    @Test
    void getCameras_whenCreated_returnsCamerasInOrder() {
        final var camera1 = new EstimatedCamera();
        final var camera2 = new EstimatedCamera();

        final var input = new InMemoryBundleAdjusterInput(List.of(camera1, camera2), List.of(), List.of());

        assertEquals(2, input.getCameras().size());
        assertSame(camera1, input.getCameras().get(0));
        assertSame(camera2, input.getCameras().get(1));
    }

    /**
     * Changes made to the given collection do not affect the cameras, and the returned list cannot be modified.
     */
    @Test
    void getCameras_whenCollectionChangesLater_returnsUnmodifiableCopy() {
        final var cameras = new ArrayList<>(List.of(new EstimatedCamera()));

        final var input = new InMemoryBundleAdjusterInput(cameras, List.of(), List.of());
        cameras.clear();
        final var result = input.getCameras();

        assertEquals(1, result.size());
        assertThrows(UnsupportedOperationException.class, result::clear);
    }

    /**
     * The number of points is the number of the given ones, including those without samples.
     */
    @Test
    void getNumberOfPoints_whenPointHasNoSamples_countsIt() {
        final var input = new InMemoryBundleAdjusterInput(List.of(),
                List.of(new ReconstructedPoint3D(), new ReconstructedPoint3D()), List.of());

        assertEquals(2, input.getNumberOfPoints(GROUP));
    }

    /**
     * The number of samples is the total of all points.
     */
    @Test
    void getNumberOfSamples_whenSeveralPoints_returnsTotal() {
        final var point1 = new ReconstructedPoint3D();
        final var point2 = new ReconstructedPoint3D();

        final var input = new InMemoryBundleAdjusterInput(List.of(), List.of(point1, point2),
                List.of(createSample(point1), createSample(point2), createSample(point1)));

        assertEquals(NUMBER_OF_SAMPLES, input.getNumberOfSamples(GROUP));
    }

    /**
     * Samples are grouped by point, keeping the order of the points and the relative order of the samples.
     */
    @Test
    void read_whenSamplesAreInterleaved_groupsThemByPointInOrder() {
        final var point1 = new ReconstructedPoint3D();
        final var point2 = new ReconstructedPoint3D();
        final var point3 = new ReconstructedPoint3D();
        final var sample1 = createSample(point2);
        final var sample2 = createSample(point1);
        final var sample3 = createSample(point2);
        final var input = new InMemoryBundleAdjusterInput(List.of(), List.of(point1, point2, point3),
                List.of(sample1, sample2, sample3));

        final var group = input.read(GROUP);

        assertEquals(List.of(point1, point2, point3), group.points());
        assertEquals(List.of(List.of(sample2), List.of(sample1, sample3), List.of()), group.samples());
    }

    /**
     * A group read twice gives the same data.
     */
    @Test
    void read_whenCalledTwice_returnsSameData() {
        final var point = new ReconstructedPoint3D();
        final var input = new InMemoryBundleAdjusterInput(List.of(), List.of(point), List.of(createSample(point)));

        assertEquals(input.read(GROUP), input.read(GROUP));
    }

    /**
     * Points and samples with null ids are told apart by their instance.
     */
    @Test
    void read_whenIdsAreNull_groupsByInstance() {
        assertGroupedByInstance(null);
    }

    /**
     * Points and samples with the same id are told apart by their instance.
     */
    @Test
    void read_whenIdsAreRepeated_groupsByInstance() {
        assertGroupedByInstance(REPEATED_ID);
    }

    /**
     * A group other than the only one is rejected by every method.
     *
     * @param group position of a group that does not exist.
     */
    @ParameterizedTest
    @ValueSource(ints = {-1, 1})
    void read_whenGroupDoesNotExist_throwsIllegalArgumentException(final int group) {
        final var input = new InMemoryBundleAdjusterInput(List.of(), List.of(), List.of());

        assertThrows(IllegalArgumentException.class, () -> input.read(group));
        assertThrows(IllegalArgumentException.class, () -> input.getNumberOfPoints(group));
        assertThrows(IllegalArgumentException.class, () -> input.getNumberOfSamples(group));
    }

    /**
     * A missing collection of cameras is rejected.
     */
    @Test
    void constructor_whenCamerasIsNull_throwsIllegalArgumentException() {
        final var points = List.<ReconstructedPoint3D>of();
        final var samples = List.<Sample2D>of();

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(null, points, samples));
    }

    /**
     * A missing camera is rejected.
     */
    @Test
    void constructor_whenCameraIsNull_throwsIllegalArgumentException() {
        final var cameras = Collections.<EstimatedCamera>singletonList(null);
        final var points = List.<ReconstructedPoint3D>of();
        final var samples = List.<Sample2D>of();

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, points, samples));
    }

    /**
     * A missing collection of points is rejected.
     */
    @Test
    void constructor_whenPointsIsNull_throwsIllegalArgumentException() {
        final var cameras = List.<EstimatedCamera>of();
        final var samples = List.<Sample2D>of();

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, null, samples));
    }

    /**
     * A missing point is rejected.
     */
    @Test
    void constructor_whenPointIsNull_throwsIllegalArgumentException() {
        final var cameras = List.<EstimatedCamera>of();
        final var points = Collections.<ReconstructedPoint3D>singletonList(null);
        final var samples = List.<Sample2D>of();

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, points, samples));
    }

    /**
     * A missing collection of samples is rejected.
     */
    @Test
    void constructor_whenSamplesIsNull_throwsIllegalArgumentException() {
        final var cameras = List.<EstimatedCamera>of();
        final var points = List.<ReconstructedPoint3D>of();

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, points, null));
    }

    /**
     * A missing sample is rejected.
     */
    @Test
    void constructor_whenSampleIsNull_throwsIllegalArgumentException() {
        final var cameras = List.<EstimatedCamera>of();
        final var points = List.<ReconstructedPoint3D>of();
        final var samples = Collections.<Sample2D>singletonList(null);

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, points, samples));
    }

    /**
     * The same point instance given twice is rejected.
     */
    @Test
    void constructor_whenPointInstanceIsRepeated_throwsIllegalArgumentException() {
        final var point = new ReconstructedPoint3D();
        final var cameras = List.<EstimatedCamera>of();
        final var points = List.of(point, point);
        final var samples = List.<Sample2D>of();

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, points, samples));
    }

    /**
     * A sample without a point is rejected.
     */
    @Test
    void constructor_whenSampleHasNoPoint_throwsIllegalArgumentException() {
        final var cameras = List.<EstimatedCamera>of();
        final var points = List.of(new ReconstructedPoint3D());
        final var samples = List.of(new Sample2D());

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, points, samples));
    }

    /**
     * A sample whose point is not among the points is rejected, even if it has the same id as one of them.
     */
    @Test
    void constructor_whenSamplePointIsUnknown_throwsIllegalArgumentException() {
        final var cameras = List.<EstimatedCamera>of();
        final var points = List.of(createPoint(REPEATED_ID));
        final var samples = List.of(createSample(createPoint(REPEATED_ID)));

        assertThrows(IllegalArgumentException.class,
                () -> new InMemoryBundleAdjusterInput(cameras, points, samples));
    }

    /**
     * Checks that samples are assigned to their point instance when points and samples have the given id.
     *
     * @param id id of all points and samples.
     */
    private static void assertGroupedByInstance(final String id) {
        final var point1 = createPoint(id);
        final var point2 = createPoint(id);
        final var sample1 = createSample(point2);
        sample1.setId(id);
        final var sample2 = createSample(point1);
        sample2.setId(id);
        final var input = new InMemoryBundleAdjusterInput(List.of(), List.of(point1, point2),
                List.of(sample1, sample2));

        final var samples = input.read(GROUP).samples();

        assertSame(sample2, samples.get(0).getFirst());
        assertSame(sample1, samples.get(1).getFirst());
    }

    /**
     * Creates a point with an id.
     *
     * @param id id of the point, which can be {@code null}.
     * @return the point.
     */
    private static ReconstructedPoint3D createPoint(final String id) {
        final var point = new ReconstructedPoint3D();
        point.setId(id);
        return point;
    }

    /**
     * Creates a sample of a point.
     *
     * @param point point of the sample.
     * @return the sample.
     */
    private static Sample2D createSample(final ReconstructedPoint3D point) {
        final var sample = new Sample2D();
        sample.setReconstructedPoint(point);
        return sample;
    }
}
