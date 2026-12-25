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

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests {@link BundleAdjusterPointGroup}.
 */
class BundleAdjusterPointGroupTest {

    /**
     * A valid group keeps the instances of its points and samples, in order.
     */
    @Test
    void constructor_whenValid_keepsPointsAndSamples() {
        final var point1 = new ReconstructedPoint3D();
        final var point2 = new ReconstructedPoint3D();
        final var sample = new Sample2D();

        final var group = new BundleAdjusterPointGroup(List.of(point1, point2),
                List.of(List.of(sample), List.of()));

        assertEquals(2, group.points().size());
        assertSame(point1, group.points().get(0));
        assertSame(point2, group.points().get(1));
        assertEquals(2, group.samples().size());
        assertSame(sample, group.samples().get(0).getFirst());
        assertEquals(List.of(), group.samples().get(1));
    }

    /**
     * Changes made to the given lists do not affect the group.
     */
    @Test
    void constructor_whenListsChangeLater_keepsCopies() {
        final var points = new ArrayList<>(List.of(new ReconstructedPoint3D()));
        final var pointSamples = new ArrayList<>(List.of(new Sample2D()));
        final var samples = new ArrayList<List<Sample2D>>();
        samples.add(pointSamples);

        final var group = new BundleAdjusterPointGroup(points, samples);
        points.clear();
        samples.clear();
        pointSamples.clear();

        assertEquals(1, group.points().size());
        assertEquals(1, group.samples().size());
        assertEquals(1, group.samples().getFirst().size());
    }

    /**
     * The lists of the group cannot be modified.
     */
    @Test
    void constructor_whenValid_returnsUnmodifiableLists() {
        final var group = new BundleAdjusterPointGroup(List.of(new ReconstructedPoint3D()),
                List.of(new ArrayList<>()));
        final var points = group.points();
        final var samples = group.samples();
        final var pointSamples = samples.getFirst();
        final var sample = new Sample2D();

        assertThrows(UnsupportedOperationException.class, points::clear);
        assertThrows(UnsupportedOperationException.class, samples::clear);
        assertThrows(UnsupportedOperationException.class, () -> pointSamples.add(sample));
    }

    /**
     * A missing list of points is rejected.
     */
    @Test
    void constructor_whenPointsIsNull_throwsIllegalArgumentException() {
        final var samples = List.<List<Sample2D>>of();

        assertThrows(IllegalArgumentException.class, () -> new BundleAdjusterPointGroup(null, samples));
    }

    /**
     * A missing point is rejected.
     */
    @Test
    void constructor_whenPointIsNull_throwsIllegalArgumentException() {
        final var points = Collections.<ReconstructedPoint3D>singletonList(null);
        final var samples = List.of(List.<Sample2D>of());

        assertThrows(IllegalArgumentException.class, () -> new BundleAdjusterPointGroup(points, samples));
    }

    /**
     * A missing list of samples is rejected.
     */
    @Test
    void constructor_whenSamplesIsNull_throwsIllegalArgumentException() {
        final var points = List.<ReconstructedPoint3D>of();

        assertThrows(IllegalArgumentException.class, () -> new BundleAdjusterPointGroup(points, null));
    }

    /**
     * A missing list of samples of a point is rejected.
     */
    @Test
    void constructor_whenPointSamplesIsNull_throwsIllegalArgumentException() {
        final var points = List.of(new ReconstructedPoint3D());
        final var samples = Collections.<List<Sample2D>>singletonList(null);

        assertThrows(IllegalArgumentException.class, () -> new BundleAdjusterPointGroup(points, samples));
    }

    /**
     * A missing sample is rejected.
     */
    @Test
    void constructor_whenSampleIsNull_throwsIllegalArgumentException() {
        final var points = List.of(new ReconstructedPoint3D());
        final var samples = List.of(Arrays.asList(new Sample2D(), null));

        assertThrows(IllegalArgumentException.class, () -> new BundleAdjusterPointGroup(points, samples));
    }

    /**
     * Points and samples of different sizes are rejected.
     */
    @Test
    void constructor_whenSizesDiffer_throwsIllegalArgumentException() {
        final var points = List.of(new ReconstructedPoint3D());
        final var samples = List.<List<Sample2D>>of();

        assertThrows(IllegalArgumentException.class, () -> new BundleAdjusterPointGroup(points, samples));
    }
}
