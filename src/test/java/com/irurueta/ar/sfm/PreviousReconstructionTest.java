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
import org.junit.jupiter.api.function.Executable;

import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link PreviousReconstruction}.
 */
class PreviousReconstructionTest {

    /**
     * Id of the first view of the reconstruction.
     */
    private static final int FIRST_VIEW_ID = 3;

    /**
     * Id following that of the last view of the reconstruction.
     */
    private static final int END_VIEW_ID = 5;

    /**
     * Number of the id of the first point of the reconstruction.
     */
    private static final long FIRST_POINT_ID = 7L;

    /**
     * Number following that of the id of the last point of the reconstruction.
     */
    private static final long END_POINT_ID = 8L;

    /**
     * Scale of the reconstruction.
     */
    private static final double SCALE = 2.0;

    /**
     * Coordinate of the point of the reconstruction.
     */
    private static final double COORDINATE = 1.5;

    /**
     * Range of the reconstruction.
     */
    private final ReconstructionRange range =
            new ReconstructionRange(FIRST_VIEW_ID, END_VIEW_ID, FIRST_POINT_ID, END_POINT_ID, SCALE);

    /**
     * The values of the range are those of the reconstruction.
     */
    @Test
    void getViewCount_whenAvailable_returnsValuesOfTheRange() {
        final var previous = new PreviousReconstruction(mock(SparseReconstruction.class), range, () -> false);

        assertEquals(FIRST_VIEW_ID, previous.getFirstViewId());
        assertEquals(END_VIEW_ID - FIRST_VIEW_ID, previous.getViewCount());
        assertEquals(SCALE, previous.getScale(), 0.0);
    }

    /**
     * Cameras and points are read from the storage, and the Euclidean ones have the scale of the reconstruction.
     */
    @Test
    void getEuclideanPoints_whenAvailable_returnsStoredDataScaled() {
        final var storage = mock(GuardedReconstructionStorage.class);
        final var reconstruction = mock(SparseReconstruction.class);
        when(reconstruction.getStorage()).thenReturn(storage);
        when(reconstruction.getViewIds(range)).thenReturn(List.of());
        final var ids = List.of(String.valueOf(FIRST_POINT_ID));
        when(reconstruction.getPointIds(range)).thenReturn(ids);
        final var point = new ReconstructedPoint3D();
        point.setId(ids.getFirst());
        point.setPoint(new InhomogeneousPoint3D(COORDINATE, COORDINATE, COORDINATE));
        when(storage.getPoints(ids)).thenReturn(List.of(point));
        final var previous = new PreviousReconstruction(reconstruction, range, () -> false);

        assertEquals(List.of(), previous.getMetricCameras());
        assertEquals(List.of(), previous.getEuclideanCameras());
        assertSame(ids, previous.getPointIds());
        assertSame(point, previous.getMetricPoints().getFirst());
        assertEquals(SCALE * COORDINATE, previous.getEuclideanPoints().getFirst().getPoint().getInhomX(), 0.0);
    }

    /**
     * Once the re-constructor has been reset, no method can be used.
     */
    @Test
    void getViewCount_whenReconstructorReset_throwsIllegalStateException() {
        final var discarded = new AtomicBoolean(true);
        final var previous = new PreviousReconstruction(mock(SparseReconstruction.class), range, discarded::get);

        final var methods = List.<Executable>of(previous::getFirstViewId, previous::getViewCount, previous::getScale,
                previous::getMetricCameras, previous::getEuclideanCameras, previous::getPointIds,
                previous::getMetricPoints, previous::getEuclideanPoints);

        methods.forEach(method -> assertThrows(IllegalStateException.class, method));
    }
}
