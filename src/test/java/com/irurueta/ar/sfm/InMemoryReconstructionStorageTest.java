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

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link InMemoryReconstructionStorage}.
 */
class InMemoryReconstructionStorageTest extends BaseReconstructionStorageTest {

    /**
     * Id of a sample.
     */
    private static final String SAMPLE_ID = "a";

    /**
     * Id of a point.
     */
    private static final String POINT_ID = "1";

    /**
     * The instances that are put are the ones returned.
     */
    @Test
    void getSample_whenDataPut_returnsSameInstances() {
        final var storage = new InMemoryReconstructionStorage();
        final var camera = new EstimatedCamera();
        final var point = new ReconstructedPoint3D();
        point.setId(POINT_ID);
        final var sample = new Sample2D();
        sample.setId(SAMPLE_ID);

        storage.putCamera(camera);
        storage.putPoints(List.of(point));
        storage.putSamples(List.of(sample));

        assertSame(camera, storage.getCamera(camera.getViewId()));
        assertSame(point, storage.getPoints(List.of(POINT_ID)).getFirst());
        assertSame(sample, storage.getSample(sample.getViewId(), SAMPLE_ID));
    }

    /**
     * Closing removes all data, and the storage can still be used.
     */
    @Test
    void close_whenDataStored_removesEverything() {
        final var storage = new InMemoryReconstructionStorage();
        final var point = new ReconstructedPoint3D();
        point.setId(POINT_ID);
        final var sample = new Sample2D();
        sample.setId(SAMPLE_ID);
        sample.setPointId(POINT_ID);
        storage.putCamera(new EstimatedCamera());
        storage.putPoints(List.of(point));
        storage.putSamples(List.of(sample));

        storage.close();

        assertTrue(storage.getViewIds().isEmpty());
        assertTrue(storage.getPointIds().isEmpty());
        assertTrue(storage.getViewSamples(sample.getViewId()).isEmpty());
        assertEquals(List.of(List.of()), storage.getPointSamples(List.of(POINT_ID)));
    }

    @Override
    ReconstructionStorage createStorage() {
        return new InMemoryReconstructionStorage();
    }
}
