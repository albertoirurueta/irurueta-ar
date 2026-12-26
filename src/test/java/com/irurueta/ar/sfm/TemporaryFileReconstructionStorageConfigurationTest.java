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

import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests {@link TemporaryFileReconstructionStorageConfiguration}.
 */
class TemporaryFileReconstructionStorageConfigurationTest {

    /**
     * Default maximum number of cameras.
     */
    private static final int DEFAULT_CAMERAS = 100;

    /**
     * Default maximum number of points and samples.
     */
    private static final int DEFAULT_ELEMENTS = 10_000;

    /**
     * Maximum number of cameras of a test.
     */
    private static final int CAMERAS = 2;

    /**
     * Maximum number of points of a test.
     */
    private static final int POINTS = 3;

    /**
     * Maximum number of samples of a test.
     */
    private static final int SAMPLES = 4;

    /**
     * Directory of a test.
     */
    private static final Path DIRECTORY = Path.of("directory");

    /**
     * A new configuration has default values.
     */
    @Test
    void make_whenCalled_hasDefaultValues() {
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make();

        assertFalse(configuration.isCamerasOnDisk());
        assertFalse(configuration.isPointsOnDisk());
        assertFalse(configuration.isSamplesOnDisk());
        assertNull(configuration.getDirectory());
        assertEquals(DEFAULT_CAMERAS, configuration.getMaxCamerasInMemory());
        assertEquals(DEFAULT_ELEMENTS, configuration.getMaxPointsInMemory());
        assertEquals(DEFAULT_ELEMENTS, configuration.getMaxSamplesInMemory());
    }

    /**
     * A copy has the same values and is another instance.
     */
    @Test
    void copy_whenValuesChanged_copiesThem() {
        final var configuration = changed();

        final var result = configuration.copy();

        assertNotSame(configuration, result);
        assertChanged(result);
    }

    /**
     * Values that are set are returned.
     */
    @Test
    void setters_whenValidValues_storeThem() {
        assertChanged(changed());
    }

    /**
     * The directory can be unset.
     */
    @Test
    void setDirectory_whenNull_unsetsDirectory() {
        final var configuration = changed().setDirectory(null);

        assertNull(configuration.getDirectory());
    }

    /**
     * A maximum of cameras below 1 is rejected.
     */
    @Test
    void setMaxCamerasInMemory_whenLessThanOne_throwsIllegalArgumentException() {
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make();

        assertThrows(IllegalArgumentException.class, () -> configuration.setMaxCamerasInMemory(0));
    }

    /**
     * A maximum of points below 1 is rejected.
     */
    @Test
    void setMaxPointsInMemory_whenLessThanOne_throwsIllegalArgumentException() {
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make();

        assertThrows(IllegalArgumentException.class, () -> configuration.setMaxPointsInMemory(0));
    }

    /**
     * A maximum of samples below 1 is rejected.
     */
    @Test
    void setMaxSamplesInMemory_whenLessThanOne_throwsIllegalArgumentException() {
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make();

        assertThrows(IllegalArgumentException.class, () -> configuration.setMaxSamplesInMemory(0));
    }

    /**
     * Creates a configuration with no default value.
     *
     * @return a new configuration.
     */
    private static TemporaryFileReconstructionStorageConfiguration changed() {
        return TemporaryFileReconstructionStorageConfiguration.make()
                .setCamerasOnDisk(true)
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true)
                .setDirectory(DIRECTORY)
                .setMaxCamerasInMemory(CAMERAS)
                .setMaxPointsInMemory(POINTS)
                .setMaxSamplesInMemory(SAMPLES);
    }

    /**
     * Checks the values of a changed configuration.
     *
     * @param configuration configuration to check.
     */
    private static void assertChanged(final TemporaryFileReconstructionStorageConfiguration configuration) {
        assertTrue(configuration.isCamerasOnDisk());
        assertTrue(configuration.isPointsOnDisk());
        assertTrue(configuration.isSamplesOnDisk());
        assertEquals(DIRECTORY, configuration.getDirectory());
        assertEquals(CAMERAS, configuration.getMaxCamerasInMemory());
        assertEquals(POINTS, configuration.getMaxPointsInMemory());
        assertEquals(SAMPLES, configuration.getMaxSamplesInMemory());
    }
}
