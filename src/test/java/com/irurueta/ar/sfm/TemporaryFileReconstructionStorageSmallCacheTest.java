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

import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Path;

/**
 * Tests the contract of {@link ReconstructionStorage} on a {@link TemporaryFileReconstructionStorage} that keeps all data
 * on disk and only one element of each kind in memory.
 */
class TemporaryFileReconstructionStorageSmallCacheTest extends BaseReconstructionStorageTest {

    /**
     * Directory of the files.
     */
    @TempDir
    private Path directory;

    @Override
    ReconstructionStorage createStorage() {
        return new TemporaryFileReconstructionStorage(TemporaryFileReconstructionStorageConfiguration.make()
                .setCamerasOnDisk(true)
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true)
                .setDirectory(directory)
                .setMaxCamerasInMemory(1)
                .setMaxPointsInMemory(1)
                .setMaxSamplesInMemory(1));
    }
}
