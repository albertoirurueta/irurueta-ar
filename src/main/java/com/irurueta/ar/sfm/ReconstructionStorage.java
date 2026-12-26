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

/**
 * Keeps the cameras, reconstructed points and samples of a reconstruction.
 * <p>
 * All cameras and points are expressed in the metric stratum.
 * <p>
 * Each method refers to one kind of data only (cameras, points or samples), as declared by {@link CameraStorage},
 * {@link PointStorage} and {@link SampleStorage}. Removing data of one kind does not change data of the other kinds.
 * {@link CompositeReconstructionStorage} builds a storage out of one storage of each kind.
 * <p>
 * Implementations are free to keep the instances that are put or copies of them. Hence, returned objects need not be
 * the instances that were put, and they must not be modified. To change stored data, it must be put again.
 * In particular, {@link Sample2D#getReconstructedPoint()} need not be kept, and the point of a sample is identified by
 * {@link Sample2D#getPointId()}.
 * <p>
 * Any method can throw {@link ReconstructionStorageException} when data cannot be stored or retrieved.
 * <p>
 * The storage is closed by the caller that created it, once it is no longer needed.
 */
public interface ReconstructionStorage extends CameraStorage, PointStorage, SampleStorage {

    /**
     * Removes all cameras, points and samples.
     *
     * @throws ReconstructionStorageException if data cannot be removed.
     */
    @Override
    void clear();

    /**
     * Releases the resources held by this storage.
     *
     * @throws ReconstructionStorageException if the storage cannot be closed.
     */
    @Override
    void close();
}
