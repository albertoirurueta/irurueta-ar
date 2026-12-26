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

import java.util.List;

/**
 * Keeps the reconstructed points of a reconstruction, which are expressed in the metric stratum.
 * <p>
 * Implementations are free to keep the instances that are put or copies of them. Hence, returned objects need not be
 * the instances that were put, and they must not be modified. To change stored data, it must be put again.
 * <p>
 * Any method can throw {@link ReconstructionStorageException} when data cannot be stored or retrieved.
 * <p>
 * The storage is closed by the caller that created it, once it is no longer needed.
 */
public interface PointStorage extends AutoCloseable {

    /**
     * Stores a block of points, replacing those having the same id.
     *
     * @param points points to be stored, identified by their ids, which must not be null.
     * @throws ReconstructionStorageException if the points cannot be stored.
     */
    void putPoints(List<ReconstructedPoint3D> points);

    /**
     * Removes a point. Nothing is done if there is no point with the provided id. Samples of the point are kept.
     *
     * @param pointId id of the point to be removed.
     * @throws ReconstructionStorageException if the point cannot be removed.
     */
    void removePoint(String pointId);

    /**
     * Gets the ids of all points.
     *
     * @return ids of all points, in the order they were first put. Replacing a point does not change its position,
     * while a point that is removed and put again goes to the end. Empty if there is no point.
     * @throws ReconstructionStorageException if the ids cannot be retrieved.
     */
    List<String> getPointIds();

    /**
     * Gets a block of points.
     *
     * @param pointIds ids of the points to be retrieved.
     * @return a list of the same size as the provided one, containing at each position the point having the id at that
     * position, or null if there is no such point.
     * @throws ReconstructionStorageException if the points cannot be retrieved.
     */
    List<ReconstructedPoint3D> getPoints(List<String> pointIds);

    /**
     * Gets the maximum number of points that this storage keeps in memory.
     * <p>
     * The default value, {@link Integer#MAX_VALUE}, means that all points are kept in memory. A lower value, which
     * must be at least 1, means that the data is not in memory, so the re-constructor reads blocks of at most that size
     * and uses an adjuster that reads them in blocks.
     *
     * @return maximum number of points kept in memory.
     * @throws ReconstructionStorageException if the value cannot be retrieved.
     */
    default int getMaxPointsInMemory() {
        return Integer.MAX_VALUE;
    }

    /**
     * Removes all points.
     *
     * @throws ReconstructionStorageException if data cannot be removed.
     */
    void clear();

    /**
     * Releases the resources held by this storage.
     *
     * @throws ReconstructionStorageException if the storage cannot be closed.
     */
    @Override
    void close();
}
