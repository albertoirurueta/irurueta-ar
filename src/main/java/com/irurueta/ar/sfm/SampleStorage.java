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
 * Keeps the samples of a reconstruction.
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
public interface SampleStorage extends AutoCloseable {

    /**
     * Stores a block of samples, replacing those having the same view id and id. A sample that is put again with
     * another point id no longer belongs to the previous point. Samples can belong to a view that has no camera yet,
     * as happens with the first view until the second one is accepted.
     *
     * @param samples samples to be stored, identified by their view ids and ids. Ids must not be null.
     * @throws ReconstructionStorageException if the samples cannot be stored.
     */
    void putSamples(List<Sample2D> samples);

    /**
     * Gets a sample.
     *
     * @param viewId   id of the view of the sample.
     * @param sampleId id of the sample within the view.
     * @return the sample, or null if there is none.
     * @throws ReconstructionStorageException if the sample cannot be retrieved.
     */
    Sample2D getSample(int viewId, String sampleId);

    /**
     * Gets all samples of a view.
     *
     * @param viewId id of the view.
     * @return samples of the view, in the order they were first put. Empty if the view has no samples.
     * @throws ReconstructionStorageException if the samples cannot be retrieved.
     */
    List<Sample2D> getViewSamples(int viewId);

    /**
     * Gets the samples of a block of points, according to {@link Sample2D#getPointId()} at the time they were put.
     *
     * @param pointIds ids of the points.
     * @return a list of the same size as the provided one, containing at each position the samples of the point having
     * the id at that position, in ascending order of view id. A point without samples has an empty list.
     * @throws ReconstructionStorageException if the samples cannot be retrieved.
     */
    List<List<Sample2D>> getPointSamples(List<String> pointIds);

    /**
     * Removes all samples of a view, which also stop belonging to their points. Nothing is done if the view has no
     * samples.
     *
     * @param viewId id of the view.
     * @throws ReconstructionStorageException if the samples cannot be removed.
     */
    void removeViewSamples(int viewId);

    /**
     * Gets the maximum number of samples that this storage keeps in memory.
     * <p>
     * The default value, {@link Integer#MAX_VALUE}, means that all samples are kept in memory. A lower value, which
     * must be at least 1, means that the data is not in memory, so the re-constructor reads blocks of at most that size
     * and uses an adjuster that reads them in blocks.
     *
     * @return maximum number of samples kept in memory.
     * @throws ReconstructionStorageException if the value cannot be retrieved.
     */
    default int getMaxSamplesInMemory() {
        return Integer.MAX_VALUE;
    }

    /**
     * Removes all samples.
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
