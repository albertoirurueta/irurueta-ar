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
 * Keeps the cameras, reconstructed points and samples of a reconstruction.
 * <p>
 * All cameras and points are expressed in the metric stratum.
 * <p>
 * Each method refers to one kind of data only (cameras, points or samples). Removing data of one kind does not
 * change data of the other kinds.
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
public interface ReconstructionStorage extends AutoCloseable {

    /**
     * Stores a camera, replacing the camera of the same view, if any.
     *
     * @param camera camera to be stored, identified by its view id.
     * @throws ReconstructionStorageException if the camera cannot be stored.
     */
    void putCamera(EstimatedCamera camera);

    /**
     * Gets the camera of a view.
     *
     * @param viewId id of the view.
     * @return camera of the view, or null if there is none.
     * @throws ReconstructionStorageException if the camera cannot be retrieved.
     */
    EstimatedCamera getCamera(int viewId);

    /**
     * Gets the ids of the views that have a camera.
     *
     * @return ids of the views that have a camera, in ascending order. Empty if there is no camera.
     * @throws ReconstructionStorageException if the ids cannot be retrieved.
     */
    List<Integer> getViewIds();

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
     * Removes all cameras, points and samples.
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
