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
 * Keeps the cameras of a reconstruction, which are expressed in the metric stratum.
 * <p>
 * Implementations are free to keep the instances that are put or copies of them. Hence, returned objects need not be
 * the instances that were put, and they must not be modified. To change stored data, it must be put again.
 * <p>
 * Any method can throw {@link ReconstructionStorageException} when data cannot be stored or retrieved.
 * <p>
 * The storage is closed by the caller that created it, once it is no longer needed.
 */
public interface CameraStorage extends AutoCloseable {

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
     * Removes the camera of a view. Nothing is done if the view has no camera.
     *
     * @param viewId id of the view.
     * @throws ReconstructionStorageException if the camera cannot be removed.
     */
    void removeCamera(int viewId);

    /**
     * Removes all cameras.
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
