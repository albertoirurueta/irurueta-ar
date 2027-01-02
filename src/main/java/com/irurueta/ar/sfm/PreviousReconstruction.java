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
import java.util.function.BooleanSupplier;

/**
 * A reconstruction that a sparse re-constructor closed when a new one was started, which can be obtained with
 * {@link BaseSparseReconstructor#getPreviousReconstructions()}.
 * <p>
 * Nothing is kept by this instance: every method reads the storage of the re-constructor when it is called, and returned
 * objects must not be modified. Ids of its views and points are not used by any other reconstruction. Points can also be
 * obtained by id from the re-constructor.
 * <p>
 * Once the re-constructor is reset, its data no longer exists and every method throws {@link IllegalStateException}.
 */
public final class PreviousReconstruction {

    /**
     * Points and samples of the re-constructor.
     */
    private final SparseReconstruction reconstruction;

    /**
     * Data of this reconstruction in the storage.
     */
    private final ReconstructionRange range;

    /**
     * Indicates whether the re-constructor has been reset.
     */
    private final BooleanSupplier discarded;

    /**
     * Constructor.
     *
     * @param reconstruction points and samples of the re-constructor.
     * @param range          data of this reconstruction in the storage.
     * @param discarded      indicates whether the re-constructor has been reset.
     */
    PreviousReconstruction(final SparseReconstruction reconstruction, final ReconstructionRange range,
                           final BooleanSupplier discarded) {
        this.reconstruction = reconstruction;
        this.range = range;
        this.discarded = discarded;
    }

    /**
     * Gets the id of the first view of this reconstruction. The ids of the following ones are consecutive.
     *
     * @return id of the first view.
     * @throws IllegalStateException if the re-constructor has been reset.
     */
    public int getFirstViewId() {
        checkAvailable();
        return range.firstViewId();
    }

    /**
     * Gets the number of accepted views of this reconstruction.
     *
     * @return number of views.
     * @throws IllegalStateException if the re-constructor has been reset.
     */
    public int getViewCount() {
        checkAvailable();
        return range.endViewId() - range.firstViewId();
    }

    /**
     * Gets the scale of this reconstruction.
     *
     * @return the scale that it had when it was closed.
     * @throws IllegalStateException if the re-constructor has been reset.
     */
    public double getScale() {
        checkAvailable();
        return range.scale();
    }

    /**
     * Gets the cameras of this reconstruction in a metric stratum (i.e. up to scale).
     *
     * @return metric cameras in ascending order of view id.
     * @throws IllegalStateException          if the re-constructor has been reset.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<EstimatedCamera> getMetricCameras() {
        checkAvailable();
        final var storage = reconstruction.getStorage();
        return reconstruction.getViewIds(range).stream().map(storage::getCamera).toList();
    }

    /**
     * Gets the cameras of this reconstruction in a Euclidean stratum (i.e. with its actual scale).
     *
     * @return Euclidean cameras in ascending order of view id.
     * @throws IllegalStateException          if the re-constructor has been reset.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<EstimatedCamera> getEuclideanCameras() {
        return getMetricCameras().stream()
                .map(camera -> BaseSparseReconstructor.createEuclideanCamera(camera, range.scale()))
                .toList();
    }

    /**
     * Gets the ids of the points of this reconstruction.
     *
     * @return ids of the points, in the order they were created.
     * @throws IllegalStateException          if the re-constructor has been reset.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<String> getPointIds() {
        checkAvailable();
        return reconstruction.getPointIds(range);
    }

    /**
     * Gets the points of this reconstruction in a metric stratum (i.e. up to scale), outliers included.
     *
     * @return metric points, in the order they were created.
     * @throws IllegalStateException          if the re-constructor has been reset.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getMetricPoints() {
        final var ids = getPointIds();
        return reconstruction.getStorage().getPoints(ids);
    }

    /**
     * Gets the points of this reconstruction in a Euclidean stratum (i.e. with its actual scale), outliers included.
     *
     * @return Euclidean points, in the order they were created.
     * @throws IllegalStateException          if the re-constructor has been reset.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getEuclideanPoints() {
        return BaseSparseReconstructor.createEuclideanPoints(getMetricPoints(), range.scale());
    }

    /**
     * Checks that the data of this reconstruction still exists.
     *
     * @throws IllegalStateException if the re-constructor has been reset.
     */
    private void checkAvailable() {
        if (discarded.getAsBoolean()) {
            throw new IllegalStateException("the re-constructor has been reset");
        }
    }
}
