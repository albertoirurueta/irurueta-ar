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

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * A {@link ReconstructionStorage} that keeps each kind of data in its own storage.
 * <p>
 * The same instance can be given for several kinds of data, in which case it is cleared and closed only once.
 * Closing this storage closes the provided ones.
 */
public final class CompositeReconstructionStorage implements ReconstructionStorage {

    /**
     * Storage of cameras.
     */
    private final CameraStorage cameraStorage;

    /**
     * Storage of points.
     */
    private final PointStorage pointStorage;

    /**
     * Storage of samples.
     */
    private final SampleStorage sampleStorage;

    /**
     * Constructor.
     *
     * @param cameraStorage storage of cameras.
     * @param pointStorage  storage of points.
     * @param sampleStorage storage of samples.
     * @throws NullPointerException if any storage is null.
     */
    public CompositeReconstructionStorage(final CameraStorage cameraStorage, final PointStorage pointStorage,
                                          final SampleStorage sampleStorage) {
        this.cameraStorage = Objects.requireNonNull(cameraStorage, "cameraStorage is required");
        this.pointStorage = Objects.requireNonNull(pointStorage, "pointStorage is required");
        this.sampleStorage = Objects.requireNonNull(sampleStorage, "sampleStorage is required");
    }

    @Override
    public void putCamera(final EstimatedCamera camera) {
        cameraStorage.putCamera(camera);
    }

    @Override
    public EstimatedCamera getCamera(final int viewId) {
        return cameraStorage.getCamera(viewId);
    }

    @Override
    public List<Integer> getViewIds() {
        return cameraStorage.getViewIds();
    }

    @Override
    public void removeCamera(final int viewId) {
        cameraStorage.removeCamera(viewId);
    }

    @Override
    public void putPoints(final List<ReconstructedPoint3D> points) {
        pointStorage.putPoints(points);
    }

    @Override
    public void removePoint(final String pointId) {
        pointStorage.removePoint(pointId);
    }

    @Override
    public List<String> getPointIds() {
        return pointStorage.getPointIds();
    }

    @Override
    public List<ReconstructedPoint3D> getPoints(final List<String> pointIds) {
        return pointStorage.getPoints(pointIds);
    }

    @Override
    public int getMaxPointsInMemory() {
        return pointStorage.getMaxPointsInMemory();
    }

    @Override
    public void putSamples(final List<Sample2D> samples) {
        sampleStorage.putSamples(samples);
    }

    @Override
    public Sample2D getSample(final int viewId, final String sampleId) {
        return sampleStorage.getSample(viewId, sampleId);
    }

    @Override
    public List<Sample2D> getViewSamples(final int viewId) {
        return sampleStorage.getViewSamples(viewId);
    }

    @Override
    public List<List<Sample2D>> getPointSamples(final List<String> pointIds) {
        return sampleStorage.getPointSamples(pointIds);
    }

    @Override
    public void removeViewSamples(final int viewId) {
        sampleStorage.removeViewSamples(viewId);
    }

    @Override
    public int getMaxSamplesInMemory() {
        return sampleStorage.getMaxSamplesInMemory();
    }

    /**
     * {@inheritDoc}
     * Each different storage is cleared once, even if clearing another one fails. The first failure is thrown, with
     * the following ones as suppressed exceptions.
     */
    @Override
    public void clear() {
        onEachStorage(cameraStorage::clear, pointStorage::clear, sampleStorage::clear);
    }

    /**
     * {@inheritDoc}
     * Each different storage is closed once, even if closing another one fails. The first failure is thrown, with
     * the following ones as suppressed exceptions.
     */
    @Override
    public void close() {
        onEachStorage(cameraStorage::close, pointStorage::close, sampleStorage::close);
    }

    /**
     * Executes an operation once on each different storage instance, even if some of them fail.
     *
     * @param cameraOperation operation of the storage of cameras.
     * @param pointOperation  operation of the storage of points.
     * @param sampleOperation operation of the storage of samples.
     * @throws RuntimeException the first failure, with the following ones as suppressed exceptions.
     */
    private void onEachStorage(final Runnable cameraOperation, final Runnable pointOperation,
                               final Runnable sampleOperation) {
        // instances are compared by identity, because a storage might override equals
        final var operations = new ArrayList<Runnable>();
        operations.add(cameraOperation);
        if (pointStorage != cameraStorage) {
            operations.add(pointOperation);
        }
        if (sampleStorage != cameraStorage && sampleStorage != pointStorage) {
            operations.add(sampleOperation);
        }

        RuntimeException failure = null;
        for (final var operation : operations) {
            try {
                operation.run();
            } catch (final RuntimeException e) {
                if (failure == null) {
                    failure = e;
                } else if (failure != e) {
                    failure.addSuppressed(e);
                }
            }
        }
        if (failure != null) {
            throw failure;
        }
    }
}
