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
import java.util.function.Supplier;

/**
 * Decorator of a {@link ReconstructionStorage}, through which the sparse re-constructors access their storage.
 * <p>
 * Any {@link RuntimeException} thrown by the wrapped storage is turned into a {@link ReconstructionStorageException},
 * and the first one is remembered until the storage is cleared. This way a storage failure is noticed even if the code
 * that accessed the storage hides the exception.
 */
final class GuardedReconstructionStorage implements ReconstructionStorage {

    /**
     * Maximum number of points that the library reads or writes at once.
     */
    static final int MAX_POINTS_PER_BLOCK = 1000;

    /**
     * Wrapped storage.
     */
    private final ReconstructionStorage storage;

    /**
     * First failure of the wrapped storage since the last time it was cleared, or null if there is none.
     */
    private ReconstructionStorageException failure;

    /**
     * Constructor.
     *
     * @param storage storage to be wrapped.
     */
    GuardedReconstructionStorage(final ReconstructionStorage storage) {
        this.storage = storage;
    }

    @Override
    public void putCamera(final EstimatedCamera camera) {
        run(() -> storage.putCamera(camera));
    }

    @Override
    public EstimatedCamera getCamera(final int viewId) {
        return call(() -> storage.getCamera(viewId));
    }

    @Override
    public List<Integer> getViewIds() {
        return call(storage::getViewIds);
    }

    @Override
    public void putPoints(final List<ReconstructedPoint3D> points) {
        run(() -> storage.putPoints(points));
    }

    @Override
    public void removePoint(final String pointId) {
        run(() -> storage.removePoint(pointId));
    }

    @Override
    public List<String> getPointIds() {
        return call(storage::getPointIds);
    }

    @Override
    public List<ReconstructedPoint3D> getPoints(final List<String> pointIds) {
        return call(() -> storage.getPoints(pointIds));
    }

    @Override
    public int getMaxPointsInMemory() {
        return call(storage::getMaxPointsInMemory);
    }

    @Override
    public void putSamples(final List<Sample2D> samples) {
        run(() -> storage.putSamples(samples));
    }

    @Override
    public Sample2D getSample(final int viewId, final String sampleId) {
        return call(() -> storage.getSample(viewId, sampleId));
    }

    @Override
    public List<Sample2D> getViewSamples(final int viewId) {
        return call(() -> storage.getViewSamples(viewId));
    }

    @Override
    public List<List<Sample2D>> getPointSamples(final List<String> pointIds) {
        return call(() -> storage.getPointSamples(pointIds));
    }

    @Override
    public int getMaxSamplesInMemory() {
        return call(storage::getMaxSamplesInMemory);
    }

    /**
     * {@inheritDoc}
     * The remembered failure is forgotten before clearing the wrapped storage.
     */
    @Override
    public void clear() {
        failure = null;
        run(storage::clear);
    }

    @Override
    public void close() {
        run(storage::close);
    }

    /**
     * Gets the number of points to be read or written at once, so that a block of points and its samples do not exceed
     * the maximum numbers of points and samples that the wrapped storage keeps in memory. A point has at most one sample
     * on each view.
     * <p>
     * At least one point is given, so the maximum number of samples is only exceeded when there are more views than that
     * maximum.
     *
     * @param views number of views of the storage.
     * @return the number of points of a block, from 1 to {@value #MAX_POINTS_PER_BLOCK}.
     * @throws ReconstructionStorageException if the storage fails.
     */
    int getPointsPerBlock(final int views) {
        final var pointsOfSamples = getMaxSamplesInMemory() / Math.max(1, views);
        return Math.max(1, Math.min(MAX_POINTS_PER_BLOCK, Math.min(getMaxPointsInMemory(), pointsOfSamples)));
    }

    /**
     * Gets the first failure of the wrapped storage since the last time it was cleared.
     *
     * @return the first failure, or null if there is none.
     */
    ReconstructionStorageException getFailure() {
        return failure;
    }

    /**
     * Executes an operation of the wrapped storage that returns no value.
     *
     * @param operation operation to be executed.
     * @throws ReconstructionStorageException if the operation fails.
     */
    private void run(final Runnable operation) {
        call(() -> {
            operation.run();
            return null;
        });
    }

    /**
     * Executes an operation of the wrapped storage.
     *
     * @param <T>       type of the result.
     * @param operation operation to be executed.
     * @return result of the operation.
     * @throws ReconstructionStorageException if the operation fails.
     */
    private <T> T call(final Supplier<T> operation) {
        try {
            return operation.get();
        } catch (final RuntimeException e) {
            final var exception = e instanceof ReconstructionStorageException storageException
                    ? storageException
                    : new ReconstructionStorageException(e);
            if (failure == null) {
                failure = exception;
            }
            throw exception;
        }
    }
}
