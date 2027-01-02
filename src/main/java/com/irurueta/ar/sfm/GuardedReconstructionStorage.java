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

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * Decorator of a {@link ReconstructionStorage}, through which the sparse re-constructors access their storage.
 * <p>
 * Any {@link RuntimeException} thrown by the wrapped storage is turned into a {@link ReconstructionStorageException},
 * and the first one is remembered until the storage is cleared. This way a storage failure is noticed even if the code
 * that accessed the storage hides the exception.
 * <p>
 * Changes can also be undone. While recording, the first time that a camera, point or sample is put or removed, its
 * previous value is kept, or the fact that there was none, so that {@link #rollback()} can restore it. The previous
 * instances are kept, not copies of them, as the library never modifies stored instances. Nothing is read or kept when
 * it is not recording.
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
     * Previous values of what has been changed since recording started, or null if it is not recording.
     */
    private UndoRecord undoRecord;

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
        run(() -> {
            if (undoRecord != null && camera != null) {
                recordCamera(camera.getViewId());
            }
            storage.putCamera(camera);
        });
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
    public void removeCamera(final int viewId) {
        run(() -> {
            if (undoRecord != null) {
                recordCamera(viewId);
            }
            storage.removeCamera(viewId);
        });
    }

    @Override
    public void putPoints(final List<ReconstructedPoint3D> points) {
        run(() -> {
            if (undoRecord != null) {
                recordPoints(points.stream()
                        .filter(point -> point != null && point.getId() != null)
                        .map(ReconstructedPoint3D::getId)
                        .toList());
            }
            storage.putPoints(points);
        });
    }

    @Override
    public void removePoint(final String pointId) {
        run(() -> {
            if (undoRecord != null && pointId != null) {
                recordPoints(List.of(pointId));
            }
            storage.removePoint(pointId);
        });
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
        run(() -> {
            if (undoRecord != null) {
                samples.stream()
                        .filter(sample -> sample != null && sample.getId() != null)
                        .forEach(this::recordSample);
            }
            storage.putSamples(samples);
        });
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
    public void removeViewSamples(final int viewId) {
        run(() -> {
            if (undoRecord != null) {
                recordViewSamples(viewId);
            }
            storage.removeViewSamples(viewId);
        });
    }

    @Override
    public int getMaxSamplesInMemory() {
        return call(storage::getMaxSamplesInMemory);
    }

    /**
     * {@inheritDoc}
     * The remembered failure and the undo record are forgotten before clearing the wrapped storage.
     */
    @Override
    public void clear() {
        failure = null;
        undoRecord = null;
        run(storage::clear);
    }

    @Override
    public void close() {
        run(storage::close);
    }

    /**
     * Starts recording the previous values of what is changed, forgetting any previous record.
     */
    void startRecording() {
        undoRecord = new UndoRecord();
    }

    /**
     * Stops recording and forgets the record, so that the changes can no longer be undone.
     */
    void stopRecording() {
        undoRecord = null;
    }

    /**
     * Undoes the changes made since recording started: previous values are put again, and what did not exist is
     * removed. A point that had been removed goes to the end of the points of the storage. Then it stops recording.
     * Nothing is done if it is not recording.
     *
     * @throws ReconstructionStorageException if the storage fails, in which case the changes are only partly undone.
     */
    void rollback() {
        final var previous = undoRecord;
        if (previous == null) {
            return;
        }

        // the changes made to undo are not recorded
        undoRecord = null;
        run(() -> {
            restoreCameras(previous);
            restorePoints(previous);
            restoreSamples(previous);
        });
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
     * Keeps the camera of a view, unless it has already been kept.
     *
     * @param viewId id of the view.
     */
    private void recordCamera(final int viewId) {
        if (!undoRecord.cameras.containsKey(viewId)) {
            undoRecord.cameras.put(viewId, storage.getCamera(viewId));
        }
    }

    /**
     * Keeps the points that have not been kept yet.
     *
     * @param pointIds ids of the points.
     */
    private void recordPoints(final List<String> pointIds) {
        final var ids = pointIds.stream()
                .filter(id -> !undoRecord.points.containsKey(id))
                .distinct()
                .toList();
        if (ids.isEmpty()) {
            return;
        }

        final var points = storage.getPoints(ids);
        for (var i = 0; i < ids.size(); i++) {
            undoRecord.points.put(ids.get(i), points.get(i));
        }
    }

    /**
     * Keeps the stored value of a sample, unless it has already been kept.
     *
     * @param sample sample having an id, which identifies the stored one along with its view id.
     */
    private void recordSample(final Sample2D sample) {
        final var viewSamples = undoRecord.samples.computeIfAbsent(sample.getViewId(),
                viewId -> new LinkedHashMap<>());
        if (!viewSamples.containsKey(sample.getId())) {
            viewSamples.put(sample.getId(), storage.getSample(sample.getViewId(), sample.getId()));
        }
    }

    /**
     * Keeps the samples of a view that have not been kept yet.
     *
     * @param viewId id of the view.
     */
    private void recordViewSamples(final int viewId) {
        final var viewSamples = undoRecord.samples.computeIfAbsent(viewId, id -> new LinkedHashMap<>());
        for (final var sample : storage.getViewSamples(viewId)) {
            if (!viewSamples.containsKey(sample.getId())) {
                viewSamples.put(sample.getId(), sample);
            }
        }
    }

    /**
     * Restores the recorded cameras.
     *
     * @param previous record of previous values.
     */
    private void restoreCameras(final UndoRecord previous) {
        previous.cameras.forEach((viewId, camera) -> {
            if (camera != null) {
                storage.putCamera(camera);
            } else {
                storage.removeCamera(viewId);
            }
        });
    }

    /**
     * Restores the recorded points.
     *
     * @param previous record of previous values.
     */
    private void restorePoints(final UndoRecord previous) {
        previous.points.forEach((pointId, point) -> {
            if (point == null) {
                storage.removePoint(pointId);
            }
        });

        final var points = previous.points.values().stream().filter(Objects::nonNull).toList();
        final var blockSize = Math.max(1, Math.min(MAX_POINTS_PER_BLOCK, storage.getMaxPointsInMemory()));
        for (var start = 0; start < points.size(); start += blockSize) {
            storage.putPoints(points.subList(start, Math.min(start + blockSize, points.size())));
        }
    }

    /**
     * Restores the recorded samples. Since a single sample cannot be removed, all samples of a view that has new ones
     * are removed, and those that remain are put again.
     *
     * @param previous record of previous values.
     */
    private void restoreSamples(final UndoRecord previous) {
        previous.samples.forEach((viewId, viewSamples) -> {
            if (!viewSamples.containsValue(null)) {
                storage.putSamples(List.copyOf(viewSamples.values()));
                return;
            }

            final var samples = new LinkedHashMap<String, Sample2D>();
            storage.getViewSamples(viewId).forEach(sample -> samples.put(sample.getId(), sample));
            viewSamples.forEach((sampleId, sample) -> {
                if (sample != null) {
                    samples.put(sampleId, sample);
                } else {
                    samples.remove(sampleId);
                }
            });
            storage.removeViewSamples(viewId);
            if (!samples.isEmpty()) {
                storage.putSamples(List.copyOf(samples.values()));
            }
        });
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

    /**
     * Previous values of what has been changed, where null means that there was none.
     */
    private static final class UndoRecord {

        /**
         * Previous cameras by view id.
         */
        private final Map<Integer, EstimatedCamera> cameras = new LinkedHashMap<>();

        /**
         * Previous points by id.
         */
        private final Map<String, ReconstructedPoint3D> points = new LinkedHashMap<>();

        /**
         * Previous samples by view id and sample id.
         */
        private final Map<Integer, Map<String, Sample2D>> samples = new LinkedHashMap<>();
    }
}
