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
import java.util.Objects;

/**
 * A {@link ReconstructionStorage} that can keep cameras, points and samples, each on its own choice, in temporary
 * files, so that a large reconstruction needs less memory. The choice is made with a
 * {@link TemporaryFileReconstructionStorageConfiguration}. With the default configuration all data is kept in memory,
 * as an {@link InMemoryReconstructionStorage} does, and no file is created.
 * <p>
 * For each kind of data kept in files, memory only has a cache of the elements used last, which never holds more than
 * the configured maximum, and an index. A list returned to a caller has everything the caller asked for, whatever the
 * maximum is. {@link #getMaxPointsInMemory()} and {@link #getMaxSamplesInMemory()} tell the re-constructors to work in
 * blocks.
 * <p>
 * For a kind of data kept in files, changing an instance after putting it does not change the stored data. Returned
 * instances must not be modified, and {@link Sample2D#getReconstructedPoint()} is not kept. Color data must be
 * serializable.
 * <p>
 * Files belong to the running process. They are created when the first data of their kind is stored, deleted by
 * {@link #clear()} and {@link #close()}, and also when the virtual machine ends normally without the storage having
 * been closed. A closed storage cannot be used again: every method but {@link #close()} throws a
 * {@link ReconstructionStorageException}.
 * <p>
 * Interrupting a thread while it reads or writes a file closes that file, so that operation and the following ones that
 * need to access it fail with a {@link ReconstructionStorageException} until the storage is cleared.
 * <p>
 * This class is not thread safe.
 */
public final class TemporaryFileReconstructionStorage implements ReconstructionStorage {

    /**
     * Storage that keeps each kind of data.
     */
    private final ReconstructionStorage delegate;

    /**
     * Storage of cameras on disk, or null if cameras are kept in memory.
     */
    private final TemporaryFileCameraStorage cameraFiles;

    /**
     * Storage of points on disk, or null if points are kept in memory.
     */
    private final TemporaryFilePointStorage pointFiles;

    /**
     * Storage of samples on disk, or null if samples are kept in memory.
     */
    private final TemporaryFileSampleStorage sampleFiles;

    /**
     * Whether this storage has been closed.
     */
    private boolean closed;

    /**
     * Creates an empty storage with the default configuration, which keeps all data in memory.
     */
    public TemporaryFileReconstructionStorage() {
        this(new TemporaryFileReconstructionStorageConfiguration());
    }

    /**
     * Creates an empty storage. No file is created yet. Later changes of the configuration have no effect.
     *
     * @param configuration configuration of the storage.
     * @throws NullPointerException if the configuration is null.
     */
    public TemporaryFileReconstructionStorage(final TemporaryFileReconstructionStorageConfiguration configuration) {
        this(configuration, TemporaryFileFactory.DEFAULT);
    }

    /**
     * Creates an empty storage using a given factory of files.
     *
     * @param configuration configuration of the storage.
     * @param factory       creates and opens the files.
     * @throws NullPointerException if the configuration or the factory is null.
     */
    TemporaryFileReconstructionStorage(final TemporaryFileReconstructionStorageConfiguration configuration,
                                       final TemporaryFileFactory factory) {
        Objects.requireNonNull(configuration, "configuration is required");
        Objects.requireNonNull(factory, "factory is required");

        final var directory = configuration.getDirectory();
        cameraFiles = configuration.isCamerasOnDisk()
                ? new TemporaryFileCameraStorage(directory, factory, configuration.getMaxCamerasInMemory()) : null;
        pointFiles = configuration.isPointsOnDisk()
                ? new TemporaryFilePointStorage(directory, factory, configuration.getMaxPointsInMemory()) : null;
        sampleFiles = configuration.isSamplesOnDisk()
                ? new TemporaryFileSampleStorage(directory, factory, configuration.getMaxSamplesInMemory()) : null;
        delegate = new CompositeReconstructionStorage(
                cameraFiles != null ? cameraFiles : new InMemoryReconstructionStorage(),
                pointFiles != null ? pointFiles : new InMemoryReconstructionStorage(),
                sampleFiles != null ? sampleFiles : new InMemoryReconstructionStorage());
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the camera is null.
     */
    @Override
    public void putCamera(final EstimatedCamera camera) {
        open().putCamera(camera);
    }

    @Override
    public EstimatedCamera getCamera(final int viewId) {
        return open().getCamera(viewId);
    }

    @Override
    public List<Integer> getViewIds() {
        return open().getViewIds();
    }

    @Override
    public void removeCamera(final int viewId) {
        open().removeCamera(viewId);
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the list or any of its points is null.
     */
    @Override
    public void putPoints(final List<ReconstructedPoint3D> points) {
        open().putPoints(points);
    }

    @Override
    public void removePoint(final String pointId) {
        open().removePoint(pointId);
    }

    @Override
    public List<String> getPointIds() {
        return open().getPointIds();
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the list is null.
     */
    @Override
    public List<ReconstructedPoint3D> getPoints(final List<String> pointIds) {
        return open().getPoints(pointIds);
    }

    /**
     * {@inheritDoc}
     * It is the configured maximum only when points are kept in temporary files.
     */
    @Override
    public int getMaxPointsInMemory() {
        return open().getMaxPointsInMemory();
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the list or any of its samples is null.
     */
    @Override
    public void putSamples(final List<Sample2D> samples) {
        open().putSamples(samples);
    }

    @Override
    public Sample2D getSample(final int viewId, final String sampleId) {
        return open().getSample(viewId, sampleId);
    }

    @Override
    public List<Sample2D> getViewSamples(final int viewId) {
        return open().getViewSamples(viewId);
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the list is null.
     */
    @Override
    public List<List<Sample2D>> getPointSamples(final List<String> pointIds) {
        return open().getPointSamples(pointIds);
    }

    @Override
    public void removeViewSamples(final int viewId) {
        open().removeViewSamples(viewId);
    }

    /**
     * {@inheritDoc}
     * It is the configured maximum only when samples are kept in temporary files.
     */
    @Override
    public int getMaxSamplesInMemory() {
        return open().getMaxSamplesInMemory();
    }

    /**
     * Removes all cameras, points and samples, and deletes the files. The next data that is stored creates new ones.
     *
     * @throws ReconstructionStorageException if the storage is closed or a file cannot be deleted.
     */
    @Override
    public void clear() {
        open().clear();
    }

    /**
     * Removes all data and deletes the files. Nothing is done if the storage is already closed. A file that cannot be
     * deleted is tried again when the virtual machine ends.
     *
     * @throws ReconstructionStorageException if a file cannot be deleted.
     */
    @Override
    public void close() {
        if (closed) {
            return;
        }

        closed = true;
        delegate.close();
    }

    /**
     * Gets the highest number of cameras that have been cached at once.
     *
     * @return highest number of cameras cached, or zero if cameras are not kept in files.
     */
    int getHighestCachedCameras() {
        return cameraFiles != null ? cameraFiles.getHighestCachedCount() : 0;
    }

    /**
     * Gets the highest number of points that have been cached at once.
     *
     * @return highest number of points cached, or zero if points are not kept in files.
     */
    int getHighestCachedPoints() {
        return pointFiles != null ? pointFiles.getHighestCachedCount() : 0;
    }

    /**
     * Gets the highest number of samples that have been cached at once.
     *
     * @return highest number of samples cached, or zero if samples are not kept in files.
     */
    int getHighestCachedSamples() {
        return sampleFiles != null ? sampleFiles.getHighestCachedCount() : 0;
    }

    /**
     * Gets the storage of the data, checking that this storage has not been closed.
     *
     * @return storage of the data.
     * @throws ReconstructionStorageException if this storage is closed.
     */
    private ReconstructionStorage open() {
        if (closed) {
            throw new ReconstructionStorageException("storage is closed");
        }
        return delegate;
    }
}
