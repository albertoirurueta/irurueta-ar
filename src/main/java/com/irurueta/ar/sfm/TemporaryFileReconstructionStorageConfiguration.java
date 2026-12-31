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

import com.irurueta.geometry.Copyable;

import java.io.File;
import java.io.Serial;
import java.io.Serializable;
import java.nio.file.Path;

/**
 * Contains configuration of a {@link TemporaryFileReconstructionStorage}: which kinds of data are kept in temporary
 * files, where the files are created and how much of their data is kept in memory.
 * <p>
 * By default all data is kept in memory.
 */
public final class TemporaryFileReconstructionStorageConfiguration
        implements Serializable, Copyable<TemporaryFileReconstructionStorageConfiguration> {

    /**
     * Default value of whether cameras are kept in temporary files.
     */
    public static final boolean DEFAULT_CAMERAS_ON_DISK = false;

    /**
     * Default value of whether points are kept in temporary files.
     */
    public static final boolean DEFAULT_POINTS_ON_DISK = false;

    /**
     * Default value of whether samples are kept in temporary files.
     */
    public static final boolean DEFAULT_SAMPLES_ON_DISK = false;

    /**
     * Default value of the maximum number of cameras kept in memory when they are kept in temporary files.
     */
    public static final int DEFAULT_MAX_CAMERAS_IN_MEMORY = 100;

    /**
     * Default value of the maximum number of points kept in memory when they are kept in temporary files.
     */
    public static final int DEFAULT_MAX_POINTS_IN_MEMORY = 10_000;

    /**
     * Default value of the maximum number of samples kept in memory when they are kept in temporary files.
     */
    public static final int DEFAULT_MAX_SAMPLES_IN_MEMORY = 10_000;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = -5368886576651245786L;

    /**
     * Whether cameras are kept in temporary files.
     */
    private boolean camerasOnDisk = DEFAULT_CAMERAS_ON_DISK;

    /**
     * Whether points are kept in temporary files.
     */
    private boolean pointsOnDisk = DEFAULT_POINTS_ON_DISK;

    /**
     * Whether samples are kept in temporary files.
     */
    private boolean samplesOnDisk = DEFAULT_SAMPLES_ON_DISK;

    /**
     * Directory of the temporary files, or null to use the temporary directory of the system. It is kept as a file
     * because paths cannot be serialized.
     */
    private File directory;

    /**
     * Maximum number of cameras kept in memory when they are kept in temporary files.
     */
    private int maxCamerasInMemory = DEFAULT_MAX_CAMERAS_IN_MEMORY;

    /**
     * Maximum number of points kept in memory when they are kept in temporary files.
     */
    private int maxPointsInMemory = DEFAULT_MAX_POINTS_IN_MEMORY;

    /**
     * Maximum number of samples kept in memory when they are kept in temporary files.
     */
    private int maxSamplesInMemory = DEFAULT_MAX_SAMPLES_IN_MEMORY;

    /**
     * Creates a configuration with default values.
     */
    public TemporaryFileReconstructionStorageConfiguration() {
    }

    /**
     * Creates a configuration copying every option of another one, as done by
     * {@link #copyFrom(TemporaryFileReconstructionStorageConfiguration)}.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    public TemporaryFileReconstructionStorageConfiguration(
            final TemporaryFileReconstructionStorageConfiguration other) {
        copyState(other);
    }

    /**
     * Creates a configuration with default values.
     *
     * @return configuration instance.
     */
    public static TemporaryFileReconstructionStorageConfiguration make() {
        return new TemporaryFileReconstructionStorageConfiguration();
    }

    /**
     * Creates a copy of this configuration having every option with the same value. Changing options of either instance
     * does not affect the other one. The directory is immutable, so it is shared.
     *
     * @return a new configuration with the same options.
     */
    @Override
    public TemporaryFileReconstructionStorageConfiguration copy() {
        return new TemporaryFileReconstructionStorageConfiguration(this);
    }

    /**
     * Copies every option of provided configuration into this instance, replacing its whole state.
     * <p>
     * The directory is immutable, so it is shared with the other configuration.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    @Override
    public void copyFrom(final TemporaryFileReconstructionStorageConfiguration other) {
        copyState(other);
    }

    /**
     * Copies every option of this instance into provided configuration, as done by
     * {@link #copyFrom(TemporaryFileReconstructionStorageConfiguration)}.
     *
     * @param result configuration to copy into.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    @Override
    public void copyTo(final TemporaryFileReconstructionStorageConfiguration result) {
        result.copyFrom(this);
    }

    /**
     * Gets whether cameras are kept in temporary files.
     *
     * @return whether cameras are kept in temporary files.
     */
    public boolean isCamerasOnDisk() {
        return camerasOnDisk;
    }

    /**
     * Sets whether cameras are kept in temporary files.
     *
     * @param camerasOnDisk whether cameras are kept in temporary files.
     * @return this instance so that methods can be easily chained.
     */
    public TemporaryFileReconstructionStorageConfiguration setCamerasOnDisk(final boolean camerasOnDisk) {
        this.camerasOnDisk = camerasOnDisk;
        return this;
    }

    /**
     * Gets whether points are kept in temporary files.
     *
     * @return whether points are kept in temporary files.
     */
    public boolean isPointsOnDisk() {
        return pointsOnDisk;
    }

    /**
     * Sets whether points are kept in temporary files.
     *
     * @param pointsOnDisk whether points are kept in temporary files.
     * @return this instance so that methods can be easily chained.
     */
    public TemporaryFileReconstructionStorageConfiguration setPointsOnDisk(final boolean pointsOnDisk) {
        this.pointsOnDisk = pointsOnDisk;
        return this;
    }

    /**
     * Gets whether samples are kept in temporary files.
     *
     * @return whether samples are kept in temporary files.
     */
    public boolean isSamplesOnDisk() {
        return samplesOnDisk;
    }

    /**
     * Sets whether samples are kept in temporary files.
     *
     * @param samplesOnDisk whether samples are kept in temporary files.
     * @return this instance so that methods can be easily chained.
     */
    public TemporaryFileReconstructionStorageConfiguration setSamplesOnDisk(final boolean samplesOnDisk) {
        this.samplesOnDisk = samplesOnDisk;
        return this;
    }

    /**
     * Gets the directory where temporary files are created.
     *
     * @return directory of the temporary files, or null to use the temporary directory of the system.
     */
    public Path getDirectory() {
        return directory != null ? directory.toPath() : null;
    }

    /**
     * Sets the directory where temporary files are created. It is not created by the storage, so it must exist when the
     * first data is stored.
     *
     * @param directory directory of the default file system, or null to use the temporary directory of the system.
     * @return this instance so that methods can be easily chained.
     * @throws UnsupportedOperationException if the path belongs to another file system.
     */
    public TemporaryFileReconstructionStorageConfiguration setDirectory(final Path directory) {
        this.directory = directory != null ? directory.toFile() : null;
        return this;
    }

    /**
     * Gets the maximum number of cameras kept in memory when they are kept in temporary files.
     *
     * @return maximum number of cameras kept in memory.
     */
    public int getMaxCamerasInMemory() {
        return maxCamerasInMemory;
    }

    /**
     * Sets the maximum number of cameras kept in memory when they are kept in temporary files. It is not used
     * otherwise. Must be 1 or greater.
     *
     * @param maxCamerasInMemory maximum number of cameras kept in memory.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is less than 1.
     */
    public TemporaryFileReconstructionStorageConfiguration setMaxCamerasInMemory(final int maxCamerasInMemory) {
        if (maxCamerasInMemory < 1) {
            throw new IllegalArgumentException("maxCamerasInMemory must be 1 or greater");
        }
        this.maxCamerasInMemory = maxCamerasInMemory;
        return this;
    }

    /**
     * Gets the maximum number of points kept in memory when they are kept in temporary files.
     *
     * @return maximum number of points kept in memory.
     */
    public int getMaxPointsInMemory() {
        return maxPointsInMemory;
    }

    /**
     * Sets the maximum number of points kept in memory when they are kept in temporary files. It is not used otherwise.
     * Must be 1 or greater.
     *
     * @param maxPointsInMemory maximum number of points kept in memory.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is less than 1.
     */
    public TemporaryFileReconstructionStorageConfiguration setMaxPointsInMemory(final int maxPointsInMemory) {
        if (maxPointsInMemory < 1) {
            throw new IllegalArgumentException("maxPointsInMemory must be 1 or greater");
        }
        this.maxPointsInMemory = maxPointsInMemory;
        return this;
    }

    /**
     * Gets the maximum number of samples kept in memory when they are kept in temporary files.
     *
     * @return maximum number of samples kept in memory.
     */
    public int getMaxSamplesInMemory() {
        return maxSamplesInMemory;
    }

    /**
     * Sets the maximum number of samples kept in memory when they are kept in temporary files. It is not used
     * otherwise. Must be 1 or greater.
     *
     * @param maxSamplesInMemory maximum number of samples kept in memory.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is less than 1.
     */
    public TemporaryFileReconstructionStorageConfiguration setMaxSamplesInMemory(final int maxSamplesInMemory) {
        if (maxSamplesInMemory < 1) {
            throw new IllegalArgumentException("maxSamplesInMemory must be 1 or greater");
        }
        this.maxSamplesInMemory = maxSamplesInMemory;
        return this;
    }

    /**
     * Copies every option of provided configuration into this instance. Copying a configuration into itself has no
     * effect.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    private void copyState(final TemporaryFileReconstructionStorageConfiguration other) {
        if (other == this) {
            return;
        }
        camerasOnDisk = other.camerasOnDisk;
        pointsOnDisk = other.pointsOnDisk;
        samplesOnDisk = other.samplesOnDisk;
        directory = other.directory;
        maxCamerasInMemory = other.maxCamerasInMemory;
        maxPointsInMemory = other.maxPointsInMemory;
        maxSamplesInMemory = other.maxSamplesInMemory;
    }
}
