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

import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.Deque;
import java.util.List;
import java.util.NavigableMap;
import java.util.TreeMap;

/**
 * Keeps cameras in a temporary file, with a cache of the ones used last. Only the view ids of the cameras are kept in
 * memory besides the cache.
 * <p>
 * Returned instances must not be modified. Any method can throw {@link ReconstructionStorageException}.
 * <p>
 * This class is not thread safe.
 */
final class TemporaryFileCameraStorage implements CameraStorage {

    /**
     * Converts cameras.
     */
    private static final CachedRecords.Format<EstimatedCamera> FORMAT = new CachedRecords.Format<>() {
        @Override
        public byte[] encode(final EstimatedCamera camera, final int colorPosition) {
            return ReconstructionCodec.encodeCamera(camera);
        }

        @Override
        public EstimatedCamera decode(final byte[] data) {
            return ReconstructionCodec.decodeCamera(data);
        }
    };

    /**
     * Record of the camera of each view.
     */
    private final NavigableMap<Integer, Integer> index = new TreeMap<>();

    /**
     * Cameras.
     */
    private final CachedRecords<EstimatedCamera> cameras;

    /**
     * Records of removed cameras, which are reused by new cameras.
     */
    private final Deque<Integer> removed = new ArrayDeque<>();

    /**
     * Creates an empty storage without creating any file.
     *
     * @param directory directory of the file, or null to use the temporary directory of the system.
     * @param factory   creates and opens the file.
     * @param maxSize   maximum number of cameras kept in memory, which must be 1 or greater.
     */
    TemporaryFileCameraStorage(final Path directory, final TemporaryFileFactory factory, final int maxSize) {
        cameras = new CachedRecords<>(FORMAT, directory, "cameras", factory, maxSize);
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the camera is null.
     */
    @Override
    public void putCamera(final EstimatedCamera camera) {
        final var viewId = camera.getViewId();
        final var record = index.get(viewId);
        if (record != null) {
            cameras.set(record, camera);
        } else if (!removed.isEmpty()) {
            final var reused = removed.peek();
            cameras.set(reused, camera);
            removed.pop();
            index.put(viewId, reused);
        } else {
            index.put(viewId, cameras.add(camera));
        }
    }

    @Override
    public EstimatedCamera getCamera(final int viewId) {
        final var record = index.get(viewId);
        return record != null ? cameras.get(record.intValue()) : null;
    }

    @Override
    public List<Integer> getViewIds() {
        return List.copyOf(index.keySet());
    }

    @Override
    public void removeCamera(final int viewId) {
        final var record = index.remove(viewId);
        if (record == null) {
            return;
        }

        cameras.evict(record);
        removed.push(record);
    }

    @Override
    public void clear() {
        index.clear();
        removed.clear();
        cameras.clear();
    }

    /**
     * Removes all cameras and deletes the file.
     */
    @Override
    public void close() {
        clear();
    }

    /**
     * Gets the highest number of cameras that have been kept in memory at once.
     *
     * @return highest number of cameras kept in memory.
     */
    int getHighestCachedCount() {
        return cameras.getHighestCachedCount();
    }
}
