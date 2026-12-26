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
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Keeps reconstructed points in temporary files, with a cache of the ones used last. The ids of the points are kept in
 * memory besides the cache.
 * <p>
 * Returned instances must not be modified. Any method can throw {@link ReconstructionStorageException}.
 * <p>
 * This class is not thread safe.
 */
final class TemporaryFilePointStorage implements PointStorage {

    /**
     * Converts points.
     */
    private static final CachedRecords.Format<ReconstructedPoint3D> FORMAT = new CachedRecords.Format<>() {
        @Override
        public byte[] encode(final ReconstructedPoint3D point, final int colorPosition) {
            return ReconstructionCodec.encode(point, colorPosition);
        }

        @Override
        public ReconstructedPoint3D decode(final byte[] data) {
            return ReconstructionCodec.decodePoint(data);
        }

        @Override
        public int getColorPosition(final byte[] data) {
            return ReconstructionCodec.getColorPosition(data);
        }

        @Override
        public PointColorData getColorData(final ReconstructedPoint3D point) {
            return point.getColorData();
        }

        @Override
        public void setColorData(final ReconstructedPoint3D point, final PointColorData colorData) {
            point.setColorData(colorData);
        }
    };

    /**
     * Number of removed records for which there is room before the array grows for the first time.
     */
    private static final int INITIAL_REMOVED = 16;

    /**
     * Record of each point by id, in the order points were first put.
     */
    private final Map<String, Integer> index = new LinkedHashMap<>();

    /**
     * Points.
     */
    private final CachedRecords<ReconstructedPoint3D> points;

    /**
     * Records of removed points, which are reused by new points.
     */
    private int[] removed = new int[INITIAL_REMOVED];

    /**
     * Number of records of removed points.
     */
    private int removedCount;

    /**
     * Creates an empty storage without creating any file.
     *
     * @param directory directory of the files, or null to use the temporary directory of the system.
     * @param factory   creates and opens the files.
     * @param maxSize   maximum number of points kept in memory, which must be 1 or greater.
     */
    TemporaryFilePointStorage(final Path directory, final TemporaryFileFactory factory, final int maxSize) {
        points = new CachedRecords<>(FORMAT, directory, "points", factory, maxSize);
    }

    /**
     * {@inheritDoc}
     * Nothing is stored if any point has no id.
     *
     * @throws NullPointerException           if the list or any of its points is null.
     * @throws ReconstructionStorageException if a point has no id or cannot be written.
     */
    @Override
    public void putPoints(final List<ReconstructedPoint3D> newPoints) {
        for (final var point : newPoints) {
            if (point.getId() == null) {
                throw new ReconstructionStorageException("point without id");
            }
        }

        newPoints.forEach(this::putPoint);
    }

    @Override
    public void removePoint(final String pointId) {
        final var record = index.remove(pointId);
        if (record == null) {
            return;
        }

        points.evict(record);
        if (removedCount == removed.length) {
            removed = Arrays.copyOf(removed, 2 * removedCount);
        }
        removed[removedCount++] = record;
    }

    @Override
    public List<String> getPointIds() {
        return List.copyOf(index.keySet());
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the list is null.
     */
    @Override
    public List<ReconstructedPoint3D> getPoints(final List<String> pointIds) {
        return points.get(pointIds.stream()
                .mapToInt(id -> index.getOrDefault(id, CachedRecords.NO_RECORD))
                .toArray());
    }

    @Override
    public int getMaxPointsInMemory() {
        return points.getMaxCachedCount();
    }

    @Override
    public void clear() {
        index.clear();
        removed = new int[INITIAL_REMOVED];
        removedCount = 0;
        points.clear();
    }

    /**
     * Removes all points and deletes the files.
     */
    @Override
    public void close() {
        clear();
    }

    /**
     * Gets the highest number of points that have been kept in memory at once.
     *
     * @return highest number of points kept in memory.
     */
    int getHighestCachedCount() {
        return points.getHighestCachedCount();
    }

    /**
     * Stores a point, reusing the record of a removed one if the point is new.
     *
     * @param point point to be stored, having an id.
     * @throws ReconstructionStorageException if the point cannot be written.
     */
    private void putPoint(final ReconstructedPoint3D point) {
        final var id = point.getId();
        final var record = index.get(id);
        if (record != null) {
            points.set(record, point);
        } else if (removedCount > 0) {
            final var reused = removed[removedCount - 1];
            points.set(reused, point);
            removedCount--;
            index.put(id, reused);
        } else {
            index.put(id, points.add(point));
        }
    }
}
