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
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Elements of one kind kept in a {@link RecordFile}, with a cache of the ones used last. Each element is identified by
 * the record given when it is added.
 * <p>
 * The color of an element, if any, is kept in a second file, which is only created when there is a color. A record keeps
 * the same record for its color for as long as the files exist.
 * <p>
 * Elements are written at once, so removing one from the cache never writes. The cache holds copies of the elements that
 * are written, so changing an instance after writing it does not change what is read.
 * <p>
 * This class is not thread safe.
 *
 * @param <T> type of the elements.
 */
final class CachedRecords<T> {

    /**
     * Record of an element that does not exist.
     */
    static final int NO_RECORD = -1;

    /**
     * Number of records for which there is room before the array grows for the first time.
     */
    private static final int INITIAL_RECORDS = 16;

    /**
     * Converts the elements.
     */
    private final Format<T> format;

    /**
     * Records of the elements.
     */
    private final RecordFile records;

    /**
     * Records of the colors.
     */
    private final RecordFile colors;

    /**
     * Copies of the elements used last, by record.
     */
    private final LruCache<Integer, T> cache;

    /**
     * For each record, the record of its color plus one, or zero if it has never had a color.
     */
    private int[] colorSlots = new int[INITIAL_RECORDS];

    /**
     * Creates an empty instance without creating any file.
     *
     * @param format    converts the elements.
     * @param directory directory of the files, or null to use the temporary directory of the system.
     * @param prefix    prefix of the names of the files.
     * @param factory   creates and opens the files.
     * @param maxSize   maximum number of elements kept in the cache, which must be 1 or greater.
     * @throws IllegalArgumentException if the maximum is less than 1.
     */
    CachedRecords(final Format<T> format, final Path directory, final String prefix,
                  final TemporaryFileFactory factory, final int maxSize) {
        this.format = format;
        records = new RecordFile(directory, prefix + "-", factory);
        colors = new RecordFile(directory, prefix + "-colors-", factory);
        cache = new LruCache<>(maxSize);
    }

    /**
     * Writes a new element.
     *
     * @param element element to be written.
     * @return record of the element. Records are consecutive and start at zero.
     * @throws ReconstructionStorageException if the element cannot be written.
     */
    int add(final T element) {
        final var colorData = encodeColor(element);
        var colorPosition = ReconstructionCodec.NO_COLOR;
        if (colorData != null) {
            colorPosition = colors.append(colorData);
        }
        final var data = format.encode(element, colorPosition);
        final var result = records.append(data);

        if (result >= colorSlots.length) {
            colorSlots = Arrays.copyOf(colorSlots, Math.max(2 * colorSlots.length, result + 1));
        }
        colorSlots[result] = colorPosition + 1;
        cache.put(result, copy(data, colorData));
        return result;
    }

    /**
     * Replaces an element.
     *
     * @param record  record of the element.
     * @param element new content of the element.
     * @throws ReconstructionStorageException if the element cannot be written.
     */
    void set(final int record, final T element) {
        cache.remove(record);
        final var colorData = encodeColor(element);
        var colorPosition = ReconstructionCodec.NO_COLOR;
        if (colorData != null) {
            colorPosition = colorSlots[record] - 1;
            if (colorPosition == ReconstructionCodec.NO_COLOR) {
                colorPosition = colors.append(colorData);
                colorSlots[record] = colorPosition + 1;
            } else {
                colors.replace(colorPosition, colorData);
            }
        }
        final var data = format.encode(element, colorPosition);
        records.replace(record, data);
        cache.put(record, copy(data, colorData));
    }

    /**
     * Gets an element, keeping it in the cache.
     *
     * @param record record of the element.
     * @return the element.
     * @throws ReconstructionStorageException if the element cannot be read.
     */
    T get(final int record) {
        return get(new int[]{record}).getFirst();
    }

    /**
     * Gets several elements. Those that are not in the cache are read at once and then kept in it, as long as there is
     * room.
     *
     * @param requested records of the elements, in any order. {@link #NO_RECORD} stands for no element.
     * @return an unmodifiable list with the element of each record, or null for {@link #NO_RECORD}.
     * @throws ReconstructionStorageException if the elements cannot be read.
     */
    List<T> get(final int[] requested) {
        final var result = new ArrayList<T>(Collections.nCopies(requested.length, null));
        final var missing = new int[requested.length];
        var count = 0;
        for (var i = 0; i < requested.length; i++) {
            if (requested[i] == NO_RECORD) {
                continue;
            }
            final var cached = cache.get(requested[i]);
            if (cached != null) {
                result.set(i, cached);
            } else {
                missing[count++] = i;
            }
        }
        if (count > 0) {
            load(requested, Arrays.copyOf(missing, count), result);
        }
        return Collections.unmodifiableList(result);
    }

    /**
     * Gets an element without keeping it in the cache.
     *
     * @param record record of the element.
     * @return the element, which might not have its color.
     * @throws ReconstructionStorageException if the element cannot be read.
     */
    T peek(final int record) {
        final var cached = cache.get(record);
        return cached != null ? cached : format.decode(records.read(record));
    }

    /**
     * Removes an element from the cache, without changing the files.
     *
     * @param record record of the element.
     */
    void evict(final int record) {
        cache.remove(record);
    }

    /**
     * Empties the cache and deletes the files. New files are created by the next element that is added.
     *
     * @throws ReconstructionStorageException if a file cannot be deleted.
     */
    void clear() {
        cache.clear();
        colorSlots = new int[INITIAL_RECORDS];
        try {
            records.delete();
        } finally {
            colors.delete();
        }
    }

    /**
     * Gets the maximum number of elements kept in the cache.
     *
     * @return maximum number of elements kept in the cache.
     */
    int getMaxCachedCount() {
        return cache.getMaxSize();
    }

    /**
     * Gets the highest number of elements that the cache has held at once.
     *
     * @return highest number of elements held by the cache.
     */
    int getHighestCachedCount() {
        return cache.getHighestSize();
    }

    /**
     * Converts the color of an element to bytes.
     *
     * @param element an element.
     * @return the record of its color, or null if it has no color.
     * @throws ReconstructionStorageException if the color cannot be converted.
     */
    private byte[] encodeColor(final T element) {
        final var color = format.getColorData(element);
        return color != null ? ReconstructionCodec.encodeColor(color) : null;
    }

    /**
     * Creates an element from its records.
     *
     * @param data      record of the element.
     * @param colorData record of its color, or null if it has no color.
     * @return a new element.
     * @throws ReconstructionStorageException if the records cannot be converted.
     */
    private T copy(final byte[] data, final byte[] colorData) {
        final var result = format.decode(data);
        if (colorData != null) {
            format.setColorData(result, ReconstructionCodec.decodeColor(colorData));
        }
        return result;
    }

    /**
     * Reads the elements that are not in the cache and keeps them in it.
     *
     * @param requested records of all requested elements.
     * @param missing   positions within requested of the elements to be read.
     * @param result    where each element is set, at its position.
     * @throws ReconstructionStorageException if the elements cannot be read.
     */
    private void load(final int[] requested, final int[] missing, final List<T> result) {
        final var data = records.read(Arrays.stream(missing).map(i -> requested[i]).toArray());
        final var colorData = colors.read(data.stream()
                .mapToInt(format::getColorPosition)
                .filter(position -> position != ReconstructionCodec.NO_COLOR)
                .toArray());

        var color = 0;
        for (var i = 0; i < missing.length; i++) {
            final var content = data.get(i);
            final var hasColor = format.getColorPosition(content) != ReconstructionCodec.NO_COLOR;
            final var element = copy(content, hasColor ? colorData.get(color++) : null);
            cache.put(requested[missing[i]], element);
            result.set(missing[i], element);
        }
    }

    /**
     * Converts elements of one kind to records and back.
     *
     * @param <T> type of the elements.
     */
    interface Format<T> {

        /**
         * Converts an element to bytes, without its color.
         *
         * @param element       element to be converted.
         * @param colorPosition record of the color of the element, or {@link ReconstructionCodec#NO_COLOR}.
         * @return record of the element.
         * @throws ReconstructionStorageException if the element cannot be converted.
         */
        byte[] encode(T element, int colorPosition);

        /**
         * Converts a record back to an element without color.
         *
         * @param data record of the element.
         * @return a new element.
         * @throws ReconstructionStorageException if the record cannot be converted.
         */
        T decode(byte[] data);

        /**
         * Gets the record of the color held by a record of an element.
         *
         * @param data record of an element.
         * @return record of the color, or {@link ReconstructionCodec#NO_COLOR}.
         */
        default int getColorPosition(final byte[] data) {
            return ReconstructionCodec.NO_COLOR;
        }

        /**
         * Gets the color of an element.
         *
         * @param element an element.
         * @return its color, or null if it has none.
         */
        default PointColorData getColorData(final T element) {
            return null;
        }

        /**
         * Sets the color of an element. It does nothing for elements that have no color.
         *
         * @param element   an element.
         * @param colorData its color.
         */
        default void setColorData(final T element, final PointColorData colorData) {
            // elements without color keep nothing
        }
    }
}
