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
import java.util.Map;

/**
 * A map that never holds more than a maximum number of entries. When an entry has to be added to a full cache, the one
 * that was used the longest time ago is removed first, so the maximum is not exceeded even for an instant.
 * <p>
 * This class is not thread safe.
 *
 * @param <K> type of the keys.
 * @param <V> type of the values.
 */
final class LruCache<K, V> {

    /**
     * Initial capacity of the map.
     */
    private static final int INITIAL_CAPACITY = 16;

    /**
     * Load factor of the map.
     */
    private static final float LOAD_FACTOR = 0.75f;

    /**
     * Entries, from the one used the longest time ago to the one used last.
     */
    private final Map<K, V> entries = new LinkedHashMap<>(INITIAL_CAPACITY, LOAD_FACTOR, true);

    /**
     * Maximum number of entries.
     */
    private final int maxSize;

    /**
     * Highest number of entries that have been held at once.
     */
    private int highestSize;

    /**
     * Creates an empty cache.
     *
     * @param maxSize maximum number of entries, which must be 1 or greater.
     * @throws IllegalArgumentException if the maximum is less than 1.
     */
    LruCache(final int maxSize) {
        if (maxSize < 1) {
            throw new IllegalArgumentException("maxSize must be 1 or greater");
        }
        this.maxSize = maxSize;
    }

    /**
     * Gets the value of a key, which becomes the one used last.
     *
     * @param key key of the value.
     * @return the value, or null if the cache does not hold it.
     */
    V get(final K key) {
        return entries.get(key);
    }

    /**
     * Adds or replaces the value of a key, removing before the entry used the longest time ago if there is no room.
     *
     * @param key   key of the value.
     * @param value value, which must not be null.
     */
    void put(final K key, final V value) {
        if (entries.size() == maxSize && !entries.containsKey(key)) {
            final var eldest = entries.keySet().iterator();
            eldest.next();
            eldest.remove();
        }
        entries.put(key, value);
        highestSize = Math.max(highestSize, entries.size());
    }

    /**
     * Removes the value of a key, if the cache holds it.
     *
     * @param key key of the value.
     */
    void remove(final K key) {
        entries.remove(key);
    }

    /**
     * Removes all entries. The highest number of entries held is not forgotten.
     */
    void clear() {
        entries.clear();
    }

    /**
     * Gets the maximum number of entries.
     *
     * @return maximum number of entries.
     */
    int getMaxSize() {
        return maxSize;
    }

    /**
     * Gets the highest number of entries that have been held at once.
     *
     * @return highest number of entries held.
     */
    int getHighestSize() {
        return highestSize;
    }
}
