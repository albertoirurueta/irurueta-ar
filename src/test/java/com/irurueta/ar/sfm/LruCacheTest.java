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

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests {@link LruCache}.
 */
class LruCacheTest {

    /**
     * Maximum number of entries.
     */
    private static final int MAXIMUM = 2;

    /**
     * Key of the first entry.
     */
    private static final int FIRST = 1;

    /**
     * Key of the second entry.
     */
    private static final int SECOND = 2;

    /**
     * Key of the third entry.
     */
    private static final int THIRD = 3;

    /**
     * A maximum below 1 is rejected.
     */
    @Test
    void constructor_whenMaximumIsZero_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> new LruCache<Integer, String>(0));
    }

    /**
     * The entry used the longest time ago is removed, and the maximum is never exceeded.
     */
    @Test
    void put_whenFull_removesLeastRecentlyUsed() {
        final var cache = new LruCache<Integer, String>(MAXIMUM);
        cache.put(FIRST, "a");
        cache.put(SECOND, "b");
        cache.get(FIRST);

        cache.put(THIRD, "c");

        assertNull(cache.get(SECOND));
        assertEquals("a", cache.get(FIRST));
        assertEquals("c", cache.get(THIRD));
        assertEquals(MAXIMUM, cache.getHighestSize());
        assertEquals(MAXIMUM, cache.getMaxSize());
    }

    /**
     * Replacing a value of a full cache removes no entry.
     */
    @Test
    void put_whenKeyExists_replacesValue() {
        final var cache = new LruCache<Integer, String>(MAXIMUM);
        cache.put(FIRST, "a");
        cache.put(SECOND, "b");

        cache.put(FIRST, "c");

        assertEquals("c", cache.get(FIRST));
        assertEquals("b", cache.get(SECOND));
    }

    /**
     * Removed and cleared entries are forgotten.
     */
    @Test
    void clear_whenEntries_removesThem() {
        final var cache = new LruCache<Integer, String>(MAXIMUM);
        cache.put(FIRST, "a");
        cache.put(SECOND, "b");

        cache.remove(FIRST);

        assertNull(cache.get(FIRST));

        cache.clear();

        assertNull(cache.get(SECOND));
        assertEquals(MAXIMUM, cache.getHighestSize());
    }
}
