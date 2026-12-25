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

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * Tests for {@link BundleAdjusterIntrinsicsMode}.
 */
class BundleAdjusterIntrinsicsModeTest {

    /**
     * All modes are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsAllModes() {
        assertArrayEquals(new BundleAdjusterIntrinsicsMode[]{
                BundleAdjusterIntrinsicsMode.FIXED,
                BundleAdjusterIntrinsicsMode.SHARED,
                BundleAdjusterIntrinsicsMode.PER_VIEW
        }, BundleAdjusterIntrinsicsMode.values());
    }

    /**
     * Each name is resolved to its mode.
     */
    @Test
    void valueOf_whenValidName_returnsMode() {
        assertEquals(BundleAdjusterIntrinsicsMode.FIXED, BundleAdjusterIntrinsicsMode.valueOf("FIXED"));
        assertEquals(BundleAdjusterIntrinsicsMode.SHARED, BundleAdjusterIntrinsicsMode.valueOf("SHARED"));
        assertEquals(BundleAdjusterIntrinsicsMode.PER_VIEW, BundleAdjusterIntrinsicsMode.valueOf("PER_VIEW"));
    }
}
