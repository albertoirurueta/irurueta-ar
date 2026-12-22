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
package com.irurueta.ar.epipolar;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link CorrectorType}.
 */
class CorrectorTypeTest {

    /**
     * Checks that all values are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsAllValuesInOrder() {
        assertArrayEquals(new CorrectorType[]{
                CorrectorType.SAMPSON_CORRECTOR,
                CorrectorType.GOLD_STANDARD
        }, CorrectorType.values());
    }

    /**
     * Checks that every value is obtained from its name.
     */
    @Test
    void valueOf_whenKnownName_returnsValue() {
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, CorrectorType.valueOf("SAMPSON_CORRECTOR"));
        assertEquals(CorrectorType.GOLD_STANDARD, CorrectorType.valueOf("GOLD_STANDARD"));
    }

    /**
     * Checks that an unknown name is rejected.
     */
    @Test
    void valueOf_whenUnknownName_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> CorrectorType.valueOf("UNKNOWN"));
    }
}
