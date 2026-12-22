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
package com.irurueta.ar.calibration;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for {@link Pattern2DType}.
 */
class Pattern2DTypeTest {

    /**
     * Name that does not match any constant of the enumeration.
     */
    private static final String UNKNOWN_NAME = "UNKNOWN";

    /**
     * Checks that all constants are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsConstantsInDeclarationOrder() {
        final var expected = new Pattern2DType[]{
                Pattern2DType.CIRCLES,
                Pattern2DType.QR
        };

        assertArrayEquals(expected, Pattern2DType.values());
    }

    /**
     * Checks that each constant is obtained from its name.
     */
    @Test
    void valueOf_whenNameIsKnown_returnsConstant() {
        assertEquals(Pattern2DType.CIRCLES,
                Pattern2DType.valueOf("CIRCLES"));
        assertEquals(Pattern2DType.QR,
                Pattern2DType.valueOf("QR"));
    }

    /**
     * Checks that an unknown name is rejected.
     */
    @Test
    void valueOf_whenNameIsUnknown_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> Pattern2DType.valueOf(UNKNOWN_NAME));
    }
}
