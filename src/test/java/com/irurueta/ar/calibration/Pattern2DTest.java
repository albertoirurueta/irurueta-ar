/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.Copyable;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link Pattern2D}.
 */
class Pattern2DTest {

    /**
     * Checks that a QR pattern is created for its type.
     */
    @Test
    void create_whenQrType_returnsQrPattern() {
        final var pattern = Pattern2D.create(Pattern2DType.QR);

        assertEquals(Pattern2DType.QR, pattern.getType());
        assertInstanceOf(QRPattern2D.class, pattern);
    }

    /**
     * Checks that a circles pattern is created for its type.
     */
    @Test
    void create_whenCirclesType_returnsCirclesPattern() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);

        assertEquals(Pattern2DType.CIRCLES, pattern.getType());
        assertInstanceOf(CirclesPattern2D.class, pattern);
    }

    /**
     * Checks that patterns are copyable.
     */
    @Test
    void create_whenAnyType_returnsCopyablePattern() {
        for (final var type : Pattern2DType.values()) {
            assertInstanceOf(Copyable.class, Pattern2D.create(type));
        }
    }

    /**
     * Checks that copying to another pattern makes the result copy from this one.
     */
    @Test
    void copyTo_whenResultProvided_callsCopyFromOnResult() {
        final var pattern = mock(Pattern2D.class, CALLS_REAL_METHODS);
        final var result = mock(Pattern2D.class);

        pattern.copyTo(result);

        verify(result).copyFrom(pattern);
    }

    /**
     * Checks that copying to a null pattern is rejected.
     */
    @Test
    void copyTo_whenResultIsNull_throwsNullPointerException() {
        final var pattern = mock(Pattern2D.class, CALLS_REAL_METHODS);

        assertThrows(NullPointerException.class, () -> pattern.copyTo(null));
    }
}
