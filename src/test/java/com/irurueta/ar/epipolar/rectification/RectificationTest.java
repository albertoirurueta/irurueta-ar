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
package com.irurueta.ar.epipolar.rectification;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.mockito.Mockito.mock;

/**
 * Tests for {@link Rectification}.
 */
class RectificationTest {

    /**
     * Width of the rectified images.
     */
    private static final int WIDTH = 800;

    /**
     * Height of the rectified images.
     */
    private static final int HEIGHT = 600;

    /**
     * The values provided to the constructor are returned by the getters.
     */
    @Test
    void constructor_whenValuesProvided_returnsThem() {
        final var leftMapping = mock(RectificationMapping.class);
        final var rightMapping = mock(RectificationMapping.class);

        final var rectification = new Rectification(RectifierMethod.POLAR, leftMapping, rightMapping, WIDTH, HEIGHT);

        assertEquals(RectifierMethod.POLAR, rectification.getMethod());
        assertSame(leftMapping, rectification.getLeftMapping());
        assertSame(rightMapping, rectification.getRightMapping());
        assertEquals(WIDTH, rectification.getWidth());
        assertEquals(HEIGHT, rectification.getHeight());
    }
}
