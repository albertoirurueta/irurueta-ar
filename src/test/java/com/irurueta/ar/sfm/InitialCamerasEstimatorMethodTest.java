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
 * Tests for {@link InitialCamerasEstimatorMethod}.
 */
class InitialCamerasEstimatorMethodTest {

    /**
     * Checks that all constants are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsAllConstantsInOrder() {
        final var expected = new InitialCamerasEstimatorMethod[]{
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX,
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC,
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC,
                InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX
        };

        assertArrayEquals(expected, InitialCamerasEstimatorMethod.values());
    }

    /**
     * Checks that each constant is obtained from its name.
     */
    @Test
    void valueOf_whenNameExists_returnsConstant() {
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX,
                InitialCamerasEstimatorMethod.valueOf("DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX"));
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC,
                InitialCamerasEstimatorMethod.valueOf("DUAL_ABSOLUTE_QUADRIC"));
        assertEquals(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC,
                InitialCamerasEstimatorMethod.valueOf("DUAL_IMAGE_OF_ABSOLUTE_CONIC"));
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX,
                InitialCamerasEstimatorMethod.valueOf("ESSENTIAL_MATRIX"));
    }
}
