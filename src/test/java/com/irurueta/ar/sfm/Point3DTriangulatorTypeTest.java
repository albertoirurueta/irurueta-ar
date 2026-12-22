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
 * Tests for {@link Point3DTriangulatorType}.
 */
class Point3DTriangulatorTypeTest {

    /**
     * Checks that all constants are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsAllConstantsInOrder() {
        final var expected = new Point3DTriangulatorType[]{
                Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR,
                Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR,
                Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR,
                Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR
        };

        assertArrayEquals(expected, Point3DTriangulatorType.values());
    }

    /**
     * Checks that each constant is obtained from its name.
     */
    @Test
    void valueOf_whenNameExists_returnsConstant() {
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR,
                Point3DTriangulatorType.valueOf("LMSE_HOMOGENEOUS_TRIANGULATOR"));
        assertEquals(Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR,
                Point3DTriangulatorType.valueOf("LMSE_INHOMOGENEOUS_TRIANGULATOR"));
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR,
                Point3DTriangulatorType.valueOf("WEIGHTED_HOMOGENEOUS_TRIANGULATOR"));
        assertEquals(Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR,
                Point3DTriangulatorType.valueOf("WEIGHTED_INHOMOGENEOUS_TRIANGULATOR"));
    }
}
