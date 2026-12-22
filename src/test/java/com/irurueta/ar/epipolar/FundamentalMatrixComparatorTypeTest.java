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
 * Tests for {@link FundamentalMatrixComparatorType}.
 */
class FundamentalMatrixComparatorTypeTest {

    /**
     * Checks that all values are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsAllValuesInOrder() {
        assertArrayEquals(new FundamentalMatrixComparatorType[]{
                FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR,
                FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR
        }, FundamentalMatrixComparatorType.values());
    }

    /**
     * Checks that every value is obtained from its name.
     */
    @Test
    void valueOf_whenKnownName_returnsValue() {
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR,
                FundamentalMatrixComparatorType.valueOf("ALGEBRAIC_COMPARATOR"));
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR,
                FundamentalMatrixComparatorType.valueOf("EPIPOLAR_DISTANCE_COMPARATOR"));
    }

    /**
     * Checks that an unknown name is rejected.
     */
    @Test
    void valueOf_whenUnknownName_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> FundamentalMatrixComparatorType.valueOf("UNKNOWN"));
    }
}
