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
package com.irurueta.ar.epipolar.estimators;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link FundamentalMatrixEstimatorMethod}.
 */
class FundamentalMatrixEstimatorMethodTest {

    /**
     * Checks that all values are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsAllValuesInOrder() {
        assertArrayEquals(new FundamentalMatrixEstimatorMethod[]{
                FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM,
                FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM
        }, FundamentalMatrixEstimatorMethod.values());
    }

    /**
     * Checks that every value is obtained from its name.
     */
    @Test
    void valueOf_whenKnownName_returnsValue() {
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                FundamentalMatrixEstimatorMethod.valueOf("SEVEN_POINTS_ALGORITHM"));
        assertEquals(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM,
                FundamentalMatrixEstimatorMethod.valueOf("EIGHT_POINTS_ALGORITHM"));
        assertEquals(FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM,
                FundamentalMatrixEstimatorMethod.valueOf("AFFINE_ALGORITHM"));
    }

    /**
     * Checks that an unknown name is rejected.
     */
    @Test
    void valueOf_whenUnknownName_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> FundamentalMatrixEstimatorMethod.valueOf("UNKNOWN"));
    }
}
