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
package com.irurueta.ar.calibration.estimators;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for {@link DualAbsoluteQuadricEstimatorType}.
 */
class DualAbsoluteQuadricEstimatorTypeTest {

    /**
     * Name that does not match any constant of the enumeration.
     */
    private static final String UNKNOWN_NAME = "UNKNOWN";

    /**
     * Checks that all constants are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsConstantsInDeclarationOrder() {
        final var expected = new DualAbsoluteQuadricEstimatorType[]{
                DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR,
                DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR
        };

        assertArrayEquals(expected, DualAbsoluteQuadricEstimatorType.values());
    }

    /**
     * Checks that each constant is obtained from its name.
     */
    @Test
    void valueOf_whenNameIsKnown_returnsConstant() {
        assertEquals(DualAbsoluteQuadricEstimatorType.LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR,
                DualAbsoluteQuadricEstimatorType.valueOf("LMSE_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR"));
        assertEquals(DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR,
                DualAbsoluteQuadricEstimatorType.valueOf("WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR"));
    }

    /**
     * Checks that an unknown name is rejected.
     */
    @Test
    void valueOf_whenNameIsUnknown_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> DualAbsoluteQuadricEstimatorType.valueOf(UNKNOWN_NAME));
    }
}
