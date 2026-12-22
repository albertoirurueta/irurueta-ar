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
 * Tests for {@link ImageOfAbsoluteConicEstimatorType}.
 */
class ImageOfAbsoluteConicEstimatorTypeTest {

    /**
     * Name that does not match any constant of the enumeration.
     */
    private static final String UNKNOWN_NAME = "UNKNOWN";

    /**
     * Checks that all constants are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsConstantsInDeclarationOrder() {
        final var expected = new ImageOfAbsoluteConicEstimatorType[]{
                ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR,
                ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR
        };

        assertArrayEquals(expected, ImageOfAbsoluteConicEstimatorType.values());
    }

    /**
     * Checks that each constant is obtained from its name.
     */
    @Test
    void valueOf_whenNameIsKnown_returnsConstant() {
        assertEquals(ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR,
                ImageOfAbsoluteConicEstimatorType.valueOf("LMSE_IAC_ESTIMATOR"));
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR,
                ImageOfAbsoluteConicEstimatorType.valueOf("WEIGHTED_IAC_ESTIMATOR"));
    }

    /**
     * Checks that an unknown name is rejected.
     */
    @Test
    void valueOf_whenNameIsUnknown_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class, () -> ImageOfAbsoluteConicEstimatorType.valueOf(UNKNOWN_NAME));
    }
}
