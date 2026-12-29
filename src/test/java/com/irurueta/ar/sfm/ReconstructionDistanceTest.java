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

import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * Tests for {@link ReconstructionDistance}.
 */
class ReconstructionDistanceTest {

    /**
     * Distance of the tested instance.
     */
    private static final double DISTANCE = 5.0;

    /**
     * Variance of the tested instance.
     */
    private static final double VARIANCE = 0.25;

    /**
     * Standard deviation of the tested instance.
     */
    private static final double STANDARD_DEVIATION = 0.5;

    /**
     * The provided values are returned, and the standard deviation is the square root of the variance.
     */
    @Test
    void constructor_whenValuesProvided_returnsThem() {
        final var result = new ReconstructionDistance(
                DISTANCE, VARIANCE, ReconstructionDistanceCorrelationMode.CORRELATED);

        assertEquals(DISTANCE, result.getDistance(), 0.0);
        assertEquals(VARIANCE, result.getVariance(), 0.0);
        assertEquals(STANDARD_DEVIATION, result.getStandardDeviation(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.CORRELATED, result.getCorrelationMode());
    }
}
