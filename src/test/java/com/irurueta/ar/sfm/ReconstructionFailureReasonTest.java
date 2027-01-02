/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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
 * Tests for {@link ReconstructionFailureReason}.
 */
class ReconstructionFailureReasonTest {

    /**
     * Checks that all constants are returned in declaration order.
     */
    @Test
    void values_whenCalled_returnsAllConstantsInOrder() {
        final var expected = new ReconstructionFailureReason[]{
                ReconstructionFailureReason.NOT_ENOUGH_SAMPLES,
                ReconstructionFailureReason.INVALID_SAMPLES_OR_MATCHES,
                ReconstructionFailureReason.NOT_ENOUGH_MATCHES,
                ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED,
                ReconstructionFailureReason.MISSING_INTRINSIC_PARAMETERS,
                ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED,
                ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED,
                ReconstructionFailureReason.QUALITY_BELOW_MINIMUM,
                ReconstructionFailureReason.PARALLAX_TOO_LOW,
                ReconstructionFailureReason.ADJUSTMENT_FAILED,
                ReconstructionFailureReason.POST_PROCESSING_FAILED,
                ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE,
                ReconstructionFailureReason.LISTENER_EXCEPTION,
                ReconstructionFailureReason.STORAGE_EXCEPTION,
                ReconstructionFailureReason.LIMIT_REACHED,
                ReconstructionFailureReason.OTHER
        };

        assertArrayEquals(expected, ReconstructionFailureReason.values());
    }

    /**
     * Checks that each constant is obtained from its name.
     */
    @Test
    void valueOf_whenNameExists_returnsConstant() {
        for (final var reason : ReconstructionFailureReason.values()) {
            assertEquals(reason, ReconstructionFailureReason.valueOf(reason.name()));
        }
    }
}
