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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link StepOutcome}.
 */
class StepOutcomeTest {

    /**
     * Value of a successful step.
     */
    private static final String VALUE = "value";

    /**
     * Checks that a successful outcome only has a value.
     */
    @Test
    void success_whenValue_keepsValueAndIsNotFailure() {
        final var outcome = StepOutcome.success(VALUE);

        assertSame(VALUE, outcome.value());
        assertNull(outcome.reason());
        assertNull(outcome.cause());
        assertFalse(outcome.isFailure());
    }

    /**
     * Checks that a failure without exception has no cause.
     */
    @Test
    void failure_whenNoCause_keepsReasonOnly() {
        final var outcome = StepOutcome.<String>failure(ReconstructionFailureReason.OTHER, null);

        assertNull(outcome.value());
        assertEquals(ReconstructionFailureReason.OTHER, outcome.reason());
        assertNull(outcome.cause());
        assertTrue(outcome.isFailure());
    }

    /**
     * Checks that a runtime exception is kept as the cause.
     */
    @Test
    void failure_whenRuntimeException_keepsSameInstance() {
        final var cause = new IllegalStateException();

        final var outcome = StepOutcome.<String>failure(ReconstructionFailureReason.OTHER, cause);

        assertSame(cause, outcome.cause());
    }

    /**
     * Checks that a checked exception is wrapped.
     */
    @Test
    void failure_whenCheckedException_wrapsIt() {
        final var cause = new Exception();

        final var outcome = StepOutcome.<String>failure(ReconstructionFailureReason.OTHER, cause);

        assertInstanceOf(ReconstructionStepException.class, outcome.cause());
        assertSame(cause, outcome.cause().getCause());
    }

    /**
     * Checks that a failure needs a reason.
     */
    @Test
    void failure_whenNoReason_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> StepOutcome.failure(null, null));
    }
}
