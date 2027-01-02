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

import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

/**
 * Tests for {@link ReconstructionStepException}.
 */
class ReconstructionStepExceptionTest {

    /**
     * Checks that the cause given on construction is kept.
     */
    @Test
    void constructor_whenCause_keepsCause() {
        final var cause = new Exception();

        final var ex = new ReconstructionStepException(cause);

        assertSame(cause, ex.getCause());
    }

    /**
     * Checks that a runtime exception is not wrapped.
     */
    @Test
    void unchecked_whenRuntimeException_returnsSameInstance() {
        final var exception = new IllegalStateException();

        assertSame(exception, ReconstructionStepException.unchecked(exception));
    }

    /**
     * Checks that a checked exception is wrapped.
     */
    @Test
    void unchecked_whenCheckedException_wrapsIt() {
        final var exception = new Exception();

        final var result = ReconstructionStepException.unchecked(exception);

        assertInstanceOf(ReconstructionStepException.class, result);
        assertSame(exception, result.getCause());
    }

    /**
     * Checks that no exception is created when there is none.
     */
    @Test
    void unchecked_whenNull_returnsNull() {
        assertNull(ReconstructionStepException.unchecked(null));
    }
}
