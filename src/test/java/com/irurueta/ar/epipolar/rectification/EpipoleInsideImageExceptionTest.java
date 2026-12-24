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
package com.irurueta.ar.epipolar.rectification;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

/**
 * Tests for {@link EpipoleInsideImageException}.
 */
class EpipoleInsideImageExceptionTest {

    /**
     * Message used to build exceptions.
     */
    private static final String MESSAGE = "message";

    /**
     * Checks that an exception created without arguments has neither message nor cause.
     */
    @Test
    void constructor_whenNoArguments_createsInstance() {
        final var ex = new EpipoleInsideImageException();

        assertNull(ex.getMessage());
        assertNull(ex.getCause());
    }

    /**
     * Checks that an exception created with a message keeps it.
     */
    @Test
    void constructor_whenMessage_keepsMessage() {
        final var ex = new EpipoleInsideImageException(MESSAGE);

        assertEquals(MESSAGE, ex.getMessage());
        assertNull(ex.getCause());
    }

    /**
     * Checks that an exception created with a cause keeps it.
     */
    @Test
    void constructor_whenCause_keepsCause() {
        final var cause = new Exception();

        final var ex = new EpipoleInsideImageException(cause);

        assertSame(cause, ex.getCause());
    }

    /**
     * Checks that an exception created with a message and a cause keeps both.
     */
    @Test
    void constructor_whenMessageAndCause_keepsBoth() {
        final var cause = new Exception();

        final var ex = new EpipoleInsideImageException(MESSAGE, cause);

        assertEquals(MESSAGE, ex.getMessage());
        assertSame(cause, ex.getCause());
    }
}
