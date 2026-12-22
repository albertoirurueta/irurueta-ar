/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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

import static org.junit.jupiter.api.Assertions.assertNotNull;

/**
 * Unit tests for {@link KruppaDualImageOfAbsoluteConicEstimatorException}.
 */
class KruppaDualImageOfAbsoluteConicEstimatorExceptionTest {

    /**
     * Message of the exceptions under test.
     */
    private static final String MESSAGE = "message";

    /**
     * Checks that an exception can be created without arguments.
     */
    @Test
    void constructor_whenNoArguments_createsInstance() {
        final var ex = new KruppaDualImageOfAbsoluteConicEstimatorException();
        assertNotNull(ex);
    }

    /**
     * Checks that an exception can be created with a message.
     */
    @Test
    void constructor_whenMessage_createsInstance() {
        final var ex = new KruppaDualImageOfAbsoluteConicEstimatorException(MESSAGE);
        assertNotNull(ex);
    }

    /**
     * Checks that an exception can be created with a cause.
     */
    @Test
    void constructor_whenCause_createsInstance() {
        final var ex = new KruppaDualImageOfAbsoluteConicEstimatorException(new Exception());
        assertNotNull(ex);
    }

    /**
     * Checks that an exception can be created with a message and a cause.
     */
    @Test
    void constructor_whenMessageAndCause_createsInstance() {
        final var ex = new KruppaDualImageOfAbsoluteConicEstimatorException(MESSAGE, new Exception());
        assertNotNull(ex);
    }
}
