/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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

import static org.junit.jupiter.api.Assertions.assertNotNull;

    /**
     * Unit tests for {@link FundamentalMatrixEstimatorException}.
     */
class FundamentalMatrixEstimatorExceptionTest {

    /**
     * Checks that the exception can be built without arguments.
     */
    @Test
    void constructor_whenNoArguments_createsException() {
        final var ex = new FundamentalMatrixEstimatorException();

        assertNotNull(ex);
    }

    /**
     * Checks that the exception can be built with a message.
     */
    @Test
    void constructor_whenMessage_createsException() {
        final var ex = new FundamentalMatrixEstimatorException("message");

        assertNotNull(ex);
    }

    /**
     * Checks that the exception can be built with a cause.
     */
    @Test
    void constructor_whenCause_createsException() {
        final var ex = new FundamentalMatrixEstimatorException(new Exception());

        assertNotNull(ex);
    }

    /**
     * Checks that the exception can be built with a message and a cause.
     */
    @Test
    void constructor_whenMessageAndCause_createsException() {
        final var ex = new FundamentalMatrixEstimatorException("message", new Exception());

        assertNotNull(ex);
    }
}
