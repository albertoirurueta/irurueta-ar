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

/**
 * Unchecked exception wrapping a checked exception raised by a step of a reconstruction, so that it can be given as the
 * cause of a failure or of a rejection.
 */
public class ReconstructionStepException extends RuntimeException {

    /**
     * Constructor.
     *
     * @param cause exception raised by a step of the reconstruction.
     */
    public ReconstructionStepException(final Throwable cause) {
        super(cause);
    }

    /**
     * Converts an exception into an unchecked one.
     *
     * @param exception exception to be converted. Can be null.
     * @return the given instance if it is a {@link RuntimeException}, a new {@link ReconstructionStepException}
     * wrapping it if it is a checked one, or null if it is null.
     */
    static RuntimeException unchecked(final Exception exception) {
        if (exception == null) {
            return null;
        }
        return exception instanceof RuntimeException runtimeException
                ? runtimeException : new ReconstructionStepException(exception);
    }
}
