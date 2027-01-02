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

import java.util.Objects;

/**
 * Outcome of a step of a reconstruction, which either gives a value or fails for a reason.
 *
 * @param value  result of a successful step, null if it fails.
 * @param reason why the step fails, null if it succeeds.
 * @param cause  exception that made the step fail, null if it succeeds or no exception was involved.
 * @param <T>    type of the result.
 */
record StepOutcome<T>(T value, ReconstructionFailureReason reason, RuntimeException cause) {

    /**
     * Creates the outcome of a successful step.
     *
     * @param value result of the step.
     * @param <T>   type of the result.
     * @return a new outcome.
     */
    static <T> StepOutcome<T> success(final T value) {
        return new StepOutcome<>(value, null, null);
    }

    /**
     * Creates the outcome of a failed step.
     *
     * @param reason why the step fails.
     * @param cause  exception that made the step fail, which is wrapped if it is a checked one. Can be null.
     * @param <T>    type of the result.
     * @return a new outcome.
     * @throws NullPointerException if the reason is not provided.
     */
    static <T> StepOutcome<T> failure(final ReconstructionFailureReason reason, final Exception cause) {
        Objects.requireNonNull(reason);
        return new StepOutcome<>(null, reason, ReconstructionStepException.unchecked(cause));
    }

    /**
     * Indicates whether the step has failed.
     *
     * @return true if it has a reason to fail, false otherwise.
     */
    boolean isFailure() {
        return reason != null;
    }
}
