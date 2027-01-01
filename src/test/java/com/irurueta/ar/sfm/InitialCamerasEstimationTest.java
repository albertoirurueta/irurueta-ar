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

import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockConstruction;

/**
 * Tests for {@link InitialCamerasEstimation}.
 */
class InitialCamerasEstimationTest {

    /**
     * Settings of the estimations.
     */
    private static final InitialCamerasEstimation.Settings SETTINGS =
            new InitialCamerasEstimation.Settings(1.0, 0.0, 0.0, null, false, true);

    /**
     * Wiring of the estimations, which updates nothing.
     */
    private static final InitialCamerasEstimation.Wiring WIRING =
            new InitialCamerasEstimation.Wiring(null, null, null);

    /**
     * A checked exception of the estimation with the Dual Absolute Quadric and the essential matrix is wrapped.
     */
    @Test
    void estimateDAQAndEssential_whenEstimationFails_returnsWrappedCause() {
        final var exception = new InitialCamerasEstimationFailedException();

        try (final var ignored = mockConstruction(DualAbsoluteQuadricInitialCamerasEstimator.class,
                (estimator, context) -> doThrow(exception).when(estimator).estimate())) {
            final var outcome = InitialCamerasEstimation.estimateDAQAndEssential(fundamentalMatrix(), SETTINGS,
                    WIRING);

            assertWrapped(exception, outcome);
        }
    }

    /**
     * A checked exception of the estimation with the Dual Absolute Quadric is wrapped.
     */
    @Test
    void estimateDAQ_whenEstimationFails_returnsWrappedCause() {
        final var exception = new InitialCamerasEstimationFailedException();

        try (final var ignored = mockConstruction(DualAbsoluteQuadricInitialCamerasEstimator.class,
                (estimator, context) -> doThrow(exception).when(estimator).estimate())) {
            final var outcome = InitialCamerasEstimation.estimateDAQ(fundamentalMatrix(), SETTINGS, WIRING);

            assertWrapped(exception, outcome);
        }
    }

    /**
     * A checked exception of the estimation with the Dual Image of Absolute Conic is wrapped.
     */
    @Test
    void estimateDIAC_whenEstimationFails_returnsWrappedCause() {
        final var exception = new InitialCamerasEstimationFailedException();

        try (final var ignored = mockConstruction(DualImageOfAbsoluteConicInitialCamerasEstimator.class,
                (estimator, context) -> doThrow(exception).when(estimator).estimate())) {
            final var outcome = InitialCamerasEstimation.estimateDIAC(fundamentalMatrix(), SETTINGS, WIRING);

            assertWrapped(exception, outcome);
        }
    }

    /**
     * A checked exception of the estimation with the essential matrix is wrapped.
     */
    @Test
    void estimateEssential_whenEstimationFails_returnsWrappedCause() {
        final var exception = new InitialCamerasEstimationFailedException();

        try (final var ignored = mockConstruction(EssentialMatrixInitialCamerasEstimator.class,
                (estimator, context) -> doThrow(exception).when(estimator).estimate())) {
            final var outcome = InitialCamerasEstimation.estimateEssential(fundamentalMatrix(),
                    new PinholeCameraIntrinsicParameters(), new PinholeCameraIntrinsicParameters(), SETTINGS,
                    WIRING);

            assertWrapped(exception, outcome);
        }
    }

    /**
     * A runtime exception of an estimation is the cause of the failure.
     */
    @Test
    void estimateEssential_whenRuntimeException_returnsItAsCause() {
        final var exception = new IllegalStateException();

        try (final var ignored = mockConstruction(EssentialMatrixInitialCamerasEstimator.class,
                (estimator, context) -> doThrow(exception).when(estimator).estimate())) {
            final var outcome = InitialCamerasEstimation.estimateEssential(fundamentalMatrix(),
                    new PinholeCameraIntrinsicParameters(), new PinholeCameraIntrinsicParameters(), SETTINGS,
                    WIRING);

            assertFailed(outcome);
            assertSame(exception, outcome.cause());
        }
    }

    /**
     * Creates an estimated fundamental matrix without samples.
     *
     * @return the estimated fundamental matrix.
     */
    private static EstimatedFundamentalMatrix fundamentalMatrix() {
        final var result = new EstimatedFundamentalMatrix();
        result.setFundamentalMatrix(mock(FundamentalMatrix.class));
        result.setLeftSamples(new ArrayList<>());
        result.setRightSamples(new ArrayList<>());
        return result;
    }

    /**
     * Asserts that the estimation of the initial cameras has failed.
     *
     * @param outcome outcome of the estimation.
     */
    private static void assertFailed(final StepOutcome<InitialCamerasEstimation.Result> outcome) {
        assertTrue(outcome.isFailure());
        assertNull(outcome.value());
        assertEquals(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, outcome.reason());
    }

    /**
     * Asserts that an estimation has failed with a wrapped checked exception.
     *
     * @param exception checked exception.
     * @param outcome   outcome of the estimation.
     */
    private static void assertWrapped(
            final Exception exception, final StepOutcome<InitialCamerasEstimation.Result> outcome) {
        assertFailed(outcome);
        assertInstanceOf(ReconstructionStepException.class, outcome.cause());
        assertSame(exception, outcome.cause().getCause());
    }
}
