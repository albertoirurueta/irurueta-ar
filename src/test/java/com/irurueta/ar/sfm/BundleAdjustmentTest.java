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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Consumer;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;

/**
 * Tests for {@link BundleAdjustment}.
 */
class BundleAdjustmentTest {

    /**
     * Number of views of the scenes.
     */
    private static final int VIEWS = 3;

    /**
     * Number of points of the scenes.
     */
    private static final int POINTS = 20;

    /**
     * Number of points of each group.
     */
    private static final int POINTS_PER_GROUP = 7;

    /**
     * Noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Tolerance between the results of both modes.
     */
    private static final double TOLERANCE = 1e-6;

    /**
     * A problem by blocks gives the same result as one in memory.
     *
     * @param mode intrinsics mode.
     * @throws ReconstructionException if the adjustment fails.
     */
    @ParameterizedTest
    @EnumSource(value = BundleAdjusterIntrinsicsMode.class, names = {"FIXED", "SHARED"})
    void run_whenByBlocks_givesSameResultAsInMemory(final BundleAdjusterIntrinsicsMode mode)
            throws ReconstructionException {
        final var input = input();
        final var configuration = BundleAdjusterConfiguration.make().setIntrinsicsMode(mode);

        final var expected = adjustment(new BundleAdjustmentProblem(input, configuration)).run();
        final var result = adjustment(new BundleAdjustmentProblem(input, configuration, true)).run();

        assertEquals(expected.getInitialError(), result.getInitialError(), TOLERANCE);
        assertEquals(expected.getFinalError(), result.getFinalError(), TOLERANCE);
        assertEquals(expected.getOutliers(), result.getOutliers());
        assertEquals(expected.getPoints().size(), result.getPoints().size());
        for (var i = 0; i < expected.getPoints().size(); i++) {
            final var expectedPoint = expected.getPoints().get(i).getPoint();
            final var point = result.getPoints().get(i).getPoint();
            assertArrayEquals(
                    new double[]{expectedPoint.getInhomX(), expectedPoint.getInhomY(), expectedPoint.getInhomZ()},
                    new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()}, TOLERANCE);
        }
    }

    /**
     * An input that fails in the middle of a fit gives its own exception.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void run_whenInputFailsDuringFit_throwsExceptionOfInput() throws ReconstructionException {
        final var exception = new ReconstructionException();

        assertSame(exception, assertThrows(ReconstructionException.class, () -> runFailingWith(exception)));
    }

    /**
     * A failure of the storage is not wrapped, nor reported as an adjustment that did not converge.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void run_whenStorageFailsDuringFit_throwsStorageException() throws ReconstructionException {
        final var exception = new ReconstructionStorageException();

        assertSame(exception, assertThrows(ReconstructionStorageException.class, () -> runFailingWith(exception)));
    }

    /**
     * A cancellation found while a group is read cancels the adjustment.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void run_whenCancelledDuringFit_throwsCancelledReconstructionException() throws ReconstructionException {
        final var cancelled = new AtomicBoolean();
        final var problem = new BundleAdjustmentProblem(input(), BundleAdjusterConfiguration.make(), true);
        final var adjustment = new BundleAdjustment(problem, progress -> cancelled.set(true), cancelled::get);

        assertThrows(CancelledReconstructionException.class, adjustment::run);
        assertTrue(cancelled.get());
    }

    /**
     * Runs an adjustment by blocks whose input starts failing once the fit has started.
     *
     * @param failure exception thrown by the input.
     * @throws ReconstructionException if the adjustment fails.
     */
    private static void runFailingWith(final Exception failure) throws ReconstructionException {
        final var source = input();
        final var failing = new AtomicBoolean();
        final var input = mock(BundleAdjusterInput.class, invocation -> invocation.getMethod().invoke(
                source, invocation.getArguments()));
        doAnswer(invocation -> {
            if (failing.get()) {
                throw failure;
            }
            return source.read(invocation.getArgument(0));
        }).when(input).read(anyInt());
        final var problem = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true);

        new BundleAdjustment(problem, progress -> failing.set(true), () -> false).run();
    }

    /**
     * Creates an adjustment that is never cancelled.
     *
     * @param problem problem to be adjusted.
     * @return the adjustment.
     */
    private static BundleAdjustment adjustment(final BundleAdjustmentProblem problem) {
        @SuppressWarnings("unchecked")
        final var progress = (Consumer<Float>) mock(Consumer.class);
        return new BundleAdjustment(problem, progress, () -> false);
    }

    /**
     * Creates an input of several groups.
     *
     * @return the input.
     * @throws ReconstructionException never.
     */
    private static BundleAdjusterInput input() throws ReconstructionException {
        return GroupedBundleAdjusterInputs.split(BundleAdjustmentScene.builder().views(VIEWS).points(POINTS)
                .noise(NOISE).build().createInput().toInput(), POINTS_PER_GROUP);
    }
}
