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

import com.irurueta.geometry.estimators.LockedException;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.inOrder;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;
import static org.mockito.Mockito.withSettings;

/**
 * Tests of {@link BundleAdjuster}.
 */
class BundleAdjusterTest {

    /**
     * Progress halfway through an adjustment.
     */
    private static final float HALF = 0.5f;

    /**
     * Progress lower than halfway.
     */
    private static final float QUARTER = 0.25f;

    /**
     * Progress of a finished adjustment.
     */
    private static final float COMPLETED = 1.0f;

    /**
     * Time limit shorter than the duration of a slow adjustment.
     */
    private static final int SHORT_LIMIT_MILLISECONDS = 1;

    /**
     * Time limit much longer than the duration of a slow adjustment.
     */
    private static final int LONG_LIMIT_MILLISECONDS = 60000;

    /**
     * Duration of a slow adjustment.
     */
    private static final int SLOW_ADJUSTMENT_MILLISECONDS = 20;

    /**
     * Input of the adjustments.
     */
    private final BundleAdjusterInput input = mock(BundleAdjusterInput.class);

    /**
     * Result of the adjustments.
     */
    private final BundleAdjusterResult result = mock(BundleAdjusterResult.class);

    /**
     * Listener of the adjuster.
     */
    private final BundleAdjusterListener listener = mock(BundleAdjusterListener.class);

    /**
     * A constructor without arguments uses a default configuration and no listener.
     */
    @Test
    void constructor_whenNoArguments_setsDefaults() {
        final var adjuster = mock(BundleAdjuster.class,
                withSettings().useConstructor().defaultAnswer(CALLS_REAL_METHODS));

        assertNotNull(adjuster.getConfiguration());
        assertNull(adjuster.getListener());
        assertFalse(adjuster.isLocked());
    }

    /**
     * A constructor with a configuration keeps it and sets no listener.
     */
    @Test
    void constructor_whenConfiguration_setsConfiguration() {
        final var configuration = BundleAdjusterConfiguration.make();

        final var adjuster = mock(BundleAdjuster.class,
                withSettings().useConstructor(configuration).defaultAnswer(CALLS_REAL_METHODS));

        assertSame(configuration, adjuster.getConfiguration());
        assertNull(adjuster.getListener());
    }

    /**
     * A constructor with a listener keeps it and sets a default configuration.
     */
    @Test
    void constructor_whenListener_setsListener() {
        final var adjuster = mock(BundleAdjuster.class,
                withSettings().useConstructor(listener).defaultAnswer(CALLS_REAL_METHODS));

        assertNotNull(adjuster.getConfiguration());
        assertSame(listener, adjuster.getListener());
    }

    /**
     * A constructor with a configuration and a listener keeps both.
     */
    @Test
    void constructor_whenConfigurationAndListener_setsBoth() {
        final var configuration = BundleAdjusterConfiguration.make();

        final var adjuster = createAdjuster(configuration);

        assertSame(configuration, adjuster.getConfiguration());
        assertSame(listener, adjuster.getListener());
    }

    /**
     * A null configuration is rejected by the constructor.
     */
    @Test
    void constructor_whenConfigurationIsNull_throwsIllegalArgumentException() {
        final var settings = withSettings().useConstructor(null, listener).defaultAnswer(CALLS_REAL_METHODS);

        final var exception = assertThrows(RuntimeException.class, () -> mock(BundleAdjuster.class, settings));

        assertTrue(hasCause(exception, IllegalArgumentException.class));
    }

    /**
     * The configuration can be changed when not running.
     *
     * @throws LockedException never.
     */
    @Test
    void setConfiguration_whenNotLocked_setsValue() throws LockedException {
        final var adjuster = createAdjuster();
        final var configuration = BundleAdjusterConfiguration.make();

        adjuster.setConfiguration(configuration);

        assertSame(configuration, adjuster.getConfiguration());
    }

    /**
     * A null configuration is rejected by the setter.
     */
    @Test
    void setConfiguration_whenNull_throwsIllegalArgumentException() {
        final var adjuster = createAdjuster();

        assertThrows(IllegalArgumentException.class, () -> adjuster.setConfiguration(null));
    }

    /**
     * The listener can be changed when not running.
     *
     * @throws LockedException never.
     */
    @Test
    void setListener_whenNotLocked_setsValue() throws LockedException {
        final var adjuster = createAdjuster();

        adjuster.setListener(null);

        assertNull(adjuster.getListener());
    }

    /**
     * While running the instance is locked and cannot be modified nor run again. It is unlocked afterwards.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenRunning_isLocked() throws LockedException, ReconstructionException {
        final var adjuster = createAdjuster();
        doAnswer(invocation -> {
            assertTrue(adjuster.isLocked());
            assertThrows(LockedException.class,
                    () -> adjuster.setConfiguration(BundleAdjusterConfiguration.make()));
            assertThrows(LockedException.class, () -> adjuster.setListener(null));
            assertThrows(LockedException.class, () -> adjuster.adjust(input));
            return result;
        }).when(adjuster).doAdjust(input);

        assertSame(result, adjuster.adjust(input));

        assertFalse(adjuster.isLocked());
    }

    /**
     * A null input is rejected without notifying anything.
     */
    @Test
    void adjust_whenInputIsNull_throwsIllegalArgumentException() {
        final var adjuster = createAdjuster();

        assertThrows(IllegalArgumentException.class, () -> adjuster.adjust(null));

        assertFalse(adjuster.isLocked());
        verifyNoInteractions(listener);
    }

    /**
     * Start, progress and end are notified in order, ending with a progress of 1.0.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenSuccessful_notifiesInOrder() throws LockedException, ReconstructionException {
        final var adjuster = createAdjuster();
        doAnswer(invocation -> {
            adjuster.notifyProgress(HALF);
            return result;
        }).when(adjuster).doAdjust(input);

        adjuster.adjust(input);

        final var order = inOrder(listener);
        order.verify(listener).onAdjustStart(adjuster);
        order.verify(listener).onAdjustProgressChange(adjuster, HALF);
        order.verify(listener).onAdjustProgressChange(adjuster, COMPLETED);
        order.verify(listener).onAdjustEnd(adjuster);
    }

    /**
     * An adjustment works without a listener.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenNoListener_returnsResult() throws LockedException, ReconstructionException {
        final var adjuster = createAdjuster();
        adjuster.setListener(null);
        doAnswer(invocation -> {
            adjuster.notifyProgress(HALF);
            return result;
        }).when(adjuster).doAdjust(input);

        assertSame(result, adjuster.adjust(input));
    }

    /**
     * Progress values that do not increase are ignored.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void notifyProgress_whenNotIncreasing_isIgnored() throws LockedException, ReconstructionException {
        final var adjuster = createAdjuster();
        doAnswer(invocation -> {
            adjuster.notifyProgress(HALF);
            adjuster.notifyProgress(QUARTER);
            adjuster.notifyProgress(HALF);
            adjuster.notifyProgress(COMPLETED);
            return result;
        }).when(adjuster).doAdjust(input);

        adjuster.adjust(input);

        verify(listener).onAdjustProgressChange(adjuster, HALF);
        verify(listener).onAdjustProgressChange(adjuster, COMPLETED);
        verify(listener, times(2)).onAdjustProgressChange(any(), anyFloat());
    }

    /**
     * Progress starts again on each adjustment.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenReused_notifiesProgressAgain() throws LockedException, ReconstructionException {
        final var adjuster = createAdjuster();
        doReturn(result).when(adjuster).doAdjust(input);

        adjuster.adjust(input);
        adjuster.adjust(input);

        verify(listener, times(2)).onAdjustProgressChange(adjuster, COMPLETED);
    }

    /**
     * Cancelling from the listener ends the adjustment with an exception, without notifying its end, and the adjuster
     * can be used again.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void cancel_whenCalledFromListener_stopsAdjustment() throws LockedException, ReconstructionException {
        final var adjuster = createAdjuster();
        doAnswer(invocation -> {
            adjuster.notifyProgress(HALF);
            adjuster.checkCancelled();
            return result;
        }).when(adjuster).doAdjust(input);
        doAnswer(invocation -> {
            adjuster.cancel();
            return null;
        }).when(listener).onAdjustProgressChange(adjuster, HALF);

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));

        assertFalse(adjuster.isLocked());
        verify(listener, never()).onAdjustEnd(adjuster);
        verify(listener, never()).onAdjustProgressChange(adjuster, COMPLETED);

        doReturn(result).when(adjuster).doAdjust(input);
        assertSame(result, adjuster.adjust(input));
    }

    /**
     * A cancellation requested after the last check of the implementation still ends with an exception.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void cancel_whenImplementationDoesNotCheck_stopsAdjustment() throws ReconstructionException {
        final var adjuster = createAdjuster();
        doAnswer(invocation -> {
            adjuster.cancel();
            return result;
        }).when(adjuster).doAdjust(input);

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));

        verify(listener, never()).onAdjustEnd(adjuster);
    }

    /**
     * Cancelling when not running has no effect.
     */
    @Test
    void cancel_whenNotRunning_hasNoEffect() {
        final var adjuster = createAdjuster();

        adjuster.cancel();

        assertDoesNotThrow(adjuster::checkCancelled);
    }

    /**
     * The adjuster is unlocked after a failure, and the end is not notified.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenFails_unlocks() throws ReconstructionException {
        final var adjuster = createAdjuster();
        final var failure = new FailedReconstructionException();
        doThrow(failure).when(adjuster).doAdjust(input);

        assertSame(failure, assertThrows(ReconstructionException.class, () -> adjuster.adjust(input)));

        assertFalse(adjuster.isLocked());
        verify(listener, never()).onAdjustEnd(adjuster);
    }

    /**
     * An adjustment taking longer than its time limit is cancelled, without notifying its end.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenTimeLimitExceeded_throwsCancelledReconstructionException() throws ReconstructionException {
        final var adjuster = createSlowAdjuster();
        adjuster.setMaxMilliseconds(SHORT_LIMIT_MILLISECONDS);

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));

        assertFalse(adjuster.isLocked());
        verify(listener, never()).onAdjustEnd(adjuster);
    }

    /**
     * Once the time limit has passed the running adjustment is reported as cancelled, and it no longer is after the
     * adjustment ends.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void isCancelled_whenTimeLimitExceeded_returnsTrueOnlyWhileRunning() throws ReconstructionException {
        final var adjuster = createAdjuster();
        adjuster.setMaxMilliseconds(SHORT_LIMIT_MILLISECONDS);
        doAnswer(invocation -> {
            Thread.sleep(SLOW_ADJUSTMENT_MILLISECONDS);
            assertTrue(adjuster.isCancelled());
            return result;
        }).when(adjuster).doAdjust(input);

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));

        assertFalse(adjuster.isCancelled());
        assertDoesNotThrow(adjuster::checkCancelled);
    }

    /**
     * An adjustment finishing within its time limit returns its result.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenWithinTimeLimit_returnsResult() throws LockedException, ReconstructionException {
        final var adjuster = createSlowAdjuster();
        adjuster.setMaxMilliseconds(LONG_LIMIT_MILLISECONDS);

        assertSame(result, adjuster.adjust(input));
    }

    /**
     * Without a time limit a slow adjustment returns its result.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void adjust_whenNoTimeLimit_returnsResult() throws LockedException, ReconstructionException {
        final var adjuster = createSlowAdjuster();

        assertSame(result, adjuster.adjust(input));
    }

    /**
     * A removed time limit does not apply to the next adjustment.
     *
     * @throws LockedException         never.
     * @throws ReconstructionException never.
     */
    @Test
    void setMaxMilliseconds_whenSetBackToNoLimit_doesNotKeepPreviousLimit()
            throws LockedException, ReconstructionException {
        final var adjuster = createSlowAdjuster();
        adjuster.setMaxMilliseconds(SHORT_LIMIT_MILLISECONDS);
        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));

        adjuster.setMaxMilliseconds(Integer.MAX_VALUE);

        assertSame(result, adjuster.adjust(input));
    }

    /**
     * Creates an adjuster whose implementation waits and then checks cancellation before returning the result.
     *
     * @return adjuster calling its real methods.
     * @throws ReconstructionException never.
     */
    private BundleAdjuster createSlowAdjuster() throws ReconstructionException {
        final var adjuster = createAdjuster();
        doAnswer(invocation -> {
            Thread.sleep(SLOW_ADJUSTMENT_MILLISECONDS);
            adjuster.checkCancelled();
            return result;
        }).when(adjuster).doAdjust(input);
        return adjuster;
    }

    /**
     * Creates an adjuster with a default configuration and the listener of this test.
     *
     * @return adjuster calling its real methods.
     */
    private BundleAdjuster createAdjuster() {
        return createAdjuster(BundleAdjusterConfiguration.make());
    }

    /**
     * Creates an adjuster with the listener of this test.
     *
     * @param configuration configuration of the adjuster.
     * @return adjuster calling its real methods.
     */
    private BundleAdjuster createAdjuster(final BundleAdjusterConfiguration configuration) {
        return mock(BundleAdjuster.class,
                withSettings().useConstructor(configuration, listener).defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Indicates whether a throwable or any of its causes is of the provided type.
     *
     * @param throwable throwable to examine.
     * @param type      expected type.
     * @return true if found, false otherwise.
     */
    private static boolean hasCause(final Throwable throwable, final Class<? extends Throwable> type) {
        var current = throwable;
        while (current != null && !type.isInstance(current)) {
            current = current.getCause();
        }
        return current != null;
    }
}
