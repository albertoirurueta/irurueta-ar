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
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.exceptions.base.MockitoException;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/**
 * Tests for the behaviour {@link BaseTwoViewsSparseReconstructor} implements on its own. Whole reconstructions are
 * covered by the tests of
 * its concrete subclasses.
 */
@ExtendWith(MockitoExtension.class)
@SuppressWarnings("unchecked")
class BaseTwoViewsSparseReconstructorTest {

    /**
     * Number of samples enough to estimate a fundamental matrix.
     */
    private static final int ENOUGH_SAMPLES = 10;

    /**
     * Configuration of the reconstructors under test.
     */
    private final TwoViewsSparseReconstructorConfiguration configuration =
            new TwoViewsSparseReconstructorConfiguration();

    /**
     * Listener notified by the reconstructors under test.
     */
    @Mock
    private BaseTwoViewsSparseReconstructorListener listener;

    /**
     * Checks the initial state of a new reconstructor.
     */
    @Test
    void constructor_whenValid_setsDefaultValues() {
        final var reconstructor = createReconstructor();

        assertSame(configuration, reconstructor.getConfiguration());
        assertSame(listener, reconstructor.getListener());
        assertFalse(reconstructor.isRunning());
        assertFalse(reconstructor.isCancelled());
        assertFalse(reconstructor.hasFailed());
        assertFalse(reconstructor.isFinished());
        assertEquals(0, reconstructor.getViewCount());
        assertNull(reconstructor.getEstimatedFundamentalMatrix());
        assertNull(reconstructor.getEstimatedCamera1());
        assertNull(reconstructor.getEstimatedCamera2());
        assertNull(reconstructor.getReconstructedPoints());
        verifyNoInteractions(listener);
    }

    /**
     * Checks that a configuration is required.
     */
    @Test
    void constructor_whenConfigurationIsNull_throwsNullPointerException() {
        final var exception = assertThrows(MockitoException.class,
                () -> createReconstructor(null, listener));

        assertTrue(isCausedByNullPointer(exception));
    }

    /**
     * Checks that a listener is required.
     */
    @Test
    void constructor_whenListenerIsNull_throwsNullPointerException() {
        final var exception = assertThrows(MockitoException.class,
                () -> createReconstructor(configuration, null));

        assertTrue(isCausedByNullPointer(exception));
    }

    /**
     * Checks that nothing is processed when there are no more views.
     */
    @Test
    void processOneView_whenNoMoreViews_returnsFalse() {
        final var reconstructor = createReconstructor();

        assertFalse(reconstructor.processOneView());

        assertEquals(0, reconstructor.getViewCount());
        verify(listener).onStart(reconstructor);
        verify(listener, never()).onRequestSamplesForCurrentView(any(), anyInt(), anyList());
    }

    /**
     * Checks that a reentrant call made while starting is ignored.
     */
    @Test
    void processOneView_whenCalledWhileStarting_doesNotStartAgain() {
        final var reconstructor = createReconstructor();
        final var reentrantResults = new ArrayList<Boolean>();
        doAnswer(invocation -> {
            reentrantResults.add(reconstructor.processOneView());
            return null;
        }).when(listener).onStart(reconstructor);

        reconstructor.processOneView();

        assertEquals(List.of(true), reentrantResults);
        verify(listener).onStart(reconstructor);
        verify(listener).hasMoreViewsAvailable(reconstructor);
    }

    /**
     * Checks that a first view with enough samples is accepted.
     */
    @Test
    void processOneView_whenFirstViewHasEnoughSamples_acceptsSamples() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();

        assertTrue(reconstructor.processOneView());

        assertEquals(1, reconstructor.getViewCount());
        assertTrue(reconstructor.isRunning());
        verify(listener).onSamplesAccepted(eq(reconstructor), eq(0), anyList());
    }

    /**
     * Checks that a view without enough samples is not accepted.
     */
    @Test
    void processOneView_whenFirstViewLacksSamples_doesNotAcceptSamples() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);

        assertTrue(reconstructor.processOneView());

        verify(listener, never()).onSamplesAccepted(any(), anyInt(), anyList());
        verify(listener, never()).onRequestMatches(any(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Checks that nothing is estimated without enough matches.
     */
    @Test
    void processOneView_whenSecondViewLacksMatches_doesNotEstimateFundamentalMatrix() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        assertNull(reconstructor.getEstimatedFundamentalMatrix());
        assertFalse(reconstructor.hasFailed());
        verify(listener).onRequestMatches(eq(reconstructor), anyList(), anyList(), eq(0), eq(1), anyList());
        verify(listener, never()).onFundamentalMatrixEstimated(any(), any());
    }

    /**
     * Checks that cancelling is remembered without notifying the listener.
     */
    @Test
    void cancel_whenNotCancelled_marksReconstructorAsCancelled() {
        final var reconstructor = createReconstructor();

        reconstructor.cancel();

        assertTrue(reconstructor.isCancelled());
        verifyNoInteractions(listener);
    }

    /**
     * Checks that cancelling twice has no further effect.
     */
    @Test
    void cancel_whenAlreadyCancelled_keepsReconstructorCancelled() {
        final var reconstructor = createReconstructor();

        reconstructor.cancel();
        reconstructor.cancel();

        assertTrue(reconstructor.isCancelled());
        verifyNoInteractions(listener);
    }

    /**
     * Checks that cancelling from a callback stops the reconstruction.
     */
    @Test
    void start_whenCancelledByListener_stopsAndNotifiesCancel() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        doAnswer(invocation -> {
            reconstructor.cancel();
            return null;
        }).when(listener).onStart(reconstructor);

        reconstructor.start();

        assertTrue(reconstructor.isCancelled());
        assertFalse(reconstructor.isFinished());
        verify(listener).onStart(reconstructor);
        verify(listener).hasMoreViewsAvailable(reconstructor);
        verify(listener).onCancel(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
    }

    /**
     * Checks that resetting discards the progress of a reconstruction.
     */
    @Test
    void reset_whenStateWasModified_restoresDefaultValues() {
        final var reconstructor = createReconstructor();
        reconstructor.estimatedCamera1 = new EstimatedCamera();
        reconstructor.estimatedCamera2 = new EstimatedCamera();
        reconstructor.reconstructedPoints = new ArrayList<>();
        reconstructor.cancel();

        reconstructor.reset();

        assertFalse(reconstructor.isCancelled());
        assertNull(reconstructor.getEstimatedFundamentalMatrix());
        assertNull(reconstructor.getEstimatedCamera1());
        assertNull(reconstructor.getEstimatedCamera2());
        assertNull(reconstructor.getReconstructedPoints());
    }

    /**
     * Creates a reconstructor running the real methods of the abstract class.
     *
     * @return a new reconstructor.
     */
    private BaseTwoViewsSparseReconstructor createReconstructor() {
        return createReconstructor(configuration, listener);
    }

    /**
     * Creates a reconstructor running the real methods of the abstract class.
     *
     * @param configuration configuration of the reconstructor.
     * @param listener      listener of the reconstructor.
     * @return a new reconstructor.
     */
    private static BaseTwoViewsSparseReconstructor createReconstructor(
            final TwoViewsSparseReconstructorConfiguration configuration,
            final BaseTwoViewsSparseReconstructorListener listener) {
        return mock(BaseTwoViewsSparseReconstructor.class, withSettings()
                .useConstructor(configuration, listener)
                .defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Makes the listener provide enough samples for every view.
     */
    private void provideSamples() {
        doAnswer(invocation -> {
            addSamples(invocation.getArgument(2));
            return null;
        }).when(listener).onRequestSamplesForCurrentView(any(), anyInt(), anyList());
    }

    /**
     * Adds enough empty samples to be accepted by the reconstructor.
     *
     * @param samples list where samples are added.
     */
    private static void addSamples(final List<Sample2D> samples) {
        for (var i = 0; i < ENOUGH_SAMPLES; i++) {
            samples.add(new Sample2D());
        }
    }

    /**
     * Indicates whether an exception or any of its causes is a {@link NullPointerException}.
     *
     * @param throwable exception to be inspected.
     * @return true if a null pointer exception is found, false otherwise.
     */
    private static boolean isCausedByNullPointer(final Throwable throwable) {
        var cause = throwable;
        while (cause != null && !(cause instanceof NullPointerException)) {
            cause = cause.getCause();
        }
        return cause != null;
    }
}
