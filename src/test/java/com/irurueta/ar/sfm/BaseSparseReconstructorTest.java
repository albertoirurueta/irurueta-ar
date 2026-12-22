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
 * Tests for the behaviour {@link BaseSparseReconstructor} implements on its own. Whole reconstructions are covered by
 * the tests of
 * its concrete subclasses.
 */
@ExtendWith(MockitoExtension.class)
@SuppressWarnings("unchecked")
class BaseSparseReconstructorTest {

    /**
     * Position of the current view tracked samples when samples are requested.
     */
    private static final int CURRENT_SAMPLES_ARGUMENT = 4;

    /**
     * Number of samples enough to estimate a fundamental matrix.
     */
    private static final int ENOUGH_SAMPLES = 10;

    /**
     * Scale assigned before resetting a reconstructor.
     */
    private static final double NEW_SCALE = 2.5;

    /**
     * Configuration of the reconstructors under test.
     */
    private final SparseReconstructorConfiguration configuration = new SparseReconstructorConfiguration();

    /**
     * Listener notified by the reconstructors under test.
     */
    @Mock
    private BaseSparseReconstructorListener listener;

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
        assertNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
        assertNull(reconstructor.getCurrentMetricEstimatedCamera());
        assertNull(reconstructor.getPreviousMetricEstimatedCamera());
        assertNull(reconstructor.getCurrentEuclideanEstimatedCamera());
        assertNull(reconstructor.getPreviousEuclideanEstimatedCamera());
        assertNull(reconstructor.getActiveMetricReconstructedPoints());
        assertNull(reconstructor.getActiveEuclideanReconstructedPoints());
        assertNull(reconstructor.getPreviousViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewNewlySpawnedSamples());
        assertEquals(BaseSparseReconstructor.DEFAULT_SCALE, reconstructor.getCurrentScale(), 0.0);
        verifyNoInteractions(listener);
    }

    /**
     * Checks the view stage of a new reconstructor.
     */
    @Test
    void isFirstView_whenNoViewProcessed_returnsTrue() {
        final var reconstructor = createReconstructor();

        assertTrue(reconstructor.isFirstView());
        assertFalse(reconstructor.isSecondView());
        assertFalse(reconstructor.isAdditionalView());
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
     * Checks that the reconstruction finishes when there are no more views.
     */
    @Test
    void processOneView_whenNoMoreViews_finishes() {
        final var reconstructor = createReconstructor();

        assertFalse(reconstructor.processOneView());

        assertTrue(reconstructor.isFinished());
        assertFalse(reconstructor.isRunning());
        assertEquals(0, reconstructor.getViewCount());
        verify(listener).onStart(reconstructor);
        verify(listener).onFinish(reconstructor);
        verify(listener, never()).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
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
     * Checks that a first view without enough samples is rejected.
     */
    @Test
    void processOneView_whenFirstViewLacksSamples_rejectsSamples() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);

        assertTrue(reconstructor.processOneView());

        assertEquals(0, reconstructor.getViewCount());
        assertTrue(reconstructor.isRunning());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), anyList(), anyList());
        verify(listener, never()).onSamplesAccepted(any(), anyInt(), anyList(), anyList());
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
        assertEquals(ENOUGH_SAMPLES, reconstructor.getPreviousViewTrackedSamples().size());
        assertFalse(reconstructor.isFirstView());
        assertTrue(reconstructor.isSecondView());
        assertFalse(reconstructor.isAdditionalView());
        verify(listener).onSamplesAccepted(eq(reconstructor), eq(0), anyList(), anyList());
        verify(listener, never()).onSamplesRejected(any(), anyInt(), anyList(), anyList());
    }

    /**
     * Checks that a second view without enough matches is rejected.
     */
    @Test
    void processOneView_whenSecondViewLacksMatches_rejectsSamples() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        assertEquals(1, reconstructor.getViewCount());
        assertNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
        verify(listener).onRequestMatches(eq(reconstructor), anyList(), anyList(), anyList(), eq(0), eq(1), anyList());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList());
        verify(listener, never()).onFail(reconstructor);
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
     * Checks that starting without views finishes the reconstruction.
     */
    @Test
    void start_whenNoMoreViews_finishes() {
        final var reconstructor = createReconstructor();

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        verify(listener).onFinish(reconstructor);
    }

    /**
     * Checks that resetting discards the progress of a reconstruction.
     */
    @Test
    void reset_whenStateWasModified_restoresDefaultValues() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();
        reconstructor.processOneView();
        reconstructor.cancel();
        reconstructor.currentMetricEstimatedCamera = new EstimatedCamera();
        reconstructor.previousMetricEstimatedCamera = new EstimatedCamera();
        reconstructor.activeMetricReconstructedPoints = new ArrayList<>();
        reconstructor.currentEuclideanEstimatedCamera = new EstimatedCamera();
        reconstructor.previousEuclideanEstimatedCamera = new EstimatedCamera();
        reconstructor.activeEuclideanReconstructedPoints = new ArrayList<>();
        reconstructor.currentScale = NEW_SCALE;

        reconstructor.reset();

        assertEquals(0, reconstructor.getViewCount());
        assertFalse(reconstructor.isRunning());
        assertFalse(reconstructor.isCancelled());
        assertNull(reconstructor.getCurrentMetricEstimatedCamera());
        assertNull(reconstructor.getPreviousMetricEstimatedCamera());
        assertNull(reconstructor.getActiveMetricReconstructedPoints());
        assertNull(reconstructor.getCurrentEuclideanEstimatedCamera());
        assertNull(reconstructor.getPreviousEuclideanEstimatedCamera());
        assertNull(reconstructor.getActiveEuclideanReconstructedPoints());
        assertEquals(BaseSparseReconstructor.DEFAULT_SCALE, reconstructor.getCurrentScale(), 0.0);
        assertTrue(reconstructor.getPreviousViewTrackedSamples().isEmpty());
    }

    /**
     * Creates a reconstructor running the real methods of the abstract class.
     *
     * @return a new reconstructor.
     */
    private BaseSparseReconstructor createReconstructor() {
        return createReconstructor(configuration, listener);
    }

    /**
     * Creates a reconstructor running the real methods of the abstract class.
     *
     * @param configuration configuration of the reconstructor.
     * @param listener      listener of the reconstructor.
     * @return a new reconstructor.
     */
    private static BaseSparseReconstructor createReconstructor(final SparseReconstructorConfiguration configuration,
            final BaseSparseReconstructorListener listener) {
        return mock(BaseSparseReconstructor.class, withSettings()
                .useConstructor(configuration, listener)
                .defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Makes the listener provide enough tracked samples for every view.
     */
    private void provideSamples() {
        doAnswer(invocation -> {
            addSamples(invocation.getArgument(CURRENT_SAMPLES_ARGUMENT));
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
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
