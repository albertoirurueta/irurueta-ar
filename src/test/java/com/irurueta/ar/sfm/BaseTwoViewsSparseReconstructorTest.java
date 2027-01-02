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

import java.time.Duration;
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
     * Id of a view whose samples are rejected.
     */
    private static final int REJECTED_VIEW_ID = 0;

    /**
     * Maximum time a reconstruction can take before it is considered to be looping forever.
     */
    private static final Duration TIMEOUT = Duration.ofMinutes(1);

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
     * Listeners that do not use the reason of a rejection need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onSamplesRejected_whenReasonOverloadNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseTwoViewsSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseTwoViewsSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onSamplesRejected(reconstructor, REJECTED_VIEW_ID, List.of(),
                ReconstructionFailureReason.NOT_ENOUGH_MATCHES, null));

        verifyNoInteractions(reconstructor);
        verify(defaultListener, never()).onSamplesRejected(reconstructor, REJECTED_VIEW_ID, List.of());
    }

    /**
     * Listeners that do not use the reason of a failure need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onFail_whenReasonOverloadNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseTwoViewsSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseTwoViewsSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onFail(reconstructor, ReconstructionFailureReason.OTHER,
                new IllegalStateException()));

        verifyNoInteractions(reconstructor);
        verify(defaultListener, never()).onFail(reconstructor);
    }

    /**
     * When the configuration allows no type of scene, a view is not rejected for its number of samples.
     */
    @Test
    void processOneView_whenNoSceneAllowed_rejectsWithFundamentalMatrixEstimationFailed() {
        configuration.setGeneralSceneAllowed(false);
        configuration.setPlanarSceneAllowed(false);
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(REJECTED_VIEW_ID), anyList(),
                eq(ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED), isNull());
    }

    /**
     * A first view without enough samples is rejected with its reason.
     */
    @Test
    void processOneView_whenFirstViewLacksSamples_rejectsWithNotEnoughSamples() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(REJECTED_VIEW_ID), anyList());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(REJECTED_VIEW_ID), anyList(),
                eq(ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), isNull());
    }

    /**
     * A listener raising an exception makes the process fail, notifying it once, and further calls do nothing until the
     * reconstructor is reset.
     */
    @Test
    void processOneView_whenListenerThrows_failsOnceUntilReset() {
        final var reconstructor = createReconstructor();
        final var exception = new IllegalStateException();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenThrow(exception);

        assertFalse(reconstructor.processOneView());
        assertFalse(reconstructor.processOneView());
        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isRunning());
        assertEquals(ReconstructionFailureReason.LISTENER_EXCEPTION, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
        verify(listener).hasMoreViewsAvailable(reconstructor);
        verify(listener).onFail(reconstructor);
        verify(listener).onFail(reconstructor, ReconstructionFailureReason.LISTENER_EXCEPTION, exception);
        verify(listener, never()).onCancel(reconstructor);
        verify(listener, never()).onFinish(reconstructor);

        reconstructor.reset();

        assertFalse(reconstructor.hasFailed());
        assertNull(reconstructor.getFailureReason());
        assertNull(reconstructor.getFailureCause());
    }

    /**
     * A listener resetting the reconstructor when it is notified of a failure leaves it ready to start again.
     */
    @Test
    void processOneView_whenListenerResetsOnFailure_keepsNoProcessedViews() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenThrow(new IllegalStateException());
        doAnswer(invocation -> {
            reconstructor.reset();
            return null;
        }).when(listener).onFail(reconstructor);

        assertFalse(reconstructor.processOneView());

        assertEquals(0, reconstructor.getViewCount());
        assertFalse(reconstructor.hasFailed());
        verify(listener).onFail(eq(reconstructor), eq(ReconstructionFailureReason.LISTENER_EXCEPTION),
                any(IllegalStateException.class));
    }

    /**
     * An exception raised by the notification of a failure is propagated.
     */
    @Test
    void processOneView_whenFailureNotificationThrows_propagatesException() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenThrow(new IllegalStateException());
        final var exception = new UnsupportedOperationException();
        doThrow(exception).when(listener).onFail(reconstructor);

        assertSame(exception, assertThrows(UnsupportedOperationException.class, reconstructor::processOneView));

        assertTrue(reconstructor.hasFailed());
    }

    /**
     * Calls made by the listener while a view is being processed do nothing.
     */
    @Test
    void processOneView_whenCalledWhileProcessingView_doesNothing() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        final var reentrantResults = new ArrayList<Boolean>();
        doAnswer(invocation -> {
            reentrantResults.add(reconstructor.processOneView());
            reconstructor.start();
            return null;
        }).when(listener).onRequestSamplesForCurrentView(any(), anyInt(), anyList());

        assertTimeoutPreemptively(TIMEOUT, () -> assertTrue(reconstructor.processOneView()));

        assertEquals(List.of(true), reentrantResults);
        assertEquals(1, reconstructor.getViewCount());
        verify(listener).onRequestSamplesForCurrentView(any(), anyInt(), anyList());
    }

    /**
     * A listener implementing only the methods that were required before failures had a reason is still notified of
     * rejected samples and failures.
     */
    @Test
    void start_whenListenerImplementsOnlyRequiredMethods_notifiesRejectionAndFailure() {
        final var legacyListener = new LegacyListener();
        final var reconstructor = createReconstructor(configuration, legacyListener);

        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        assertEquals(1, legacyListener.rejections);
        assertEquals(1, legacyListener.failures);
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

    /**
     * Listener implementing only the methods that every listener must implement, which is a real class since its
     * compilation is what is checked. It gives no samples and fails the second time views are asked for.
     */
    private static final class LegacyListener implements BaseTwoViewsSparseReconstructorListener {

        /**
         * Number of times views have been asked for.
         */
        private int requests;

        /**
         * Number of rejected views.
         */
        private int rejections;

        /**
         * Number of failures.
         */
        private int failures;

        /**
         * {@inheritDoc}
         */
        @Override
        public boolean hasMoreViewsAvailable(final BaseTwoViewsSparseReconstructor reconstructor) {
            if (requests++ > 0) {
                throw new IllegalStateException();
            }
            return true;
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onRequestSamplesForCurrentView(final BaseTwoViewsSparseReconstructor reconstructor,
                final int viewId, final List samples) {
            // no samples are given, so that the view is rejected
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onSamplesAccepted(final BaseTwoViewsSparseReconstructor reconstructor, final int viewId,
                final List samples) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onSamplesRejected(final BaseTwoViewsSparseReconstructor reconstructor, final int viewId,
                final List samples) {
            rejections++;
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onRequestMatches(final BaseTwoViewsSparseReconstructor reconstructor, final List samples1,
                final List samples2, final int viewId1, final int viewId2, final List matches) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFundamentalMatrixEstimated(final BaseTwoViewsSparseReconstructor reconstructor,
                final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onCamerasEstimated(final BaseTwoViewsSparseReconstructor reconstructor, final int viewId1,
                final int viewId2, final EstimatedCamera camera1, final EstimatedCamera camera2) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onReconstructedPointsEstimated(final BaseTwoViewsSparseReconstructor reconstructor,
                final List matches, final List points) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onStart(final BaseTwoViewsSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFinish(final BaseTwoViewsSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onCancel(final BaseTwoViewsSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFail(final BaseTwoViewsSparseReconstructor reconstructor) {
            failures++;
        }
    }
}
