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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.MetricTransformation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.exceptions.base.MockitoException;
import org.mockito.junit.jupiter.MockitoExtension;


import java.time.Duration;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/**
 * Tests for the behaviour {@link BasePairedViewsSparseReconstructor} implements on its own. Whole reconstructions are
 * covered by the tests of
 * its concrete subclasses.
 */
@ExtendWith(MockitoExtension.class)
@SuppressWarnings("unchecked")
class BasePairedViewsSparseReconstructorTest {

    /**
     * Position of the first view samples when samples are requested.
     */
    private static final int FIRST_SAMPLES_ARGUMENT = 3;

    /**
     * Position of the second view samples when samples are requested.
     */
    private static final int SECOND_SAMPLES_ARGUMENT = 4;

    /**
     * Position of the matches when they are requested.
     */
    private static final int MATCHES_ARGUMENT = 5;

    /**
     * Number of samples enough to estimate a fundamental matrix.
     */
    private static final int ENOUGH_SAMPLES = 10;

    /**
     * Scale assigned before resetting a reconstructor.
     */
    private static final double NEW_SCALE = 2.5;

    /**
     * Id of a view whose samples are rejected.
     */
    private static final int REJECTED_VIEW_ID = 0;

    /**
     * Id of the other view of a rejected pair of views.
     */
    private static final int OTHER_REJECTED_VIEW_ID = 1;

    /**
     * Maximum time given to a process that must end, so that a regression does not loop forever.
     */
    private static final Duration TIMEOUT = Duration.ofMinutes(1);

    /**
     * Configuration of the reconstructors under test.
     */
    private final PairedViewsSparseReconstructorConfiguration configuration =
            new PairedViewsSparseReconstructorConfiguration();

    /**
     * Listener notified by the reconstructors under test.
     */
    @Mock
    private BasePairedViewsSparseReconstructorListener listener;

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
        assertNull(reconstructor.getMetricReconstructedPoints());
        assertNull(reconstructor.getEuclideanReconstructedPoints());
        assertNull(reconstructor.getPreviousViewSamples());
        assertNull(reconstructor.getCurrentViewSamples());
        assertEquals(BasePairedViewsSparseReconstructor.DEFAULT_SCALE, reconstructor.getCurrentScale(), 0.0);
        verifyNoInteractions(listener);
    }

    /**
     * Checks the view stage of a new reconstructor.
     */
    @Test
    void isFirstViewPair_whenNoViewProcessed_returnsTrue() {
        final var reconstructor = createReconstructor();

        assertTrue(reconstructor.isFirstViewPair());
        assertFalse(reconstructor.isAdditionalViewPair());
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
    void processOneViewPair_whenNoMoreViews_finishes() {
        final var reconstructor = createReconstructor();

        assertFalse(reconstructor.processOneViewPair());

        assertTrue(reconstructor.isFinished());
        assertFalse(reconstructor.isRunning());
        verify(listener).onStart(reconstructor);
        verify(listener).onFinish(reconstructor);
        verify(listener, never()).onRequestSamplesForCurrentViewPair(any(), anyInt(), anyInt(), anyList(), anyList());
    }

    /**
     * Checks that a pair of views without enough samples is rejected.
     */
    @Test
    void processOneViewPair_whenPairLacksSamples_rejectsSamples() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);

        assertTrue(reconstructor.processOneViewPair());

        assertEquals(0, reconstructor.getViewCount());
        assertTrue(reconstructor.isRunning());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), eq(0), anyList(), anyList());
        verify(listener, never()).onRequestMatches(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
    }

    /**
     * Checks that a pair of views without enough matches is rejected.
     */
    @Test
    void processOneViewPair_whenPairLacksMatches_rejectsSamples() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();

        assertTrue(reconstructor.processOneViewPair());

        assertEquals(0, reconstructor.getViewCount());
        assertEquals(ENOUGH_SAMPLES, reconstructor.getPreviousViewSamples().size());
        assertEquals(ENOUGH_SAMPLES, reconstructor.getCurrentViewSamples().size());
        verify(listener).onRequestMatches(eq(reconstructor), eq(0), eq(1), anyList(), anyList(), anyList());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), eq(0), anyList(), anyList());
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
     * Checks that a reentrant start is ignored while running.
     */
    @Test
    void start_whenAlreadyRunning_doesNothing() {
        final var reconstructor = createReconstructor();
        doAnswer(invocation -> {
            reconstructor.start();
            return null;
        }).when(listener).onStart(reconstructor);

        reconstructor.start();

        verify(listener).onStart(reconstructor);
        verify(listener).hasMoreViewsAvailable(reconstructor);
        verify(listener).onFinish(reconstructor);
    }

    /**
     * Checks that resetting discards the progress of a reconstruction.
     */
    @Test
    void reset_whenStateWasModified_restoresDefaultValues() {
        final var reconstructor = createReconstructor();
        reconstructor.currentMetricEstimatedCamera = new EstimatedCamera();
        reconstructor.previousMetricEstimatedCamera = new EstimatedCamera();
        reconstructor.metricReconstructedPoints = new ArrayList<>();
        reconstructor.currentEuclideanEstimatedCamera = new EstimatedCamera();
        reconstructor.previousEuclideanEstimatedCamera = new EstimatedCamera();
        reconstructor.euclideanReconstructedPoints = new ArrayList<>();
        reconstructor.currentScale = NEW_SCALE;
        reconstructor.cancel();

        reconstructor.reset();

        assertFalse(reconstructor.isCancelled());
        assertNull(reconstructor.getCurrentMetricEstimatedCamera());
        assertNull(reconstructor.getPreviousMetricEstimatedCamera());
        assertNull(reconstructor.getMetricReconstructedPoints());
        assertNull(reconstructor.getCurrentEuclideanEstimatedCamera());
        assertNull(reconstructor.getPreviousEuclideanEstimatedCamera());
        assertNull(reconstructor.getEuclideanReconstructedPoints());
        assertEquals(BasePairedViewsSparseReconstructor.DEFAULT_SCALE, reconstructor.getCurrentScale(), 0.0);
    }

    /**
     * Checks that the initial pair of views needs no transformation.
     */
    @Test
    void transformPairOfCamerasAndPoints_whenInitialPair_returnsTrue() {
        final var reconstructor = createReconstructor();

        assertTrue(reconstructor.transformPairOfCamerasAndPoints(true));
    }

    /**
     * Checks that both estimated cameras are required.
     */
    @Test
    void transformPairOfCamerasAndPoints_whenEstimatedCamerasAreMissing_returnsFalse() {
        final var reconstructor = createReconstructor();

        assertFalse(reconstructor.transformPairOfCamerasAndPoints(false));
    }

    /**
     * Checks that estimated cameras must contain a camera.
     */
    @Test
    void transformPairOfCamerasAndPoints_whenCamerasAreMissing_returnsFalse() {
        final var reconstructor = createReconstructor();
        reconstructor.previousMetricEstimatedCamera = new EstimatedCamera();
        reconstructor.currentMetricEstimatedCamera = new EstimatedCamera();

        assertFalse(reconstructor.transformPairOfCamerasAndPoints(false));
    }

    /**
     * A failed upgrade to the Euclidean stratum with a scale that is not a positive number is reported as an invalid
     * scale.
     *
     * @throws AlgebraException never.
     */
    @Test
    void upgradeToEuclidean_whenTransformationFailsWithZeroScale_keepsInvalidScaleReason() throws AlgebraException {
        final var reconstructor = createReconstructorFailingToUpgrade();

        assertFalse(reconstructor.upgradeToEuclidean(0.0));

        assertEquals(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, reconstructor.getFailureReason());
        assertInstanceOf(ReconstructionStepException.class, reconstructor.getFailureCause());
        assertInstanceOf(AlgebraException.class, reconstructor.getFailureCause().getCause());
    }

    /**
     * A failed upgrade to the Euclidean stratum with a valid scale is a post-processing failure.
     *
     * @throws AlgebraException never.
     */
    @Test
    void upgradeToEuclidean_whenTransformationFailsWithValidScale_keepsPostProcessingReason()
            throws AlgebraException {
        final var reconstructor = createReconstructorFailingToUpgrade();

        assertFalse(reconstructor.upgradeToEuclidean(NEW_SCALE));

        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
    }

    /**
     * Listeners that do not use the reason of a rejection need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onSamplesRejected_whenReasonOverloadNotImplemented_doesNothing() {
        final var defaultListener = mock(BasePairedViewsSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BasePairedViewsSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onSamplesRejected(reconstructor, REJECTED_VIEW_ID,
                OTHER_REJECTED_VIEW_ID, List.of(), List.of(), ReconstructionFailureReason.NOT_ENOUGH_MATCHES, null));

        verifyNoInteractions(reconstructor);
        verify(defaultListener, never()).onSamplesRejected(reconstructor, REJECTED_VIEW_ID, OTHER_REJECTED_VIEW_ID,
                List.of(), List.of());
    }

    /**
     * Listeners that do not use the reason of a failure need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onFail_whenReasonOverloadNotImplemented_doesNothing() {
        final var defaultListener = mock(BasePairedViewsSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BasePairedViewsSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onFail(reconstructor, ReconstructionFailureReason.OTHER,
                new IllegalStateException()));

        verifyNoInteractions(reconstructor);
        verify(defaultListener, never()).onFail(reconstructor);
    }

    /**
     * A listener raising an exception when intrinsic parameters are requested for a planar scene makes the process fail
     * because of the listener.
     */
    @Test
    void processOneViewPair_whenIntrinsicsRequestThrowsOnPlanarScene_failsWithListenerException() {
        configuration.setGeneralSceneAllowed(false).setPlanarSceneAllowed(true).setIntrinsicParametersKnown(true);
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();
        provideMatches();
        final var exception = new IllegalStateException();
        doThrow(exception).when(listener).onIntrinsicParametersRequested(any(), anyInt());

        assertFalse(reconstructor.processOneViewPair());

        assertTrue(reconstructor.hasFailed());
        assertEquals(ReconstructionFailureReason.LISTENER_EXCEPTION, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
        verify(listener).onFail(reconstructor);
        verify(listener).onFail(reconstructor, ReconstructionFailureReason.LISTENER_EXCEPTION, exception);
    }

    /**
     * An exception that comes neither from the listener nor from the storage makes the process fail for another reason.
     */
    @Test
    void processOneViewPair_whenMatchIsNull_failsWithOtherReason() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();
        doAnswer(invocation -> {
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            IntStream.range(0, ENOUGH_SAMPLES).forEach(i -> matches.add(null));
            return null;
        }).when(listener).onRequestMatches(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());

        assertFalse(reconstructor.processOneViewPair());

        assertEquals(ReconstructionFailureReason.OTHER, reconstructor.getFailureReason());
        assertInstanceOf(NullPointerException.class, reconstructor.getFailureCause());
        assertFalse(reconstructor.isRunning());
    }

    /**
     * A process that has failed does nothing when started again.
     */
    @Test
    void start_whenFailed_doesNothing() {
        final var reconstructor = createReconstructor();
        doThrow(new IllegalStateException()).when(listener).hasMoreViewsAvailable(reconstructor);
        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        assertFalse(reconstructor.processOneViewPair());
        verify(listener).onStart(reconstructor);
        verify(listener).hasMoreViewsAvailable(reconstructor);
        verify(listener).onFail(reconstructor);
    }

    /**
     * Cancelling while a view pair is processed notifies the cancellation and no failure.
     */
    @Test
    void start_whenCancelledWhileProcessingPair_notifiesCancelWithoutFailure() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        doAnswer(invocation -> {
            reconstructor.cancel();
            return null;
        }).when(listener).onRequestSamplesForCurrentViewPair(any(), anyInt(), anyInt(), anyList(), anyList());

        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        assertFalse(reconstructor.hasFailed());
        verify(listener).onCancel(reconstructor);
        verify(listener, never()).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
    }

    /**
     * A call to process a view pair made by the listener while one is being processed does nothing.
     */
    @Test
    void processOneViewPair_whenCalledByListener_doesNothing() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        doAnswer(invocation -> {
            assertTrue(reconstructor.processOneViewPair());
            return null;
        }).when(listener).onRequestSamplesForCurrentViewPair(any(), anyInt(), anyInt(), anyList(), anyList());

        assertTrue(reconstructor.processOneViewPair());

        assertFalse(reconstructor.hasFailed());
        verify(listener).onRequestSamplesForCurrentViewPair(any(), anyInt(), anyInt(), anyList(), anyList());
    }

    /**
     * A listener implementing only the methods that every listener must implement is still notified of rejections and
     * failures.
     */
    @Test
    void start_whenListenerImplementsOnlyRequiredMethods_notifiesRejectionAndFailure() {
        final var legacyListener = new LegacyListener();
        final var reconstructor = createReconstructor(configuration, legacyListener);

        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        assertEquals(1, legacyListener.rejections);
        assertEquals(1, legacyListener.failures);
        assertTrue(reconstructor.hasFailed());
    }

    /**
     * Creates a reconstructor running the real methods of the abstract class.
     *
     * @return a new reconstructor.
     */
    private BasePairedViewsSparseReconstructor createReconstructor() {
        return createReconstructor(configuration, listener);
    }

    /**
     * Creates a reconstructor running the real methods of the abstract class.
     *
     * @param configuration configuration of the reconstructor.
     * @param listener      listener of the reconstructor.
     * @return a new reconstructor.
     */
    private static BasePairedViewsSparseReconstructor createReconstructor(
            final PairedViewsSparseReconstructorConfiguration configuration,
            final BasePairedViewsSparseReconstructorListener listener) {
        return mock(BasePairedViewsSparseReconstructor.class, withSettings()
                .useConstructor(configuration, listener)
                .defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Creates a reconstructor whose upgrade to the Euclidean stratum fails.
     *
     * @return a new reconstructor.
     * @throws AlgebraException never.
     */
    private BasePairedViewsSparseReconstructor createReconstructorFailingToUpgrade() throws AlgebraException {
        final var reconstructor = createReconstructor();
        final var transformation = mock(MetricTransformation3D.class);
        when(transformation.transformAndReturnNew(any(PinholeCamera.class))).thenThrow(new AlgebraException());
        reconstructor.referenceEuclideanTransformation = transformation;
        reconstructor.previousMetricEstimatedCamera = new EstimatedCamera();
        reconstructor.previousMetricEstimatedCamera.setCamera(new PinholeCamera());
        reconstructor.currentMetricEstimatedCamera = new EstimatedCamera();
        reconstructor.currentMetricEstimatedCamera.setCamera(new PinholeCamera());
        return reconstructor;
    }

    /**
     * Makes the listener provide enough samples for both views of every pair.
     */
    private void provideSamples() {
        doAnswer(invocation -> {
            addSamples(invocation.getArgument(FIRST_SAMPLES_ARGUMENT));
            addSamples(invocation.getArgument(SECOND_SAMPLES_ARGUMENT));
            return null;
        }).when(listener).onRequestSamplesForCurrentViewPair(any(), anyInt(), anyInt(), anyList(), anyList());
    }

    /**
     * Makes the listener match enough samples of both views of every pair.
     */
    private void provideMatches() {
        doAnswer(invocation -> {
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            for (var i = 0; i < ENOUGH_SAMPLES; i++) {
                final var match = new MatchedSamples();
                final var sample1 = new Sample2D();
                sample1.setPoint(new InhomogeneousPoint2D(i, i));
                final var sample2 = new Sample2D();
                sample2.setPoint(new InhomogeneousPoint2D(i, i));
                match.setSamples(new Sample2D[]{sample1, sample2});
                match.setViewIds(new int[]{0, 1});
                matches.add(match);
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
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
    private static final class LegacyListener implements BasePairedViewsSparseReconstructorListener {

        /**
         * Number of times views have been asked for.
         */
        private int requests;

        /**
         * Number of rejected view pairs.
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
        public boolean hasMoreViewsAvailable(final BasePairedViewsSparseReconstructor reconstructor) {
            if (requests++ > 0) {
                throw new IllegalStateException();
            }
            return true;
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onRequestSamplesForCurrentViewPair(final BasePairedViewsSparseReconstructor reconstructor,
                final int viewId1, final int viewId2, final List samples1, final List samples2) {
            // no samples are given, so that the view pair is rejected
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onSamplesAccepted(final BasePairedViewsSparseReconstructor reconstructor, final int viewId1,
                final int viewId2, final List samples1, final List samples2) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onSamplesRejected(final BasePairedViewsSparseReconstructor reconstructor, final int viewId1,
                final int viewId2, final List samples1, final List samples2) {
            rejections++;
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onRequestMatches(final BasePairedViewsSparseReconstructor reconstructor, final int viewId1,
                final int viewId2, final List samples1, final List samples2, final List matches) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFundamentalMatrixEstimated(final BasePairedViewsSparseReconstructor reconstructor,
                final int viewId1, final int viewId2, final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onEuclideanCameraPairEstimated(final BasePairedViewsSparseReconstructor reconstructor,
                final int viewId1, final int viewId2, final double scale, final EstimatedCamera camera1,
                final EstimatedCamera camera2) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onEuclideanReconstructedPointsEstimated(final BasePairedViewsSparseReconstructor reconstructor,
                final int viewId1, final int viewId2, final double scale, final List points) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public PinholeCameraIntrinsicParameters onIntrinsicParametersRequested(
                final BasePairedViewsSparseReconstructor reconstructor, final int viewId) {
            return null;
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onStart(final BasePairedViewsSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFinish(final BasePairedViewsSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onCancel(final BasePairedViewsSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFail(final BasePairedViewsSparseReconstructor reconstructor) {
            failures++;
        }
    }
}
