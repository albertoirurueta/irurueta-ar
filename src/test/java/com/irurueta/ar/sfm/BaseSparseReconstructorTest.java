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

import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Named;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.NullSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.ArgumentCaptor;
import org.mockito.Mock;
import org.mockito.exceptions.base.MockitoException;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BiFunction;
import java.util.function.Consumer;
import java.util.stream.IntStream;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.AdditionalAnswers.delegatesTo;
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
     * Standard deviation, in pixels, of the noise of the sequence that an adjustment improves.
     */
    private static final double NOISE = 0.5;

    /**
     * Position of the samples of the last accepted view among the arguments of the request of matches.
     */
    private static final int PREVIOUS_SAMPLES_ARGUMENT = 1;

    /**
     * Number of samples enough to estimate a fundamental matrix.
     */
    private static final int ENOUGH_SAMPLES = 10;

    /**
     * Scale assigned before resetting a reconstructor.
     */
    private static final double NEW_SCALE = 2.5;

    /**
     * Maximum distance, in pixels, between two samples considered to be the same.
     */
    private static final double SAME_SAMPLE_DISTANCE = 1e-6;

    /**
     * Id of a point that does not exist.
     */
    private static final String UNKNOWN_POINT_ID = "unknown";

    /**
     * Number of views of the sequences of a scene, all of which see every point.
     */
    private static final int SCENE_VIEWS = 5;

    /**
     * Id of the second view.
     */
    private static final int SECOND_VIEW = 1;

    /**
     * Id of the first additional view.
     */
    private static final int ADDITIONAL_VIEW = 2;

    /**
     * Id of the view where an extra point is created from its samples on this view and the previous one.
     */
    private static final int CREATION_VIEW = 3;

    /**
     * Id of the view following the creation of an extra point.
     */
    private static final int NEXT_VIEW = 4;

    /**
     * Factor applied to the centre of a camera to get a point behind it, on the other side from the scene.
     */
    private static final double BEHIND_FACTOR = 2.0;

    /**
     * Sample id of a point that is behind the cameras.
     */
    private static final String BEHIND_SAMPLE_ID = "behind";

    /**
     * Sample id of a point that cannot be triangulated.
     */
    private static final String UNTRIANGULABLE_SAMPLE_ID = "untriangulable";

    /**
     * Sample id of an extra point that can be triangulated.
     */
    private static final String EXTRA_SAMPLE_ID = "extra";

    /**
     * Position of the id of the current view when samples are requested.
     */
    private static final int CURRENT_VIEW_ARGUMENT = 2;

    /**
     * Position of the id of the current view when matches are requested.
     */
    private static final int MATCHES_VIEW_ARGUMENT = 5;

    /**
     * Position of the list of matches when matches are requested.
     */
    private static final int MATCHES_ARGUMENT = 6;

    /**
     * Id of a view whose samples are rejected.
     */
    private static final int REJECTED_VIEW_ID = 0;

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
     * Checks that a storage is required.
     */
    @Test
    void constructor_whenStorageIsNull_throwsNullPointerException() {
        final var adjuster = new InMemoryBundleAdjuster();

        final var exception = assertThrows(MockitoException.class, () -> createReconstructor(null, adjuster));

        assertTrue(isCausedByNullPointer(exception));
    }

    /**
     * Checks that an adjuster is required.
     */
    @Test
    void constructor_whenAdjusterIsNull_throwsNullPointerException() {
        final var storage = new InMemoryReconstructionStorage();

        final var exception = assertThrows(MockitoException.class, () -> createReconstructor(storage, null));

        assertTrue(isCausedByNullPointer(exception));
    }

    /**
     * Checks that the adjuster depends on the kinds of data that are kept on disk.
     *
     * @param camerasOnDisk whether cameras are on disk.
     * @param pointsOnDisk  whether points are on disk.
     * @param samplesOnDisk whether samples are on disk.
     * @param expected      expected type of adjuster.
     */
    @ParameterizedTest
    @MethodSource("adjustersByKindOnDisk")
    void constructor_whenOnlyStorage_choosesAdjuster(
            final boolean camerasOnDisk, final boolean pointsOnDisk, final boolean samplesOnDisk,
            final Class<? extends BundleAdjuster> expected) {
        final var storageConfiguration = TemporaryFileReconstructionStorageConfiguration.make()
                .setCamerasOnDisk(camerasOnDisk)
                .setPointsOnDisk(pointsOnDisk)
                .setSamplesOnDisk(samplesOnDisk);

        try (final var storage = new TemporaryFileReconstructionStorage(storageConfiguration)) {
            final var reconstructor = createReconstructor(storage);

            assertSame(storage, reconstructor.getStorage());
            assertInstanceOf(expected, reconstructor.getBundleAdjuster());
        }
    }

    /**
     * Checks that a storage of the caller that limits points or samples gets an adjuster by blocks.
     *
     * @param maxPoints  maximum number of points in memory.
     * @param maxSamples maximum number of samples in memory.
     */
    @ParameterizedTest
    @CsvSource({"100, 2147483647", "2147483647, 100"})
    void constructor_whenCustomLimitedStorage_usesTemporaryFileAdjuster(final int maxPoints, final int maxSamples) {
        final var storage = mock(ReconstructionStorage.class);
        when(storage.getMaxPointsInMemory()).thenReturn(maxPoints);
        lenient().when(storage.getMaxSamplesInMemory()).thenReturn(maxSamples);

        final var reconstructor = createReconstructor(storage);

        assertInstanceOf(TemporaryFileBundleAdjuster.class, reconstructor.getBundleAdjuster());
    }

    /**
     * Checks that a storage is required when no adjuster is given.
     */
    @Test
    void constructor_whenOnlyStorageIsNull_throwsNullPointerException() {
        final var exception = assertThrows(MockitoException.class,
                () -> createReconstructor((ReconstructionStorage) null));

        assertTrue(isCausedByNullPointer(exception));
    }

    /**
     * Checks that the given storage and adjuster are kept.
     */
    @Test
    void constructor_whenStorageAndAdjuster_keepsThem() {
        final var storage = new InMemoryReconstructionStorage();
        final var adjuster = new InMemoryBundleAdjuster();

        final var reconstructor = createReconstructor(storage, adjuster);

        assertSame(storage, reconstructor.getStorage());
        assertSame(adjuster, reconstructor.getBundleAdjuster());
    }

    /**
     * Checks that a new reconstructor has no cameras, points or samples.
     */
    @Test
    void getMetricCameras_whenNothingProcessed_returnsEmpty() {
        final var reconstructor = createReconstructor();

        assertTrue(reconstructor.getMetricCameras().isEmpty());
        assertTrue(reconstructor.getEuclideanCameras().isEmpty());
        assertNull(reconstructor.getMetricCamera(0));
        assertNull(reconstructor.getEuclideanCamera(0));
        assertTrue(reconstructor.getPointIds().isEmpty());
        assertTrue(reconstructor.getMetricPoints().isEmpty());
        assertTrue(reconstructor.getEuclideanPoints().isEmpty());
        assertTrue(reconstructor.getPointSamples(UNKNOWN_POINT_ID).isEmpty());
        assertThrows(NullPointerException.class, () -> reconstructor.getMetricPoints(null));
        assertThrows(NullPointerException.class, () -> reconstructor.getPointSamples(null));
    }

    /**
     * Checks that cancelling also cancels the adjuster.
     */
    @Test
    void cancel_whenCalled_cancelsAdjuster() {
        final var adjuster = mock(BundleAdjuster.class);
        final var reconstructor = createReconstructor(new InMemoryReconstructionStorage(), adjuster);

        reconstructor.cancel();

        verify(adjuster).cancel();
    }

    /**
     * Checks that a process cancelled before being started does nothing.
     */
    @Test
    void processOneView_whenCancelledBeforeStarting_doesNothing() {
        final var reconstructor = createReconstructor();
        reconstructor.cancel();

        assertFalse(reconstructor.processOneView());

        verifyNoInteractions(listener);
    }

    /**
     * Checks that cancelling between two views notifies the cancellation once, without requesting more views.
     */
    @Test
    void processOneView_whenCancelledBetweenViews_notifiesCancel() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        provideSamples();
        reconstructor.processOneView();
        reconstructor.cancel();

        assertFalse(reconstructor.processOneView());
        assertFalse(reconstructor.processOneView());

        assertFalse(reconstructor.isRunning());
        verify(listener).onCancel(reconstructor);
        verify(listener).hasMoreViewsAvailable(reconstructor);
    }

    /**
     * Checks that a finished process notifies nothing more.
     */
    @Test
    void processOneView_whenFinished_doesNothing() {
        final var reconstructor = createReconstructor();
        reconstructor.processOneView();

        assertFalse(reconstructor.processOneView());
        reconstructor.start();

        verify(listener).onStart(reconstructor);
        verify(listener).onFinish(reconstructor);
    }

    /**
     * Checks that a listener raising an exception makes the process fail once.
     */
    @Test
    void processOneView_whenListenerThrows_fails() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenThrow(new IllegalStateException());

        assertFalse(reconstructor.processOneView());
        assertFalse(reconstructor.processOneView());

        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isRunning());
        assertFalse(reconstructor.isFinished());
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
    }

    /**
     * The exception that makes the process fail is kept until the reconstructor is reset.
     */
    @Test
    void getFailureCause_whenListenerThrows_returnsExceptionUntilReset() {
        final var reconstructor = createReconstructor();
        final var exception = new IllegalStateException();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenThrow(exception);
        assertNull(reconstructor.getFailureCause());

        reconstructor.processOneView();

        assertSame(exception, reconstructor.getFailureCause());
        reconstructor.reset();
        assertNull(reconstructor.getFailureCause());
    }

    /**
     * Checks that a process whose storage cannot be emptied fails.
     */
    @Test
    void processOneView_whenStorageCannotBeCleared_fails() {
        final var storage = mock(ReconstructionStorage.class);
        doThrow(new IllegalStateException()).when(storage).clear();
        final var reconstructor = createReconstructor(storage, new InMemoryBundleAdjuster());

        assertFalse(reconstructor.processOneView());

        assertTrue(reconstructor.hasFailed());
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onStart(reconstructor);
    }

    /**
     * Checks that resetting reports a storage that cannot be emptied.
     */
    @Test
    void reset_whenStorageCannotBeCleared_throwsReconstructionStorageException() {
        final var storage = mock(ReconstructionStorage.class);
        doThrow(new IllegalStateException()).when(storage).clear();
        final var reconstructor = createReconstructor(storage, new InMemoryBundleAdjuster());

        assertThrows(ReconstructionStorageException.class, reconstructor::reset);
    }

    /**
     * Checks that a first view whose samples have no id is rejected, and that the next one is processed.
     */
    @Test
    void processOneView_whenFirstViewSamplesHaveNoId_rejectsViewAndAcceptsNextOne() {
        final var reconstructor = createReconstructor();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenReturn(true);
        doAnswer(invocation -> {
            invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT).add(new Sample2D());
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        assertTrue(reconstructor.processOneView());
        assertEquals(0, reconstructor.getViewCount());

        provideSamples();
        assertTrue(reconstructor.processOneView());

        assertEquals(1, reconstructor.getViewCount());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), anyList(), anyList());
        verify(listener).onSamplesAccepted(eq(reconstructor), eq(0), anyList(), anyList());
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
     * Listeners that do not use adjustments need not implement their notification, which does nothing by default.
     */
    @Test
    @SuppressWarnings("unchecked")
    void onReconstructionAdjusted_whenNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onReconstructionAdjusted(reconstructor, true, List.of(), List.of()));

        verifyNoInteractions(reconstructor);
    }

    /**
     * Listeners that do not use adjustments need not implement the notification of a failed one, which does nothing by
     * default.
     */
    @Test
    void onReconstructionAdjustmentFailed_whenNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onReconstructionAdjustmentFailed(reconstructor, true));

        verifyNoInteractions(reconstructor);
    }

    /**
     * Listeners that do not use the reason of a rejection need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onSamplesRejected_whenReasonOverloadNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onSamplesRejected(reconstructor, REJECTED_VIEW_ID,
                List.of(), List.of(), ReconstructionFailureReason.NOT_ENOUGH_MATCHES, null));

        verifyNoInteractions(reconstructor);
        verify(defaultListener, never()).onSamplesRejected(reconstructor, REJECTED_VIEW_ID, List.of(), List.of());
    }

    /**
     * Listeners that do not use the reason of a failure need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onFail_whenReasonOverloadNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onFail(reconstructor, ReconstructionFailureReason.OTHER,
                new IllegalStateException()));

        verifyNoInteractions(reconstructor);
        verify(defaultListener, never()).onFail(reconstructor);
    }

    /**
     * Listeners that do not use the result of adjustments need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onReconstructionAdjustmentResult_whenNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);
        final var result = mock(BundleAdjusterResult.class);

        assertDoesNotThrow(() -> defaultListener.onReconstructionAdjustmentResult(reconstructor, true, result));

        verifyNoInteractions(reconstructor);
        verifyNoInteractions(result);
    }

    /**
     * Listeners that do not use the cause of a failed adjustment need not implement its notification, which does
     * nothing by default.
     */
    @Test
    void onReconstructionAdjustmentFailed_whenCauseOverloadNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onReconstructionAdjustmentFailed(reconstructor, true,
                new IllegalStateException()));

        verifyNoInteractions(reconstructor);
        verify(defaultListener, never()).onReconstructionAdjustmentFailed(reconstructor, true);
    }

    /**
     * Listeners that do not use statistics need not implement their notification, which does nothing by default.
     */
    @Test
    void onViewProcessed_whenNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);
        final var statistics = new ViewStatistics(REJECTED_VIEW_ID, false, 0, 0, 0, 0.0, Double.NaN, 0);

        assertDoesNotThrow(() -> defaultListener.onViewProcessed(reconstructor, statistics));

        verifyNoInteractions(reconstructor);
    }

    /**
     * Listeners that do not handle a loss of tracking need not implement its notification, which does nothing by
     * default.
     */
    @Test
    void onTrackingLost_whenNotImplemented_doesNothing() {
        final var defaultListener = mock(BaseSparseReconstructorListener.class, CALLS_REAL_METHODS);
        final var reconstructor = mock(BaseSparseReconstructor.class);

        assertDoesNotThrow(() -> defaultListener.onTrackingLost(reconstructor, ENOUGH_SAMPLES));

        verifyNoInteractions(reconstructor);
    }

    /**
     * Matches that name a point only by its id still give the pairs of samples needed to estimate the fundamental
     * matrix, from which the intrinsic parameters of an additional camera are estimated.
     */
    @Test
    void processOneView_whenMatchesNamePointsOnly_estimatesFundamentalMatrix() {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene)
                .setUseDAQForAdditionalCamerasIntrinics(true)
                .setAdditionalCamerasIntrinsics(null);
        final var reconstructor = createAccepting(configuration);
        SequenceViews.supply(listener, scene);
        supplyPointOnlyMatches(scene);
        processViews(reconstructor, ADDITIONAL_VIEW);

        try (final var estimation = mockStatic(AdditionalCameraEstimation.class, CALLS_REAL_METHODS)) {
            estimation.when(() -> AdditionalCameraEstimation.estimateIntrinsicsDAQ(any(), any()))
                    .thenReturn(StepOutcome.success(scene.getIntrinsics()));

            reconstructor.processOneView();
        }

        assertEquals(ADDITIONAL_VIEW + 1, reconstructor.getViewCount());
        verify(listener, times(ADDITIONAL_VIEW)).onFundamentalMatrixEstimated(eq(reconstructor), any());
        assertEquals(ADDITIONAL_VIEW, reconstructor.getCurrentEstimatedFundamentalMatrix().getViewId2());
    }

    /**
     * When the camera of a view cannot be estimated after its fundamental matrix, the view is rejected, the matrix is
     * not notified and the one of the last accepted view remains.
     */
    @Test
    void processOneView_whenCameraFailsAfterFundamentalMatrix_keepsPreviousMatrix() {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene).setUseDAQForAdditionalCamerasIntrinics(true);
        final var reconstructor = createAccepting(configuration);
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);
        final var matrix = reconstructor.getCurrentEstimatedFundamentalMatrix();

        try (final var estimation = mockStatic(AdditionalCameraEstimation.class, CALLS_REAL_METHODS)) {
            estimation.when(() -> AdditionalCameraEstimation.estimate(any(), anyList(), anyList(), anyList(), any(),
                    any()))
                    .thenReturn(StepOutcome.failure(
                            ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED, null));

            reconstructor.processOneView();

            estimation.verify(() -> AdditionalCameraEstimation.estimateIntrinsicsDAQ(any(), any()));
        }

        assertEquals(ADDITIONAL_VIEW, reconstructor.getViewCount());
        assertSame(matrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
        verify(listener).onFundamentalMatrixEstimated(eq(reconstructor), any());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(ADDITIONAL_VIEW), anyList(), anyList());
    }

    /**
     * A point behind the cameras is an outlier, although its samples have no reprojection error, and it is not used to
     * estimate the camera of the next view.
     *
     * @throws CameraException       if a camera cannot be decomposed.
     * @throws NotAvailableException if the centre of a camera cannot be computed.
     */
    @Test
    void processOneView_whenPointIsOutlier_doesNotUseIt() throws CameraException, NotAvailableException {
        final var scene = sequence();
        final var cameras = scene.getTrueCameras();
        final var centreCamera = cameras.get(ADDITIONAL_VIEW).copy();
        centreCamera.decompose(false, true);
        final var centre = centreCamera.getCameraCenter();
        final var behind = new InhomogeneousPoint3D(BEHIND_FACTOR * centre.getInhomX(),
                BEHIND_FACTOR * centre.getInhomY(), BEHIND_FACTOR * centre.getInhomZ());
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        SequenceViews.supply(listener, scene);
        supplyExtraPoints(scene, Map.of(BEHIND_SAMPLE_ID, behind));
        processViews(reconstructor, NEXT_VIEW);
        final var pointId = reconstructor.getStorage().getSample(CREATION_VIEW, BEHIND_SAMPLE_ID).getPointId();
        final var point = reconstructor.getMetricPoints(List.of(pointId)).getFirst();
        assertFalse(point.isInlier());
        assertFalse(reconstructor.getMetricCamera(ADDITIONAL_VIEW).getCamera()
                .isPointInFrontOfCamera(point.getPoint()));
        assertTrue(reconstructor.getPointSamples(pointId).stream().allMatch(Sample2D::isInlier));

        final ArgumentCaptor<List<Point2D>> usedSamples = ArgumentCaptor.forClass(List.class);
        try (final var estimation = mockStatic(AdditionalCameraEstimation.class, CALLS_REAL_METHODS)) {
            reconstructor.processOneView();

            estimation.verify(() -> AdditionalCameraEstimation.estimate(
                    any(), anyList(), usedSamples.capture(), anyList(), any(), any()));
        }

        final var outlierSample = cameras.get(NEXT_VIEW).project(behind);
        assertEquals(scene.getNumberOfPoints(), usedSamples.getValue().size());
        assertTrue(usedSamples.getValue().stream()
                .noneMatch(used -> used.distanceTo(outlierSample) <= SAME_SAMPLE_DISTANCE));
        assertEquals(NEXT_VIEW + 1, reconstructor.getViewCount());
    }

    /**
     * Points are triangulated with the robust method set for points, whatever the method of the cameras is, or with the
     * non-robust triangulator when it is null.
     *
     * @param method method used to triangulate points, or null.
     */
    @ParameterizedTest
    @NullSource
    @EnumSource(value = RobustEstimatorMethod.class, names = "LMEDS")
    void processOneView_whenPointMethodConfigured_usesIt(final RobustEstimatorMethod method) {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene)
                .setAdditionalCamerasRobustEstimationMethod(RobustEstimatorMethod.RANSAC)
                .setRobustPointTriangulatorMethod(method);
        // covariances differentiate the triangulator, which creates more triangulators
        configuration.setPointsCovarianceKept(false);
        final var reconstructor = createAccepting(configuration);
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);
        final var points = scene.getNumberOfPoints();

        try (final var robust = mockStatic(RobustSinglePoint3DTriangulator.class, CALLS_REAL_METHODS);
             final var nonRobust = mockStatic(SinglePoint3DTriangulator.class, CALLS_REAL_METHODS)) {
            reconstructor.processOneView();

            if (method == null) {
                robust.verify(() -> RobustSinglePoint3DTriangulator.create(any(RobustEstimatorMethod.class)), never());
                nonRobust.verify(() -> SinglePoint3DTriangulator.create(any(Point3DTriangulatorType.class)),
                        times(points));
            } else {
                robust.verify(() -> RobustSinglePoint3DTriangulator.create(method), times(points));
                robust.verify(() -> RobustSinglePoint3DTriangulator.create(any(RobustEstimatorMethod.class)),
                        times(points));
            }
        }

        assertEquals(ADDITIONAL_VIEW + 1, reconstructor.getViewCount());
    }

    /**
     * A match whose samples cannot be triangulated gives no point, while the other points of the view are created or
     * extended and the process goes on.
     */
    @Test
    void processOneView_whenPointFails_skipsIt() {
        final var scene = sequence();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        SequenceViews.supply(listener, scene);
        final var extra = scene.getTruePoints().getFirst();
        final var extras = new LinkedHashMap<String, Point3D>();
        extras.put(UNTRIANGULABLE_SAMPLE_ID, null);
        extras.put(EXTRA_SAMPLE_ID, extra);
        supplyExtraPoints(scene, extras);
        processViews(reconstructor, CREATION_VIEW);
        final var previousPoints = reconstructor.getPointIds().size();

        assertTrue(reconstructor.processOneView());

        assertEquals(CREATION_VIEW + 1, reconstructor.getViewCount());
        assertEquals(previousPoints + 1, reconstructor.getPointIds().size());
        assertNull(reconstructor.getStorage().getSample(CREATION_VIEW, UNTRIANGULABLE_SAMPLE_ID).getPointId());
        assertNotNull(reconstructor.getStorage().getSample(CREATION_VIEW, EXTRA_SAMPLE_ID).getPointId());
        final ArgumentCaptor<List<MatchedSamples>> matches = ArgumentCaptor.forClass(List.class);
        verify(listener, atLeastOnce()).onMetricReconstructedPointsEstimated(
                eq(reconstructor), matches.capture(), anyList());
        final var lastMatches = matches.getValue();
        assertEquals(scene.getNumberOfPoints() + extras.size(), lastMatches.size());
        assertEquals(1, lastMatches.stream().filter(match -> match.getReconstructedPoint() == null).count());
        verify(listener, never()).onFail(reconstructor);
    }

    /**
     * With EPnP and no intrinsic parameters the view is rejected, and once they are available the next view is
     * accepted.
     */
    @Test
    void processOneView_whenNoIntrinsics_rejectsView() {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene).setAdditionalCamerasIntrinsics(null);
        final var reconstructor = createAccepting(configuration);
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);

        assertTrue(reconstructor.processOneView());

        assertEquals(ADDITIONAL_VIEW, reconstructor.getViewCount());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(ADDITIONAL_VIEW), anyList(), anyList());
        verify(listener, never()).onMetricCameraEstimated(
                any(), anyInt(), eq(ADDITIONAL_VIEW), any(), any());

        configuration.setAdditionalCamerasIntrinsics(scene.getIntrinsics());
        assertTrue(reconstructor.processOneView());

        assertEquals(ADDITIONAL_VIEW + 1, reconstructor.getViewCount());
        verify(listener).onMetricCameraEstimated(
                eq(reconstructor), eq(SECOND_VIEW), eq(ADDITIONAL_VIEW), any(), any());
        verify(listener, never()).onFail(reconstructor);
    }

    /**
     * When the step after estimating the initial cameras fails, the process fails once, nothing is adjusted and no more
     * views are requested.
     */
    @Test
    void start_whenFailed_stops() {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true);
        final var adjuster = mock(BundleAdjuster.class);
        // the step after estimating cameras is abstract, so the mock returns false for it
        final var reconstructor = createReconstructor(new InMemoryReconstructionStorage(), adjuster);
        SequenceViews.supply(listener, scene);

        reconstructor.start();
        assertFalse(reconstructor.processOneView());

        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isFinished());
        verify(listener).onMetricCameraEstimated(eq(reconstructor), eq(0), eq(SECOND_VIEW), any(), any());
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
        verify(listener, never()).onCancel(reconstructor);
        verify(listener, times(SECOND_VIEW + 1)).hasMoreViewsAvailable(reconstructor);
        verify(listener, times(SECOND_VIEW + 1)).onRequestSamples(
                any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        verifyNoInteractions(adjuster);
    }

    /**
     * When the step after estimating the camera of an additional view fails, the process fails once and no more views
     * are requested.
     */
    @Test
    void start_whenAdditionalViewFails_stops() {
        final var scene = sequence();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        doReturn(false).when(reconstructor).postProcessOne(false);
        SequenceViews.supply(listener, scene);

        reconstructor.start();

        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isFinished());
        assertEquals(ADDITIONAL_VIEW, reconstructor.getViewCount());
        verify(listener).onMetricCameraEstimated(eq(reconstructor), eq(SECOND_VIEW), eq(ADDITIONAL_VIEW), any(), any());
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
        verify(listener, times(ADDITIONAL_VIEW + 1)).onRequestSamples(
                any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
    }

    /**
     * When the step that follows an adjustment fails, the process fails once and no more views are requested.
     */
    @Test
    void start_whenStepAfterAdjustmentFails_stops() {
        final var scene = SequenceScene.builder().views(SCENE_VIEWS).noise(NOISE).build();
        SequenceViews.configure(configuration, scene).setLocalAdjustmentEnabled(true);
        final var reconstructor = createAccepting(configuration);
        doReturn(false).when(reconstructor).postProcessOne(false);
        SequenceViews.supply(listener, scene);

        reconstructor.start();

        assertTrue(reconstructor.hasFailed());
        assertEquals(ADDITIONAL_VIEW, reconstructor.getViewCount());
        verify(reconstructor).postProcessOne(false);
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
        verify(listener, times(ADDITIONAL_VIEW)).onRequestSamples(
                any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
    }

    /**
     * The samples of the first view are stored as soon as it is accepted, before any camera is known.
     */
    @Test
    void processOneView_whenFirstViewAccepted_storesItsSamples() {
        final var scene = sequence();
        final var storage = new InMemoryReconstructionStorage();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene), storage);
        SequenceViews.supply(listener, scene);

        reconstructor.processOneView();

        assertEquals(scene.createViewSamples(0).stream().map(Sample2D::getId).toList(),
                storage.getViewSamples(0).stream().map(Sample2D::getId).toList());
        assertTrue(storage.getViewIds().isEmpty());
        assertTrue(reconstructor.getMetricCameras().isEmpty());
    }

    /**
     * A second or additional view having a sample without id is rejected, and the next one is accepted.
     *
     * @param view id of the view having a sample without id.
     */
    @ParameterizedTest
    @ValueSource(ints = {SECOND_VIEW, ADDITIONAL_VIEW})
    void processOneView_whenLaterViewSampleHasNoId_rejectsViewAndAcceptsNextOne(final int view) {
        final var scene = sequence();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, view);
        final var missing = new AtomicBoolean(true);
        doAnswer(invocation -> {
            final var samples = invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT);
            samples.addAll(scene.createViewSamples(invocation.<Integer>getArgument(CURRENT_VIEW_ARGUMENT)));
            if (missing.getAndSet(false)) {
                samples.getFirst().setId(null);
            }
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());

        assertTrue(reconstructor.processOneView());
        assertEquals(view, reconstructor.getViewCount());
        assertTrue(reconstructor.processOneView());

        assertEquals(view + 1, reconstructor.getViewCount());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(view), anyList(), anyList());
        verify(listener, never()).onFail(reconstructor);
    }

    /**
     * A listener raising an exception in any callback makes the process fail once, and nothing else is processed.
     *
     * @param callback configures the callback of the listener that fails.
     */
    @ParameterizedTest
    @MethodSource("failingCallbacks")
    void processOneView_whenCallbackThrows_failsOnce(final Consumer<BaseSparseReconstructorListener> callback) {
        final var scene = sequence();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        SequenceViews.supply(listener, scene);
        callback.accept(doThrow(new IllegalStateException()).when(listener));

        reconstructor.start();
        assertFalse(reconstructor.processOneView());

        assertTrue(reconstructor.hasFailed());
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
    }

    /**
     * A storage failing at any step of the process makes it fail once.
     *
     * @param operation configures the operation of the storage that fails.
     */
    @ParameterizedTest
    @MethodSource("failingStorageOperations")
    void start_whenStorageOperationFails_failsOnce(final Consumer<ReconstructionStorage> operation) {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true);
        final var storage = mock(ReconstructionStorage.class, delegatesTo(new InMemoryReconstructionStorage()));
        operation.accept(doThrow(new IllegalStateException()).when(storage));
        final var reconstructor = createAccepting(configuration, storage);
        SequenceViews.supply(listener, scene);

        reconstructor.start();
        assertFalse(reconstructor.processOneView());

        assertTrue(reconstructor.hasFailed());
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
        verify(listener, never()).onCancel(reconstructor);
    }

    /**
     * When the intrinsic parameters of an additional view cannot be estimated with the DAQ method, the view is rejected
     * with their cause.
     */
    @Test
    void processOneView_whenDaqIntrinsicsFail_rejectsViewWithTheirCause() {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene).setUseDAQForAdditionalCamerasIntrinics(true);
        final var reconstructor = createAccepting(configuration);
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);
        final var matrix = reconstructor.getCurrentEstimatedFundamentalMatrix();
        final var exception = new IllegalStateException();

        try (final var estimation = mockStatic(AdditionalCameraEstimation.class, CALLS_REAL_METHODS)) {
            estimation.when(() -> AdditionalCameraEstimation.estimateIntrinsicsDAQ(any(), any()))
                    .thenReturn(StepOutcome.failure(
                            ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED, exception));

            reconstructor.processOneView();
        }

        assertSame(matrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(ADDITIONAL_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED), same(exception));
    }

    /**
     * When the intrinsic parameters of an additional view cannot be estimated with the DIAC method, the view is rejected
     * with their cause.
     */
    @Test
    void processOneView_whenDiacIntrinsicsFail_rejectsViewWithTheirCause() {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene).setUseDIACForAdditionalCamerasIntrinsics(true);
        final var reconstructor = createAccepting(configuration);
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);
        final var exception = new IllegalStateException();

        try (final var estimation = mockStatic(AdditionalCameraEstimation.class, CALLS_REAL_METHODS)) {
            estimation.when(() -> AdditionalCameraEstimation.estimateIntrinsicsDIAC(any(), any()))
                    .thenReturn(StepOutcome.failure(
                            ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED, exception));

            reconstructor.processOneView();
        }

        verify(listener).onSamplesRejected(eq(reconstructor), eq(ADDITIONAL_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED), same(exception));
    }

    /**
     * When the fundamental matrix of an additional view cannot be estimated, the view is rejected because its camera
     * cannot be estimated, with the cause of the matrix.
     */
    @Test
    void processOneView_whenAdditionalFundamentalMatrixFails_rejectsViewWithItsCause() {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene).setUseDAQForAdditionalCamerasIntrinics(true);
        final var reconstructor = createAccepting(configuration);
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);
        final var exception = new IllegalStateException();

        try (final var estimation = mockStatic(FundamentalMatrixEstimation.class, CALLS_REAL_METHODS)) {
            estimation.when(() -> FundamentalMatrixEstimation.estimate(any(), any(), anyInt(), anyInt(), any()))
                    .thenReturn(StepOutcome.failure(
                            ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED, exception));

            reconstructor.processOneView();
        }

        verify(listener).onSamplesRejected(eq(reconstructor), eq(ADDITIONAL_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED), same(exception));
    }

    /**
     * An additional view without usable matches is rejected for not having enough of them.
     */
    @Test
    void processOneView_whenAdditionalViewLacksMatches_rejectsWithNotEnoughMatches() {
        final var scene = sequence();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);
        doNothing().when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(),
                anyList());

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(ADDITIONAL_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.NOT_ENOUGH_MATCHES), isNull());
    }

    /**
     * When the step that follows an adjustment returns false, the process fails because of the post-processing.
     */
    @Test
    void start_whenStepAfterAdjustmentFails_reportsPostProcessingFailed() {
        final var scene = SequenceScene.builder().views(SCENE_VIEWS).noise(NOISE).build();
        SequenceViews.configure(configuration, scene).setLocalAdjustmentEnabled(true);
        final var reconstructor = createAccepting(configuration);
        doReturn(false).when(reconstructor).postProcessOne(false);
        SequenceViews.supply(listener, scene);

        reconstructor.start();

        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
        verify(listener).onFail(reconstructor, ReconstructionFailureReason.POST_PROCESSING_FAILED, null);
    }

    /**
     * When the step after estimating cameras raises an exception, the process fails because of the post-processing,
     * with that exception as cause.
     */
    @Test
    void start_whenPostProcessingThrows_failsWithPostProcessingFailed() {
        final var scene = sequence();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        final var exception = new IllegalStateException();
        doThrow(exception).when(reconstructor).postProcessOne(true);
        SequenceViews.supply(listener, scene);

        reconstructor.start();

        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
    }

    /**
     * A storage failure raised inside a callback of the listener is a failure of the storage.
     */
    @Test
    void processOneView_whenStorageFailsInsideCallback_failsWithStorageException() {
        final var storage = mock(ReconstructionStorage.class, delegatesTo(new InMemoryReconstructionStorage()));
        doThrow(new IllegalStateException()).when(storage).getViewIds();
        final var reconstructor = createAccepting(configuration, storage);
        doAnswer(invocation -> reconstructor.getMetricCameras())
                .when(listener).onStart(any());

        assertFalse(reconstructor.processOneView());

        assertEquals(ReconstructionFailureReason.STORAGE_EXCEPTION, reconstructor.getFailureReason());
        assertInstanceOf(ReconstructionStorageException.class, reconstructor.getFailureCause());
    }

    /**
     * An exception that comes neither from the storage, the listener nor the post-processing gives the other reason.
     */
    @Test
    void processOneView_whenStepThrows_failsWithOtherReason() {
        final var scene = sequence();
        final var reconstructor = createAccepting(SequenceViews.configure(configuration, scene));
        SequenceViews.supply(listener, scene);
        processViews(reconstructor, ADDITIONAL_VIEW);
        final var exception = new IllegalStateException();

        try (final var estimation = mockStatic(AdditionalCameraEstimation.class, CALLS_REAL_METHODS)) {
            estimation.when(() -> AdditionalCameraEstimation.estimate(any(), anyList(), anyList(), anyList(), any(),
                    any())).thenThrow(exception);

            assertFalse(reconstructor.processOneView());
        }

        assertEquals(ReconstructionFailureReason.OTHER, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
    }

    /**
     * An adjustment whose result cannot be used notifies its result, then its failure and then its failure with no
     * cause.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenAdjustmentResultUnusable_notifiesResultBeforeFailure() throws Exception {
        final var scene = sequence();
        SequenceViews.configure(configuration, scene).setLocalAdjustmentEnabled(true);
        final var result = mock(BundleAdjusterResult.class);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenReturn(result);
        final var reconstructor = createReconstructor(new InMemoryReconstructionStorage(), adjuster);
        doReturn(true).when(reconstructor).postProcessOne(anyBoolean());
        SequenceViews.supply(listener, scene);

        processViews(reconstructor, ADDITIONAL_VIEW);

        final var order = inOrder(listener);
        order.verify(listener).onReconstructionAdjustmentResult(reconstructor, false, result);
        order.verify(listener).onReconstructionAdjustmentFailed(reconstructor, false);
        order.verify(listener).onReconstructionAdjustmentFailed(reconstructor, false, null);
    }

    /**
     * The overload giving the reason of a failure receives it even if the listener resets the re-constructor in the
     * previous call.
     */
    @Test
    void processOneView_whenListenerResetsOnFailure_stillNotifiesReason() {
        final var reconstructor = createReconstructor();
        final var exception = new IllegalStateException();
        when(listener.hasMoreViewsAvailable(reconstructor)).thenThrow(exception);
        doAnswer(invocation -> {
            reconstructor.reset();
            return null;
        }).when(listener).onFail(reconstructor);

        reconstructor.processOneView();

        verify(listener).onFail(reconstructor, ReconstructionFailureReason.LISTENER_EXCEPTION, exception);
    }

    /**
     * A listener implementing only the methods without reasons is still told about rejected views and failures.
     */
    @Test
    void processOneView_whenListenerWithoutReasonMethods_receivesRejectionAndFailure() {
        final var legacyListener = new LegacyListener();
        final var reconstructor = createReconstructor(configuration, legacyListener);

        assertTrue(reconstructor.processOneView());
        assertFalse(reconstructor.processOneView());

        assertEquals(1, legacyListener.rejections);
        assertEquals(1, legacyListener.failures);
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
     * Creates a reconstructor using a given storage and adjuster.
     *
     * @param storage  storage of the reconstructor.
     * @param adjuster adjuster of the reconstructor.
     * @return a new reconstructor.
     */
    private BaseSparseReconstructor createReconstructor(
            final ReconstructionStorage storage, final BundleAdjuster adjuster) {
        return mock(BaseSparseReconstructor.class, withSettings()
                .useConstructor(configuration, listener, storage, adjuster)
                .defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Creates a reconstructor using a given storage and the adjuster that suits it.
     *
     * @param storage storage of the reconstructor.
     * @return a new reconstructor.
     */
    private BaseSparseReconstructor createReconstructor(final ReconstructionStorage storage) {
        return mock(BaseSparseReconstructor.class, withSettings()
                .useConstructor(configuration, listener, storage)
                .defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Provides which kinds of data are on disk and the adjuster expected for them.
     *
     * @return arguments of the test.
     */
    private static Stream<Arguments> adjustersByKindOnDisk() {
        return Stream.of(
                Arguments.of(false, false, false, InMemoryBundleAdjuster.class),
                Arguments.of(true, false, false, InMemoryBundleAdjuster.class),
                Arguments.of(false, true, false, TemporaryFileBundleAdjuster.class),
                Arguments.of(false, false, true, TemporaryFileBundleAdjuster.class),
                Arguments.of(true, true, true, TemporaryFileBundleAdjuster.class));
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
     * Adds enough samples, having ids and coordinates, to be accepted by the reconstructor.
     *
     * @param samples list where samples are added.
     */
    private static void addSamples(final List<Sample2D> samples) {
        for (var i = 0; i < ENOUGH_SAMPLES; i++) {
            final var sample = new Sample2D();
            sample.setId(String.valueOf(i));
            sample.setPoint(new InhomogeneousPoint2D(i, (double) i * i));
            samples.add(sample);
        }
    }

    /**
     * Creates the scene of the sequences.
     *
     * @return a scene without noise where every view sees every point.
     */
    private static SequenceScene sequence() {
        return SequenceScene.builder().views(SCENE_VIEWS).build();
    }

    /**
     * Creates a reconstructor whose step after estimating cameras succeeds, using a storage in memory.
     *
     * @param configuration configuration of the reconstructor.
     * @return a new reconstructor.
     */
    private BaseSparseReconstructor<?, ?, ?> createAccepting(final SparseReconstructorConfiguration configuration) {
        return createAccepting(configuration, new InMemoryReconstructionStorage());
    }

    /**
     * Creates a reconstructor whose step after estimating cameras succeeds.
     *
     * @param configuration configuration of the reconstructor.
     * @param storage       storage of the reconstructor.
     * @return a new reconstructor.
     */
    private BaseSparseReconstructor<?, ?, ?> createAccepting(
            final SparseReconstructorConfiguration configuration, final ReconstructionStorage storage) {
        final var reconstructor = (BaseSparseReconstructor<?, ?, ?>) mock(BaseSparseReconstructor.class,
                withSettings()
                        .useConstructor(configuration, listener, storage, new InMemoryBundleAdjuster())
                        .defaultAnswer(CALLS_REAL_METHODS));
        lenient().doReturn(true).when(reconstructor).postProcessOne(anyBoolean());
        return reconstructor;
    }

    /**
     * Processes some views.
     *
     * @param reconstructor reconstructor.
     * @param views         number of views to be processed.
     */
    private static void processViews(final BaseSparseReconstructor<?, ?, ?> reconstructor, final int views) {
        for (var i = 0; i < views; i++) {
            reconstructor.processOneView();
        }
    }

    /**
     * Adds points to the sequence of a scene, which the listener must already supply. Each of them has a sample on the
     * first additional view and the following ones, and is matched from the view after that one on.
     *
     * @param scene  scene being supplied.
     * @param points point of each sample id. A null point gives samples that cannot be triangulated on the view where
     *               the point would be created.
     */
    private void supplyExtraPoints(final SequenceScene scene, final Map<String, Point3D> points) {
        final var cameras = scene.getTrueCameras();
        final var anyPoint = scene.getTruePoints().getFirst();
        final BiFunction<Integer, String, Sample2D> sample = (view, id) -> {
            final var result = new Sample2D();
            result.setId(id);
            result.setViewId(view);
            final var point = points.get(id);
            result.setPoint(point != null || view < CREATION_VIEW
                    ? cameras.get(view).project(point != null ? point : anyPoint)
                    : new InhomogeneousPoint2D(Double.NaN, Double.NaN));
            return result;
        };
        final var requestedViews = new AtomicInteger();
        lenient().doAnswer(invocation -> {
            requestedViews.incrementAndGet();
            final var view = invocation.<Integer>getArgument(CURRENT_VIEW_ARGUMENT);
            final var samples = invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT);
            samples.addAll(scene.createViewSamples(view));
            if (view >= ADDITIONAL_VIEW) {
                points.keySet().forEach(id -> samples.add(sample.apply(view, id)));
            }
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        lenient().when(listener.hasMoreViewsAvailable(any()))
                .thenAnswer(invocation -> requestedViews.get() < scene.getNumberOfViews());
        lenient().doAnswer(invocation -> {
            final var view = invocation.<Integer>getArgument(MATCHES_VIEW_ARGUMENT);
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            matches.addAll(scene.createMatches(view));
            if (view >= CREATION_VIEW) {
                points.keySet().forEach(id -> {
                    final var viewIds = IntStream.rangeClosed(ADDITIONAL_VIEW, view).toArray();
                    final var match = new MatchedSamples();
                    match.setSamples(Arrays.stream(viewIds).mapToObj(viewId -> sample.apply(viewId, id))
                            .toArray(Sample2D[]::new));
                    match.setViewIds(viewIds);
                    matches.add(match);
                });
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Makes the listener, which must already supply a scene, match additional views by naming only the reconstructed
     * point of each sample, without any earlier sample.
     *
     * @param scene scene being supplied.
     */
    private void supplyPointOnlyMatches(final SequenceScene scene) {
        lenient().doAnswer(invocation -> {
            final var view = invocation.<Integer>getArgument(MATCHES_VIEW_ARGUMENT);
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            if (view < ADDITIONAL_VIEW) {
                matches.addAll(scene.createMatches(view));
                return null;
            }

            final var previous = invocation.<List<Sample2D>>getArgument(PREVIOUS_SAMPLES_ARGUMENT);
            final var pointIds = new LinkedHashMap<String, String>();
            previous.stream().filter(sample -> sample.getPointId() != null)
                    .forEach(sample -> pointIds.put(sample.getId(), sample.getPointId()));
            for (final var sample : scene.createViewSamples(view)) {
                final var pointId = pointIds.get(sample.getId());
                if (pointId == null) {
                    continue;
                }
                final var point = new ReconstructedPoint3D();
                point.setId(pointId);
                final var match = new MatchedSamples();
                match.setSamples(new Sample2D[]{sample});
                match.setViewIds(new int[]{view});
                match.setReconstructedPoint(point);
                matches.add(match);
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Gets the callbacks of the listener that are made to fail.
     *
     * @return the callbacks.
     */
    private static Stream<Named<Consumer<BaseSparseReconstructorListener>>> failingCallbacks() {
        return Stream.of(
                Named.of("onStart", listener -> listener.onStart(any())),
                Named.of("onRequestSamples", listener -> listener.onRequestSamples(
                        any(), anyInt(), anyInt(), anyList(), anyList(), anyList())),
                Named.of("onSamplesAccepted", listener -> listener.onSamplesAccepted(
                        any(), anyInt(), anyList(), anyList())),
                Named.of("onRequestMatches", listener -> listener.onRequestMatches(
                        any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList())),
                Named.of("onFundamentalMatrixEstimated", listener -> listener.onFundamentalMatrixEstimated(
                        any(), any())),
                Named.of("onMetricCameraEstimated", listener -> listener.onMetricCameraEstimated(
                        any(), anyInt(), anyInt(), any(), any())),
                Named.of("onMetricReconstructedPointsEstimated",
                        listener -> listener.onMetricReconstructedPointsEstimated(any(), anyList(), anyList())),
                Named.of("onEuclideanCameraEstimated", listener -> listener.onEuclideanCameraEstimated(
                        any(), anyInt(), anyInt(), anyDouble(), any(), any())),
                Named.of("onEuclideanReconstructedPointsEstimated",
                        listener -> listener.onEuclideanReconstructedPointsEstimated(any(), anyDouble(), any())));
    }

    /**
     * Gets the operations of the storage that are made to fail.
     *
     * @return the operations.
     */
    private static Stream<Named<Consumer<ReconstructionStorage>>> failingStorageOperations() {
        return Stream.of(
                Named.of("clear", ReconstructionStorage::clear),
                Named.of("putCamera", storage -> storage.putCamera(any())),
                Named.of("getCamera", storage -> storage.getCamera(anyInt())),
                Named.of("getViewIds", ReconstructionStorage::getViewIds),
                Named.of("putPoints", storage -> storage.putPoints(anyList())),
                Named.of("getPoints", storage -> storage.getPoints(anyList())),
                Named.of("putSamples", storage -> storage.putSamples(anyList())),
                Named.of("getSample", storage -> storage.getSample(anyInt(), anyString())),
                Named.of("getViewSamples", storage -> storage.getViewSamples(anyInt())),
                Named.of("getPointSamples", storage -> storage.getPointSamples(anyList())));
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
    private static final class LegacyListener implements BaseSparseReconstructorListener {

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
        public boolean hasMoreViewsAvailable(final BaseSparseReconstructor reconstructor) {
            if (requests++ > 0) {
                throw new IllegalStateException();
            }
            return true;
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onRequestSamples(final BaseSparseReconstructor reconstructor, final int previousViewId,
                final int currentViewId, final List previousViewTrackedSamples, final List currentViewTrackedSamples,
                final List currentViewNewlySpawnedSamples) {
            // no samples are given, so that the view is rejected
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onSamplesAccepted(final BaseSparseReconstructor reconstructor, final int viewId,
                final List previousViewTrackedSamples, final List currentViewTrackedSamples) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onSamplesRejected(final BaseSparseReconstructor reconstructor, final int viewId,
                final List previousViewTrackedSamples, final List currentViewTrackedSamples) {
            rejections++;
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onRequestMatches(final BaseSparseReconstructor reconstructor, final List allPreviousViewSamples,
                final List previousViewTrackedSamples, final List currentViewTrackedSamples, final int previousViewId,
                final int currentViewId, final List matches) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFundamentalMatrixEstimated(final BaseSparseReconstructor reconstructor,
                final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onMetricCameraEstimated(final BaseSparseReconstructor reconstructor, final int previousViewId,
                final int currentViewId, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onMetricReconstructedPointsEstimated(final BaseSparseReconstructor reconstructor,
                final List matches, final List points) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onEuclideanCameraEstimated(final BaseSparseReconstructor reconstructor, final int previousViewId,
                final int currentViewId, final double scale, final EstimatedCamera previousCamera,
                final EstimatedCamera currentCamera) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onEuclideanReconstructedPointsEstimated(final BaseSparseReconstructor reconstructor,
                final double scale, final List points) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onStart(final BaseSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFinish(final BaseSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onCancel(final BaseSparseReconstructor reconstructor) {
            // not needed
        }

        /**
         * {@inheritDoc}
         */
        @Override
        public void onFail(final BaseSparseReconstructor reconstructor) {
            failures++;
        }
    }
}
