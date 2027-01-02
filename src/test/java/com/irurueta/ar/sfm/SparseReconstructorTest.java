/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixRobustEstimator;
import com.irurueta.ar.epipolar.estimators.RANSACFundamentalMatrixRobustEstimator;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.MetricTransformation3DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.ArgumentCaptor;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Function;
import java.util.function.IntFunction;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

import static org.mockito.AdditionalAnswers.answersWithDelay;
import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.AdditionalAnswers.delegatesTo;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link SparseReconstructor}.
 */
@ExtendWith(MockitoExtension.class)
class SparseReconstructorTest {

    /**
     * Prefix of the ids of the samples of the points seen since the first view, followed by the index of the point.
     */
    private static final String FIRST_POINTS_ID_PREFIX = "first-";
    /**
     * Prefix of the ids of the samples of the points seen since the second view, followed by the index of the point.
     */
    private static final String SPAWNED_POINTS_ID_PREFIX = "spawned-";

    /**
     * Position of the current view tracked samples when samples are requested.
     */
    private static final int CURRENT_SAMPLES_ARGUMENT = 4;
    /**
     * Position of the list of matches when matches are requested.
     */
    private static final int MATCHES_ARGUMENT = 6;

    /**
     * Position of the samples of the previous view when matches are requested.
     */
    private static final int PREVIOUS_MATCHES_SAMPLES_ARGUMENT = 1;

    /**
     * Position of the samples of the current view when matches are requested.
     */
    private static final int CURRENT_MATCHES_SAMPLES_ARGUMENT = 3;
    /**
     * Number of samples that are not enough to estimate a fundamental matrix.
     */
    private static final int FEW_SAMPLES = 3;
    /**
     * Number of matches that are not enough to estimate a fundamental matrix.
     */
    private static final int FEW_MATCHES = 5;
    /**
     * Number of samples enough to estimate a fundamental matrix.
     */
    private static final int MATCHED_SAMPLES = 20;
    /**
     * Coordinate of the samples that are all at the same point.
     */
    private static final double SAMPLE_COORDINATE = 1.0;
    /**
     * Message of a failure of the storage.
     */
    private static final String STORAGE_FAILURE_MESSAGE = "disk full";

    /**
     * Number of views of the sequences reconstructed to check what is kept.
     */
    private static final int SEQUENCE_VIEWS = 6;

    /**
     * Noise, in pixels, of the sequences that are adjusted.
     */
    private static final double SEQUENCE_NOISE = 0.5;
    /**
     * Seed of a noisy sequence whose initial pair is accurately estimated with the eight points algorithm.
     */
    private static final long NOISY_SEQUENCE_SEED = 6L;


    /**
     * Minimum random coordinate value.
     */
    private static final double MIN_RANDOM_VALUE = -100.0;
    /**
     * Maximum random coordinate value.
     */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /**
     * Minimum random coordinate value for points on a plane.
     */
    private static final double MIN_RANDOM_VALUE_PLANAR = -1500.0;
    /**
     * Maximum random coordinate value for points on a plane.
     */
    private static final double MAX_RANDOM_VALUE_PLANAR = 1500.0;

    /**
     * Minimum focal length used with the essential matrix.
     */
    private static final double MIN_FOCAL_LENGTH_ESSENTIAL = 750.0;
    /**
     * Maximum focal length used with the essential matrix.
     */
    private static final double MAX_FOCAL_LENGTH_ESSENTIAL = 1500.0;

    /**
     * Minimum focal length used with the DIAC or DAQ estimators.
     */
    private static final double MIN_FOCAL_LENGTH_DIAC = 1.0;
    /**
     * Maximum focal length used with the DIAC or DAQ estimators.
     */
    private static final double MAX_FOCAL_LENGTH_DIAC = 100.0;

    /**
     * Minimum principal point coordinate used with the essential matrix.
     */
    private static final double MIN_PRINCIPAL_POINT_ESSENTIAL = 100.0;
    /**
     * Maximum principal point coordinate used with the essential matrix.
     */
    private static final double MAX_PRINCIPAL_POINT_ESSENTIAL = 400.0;

    /**
     * Minimum principal point coordinate used with the DIAC or DAQ estimators.
     */
    private static final double MIN_PRINCIPAL_POINT_DIAC = 10.0;
    /**
     * Maximum principal point coordinate used with the DIAC or DAQ estimators.
     */
    private static final double MAX_PRINCIPAL_POINT_DIAC = 20.0;

    /**
     * Minimum rotation angle of the cameras, in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -30.0;
    /**
     * Maximum rotation angle of the cameras, in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = -15.0;

    /**
     * Minimum separation between cameras used with the DIAC or DAQ estimators.
     */
    private static final double MIN_CAMERA_SEPARATION_DIAC = 5.0;
    /**
     * Maximum separation between cameras used with the DIAC or DAQ estimators.
     */
    private static final double MAX_CAMERA_SEPARATION_DIAC = 10.0;

    /**
     * Minimum separation between cameras used with the essential matrix.
     */
    private static final double MIN_CAMERA_SEPARATION_ESSENTIAL = 500.0;
    /**
     * Maximum separation between cameras used with the essential matrix.
     */
    private static final double MAX_CAMERA_SEPARATION_ESSENTIAL = 1000.0;

    /**
     * Minimum number of 3D points to generate.
     */
    private static final int MIN_NUM_POINTS = 25;
    /**
     * Maximum number of 3D points to generate.
     */
    private static final int MAX_NUM_POINTS = 50;

    /**
     * Minimum random offset of a point used with the essential matrix.
     */
    private static final double MIN_LAMBDA_ESSENTIAL = -1000.0;
    /**
     * Maximum random offset of a point used with the essential matrix.
     */
    private static final double MAX_LAMBDA_ESSENTIAL = 1000.0;

    /**
     * Minimum random offset of a point used with the DIAC or DAQ estimators.
     */
    private static final double MIN_LAMBDA_DIAC = 100.0;
    /**
     * Maximum random offset of a point used with the DIAC or DAQ estimators.
     */
    private static final double MAX_LAMBDA_DIAC = 500.0;

    /**
     * Maximum number of attempts to obtain a valid reconstruction.
     */
    private static final int TIMES = 500;
    /**
     * Maximum number of attempts to generate a point in front of the cameras.
     */
    private static final int MAX_TRIES = 5000;

    /**
     * Tolerance used to compare values.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;
    /**
     * Relaxed tolerance used to compare values.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-3;

    /**
     * Maximum error of the fundamental matrix of a scene checked with the dual absolute quadric or the dual image of
     * the absolute conic. Both methods amplify the error of the fundamental matrix into the focal length, so less
     * accurate scenes are discarded.
     */
    private static final double STRICT_MATRIX_ERROR = 1e-8;

    /**
     * Maximum error of a focal length or principal point estimated with the dual absolute quadric, in pixels. The
     * rounding error alone can exceed 1e-3 pixels.
     */
    private static final double DAQ_INTRINSIC_ERROR = 5e-3;

    /**
     * Minimum number of tracked points.
     */
    private static final int MIN_TRACKED_POINTS = 10;
    /**
     * Maximum distance for a tracked sample to match a previous sample.
     */
    private static final double NEAREST_THRESHOLD = 1e-6;

    /**
     * Number of views processed by the tests using three views.
     */
    private static final int THREE_VIEWS = 3;

    /**
     * Maximum number of consecutive failed local adjustments used by the tests that withdraw views.
     */
    private static final int FAILED_ADJUSTMENTS_LIMIT = 2;

    /**
     * Number of statistics notified when three views are accepted and the last one is withdrawn.
     */
    private static final int FOUR_NOTIFICATIONS = 4;

    /**
     * Time budget that slow adjusters exceed, in milliseconds.
     */
    private static final int SHORT_ADJUSTMENT_MILLIS = 1;

    /**
     * Time taken by a slow adjuster, in milliseconds.
     */
    private static final long SLOW_ADJUSTMENT_MILLIS = 100;

    /**
     * Time budget of local adjustments, in milliseconds.
     */
    private static final int LOCAL_ADJUSTMENT_MILLIS = 60_000;

    /**
     * Time budget of final adjustments, in milliseconds.
     */
    private static final int FINAL_ADJUSTMENT_MILLIS = 120_000;

    /**
     * Displacement applied by a result to cameras and points.
     */
    private static final double ADJUSTMENT_SHIFT = 1e-3;

    /**
     * Initial error of a result that improves.
     */
    private static final double IMPROVED_INITIAL_ERROR = 2.0;

    /**
     * Final error of a result that improves.
     */
    private static final double IMPROVED_FINAL_ERROR = 1.0;

    /**
     * Angle, in radians, that a camera is turned to obtain a view that only rotates it.
     */
    private static final double ROTATION_ANGLE = Math.toRadians(5.0);

    /**
     * Number of second views rejected in a row.
     */
    private static final int REJECTED_SECOND_VIEWS = 3;

    /**
     * Largest error of the median triangulation angle of the cameras used to create the views, in degrees.
     */
    private static final double ANGLE_ERROR = 1e-6;

    /**
     * Largest error of the median triangulation angle of the estimated cameras and points, in degrees.
     */
    private static final double ESTIMATED_ANGLE_ERROR = 1e-3;

    /**
     * Largest baseline searched to obtain a triangulation angle.
     */
    private static final double MAX_BASELINE = 10.0;

    /**
     * Number of halvings done to find the baseline that gives a triangulation angle.
     */
    private static final int BASELINE_ITERATIONS = 60;

    /**
     * Position of the id of the current view when samples are requested.
     */
    private static final int SAMPLES_VIEW_ARGUMENT = 2;

    /**
     * Position of the id of the current view when matches are requested.
     */
    private static final int MATCHES_VIEW_ARGUMENT = 5;

    /**
     * Id of the third view, which is the first additional one.
     */
    private static final int THIRD_VIEW = 2;

    /**
     * Number of matches of a third view that only sees part of the points.
     */
    private static final int PARTIAL_VIEW_MATCHES = 30;

    /**
     * Number of good matches of a third view that only sees part of the points.
     */
    private static final int PARTIAL_VIEW_INLIERS = 20;

    /**
     * Minimum number of inliers that a partial third view does not reach.
     */
    private static final int MINIMUM_INLIERS = 50;

    /**
     * Smallest displacement, in pixels, of each coordinate of a wrong sample.
     */
    private static final double WRONG_SAMPLE_OFFSET = 100.0;

    /**
     * Difference, in pixels, between the displacements of consecutive wrong samples.
     */
    private static final double WRONG_SAMPLE_STEP = 17.0;

    /**
     * Number of points of the noise-free sequence whose statistics are checked.
     */
    private static final int NOISE_FREE_POINTS = 100;

    /**
     * Number of points that are lost and found again with another id.
     */
    private static final int RENAMED_POINTS = 10;

    /**
     * Prefix of the ids of the samples of points that are found again.
     */
    private static final String RENAMED_PREFIX = "renamed-";

    /**
     * Id of the view whose matches join the points that were found again.
     */
    private static final int JOINING_VIEW = 4;

    /**
     * Maximum median reprojection error, in pixels, that a noisy view does not reach.
     */
    private static final double SMALL_MEDIAN_ERROR = 1e-3;

    /**
     * Maximum median reprojection error, in pixels, that a noisy view reaches.
     */
    private static final double LARGE_MEDIAN_ERROR = 10.0;

    /**
     * Number of consecutive rejected views after which tracking is lost.
     */
    private static final int REJECTED_VIEWS_LIMIT = 3;

    /**
     * Number of rejected views checked with the default limit of consecutive rejected views.
     */
    private static final int MANY_REJECTED_VIEWS = 10;

    /**
     * Number of views of the reconstructions that only have their initial pair.
     */
    private static final int TWO_VIEWS = 2;

    /**
     * Number of views accepted before a new reconstruction is started.
     */
    private static final int FOUR_VIEWS = 4;

    /**
     * Number of views processed by the reconstructor listener.
     */
    private int viewCount = 0;
    /**
     * First estimated fundamental matrix.
     */
    private EstimatedFundamentalMatrix estimatedFundamentalMatrix;
    /**
     * Second estimated fundamental matrix.
     */
    private EstimatedFundamentalMatrix estimatedFundamentalMatrix2;
    /**
     * First estimated camera in the metric stratum.
     */
    private EstimatedCamera estimatedMetricCamera1;
    /**
     * Second estimated camera in the metric stratum.
     */
    private EstimatedCamera estimatedMetricCamera2;
    /**
     * Third estimated camera in the metric stratum.
     */
    private EstimatedCamera estimatedMetricCamera3;
    /**
     * First estimated camera in the Euclidean stratum.
     */
    private EstimatedCamera estimatedEuclideanCamera1;
    /**
     * Second estimated camera in the Euclidean stratum.
     */
    private EstimatedCamera estimatedEuclideanCamera2;
    /**
     * Third estimated camera in the Euclidean stratum.
     */
    private EstimatedCamera estimatedEuclideanCamera3;
    /**
     * Points reconstructed in the metric stratum.
     */
    private List<ReconstructedPoint3D> metricReconstructedPoints;
    /**
     * Points reconstructed in the Euclidean stratum.
     */
    private List<ReconstructedPoint3D> euclideanReconstructedPoints;

    /**
     * Scale notified for the first pair of views.
     */
    private double scale;
    /**
     * Scale notified for the second pair of views.
     */
    private double scale2;

    /**
     * Indicates whether the start of the reconstruction has been notified.
     */
    private boolean started;
    /**
     * Indicates whether the end of the reconstruction has been notified.
     */
    private boolean finished;
    /**
     * Indicates whether a failure has been notified.
     */
    private boolean failed;
    /**
     * Indicates whether a cancellation has been notified.
     */
    private boolean cancelled;

    /**
     * Listener used to check the constructors of the reconstructor.
     */
    @Mock
    private SparseReconstructorListener callbackListener;

    /**
     * After four accepted views and a new reconstruction, the previous one keeps its four cameras and its points, two
     * further views make a new one, and no view or point id is shared by both.
     *
     * @param onDisk true to use a storage on temporary files, false to use a storage in memory.
     * @throws Exception if the storage cannot be closed.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void startNewReconstruction_whenFourViewsAccepted_keepsPreviousReconstruction(final boolean onDisk)
            throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var storage = onDisk
                ? new TemporaryFileReconstructionStorage(TemporaryFileReconstructionStorageConfiguration.make()
                .setCamerasOnDisk(true).setPointsOnDisk(true).setSamplesOnDisk(true))
                : new InMemoryReconstructionStorage();
        try {
            final var reconstructor = new SparseReconstructor(
                    SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener, storage);
            process(reconstructor, FOUR_VIEWS);
            final var cameras = cameraValues(reconstructor.getMetricCameras());
            final var points = pointValues(reconstructor.getMetricPoints());
            final var pointIds = reconstructor.getPointIds();

            firstViewId.set(reconstructor.getViewCount());
            assertTrue(reconstructor.startNewReconstruction());
            process(reconstructor, TWO_VIEWS);

            final var previous = reconstructor.getPreviousReconstructions().getFirst();
            assertEquals(1, reconstructor.getPreviousReconstructions().size());
            assertEquals(0, previous.getFirstViewId());
            assertEquals(FOUR_VIEWS, previous.getViewCount());
            assertEquals(cameras, cameraValues(previous.getMetricCameras()));
            assertEquals(points, pointValues(previous.getMetricPoints()));
            assertEquals(pointIds, previous.getPointIds());
            assertFalse(pointIds.isEmpty());
            assertEquals(List.of(FOUR_VIEWS, FOUR_VIEWS + 1), viewIds(reconstructor.getMetricCameras()));
            assertEquals(List.of(0, 1, THIRD_VIEW, THIRD_VIEW + 1), viewIds(previous.getMetricCameras()));
            assertFalse(reconstructor.getPointIds().isEmpty());
            assertTrue(Collections.disjoint(pointIds, reconstructor.getPointIds()));
            assertEquals(SEQUENCE_VIEWS, reconstructor.getViewCount());
            assertFalse(reconstructor.processOneView());
            assertTrue(reconstructor.isFinished());
        } finally {
            if (storage instanceof TemporaryFileReconstructionStorage temporary) {
                temporary.close();
            }
        }
    }

    /**
     * A new reconstruction cannot be requested before the first view.
     */
    @Test
    void startNewReconstruction_whenNotStarted_returnsFalse() {
        final var reconstructor = new SparseReconstructor(mock(SparseReconstructorListener.class));

        assertFalse(reconstructor.startNewReconstruction());
    }

    /**
     * A new reconstruction cannot be requested once the process has ended.
     */
    @Test
    void startNewReconstruction_whenEnded_returnsFalse() {
        final var reconstructor = new SparseReconstructor(mock(SparseReconstructorListener.class));
        reconstructor.start();

        assertFalse(reconstructor.startNewReconstruction());
        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
    }

    /**
     * A request made before the first view changes nothing.
     */
    @Test
    void startNewReconstruction_whenRequestedBeforeFirstView_changesNothing() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var accepted = new AtomicBoolean();
        doAnswer(invocation -> {
            accepted.set(invocation.<SparseReconstructor>getArgument(0).startNewReconstruction());
            return null;
        }).when(listener).onStart(any());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.start();

        assertTrue(accepted.get());
        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
        assertEquals(SEQUENCE_VIEWS, reconstructor.getMetricCameras().size());
    }

    /**
     * A request made while a view is being processed is applied before the next one, so that the view belongs to the
     * reconstruction being closed.
     */
    @Test
    void startNewReconstruction_whenRequestedByCallback_closesAfterTheView() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        doAnswer(invocation -> {
            if (invocation.<Integer>getArgument(1) == FOUR_VIEWS - 1) {
                firstViewId.set(FOUR_VIEWS);
                invocation.<SparseReconstructor>getArgument(0).startNewReconstruction();
            }
            return null;
        }).when(listener).onSamplesAccepted(any(), anyInt(), anyList(), anyList());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.start();

        final var previous = reconstructor.getPreviousReconstructions().getFirst();
        assertEquals(FOUR_VIEWS, previous.getViewCount());
        assertEquals(FOUR_VIEWS, previous.getMetricCameras().size());
        assertEquals(TWO_VIEWS, reconstructor.getMetricCameras().size());
        assertTrue(reconstructor.isFinished());
    }

    /**
     * A new reconstruction can be started when tracking is lost, and the rejected view becomes its first one.
     */
    @Test
    void startNewReconstruction_whenTrackingLost_startsWithNextView() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var failed = new AtomicBoolean();
        doAnswer(invocation -> {
            final var view = invocation.<Integer>getArgument(MATCHES_VIEW_ARGUMENT);
            // the fourth view has no matches the first time, so it is rejected
            if (view != FOUR_VIEWS - 1 || failed.getAndSet(true)) {
                invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT)
                        .addAll(SequenceViews.createMatches(scene, view, firstViewId.get()));
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
        doAnswer(invocation -> {
            firstViewId.set(invocation.<SparseReconstructor>getArgument(0).getViewCount());
            return invocation.<SparseReconstructor>getArgument(0).startNewReconstruction();
        }).when(listener).onTrackingLost(any(), anyInt());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMaxConsecutiveRejectedViews(1), listener);

        reconstructor.start();

        verify(listener).onTrackingLost(reconstructor, 1);
        assertEquals(1, reconstructor.getPreviousReconstructions().size());
        assertEquals(FOUR_VIEWS - 1, reconstructor.getPreviousReconstructions().getFirst().getViewCount());
        assertEquals(List.of(FOUR_VIEWS - 1, FOUR_VIEWS), viewIds(reconstructor.getMetricCameras()));
    }

    /**
     * A request made when there are no more views is dropped.
     */
    @Test
    void startNewReconstruction_whenNoMoreViews_isDropped() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        process(reconstructor, SEQUENCE_VIEWS);

        assertTrue(reconstructor.startNewReconstruction());
        assertFalse(reconstructor.processOneView());

        assertTrue(reconstructor.isFinished());
        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
        assertEquals(SEQUENCE_VIEWS, reconstructor.getMetricCameras().size());
    }

    /**
     * A reconstruction having only one view is discarded with the samples of that view, whose id is not reused.
     */
    @Test
    void startNewReconstruction_whenOneView_discardsIt() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        process(reconstructor, 1);

        firstViewId.set(1);
        reconstructor.startNewReconstruction();
        process(reconstructor, TWO_VIEWS);

        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
        assertTrue(reconstructor.getStorage().getViewSamples(0).isEmpty());
        assertEquals(List.of(1, THIRD_VIEW), viewIds(reconstructor.getMetricCameras()));
        assertFalse(reconstructor.getMetricPoints().isEmpty());
    }

    /**
     * Several new reconstructions keep all the previous ones, oldest first, and a repeated request starts only one.
     */
    @Test
    void startNewReconstruction_whenRepeated_keepsEveryReconstruction() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        process(reconstructor, TWO_VIEWS);
        firstViewId.set(TWO_VIEWS);
        reconstructor.startNewReconstruction();
        reconstructor.startNewReconstruction();
        process(reconstructor, TWO_VIEWS);
        firstViewId.set(FOUR_VIEWS);
        reconstructor.startNewReconstruction();
        process(reconstructor, TWO_VIEWS);

        final var previous = reconstructor.getPreviousReconstructions();

        assertEquals(List.of(0, TWO_VIEWS),
                previous.stream().map(PreviousReconstruction::getFirstViewId).toList());
        assertEquals(List.of(TWO_VIEWS, TWO_VIEWS),
                previous.stream().map(PreviousReconstruction::getViewCount).toList());
        assertTrue(Collections.disjoint(previous.getFirst().getPointIds(), previous.getLast().getPointIds()));
        assertTrue(Collections.disjoint(previous.getLast().getPointIds(), reconstructor.getPointIds()));
        assertEquals(List.of(FOUR_VIEWS, FOUR_VIEWS + 1), viewIds(reconstructor.getMetricCameras()));
    }

    /**
     * With the final adjustment enabled, a reconstruction is adjusted on its own before the new one starts.
     *
     * @throws Exception never.
     */
    @Test
    void startNewReconstruction_whenFinalAdjustmentEnabled_adjustsEachReconstruction() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var adjusted = new ArrayList<List<Integer>>();
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenAnswer(invocation -> {
            final var input = invocation.<BundleAdjusterInput>getArgument(0);
            adjusted.add(viewIds(input.getCameras()));
            return createUnchangedResult(input);
        });
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setFinalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);
        process(reconstructor, FOUR_VIEWS);

        firstViewId.set(FOUR_VIEWS);
        reconstructor.startNewReconstruction();
        reconstructor.start();

        assertEquals(List.of(List.of(0, 1, THIRD_VIEW, THIRD_VIEW + 1), List.of(FOUR_VIEWS, FOUR_VIEWS + 1)),
                adjusted);
        verify(listener, times(TWO_VIEWS)).onReconstructionAdjustmentResult(eq(reconstructor), eq(true), any());
    }

    /**
     * A listener that resets the re-constructor during the final adjustment of the reconstruction being closed leaves
     * no previous reconstruction.
     *
     * @throws Exception never.
     */
    @Test
    void startNewReconstruction_whenResetDuringFinalAdjustment_keepsNoReconstruction() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenAnswer(invocation -> createUnchangedResult(invocation.getArgument(0)));
        doAnswer(invocation -> {
            invocation.<SparseReconstructor>getArgument(0).reset();
            return null;
        }).when(listener).onReconstructionAdjustmentResult(any(), anyBoolean(), any());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setFinalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);
        process(reconstructor, TWO_VIEWS);

        reconstructor.startNewReconstruction();
        reconstructor.processOneView();

        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
    }

    /**
     * Withdrawing the second view of a new reconstruction leaves the previous one untouched and the new one waiting for
     * another second view.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenSecondViewOfNewReconstructionWithdrawn_keepsPreviousOne() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS + 1).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var fail = new AtomicBoolean();
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenAnswer(invocation -> {
            if (fail.getAndSet(false)) {
                throw new IllegalStateException();
            }
            return createUnchangedResult(invocation.getArgument(0));
        });
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(1),
                listener, new InMemoryReconstructionStorage(), adjuster);
        process(reconstructor, FOUR_VIEWS);
        final var points = pointValues(reconstructor.getMetricPoints());
        firstViewId.set(FOUR_VIEWS);
        reconstructor.startNewReconstruction();
        process(reconstructor, 1);
        fail.set(true);

        process(reconstructor, 1);

        final var previous = reconstructor.getPreviousReconstructions().getFirst();
        assertEquals(FOUR_VIEWS + 1, reconstructor.getViewCount());
        assertTrue(reconstructor.isSecondView());
        assertTrue(reconstructor.getMetricCameras().isEmpty());
        assertTrue(reconstructor.getMetricPoints().isEmpty());
        assertTrue(reconstructor.getStorage().getViewSamples(FOUR_VIEWS + 1).isEmpty());
        assertEquals(FOUR_VIEWS, previous.getMetricCameras().size());
        assertEquals(points, pointValues(previous.getMetricPoints()));

        process(reconstructor, 1);

        assertEquals(List.of(FOUR_VIEWS, FOUR_VIEWS + 1), viewIds(reconstructor.getMetricCameras()));
        assertFalse(reconstructor.getMetricPoints().isEmpty());
    }

    /**
     * The count of failed local adjustments starts again with a new reconstruction.
     *
     * @throws Exception never.
     */
    @Test
    void startNewReconstruction_whenAdjustmentFailedBefore_startsCountAgain() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(new IllegalStateException());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(FAILED_ADJUSTMENTS_LIMIT),
                listener, new InMemoryReconstructionStorage(), adjuster);
        process(reconstructor, TWO_VIEWS);

        firstViewId.set(TWO_VIEWS);
        reconstructor.startNewReconstruction();
        process(reconstructor, TWO_VIEWS);

        assertEquals(FOUR_VIEWS, reconstructor.getViewCount());
        verify(listener, never()).onSamplesRejected(any(), anyInt(), anyList(), anyList());
    }

    /**
     * The count of consecutive rejected views starts again with a new reconstruction.
     */
    @Test
    void startNewReconstruction_whenViewRejectedBefore_startsCountAgain() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        doAnswer(invocation -> null).when(listener)
                .onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMaxConsecutiveRejectedViews(TWO_VIEWS), listener);
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        process(reconstructor, 1);

        reconstructor.startNewReconstruction();
        process(reconstructor, 1);

        verify(listener, times(TWO_VIEWS)).onSamplesRejected(any(), anyInt(), anyList(), anyList());
        verify(listener, never()).onTrackingLost(any(), anyInt());
    }

    /**
     * Cameras and points of a previous reconstruction are obtained by id from the re-constructor, and so is the joint
     * covariance of its points, which equals the one that the reconstruction had before being closed. Points of
     * different reconstructions have no joint covariance.
     *
     * @throws Exception if a covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenPointsOfPreviousReconstruction_returnsTheirCovariance() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).noise(SEQUENCE_NOISE)
                .seed(NOISY_SEQUENCE_SEED).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        process(reconstructor, FOUR_VIEWS);
        final var ids = reconstructor.getMetricPoints().stream()
                .filter(ReconstructedPoint3D::isInlier)
                .map(ReconstructedPoint3D::getId)
                .limit(TWO_VIEWS)
                .toList();
        firstViewId.set(FOUR_VIEWS);
        reconstructor.startNewReconstruction();
        process(reconstructor, TWO_VIEWS);
        reconstructor.processOneView();
        final var referenceListener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(referenceListener, scene);
        final var reference = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), referenceListener);
        process(reference, FOUR_VIEWS);
        reference.cancel();
        reference.processOneView();

        final var covariance = reconstructor.getPointsJointCovariance(ids);

        assertEquals(reference.getPointsJointCovariance(ids), covariance);
        assertEquals(cameraValues(reference.getMetricCameras()).getFirst(),
                reconstructor.getMetricCamera(0).getCamera().getInternalMatrix());
        assertEquals(pointValues(reference.getMetricPoints(ids)), pointValues(reconstructor.getMetricPoints(ids)));
        assertEquals(pointValues(reference.getMetricPoints(ids)), pointValues(reconstructor.getEuclideanPoints(ids)));
        final var currentId = reconstructor.getMetricPoints().stream()
                .filter(ReconstructedPoint3D::isInlier)
                .map(ReconstructedPoint3D::getId)
                .findFirst()
                .orElseThrow();
        assertNotNull(reconstructor.getPointsJointCovariance(List.of(currentId)));
        final var mixed = List.of(ids.getFirst(), currentId);
        assertThrows(IllegalArgumentException.class, () -> reconstructor.getPointsJointCovariance(mixed));
    }

    /**
     * Resetting removes the previous reconstructions, whose instances can no longer be read, and drops any request.
     */
    @Test
    void reset_whenPreviousReconstructions_removesThem() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        process(reconstructor, TWO_VIEWS);
        firstViewId.set(TWO_VIEWS);
        reconstructor.startNewReconstruction();
        process(reconstructor, TWO_VIEWS);
        final var previous = reconstructor.getPreviousReconstructions().getFirst();
        reconstructor.startNewReconstruction();

        reconstructor.reset();

        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
        assertThrows(IllegalStateException.class, previous::getViewCount);
        assertThrows(IllegalStateException.class, previous::getMetricPoints);
        firstViewId.set(0);
        process(reconstructor, TWO_VIEWS);
        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
        assertEquals(List.of(0, 1), viewIds(reconstructor.getMetricCameras()));
        assertThrows(IllegalStateException.class, previous::getScale);
    }

    /**
     * Creates the result of an adjustment that returns the cameras and points of its input without reducing the error.
     *
     * @param input input of the adjustment.
     * @return a mock of a result.
     * @throws ReconstructionException if the input cannot be read.
     */
    private static BundleAdjusterResult createUnchangedResult(final BundleAdjusterInput input)
            throws ReconstructionException {
        final var points = new ArrayList<ReconstructedPoint3D>();
        for (var group = 0; group < input.getNumberOfGroups(); group++) {
            points.addAll(input.read(group).points());
        }
        final var result = mock(BundleAdjusterResult.class);
        when(result.getCameras()).thenReturn(input.getCameras());
        when(result.getPoints()).thenReturn(points);
        return result;
    }

    /**
     * Creates a result that did not converge, reducing the error and moving all cameras and points of its input.
     *
     * @param input input of the adjustment.
     * @return a mock of a result.
     * @throws ReconstructionException if the input cannot be read.
     * @throws com.irurueta.algebra.AlgebraException if a camera cannot be moved.
     */
    private static BundleAdjusterResult createMovedResult(final BundleAdjusterInput input)
            throws ReconstructionException, com.irurueta.algebra.AlgebraException {
        final var cameras = new ArrayList<EstimatedCamera>();
        for (final var camera : input.getCameras()) {
            final var matrix = new Matrix(camera.getCamera().getInternalMatrix());
            matrix.setElementAt(0, 3, matrix.getElementAt(0, 3) + ADJUSTMENT_SHIFT);
            final var moved = new EstimatedCamera();
            moved.setViewId(camera.getViewId());
            moved.setCamera(new PinholeCamera(matrix));
            cameras.add(moved);
        }
        final var points = new ArrayList<ReconstructedPoint3D>();
        for (var group = 0; group < input.getNumberOfGroups(); group++) {
            for (final var point : input.read(group).points()) {
                final var moved = SparseReconstruction.copy(point);
                moved.setPoint(new InhomogeneousPoint3D(point.getPoint().getInhomX() + ADJUSTMENT_SHIFT,
                        point.getPoint().getInhomY(), point.getPoint().getInhomZ()));
                points.add(moved);
            }
        }
        final var result = mock(BundleAdjusterResult.class);
        when(result.getCameras()).thenReturn(cameras);
        when(result.getPoints()).thenReturn(points);
        // lenient: a discarded result is not asked for these, which would make it be stored otherwise
        lenient().when(result.getInitialError()).thenReturn(IMPROVED_INITIAL_ERROR);
        lenient().when(result.getFinalError()).thenReturn(IMPROVED_FINAL_ERROR);
        lenient().when(result.isConverged()).thenReturn(false);
        return result;
    }

    /**
     * Gets the values of the cameras and points of a reconstruction.
     *
     * @param reconstructor a re-constructor.
     * @return the matrices of its cameras followed by the ids and coordinates of its points.
     */
    private static List<Object> snapshot(final SparseReconstructor reconstructor) {
        final var result = new ArrayList<>();
        reconstructor.getMetricCameras()
                .forEach(camera -> result.add(camera.getCamera().getInternalMatrix()));
        reconstructor.getMetricPoints().forEach(point -> result.add(List.of(point.getId(),
                point.getPoint().getInhomX(), point.getPoint().getInhomY(), point.getPoint().getInhomZ())));
        return result;
    }

    /**
     * Processes some views, checking that the process can go on after each one of them.
     *
     * @param reconstructor a re-constructor.
     * @param views         number of views.
     */
    private static void process(final SparseReconstructor reconstructor, final int views) {
        for (var i = 0; i < views; i++) {
            assertTrue(reconstructor.processOneView());
        }
    }

    /**
     * Gets the matrices of some cameras.
     *
     * @param cameras estimated cameras.
     * @return their internal matrices.
     */
    private static List<Matrix> cameraValues(final List<EstimatedCamera> cameras) {
        return cameras.stream().map(camera -> camera.getCamera().getInternalMatrix()).toList();
    }

    /**
     * Gets the view ids of some cameras.
     *
     * @param cameras estimated cameras.
     * @return their view ids.
     */
    private static List<Integer> viewIds(final List<EstimatedCamera> cameras) {
        return cameras.stream().map(EstimatedCamera::getViewId).toList();
    }

    /**
     * Gets the values of some points.
     *
     * @param points reconstructed points.
     * @return the id and coordinates of each one.
     */
    private static List<List<Object>> pointValues(final List<ReconstructedPoint3D> points) {
        return points.stream()
                .map(point -> List.<Object>of(point.getId(), point.getPoint().getInhomX(),
                        point.getPoint().getInhomY(), point.getPoint().getInhomZ()))
                .toList();
    }

    /**
     * Makes the listener give samples that are all at the same point on every view.
     *
     * @param listener a mock of a listener.
     * @param count    number of samples of each view.
     */
    private static void supplyIdenticalSamples(final SparseReconstructorListener listener, final int count) {
        doAnswer(invocation -> {
            final var samples = invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT);
            IntStream.range(0, count).forEach(i -> samples.add(createIdenticalSample(i)));
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
    }

    /**
     * Makes the listener match the first samples of the first and second views.
     *
     * @param listener a mock of a listener.
     * @param count    number of matches.
     */
    private static void supplyIdenticalMatches(final SparseReconstructorListener listener, final int count) {
        doAnswer(invocation -> {
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            for (var i = 0; i < count; i++) {
                final var first = createIdenticalSample(i);
                first.setViewId(0);
                final var second = createIdenticalSample(i);
                second.setViewId(1);
                final var match = new MatchedSamples();
                match.setSamples(new Sample2D[]{first, second});
                match.setViewIds(new int[]{0, 1});
                matches.add(match);
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Creates a sample at a fixed point.
     *
     * @param index index of the sample, used as its id.
     * @return a new sample.
     */
    private static Sample2D createIdenticalSample(final int index) {
        final var result = new Sample2D();
        result.setId(String.valueOf(index));
        result.setPoint(new InhomogeneousPoint2D(SAMPLE_COORDINATE, SAMPLE_COORDINATE));
        return result;
    }

    /**
     * Clears the data collected by the reconstructor listeners.
     */
    @BeforeEach
    void setUp() {
        viewCount = 0;
        estimatedFundamentalMatrix = estimatedFundamentalMatrix2 = null;
        estimatedMetricCamera1 = estimatedMetricCamera2 = estimatedMetricCamera3 = null;
        estimatedEuclideanCamera1 = estimatedEuclideanCamera2 = estimatedEuclideanCamera3 = null;
        metricReconstructedPoints = null;
        euclideanReconstructedPoints = null;
        started = finished = failed = cancelled = false;
    }

    /**
     * Checks that building a reconstructor with a listener keeps the listener and sets default values.
     */
    @Test
    void constructor_whenListener_setsDefaultValues() {
        assertEquals(2, SparseReconstructor.MIN_NUMBER_OF_VIEWS);

        // constructor with listener
        final var reconstructor = new SparseReconstructor(callbackListener);

        // check default values
        assertNotNull(reconstructor.getConfiguration());
        assertSame(callbackListener, reconstructor.getListener());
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
        assertEquals(BaseSparseReconstructor.DEFAULT_SCALE, reconstructor.getCurrentScale(), 0.0);
        assertNull(reconstructor.getPreviousViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewNewlySpawnedSamples());
        assertTrue(reconstructor.isFirstView());
        assertFalse(reconstructor.isSecondView());
        assertFalse(reconstructor.isAdditionalView());
    }

    /**
     * Checks that building a reconstructor with a configuration and a listener keeps both and sets default values.
     */
    @Test
    void constructor_whenConfigurationAndListener_setsDefaultValues() {
        final var configuration = new SparseReconstructorConfiguration();

        // constructor with configuration and listener
        final var reconstructor = new SparseReconstructor(configuration, callbackListener);

        // check default values
        assertSame(configuration, reconstructor.getConfiguration());
        assertSame(callbackListener, reconstructor.getListener());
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
        assertEquals(BaseSparseReconstructor.DEFAULT_SCALE, reconstructor.getCurrentScale(), 0.0);
        assertNull(reconstructor.getPreviousViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewNewlySpawnedSamples());
        assertTrue(reconstructor.isFirstView());
        assertFalse(reconstructor.isSecondView());
        assertFalse(reconstructor.isAdditionalView());
    }

    /**
     * Checks that a storage in memory gets an adjuster in memory.
     */
    @Test
    void constructor_whenStorageIsUnlimited_usesInMemoryAdjuster() {
        final var storage = new InMemoryReconstructionStorage();

        final var reconstructor = new SparseReconstructor(new SparseReconstructorConfiguration(),
                mock(SparseReconstructorListener.class), storage);

        assertSame(storage, reconstructor.getStorage());
        assertInstanceOf(InMemoryBundleAdjuster.class, reconstructor.getBundleAdjuster());
    }

    /**
     * Checks that a storage with data on disk gets an adjuster by blocks.
     */
    @Test
    void constructor_whenStorageIsLimited_usesTemporaryFileAdjuster() {
        final var configuration = TemporaryFileReconstructionStorageConfiguration.make().setPointsOnDisk(true);
        try (final var storage = new TemporaryFileReconstructionStorage(configuration)) {
            final var reconstructor = new SparseReconstructor(new SparseReconstructorConfiguration(),
                    mock(SparseReconstructorListener.class), storage);

            assertSame(storage, reconstructor.getStorage());
            assertInstanceOf(TemporaryFileBundleAdjuster.class, reconstructor.getBundleAdjuster());
        }
    }

    /**
     * Checks that a storage is required.
     */
    @Test
    void constructor_whenStorageIsNull_throwsNullPointerException() {
        final var configuration = new SparseReconstructorConfiguration();
        final var listener = mock(SparseReconstructorListener.class);

        assertThrows(NullPointerException.class, () -> new SparseReconstructor(configuration, listener, null));
    }

    /**
     * Checks that the given storage and adjuster are used.
     */
    @Test
    void constructor_whenStorageAndAdjuster_keepsThem() {
        final var configuration = new SparseReconstructorConfiguration();
        final var listener = mock(SparseReconstructorListener.class);
        final var storage = new InMemoryReconstructionStorage();
        final var adjuster = new InMemoryBundleAdjuster();

        final var reconstructor = new SparseReconstructor(configuration, listener, storage, adjuster);

        assertSame(configuration, reconstructor.getConfiguration());
        assertSame(listener, reconstructor.getListener());
        assertSame(storage, reconstructor.getStorage());
        assertSame(adjuster, reconstructor.getBundleAdjuster());
    }

    /**
     * Checks that all cameras, points and samples of a sequence are kept after it finishes.
     */
    @Test
    void start_whenSequence_keepsCamerasAndPoints() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        final var viewIds = reconstructor.getMetricCameras().stream().map(EstimatedCamera::getViewId).toList();
        assertEquals(java.util.stream.IntStream.range(0, SEQUENCE_VIEWS).boxed().toList(), viewIds);
        assertEquals(scene.getNumberOfPoints(), reconstructor.getPointIds().size());
        assertEquals(reconstructor.getPointIds().size(), reconstructor.getMetricPoints().size());
        // the Euclidean stratum of this re-constructor is the metric one
        assertSame(reconstructor.getMetricCamera(0), reconstructor.getEuclideanCamera(0));
        assertSame(reconstructor.getMetricPoints().getFirst(), reconstructor.getEuclideanPoints().getFirst());
        final var samples = reconstructor.getPointSamples(reconstructor.getPointIds().getFirst());
        assertEquals(SEQUENCE_VIEWS, samples.size());
        verify(listener).onFinish(reconstructor);
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
    }

    /**
     * Checks that the local and final adjustments are notified, and that the current cameras are refreshed.
     */
    @Test
    void start_whenAdjustmentsEnabled_notifiesChanges() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).seed(NOISY_SEQUENCE_SEED)
                .noise(SEQUENCE_NOISE).build();
        final var configuration = SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true)
                .setNonRobustFundamentalMatrixEstimatorMethod(
                        com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(configuration, listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        verify(listener, atLeastOnce()).onReconstructionAdjusted(eq(reconstructor), eq(false), anyList(), anyList());
        verify(listener).onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());
        assertSame(reconstructor.getMetricCamera(SEQUENCE_VIEWS - 1), reconstructor.getCurrentMetricEstimatedCamera());
        assertSame(reconstructor.getMetricCamera(SEQUENCE_VIEWS - 2),
                reconstructor.getPreviousMetricEstimatedCamera());
    }

    /**
     * When the initial cameras cannot be estimated, every second view is rejected with that reason, and the process
     * finishes without failing.
     */
    @Test
    void start_whenInitialCamerasCannotBeEstimated_rejectsEverySecondViewWithoutFailing() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene).setInitialIntrinsic1(null),
                listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        assertFalse(reconstructor.hasFailed());
        assertNull(reconstructor.getFailureReason());
        assertNull(reconstructor.getFailureCause());
        verify(listener, times(SEQUENCE_VIEWS - 1)).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED), notNull());
        verify(listener, never()).onFail(reconstructor);
        verify(listener).onFinish(reconstructor);
    }

    /**
     * A second view that only rotates the first camera is rejected for not having enough parallax, without accepting
     * its samples nor notifying its fundamental matrix, and the next view is still expected to be the second one.
     */
    @Test
    void processOneView_whenSecondViewIsPureRotation_rejectsWithParallaxTooLow() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var first = scene.getTrueCameras().getFirst();
        supplyCameraViews(listener, scene, List.of(first, rotate(first, ROTATION_ANGLE)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.processOneView();
        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.PARALLAX_TOO_LOW), isNull());
        verify(listener, never()).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        verify(listener, never()).onFundamentalMatrixEstimated(any(), any());
        assertNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
        assertTrue(reconstructor.isSecondView());
        assertTrue(reconstructor.getMetricCameras().isEmpty());
        assertTrue(reconstructor.getPointIds().isEmpty());
    }

    /**
     * After rejecting a pure rotation, a view with a baseline is accepted as second view and gives points, and the
     * process does not fail.
     */
    @Test
    void start_whenPureRotationFollowedByBaseline_acceptsThirdViewAsSecondView() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var cameras = scene.getTrueCameras();
        supplyCameraViews(listener, scene,
                List.of(cameras.getFirst(), rotate(cameras.getFirst(), ROTATION_ANGLE), cameras.get(1)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        verify(listener, never()).onFail(reconstructor);
        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.PARALLAX_TOO_LOW), isNull());
        verify(listener).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        assertEquals(List.of(0, 1),
                reconstructor.getMetricCameras().stream().map(EstimatedCamera::getViewId).toList());
        assertEquals(scene.getNumberOfPoints(), reconstructor.getPointIds().size());
    }

    /**
     * Every one of several bad second views in a row is rejected as view 1, and the first good one is accepted.
     */
    @Test
    void start_whenSeveralSecondViewsRejectedInARow_acceptsNextOneAsSecondView() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var cameras = scene.getTrueCameras();
        final var rotation = rotate(cameras.getFirst(), ROTATION_ANGLE);
        supplyCameraViews(listener, scene, List.of(cameras.getFirst(), rotation, cameras.getFirst(),
                rotate(cameras.getFirst(), -ROTATION_ANGLE), cameras.get(1)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        verify(listener, times(REJECTED_SECOND_VIEWS)).onSamplesRejected(eq(reconstructor), eq(1), anyList(),
                anyList(), any(), any());
        verify(listener).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        assertEquals(2, reconstructor.getViewCount());
        assertEquals(scene.getNumberOfPoints(), reconstructor.getPointIds().size());
    }

    /**
     * A second view is accepted only if the median triangulation angle reaches the configured minimum. Without a
     * minimum, small angles are also accepted.
     *
     * @param angle    median triangulation angle of the pair of views, in degrees.
     * @param minimum  configured minimum angle, in degrees.
     * @param accepted whether the second view must be accepted.
     * @throws Exception never.
     */
    @ParameterizedTest
    @CsvSource({"0.1, 1.0, false", "5.0, 1.0, true", "0.1, 0.0, true", "5.0, 0.0, true"})
    void processOneView_whenMinimumTriangulationAngle_acceptsOnlyEnoughParallax(
            final double angle, final double minimum, final boolean accepted) throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var first = scene.getTrueCameras().getFirst();
        final var second = translate(first, scene.getTruePoints(), Math.toRadians(angle));
        assertEquals(angle, Math.toDegrees(medianAngle(first, second, scene.getTruePoints())), ANGLE_ERROR);
        supplyCameraViews(listener, scene, List.of(first, second));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMinInitialTriangulationAngle(Math.toRadians(minimum)), listener);

        reconstructor.processOneView();
        assertTrue(reconstructor.processOneView());

        verify(listener, times(accepted ? 1 : 0)).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        verify(listener, times(accepted ? 0 : 1)).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.PARALLAX_TOO_LOW), isNull());
        if (accepted) {
            final var estimated = reconstructor.getMetricCameras();
            final var points = reconstructor.getMetricPoints().stream().map(ReconstructedPoint3D::getPoint).toList();
            assertEquals(angle, Math.toDegrees(medianAngle(estimated.getFirst().getCamera(),
                    estimated.getLast().getCamera(), points)), ESTIMATED_ANGLE_ERROR);
        }
    }

    /**
     * A second view whose estimated cameras are not finite is rejected, without storing anything.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenInitialCameraNotFinite_rejectsWithInitialCamerasEstimationFailed() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        reconstructor.processOneView();

        final var previousCamera = new EstimatedCamera();
        previousCamera.setCamera(scene.getTrueCameras().getFirst());
        final var matrix = new Matrix(scene.getTrueCameras().get(1).getInternalMatrix());
        matrix.setElementAt(0, 0, Double.NaN);
        final var currentCamera = new EstimatedCamera();
        currentCamera.setCamera(new PinholeCamera(matrix));
        final var point = new ReconstructedPoint3D();
        point.setPoint(scene.getTruePoints().getFirst());
        point.setInlier(true);
        final var estimation = new InitialCamerasEstimation.Result(previousCamera, currentCamera, List.of(point));

        try (final var estimators = mockStatic(InitialCamerasEstimation.class)) {
            estimators.when(() -> InitialCamerasEstimation.estimateEssential(any(), any(), any(), any(), any()))
                    .thenReturn(StepOutcome.success(estimation));

            assertTrue(reconstructor.processOneView());
        }

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED), isNull());
        verify(listener, never()).onFail(reconstructor);
        assertTrue(reconstructor.getMetricCameras().isEmpty());
        assertTrue(reconstructor.getPointIds().isEmpty());
    }

    /**
     * A listener raising an exception when matches are requested makes the process fail because of the listener, and the
     * cause is the raised instance.
     */
    @Test
    void start_whenListenerThrowsWhenMatchesRequested_failsWithListenerException() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var exception = new IllegalStateException();
        doThrow(exception).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(),
                anyList());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.start();

        assertEquals(ReconstructionFailureReason.LISTENER_EXCEPTION, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
        verify(listener).onFail(eq(reconstructor), eq(ReconstructionFailureReason.LISTENER_EXCEPTION),
                same(exception));
    }

    /**
     * A storage raising a storage exception makes the process fail because of the storage.
     */
    @Test
    void start_whenStorageThrows_failsWithStorageException() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var exception = new ReconstructionStorageException(STORAGE_FAILURE_MESSAGE);
        final var storage = mock(ReconstructionStorage.class, delegatesTo(new InMemoryReconstructionStorage()));
        doThrow(exception).when(storage).putSamples(anyList());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener, storage);

        reconstructor.start();

        assertEquals(ReconstructionFailureReason.STORAGE_EXCEPTION, reconstructor.getFailureReason());
        verify(listener).onFail(eq(reconstructor), eq(ReconstructionFailureReason.STORAGE_EXCEPTION), notNull());
    }

    /**
     * A view with fewer samples than needed is rejected for not having enough of them, without any cause.
     */
    @Test
    void processOneView_whenFewSamples_rejectsWithNotEnoughSamples() {
        final var listener = mock(SparseReconstructorListener.class);
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        supplyIdenticalSamples(listener, FEW_SAMPLES);
        final var reconstructor = new SparseReconstructor(listener);

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), anyList(), anyList());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), anyList(), anyList(),
                eq(ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), isNull());
    }

    /**
     * A view repeating the id of a sample is rejected for having invalid samples.
     */
    @Test
    void processOneView_whenSampleIdDuplicated_rejectsWithInvalidSamplesOrMatches() {
        final var listener = mock(SparseReconstructorListener.class);
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        doAnswer(invocation -> {
            final var samples = invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT);
            samples.add(createIdenticalSample(0));
            samples.add(createIdenticalSample(0));
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        final var reconstructor = new SparseReconstructor(listener);

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), anyList(), anyList(),
                eq(ReconstructionFailureReason.INVALID_SAMPLES_OR_MATCHES), isNull());
    }

    /**
     * A second view having fewer matches with the first one than needed is rejected for not having enough of them.
     */
    @Test
    void processOneView_whenFewMatches_rejectsWithNotEnoughMatches() {
        final var listener = mock(SparseReconstructorListener.class);
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        supplyIdenticalSamples(listener, MATCHED_SAMPLES);
        supplyIdenticalMatches(listener, FEW_MATCHES);
        final var reconstructor = new SparseReconstructor(listener);

        reconstructor.processOneView();
        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.NOT_ENOUGH_MATCHES), isNull());
    }

    /**
     * A second view whose matches fit no fundamental matrix is rejected for failing to estimate it.
     */
    @Test
    void processOneView_whenMatchesFitNoFundamentalMatrix_rejectsWithEstimationFailed() {
        final var listener = mock(SparseReconstructorListener.class);
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        supplyIdenticalSamples(listener, MATCHED_SAMPLES);
        supplyIdenticalMatches(listener, MATCHED_SAMPLES);
        final var reconstructor = new SparseReconstructor(listener);

        reconstructor.processOneView();
        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED), any());
        verify(listener, never()).onFail(reconstructor);
    }

    /**
     * When the fundamental matrix estimator raises a checked exception, the cause of the rejection wraps it.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenEstimatorThrowsCheckedException_rejectsWithWrappedCause() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setRobustFundamentalMatrixEstimatorMethod(RobustEstimatorMethod.RANSAC)
                        .setPlanarSceneAllowed(false),
                listener);
        reconstructor.processOneView();
        final var exception = new RobustEstimatorException();
        final var estimator = mock(RANSACFundamentalMatrixRobustEstimator.class);
        doThrow(exception).when(estimator).estimate();

        try (final var estimators = mockStatic(FundamentalMatrixRobustEstimator.class)) {
            estimators.when(() -> FundamentalMatrixRobustEstimator.create(anyList(), anyList(), any(),
                    any(RobustEstimatorMethod.class))).thenReturn(estimator);

            assertTrue(reconstructor.processOneView());
        }

        final var cause = ArgumentCaptor.forClass(RuntimeException.class);
        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED), cause.capture());
        assertInstanceOf(ReconstructionStepException.class, cause.getValue());
        assertSame(exception, cause.getValue().getCause());
    }

    /**
     * An additional view whose camera cannot be estimated is rejected for that reason.
     */
    @Test
    void processOneView_whenAdditionalCameraFails_rejectsWithAdditionalCameraEstimationFailed() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setAdditionalCamerasIntrinsics(null), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(2), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED), isNull());
    }

    /**
     * A third view with 30 matches, 20 of them good, is rejected when 50 inliers are required, leaving the cameras,
     * the points and the fundamental matrix as they were.
     */
    @Test
    void processOneView_whenThirdViewHasFewerInliersThanMinimum_rejectsWithQualityBelowMinimum() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        supplyPartialThirdView(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMinAdditionalCameraInliers(MINIMUM_INLIERS), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();
        final var before = snapshot(reconstructor);
        final var cameras = reconstructor.getMetricCameras().size();
        final var points = reconstructor.getPointIds().size();
        final var fundamentalMatrix = reconstructor.getCurrentEstimatedFundamentalMatrix();

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.QUALITY_BELOW_MINIMUM), isNull());
        verify(listener, never()).onSamplesAccepted(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList());
        assertEquals(cameras, reconstructor.getMetricCameras().size());
        assertEquals(points, reconstructor.getPointIds().size());
        assertEquals(before, snapshot(reconstructor));
        assertEquals(2, reconstructor.getViewCount());
        assertSame(fundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
        final var statistics = captureStatistics(listener, THREE_VIEWS).getLast();
        assertFalse(statistics.accepted());
        assertEquals(THIRD_VIEW, statistics.viewId());
        assertEquals(PARTIAL_VIEW_MATCHES, statistics.samples());
        assertEquals(PARTIAL_VIEW_MATCHES, statistics.matches());
        assertEquals(PARTIAL_VIEW_INLIERS, statistics.inliers());
        assertEquals((double) PARTIAL_VIEW_INLIERS / PARTIAL_VIEW_MATCHES, statistics.inlierRatio());
        assertEquals(0, statistics.activeInlierPoints());
    }

    /**
     * With the default configuration, the third view with 30 matches, 20 of them good, is accepted.
     */
    @Test
    void processOneView_whenThirdViewHasFewInliersAndDefaultConfiguration_acceptsIt() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        supplyPartialThirdView(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesAccepted(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList());
        assertEquals(THREE_VIEWS, reconstructor.getMetricCameras().size());
        final var statistics = captureStatistics(listener, THREE_VIEWS).getLast();
        assertTrue(statistics.accepted());
        assertEquals(PARTIAL_VIEW_INLIERS, statistics.inliers());
    }

    /**
     * A third view with 20 good matches out of 30 is accepted only if it reaches the minimum inliers and inlier ratio.
     *
     * @param inliers  configured minimum number of inliers.
     * @param ratio    configured minimum inlier ratio.
     * @param accepted whether the third view must be accepted.
     */
    @ParameterizedTest
    @CsvSource({"20, 0.0, true", "21, 0.0, false", "0, 0.6, true", "0, 0.7, false"})
    void processOneView_whenCameraMinimums_acceptsOnlyViewsReachingThem(
            final int inliers, final double ratio, final boolean accepted) {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        supplyPartialThirdView(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMinAdditionalCameraInliers(inliers)
                        .setMinAdditionalCameraInlierRatio(ratio), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        assertEquals(accepted ? THREE_VIEWS : 2, reconstructor.getMetricCameras().size());
        verify(listener, times(accepted ? 0 : 1)).onSamplesRejected(eq(reconstructor), eq(THIRD_VIEW), anyList(),
                anyList(), eq(ReconstructionFailureReason.QUALITY_BELOW_MINIMUM), isNull());
    }

    /**
     * A noisy third view is accepted only if its median reprojection error does not exceed the maximum.
     *
     * @param maximum  configured maximum median reprojection error.
     * @param accepted whether the third view must be accepted.
     */
    @ParameterizedTest
    @CsvSource({SMALL_MEDIAN_ERROR + ", false", LARGE_MEDIAN_ERROR + ", true"})
    void processOneView_whenMaximumMedianError_acceptsOnlyAccurateViews(
            final double maximum, final boolean accepted) {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).noise(SEQUENCE_NOISE).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMaxAdditionalCameraMedianReprojectionError(maximum), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        assertEquals(accepted ? THREE_VIEWS : 2, reconstructor.getMetricCameras().size());
        final var statistics = captureStatistics(listener, THREE_VIEWS).getLast();
        assertEquals(accepted, statistics.accepted());
        assertEquals(accepted, statistics.medianReprojectionError() <= maximum);
    }

    /**
     * A camera without inliers has no median error, so it only passes when the median error is not limited.
     *
     * @param maximum  configured maximum median reprojection error.
     * @param accepted whether the third view must be accepted.
     */
    @ParameterizedTest
    @CsvSource({"Infinity, true", LARGE_MEDIAN_ERROR + ", false"})
    void processOneView_whenCameraHasNoInliers_acceptsOnlyWithoutMaximumError(
            final double maximum, final boolean accepted) {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMaxAdditionalCameraMedianReprojectionError(maximum), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();
        final var result = new AdditionalCameraEstimation.Result(
                scene.getTrueCameras().get(THIRD_VIEW), null, 0, Double.NaN);

        try (final var estimation = mockStatic(AdditionalCameraEstimation.class)) {
            estimation.when(() -> AdditionalCameraEstimation.estimate(any(), anyList(), anyList(), anyList(), any(),
                    any())).thenReturn(StepOutcome.success(result));

            assertTrue(reconstructor.processOneView());
        }

        assertEquals(accepted ? THREE_VIEWS : 2, reconstructor.getMetricCameras().size());
    }

    /**
     * A third view creating or updating exactly the required number of inlier points is accepted, and one fewer than
     * required is withdrawn before anything is notified, leaving cameras, points and samples as they were. The view
     * offered again then gets the same view id.
     */
    @Test
    void processOneView_whenFewerPointsThanMinimum_rollsBackTheView() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var configuration = SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                .setMinAdditionalViewPoints(scene.getNumberOfPoints() + 1);
        final var reconstructor = new SparseReconstructor(configuration, listener);
        reconstructor.processOneView();
        reconstructor.processOneView();
        final var before = snapshot(reconstructor);
        final var samples = snapshotSamples(reconstructor);
        final var activePoints = reconstructor.getActiveMetricReconstructedPoints();

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.QUALITY_BELOW_MINIMUM), isNull());
        verify(listener, never()).onSamplesAccepted(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList());
        verify(listener, times(1)).onMetricCameraEstimated(any(), anyInt(), anyInt(), any(), any());
        assertEquals(before, snapshot(reconstructor));
        assertEquals(samples, snapshotSamples(reconstructor));
        assertSame(activePoints, reconstructor.getActiveMetricReconstructedPoints());
        assertNull(reconstructor.getMetricCamera(THIRD_VIEW));
        final var rejected = captureStatistics(listener, THREE_VIEWS).getLast();
        assertEquals(scene.getNumberOfPoints(), rejected.activeInlierPoints());

        configuration.setMinAdditionalViewPoints(scene.getNumberOfPoints());
        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesAccepted(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList());
        assertNotNull(reconstructor.getMetricCamera(THIRD_VIEW));
    }

    /**
     * Without a minimum number of points, a view whose matches join points leaves a single point for each pair.
     */
    @Test
    void processOneView_whenMatchesJoinPoints_removesJoinedPoints() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        supplyRenamedPoints(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        for (var view = 0; view < JOINING_VIEW; view++) {
            reconstructor.processOneView();
        }
        assertEquals(scene.getNumberOfPoints() + RENAMED_POINTS, reconstructor.getPointIds().size());

        assertTrue(reconstructor.processOneView());

        assertEquals(scene.getNumberOfPoints(), reconstructor.getPointIds().size());
    }

    /**
     * Rolling back a view that had joined points restores them, with their samples and their order.
     */
    @Test
    void processOneView_whenViewJoiningPointsIsRolledBack_restoresJoinedPoints() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        supplyRenamedPoints(listener, scene);
        final var configuration = SequenceViews.configure(new SparseReconstructorConfiguration(), scene);
        final var reconstructor = new SparseReconstructor(configuration, listener);
        for (var view = 0; view < JOINING_VIEW; view++) {
            reconstructor.processOneView();
        }
        final var ids = reconstructor.getPointIds();
        final var before = snapshot(reconstructor);
        final var samples = snapshotSamples(reconstructor);
        configuration.setMinAdditionalViewPoints(Integer.MAX_VALUE);

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(JOINING_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.QUALITY_BELOW_MINIMUM), isNull());
        assertEquals(ids, reconstructor.getPointIds());
        assertEquals(before, snapshot(reconstructor));
        assertEquals(samples, snapshotSamples(reconstructor));
    }

    /**
     * The fundamental matrix estimated to obtain the intrinsic parameters of an additional view is only notified, and
     * kept, when the view is accepted.
     *
     * @param minimum  configured minimum number of inliers.
     * @param accepted whether the third view must be accepted.
     */
    @ParameterizedTest
    @CsvSource({"0, true", "1000, false"})
    void processOneView_whenIntrinsicsAreEstimated_notifiesFundamentalMatrixOnlyIfAccepted(
            final int minimum, final boolean accepted) {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setUseDAQForAdditionalCamerasIntrinics(true)
                        .setMinAdditionalCameraInliers(minimum), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();
        final var fundamentalMatrix = reconstructor.getCurrentEstimatedFundamentalMatrix();

        assertTrue(reconstructor.processOneView());

        verify(listener, times(accepted ? 2 : 1)).onFundamentalMatrixEstimated(eq(reconstructor), any());
        assertEquals(accepted, fundamentalMatrix != reconstructor.getCurrentEstimatedFundamentalMatrix());
        assertEquals(accepted, captureStatistics(listener, THREE_VIEWS).getLast().accepted());
    }

    /**
     * A noise-free third view with 100 matches reports all of them as inliers with a tiny median error, and its camera
     * gets a quality score, while the cameras of the first two views keep the default one.
     */
    @Test
    void start_whenNoiseFreeViews_reportsStatisticsAndQualityScore() {
        final var scene = SequenceScene.builder().views(THREE_VIEWS).points(NOISE_FREE_POINTS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.start();

        final var statistics = captureStatistics(listener, THREE_VIEWS);
        assertEquals(new ViewStatistics(0, true, NOISE_FREE_POINTS, 0, 0, 0.0, Double.NaN, 0),
                statistics.getFirst());
        for (var viewId = 1; viewId < THREE_VIEWS; viewId++) {
            final var view = statistics.get(viewId);
            assertEquals(viewId, view.viewId());
            assertTrue(view.accepted());
            assertEquals(NOISE_FREE_POINTS, view.samples());
            assertEquals(NOISE_FREE_POINTS, view.matches());
            assertEquals(NOISE_FREE_POINTS, view.inliers());
            assertEquals(1.0, view.inlierRatio());
            assertTrue(view.medianReprojectionError() < ABSOLUTE_ERROR);
            assertEquals(NOISE_FREE_POINTS, view.activeInlierPoints());
        }
        final var defaultScore = new EstimatedCamera().getQualityScore();
        final var cameras = reconstructor.getMetricCameras();
        assertEquals(defaultScore, cameras.get(0).getQualityScore());
        assertEquals(defaultScore, cameras.get(1).getQualityScore());
        final var score = cameras.get(THIRD_VIEW).getQualityScore();
        assertTrue(Double.isFinite(score));
        assertEquals(1.0 / (1.0 + statistics.getLast().medianReprojectionError()), score);
    }

    /**
     * A second view rejected for not having enough parallax reports its samples and matches, without inliers, points
     * nor median error.
     */
    @Test
    void processOneView_whenViewRejectedBeforeCamera_reportsStatisticsWithoutInliers() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var first = scene.getTrueCameras().getFirst();
        supplyCameraViews(listener, scene, List.of(first, rotate(first, ROTATION_ANGLE)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        reconstructor.processOneView();
        reconstructor.processOneView();

        final var points = scene.getNumberOfPoints();
        assertEquals(new ViewStatistics(1, false, points, points, 0, 0.0, Double.NaN, 0),
                captureStatistics(listener, 2).getLast());
    }

    /**
     * An additional view rejected because its camera cannot be estimated reports its samples and matches only.
     */
    @Test
    void processOneView_whenAdditionalCameraFails_reportsStatisticsWithoutInliers() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setAdditionalCamerasIntrinsics(null), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        final var points = scene.getNumberOfPoints();
        assertEquals(new ViewStatistics(THIRD_VIEW, false, points, points, 0, 0.0, Double.NaN, 0),
                captureStatistics(listener, THREE_VIEWS).getLast());
    }

    /**
     * Statistics are notified after the other methods of a view and before its local adjustment.
     */
    @Test
    void processOneView_whenLocalAdjustment_notifiesStatisticsBeforeAdjusting() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true), listener);
        reconstructor.processOneView();

        reconstructor.processOneView();

        final var order = inOrder(listener);
        order.verify(listener).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        order.verify(listener).onEuclideanReconstructedPointsEstimated(eq(reconstructor), anyDouble(), anyList());
        order.verify(listener).onViewProcessed(eq(reconstructor), argThat(statistics -> statistics.viewId() == 1));
        order.verify(listener).onReconstructionAdjustmentResult(eq(reconstructor), eq(false), any());
    }

    /**
     * Minimums that every view reaches give exactly the same cameras, points and samples as the default configuration.
     */
    @Test
    void start_whenEveryViewReachesMinimums_givesSameResultsAsDefaultConfiguration() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).noise(SEQUENCE_NOISE).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);
        reconstructor.start();
        final var listener2 = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener2, scene);
        final var reconstructor2 = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMinAdditionalCameraInliers(1)
                        .setMinAdditionalViewPoints(1)
                        .setMaxAdditionalCameraMedianReprojectionError(LARGE_MEDIAN_ERROR), listener2);

        reconstructor2.start();

        assertEquals(SEQUENCE_VIEWS, reconstructor2.getViewCount());
        assertEquals(snapshot(reconstructor), snapshot(reconstructor2));
        assertEquals(snapshotSamples(reconstructor), snapshotSamples(reconstructor2));
    }

    /**
     * The listener receives the result of every local adjustment, each one having finite errors.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenLocalAdjustment_notifiesEveryResult() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = spy(new InMemoryBundleAdjuster());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        assertEquals(SEQUENCE_VIEWS, reconstructor.getViewCount());
        final var calls = mockingDetails(adjuster).getInvocations().stream()
                .filter(invocation -> "adjust".equals(invocation.getMethod().getName()))
                .count();
        assertEquals(SEQUENCE_VIEWS - 1, calls);
        final var results = ArgumentCaptor.forClass(BundleAdjusterResult.class);
        verify(listener, times((int) calls)).onReconstructionAdjustmentResult(
                eq(reconstructor), eq(false), results.capture());
        for (final var result : results.getAllValues()) {
            assertTrue(Double.isFinite(result.getInitialError()));
            assertTrue(Double.isFinite(result.getFinalError()));
        }
    }

    /**
     * The listener also receives the results of the adjustments that change nothing, here because the adjuster returns
     * the given cameras and points without reducing the error.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenAdjustmentsChangeNothing_notifiesTheirResults() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenAnswer(invocation -> createUnchangedResult(invocation.getArgument(0)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        verify(listener, times(SEQUENCE_VIEWS - 1)).onReconstructionAdjustmentResult(
                eq(reconstructor), eq(false), any());
        verify(listener, never()).onReconstructionAdjustmentFailed(any(), anyBoolean());
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
    }

    /**
     * With results that did not converge being discarded, an adjustment that did not converge keeps cameras and points
     * and is notified as failed, although its result would improve them.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenAdjustmentNotConvergedAndDiscarded_keepsCamerasAndPoints() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setNonConvergedAdjustmentDiscarded(true),
                listener, new InMemoryReconstructionStorage(), adjuster);
        final var before = new ArrayList<List<Object>>();
        final var after = new ArrayList<List<Object>>();
        when(adjuster.adjust(any())).thenAnswer(invocation -> {
            before.add(snapshot(reconstructor));
            return createMovedResult(invocation.getArgument(0));
        });
        // lenient, since the overload without cause is also called
        lenient().doAnswer(invocation -> after.add(snapshot(reconstructor)))
                .when(listener).onReconstructionAdjustmentFailed(any(), anyBoolean(), any());

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        assertEquals(SEQUENCE_VIEWS - 1, before.size());
        assertEquals(before, after);
        verify(listener, times(SEQUENCE_VIEWS - 1)).onReconstructionAdjustmentFailed(reconstructor, false);
        verify(listener, times(SEQUENCE_VIEWS - 1)).onReconstructionAdjustmentFailed(
                eq(reconstructor), eq(false), isNull());
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
    }

    /**
     * With a time budget of 1 millisecond, an adjuster that takes 100 milliseconds is cancelled: cameras and points are
     * kept and the adjustment is notified as failed.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenAdjustmentExceedsTimeBudget_keepsCamerasAndPoints() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxLocalAdjustmentMilliseconds(SHORT_ADJUSTMENT_MILLIS),
                listener, new InMemoryReconstructionStorage(), adjuster);
        final var before = new ArrayList<List<Object>>();
        final var after = new ArrayList<List<Object>>();
        doAnswer(answersWithDelay(SLOW_ADJUSTMENT_MILLIS, invocation -> {
            before.add(snapshot(reconstructor));
            return createMovedResult(invocation.getArgument(0));
        })).when(adjuster).adjust(any());
        final var causes = ArgumentCaptor.forClass(RuntimeException.class);
        // lenient, since the overload without cause is also called
        lenient().doAnswer(invocation -> after.add(snapshot(reconstructor)))
                .when(listener).onReconstructionAdjustmentFailed(any(), anyBoolean(), any());

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        assertEquals(SEQUENCE_VIEWS - 1, before.size());
        assertEquals(before, after);
        verify(adjuster, times(SEQUENCE_VIEWS - 1)).setMaxMilliseconds(SHORT_ADJUSTMENT_MILLIS);
        verify(listener, times(SEQUENCE_VIEWS - 1)).onReconstructionAdjustmentFailed(
                eq(reconstructor), eq(false), causes.capture());
        for (final var cause : causes.getAllValues()) {
            assertInstanceOf(CancelledReconstructionException.class, cause.getCause());
        }
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
    }

    /**
     * Local and final adjustments get their own time budget.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenBothTimeBudgetsSet_limitsEachAdjustment() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenAnswer(invocation -> createUnchangedResult(invocation.getArgument(0)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setFinalAdjustmentEnabled(true)
                        .setMaxLocalAdjustmentMilliseconds(LOCAL_ADJUSTMENT_MILLIS)
                        .setMaxFinalAdjustmentMilliseconds(FINAL_ADJUSTMENT_MILLIS),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        verify(adjuster, times(SEQUENCE_VIEWS - 1)).setMaxMilliseconds(LOCAL_ADJUSTMENT_MILLIS);
        verify(adjuster).setMaxMilliseconds(FINAL_ADJUSTMENT_MILLIS);
    }

    /**
     * The listener receives the exception raised by the adjuster with each failed adjustment.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenAdjusterThrows_notifiesFailedAdjustmentWithException() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var exception = new IllegalStateException();
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(exception);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        verify(listener, times(SEQUENCE_VIEWS - 1)).onReconstructionAdjustmentFailed(
                eq(reconstructor), eq(false), same(exception));
        verify(listener, never()).onReconstructionAdjustmentResult(any(), anyBoolean(), any());
    }

    /**
     * With a limit of 2 consecutive failed local adjustments, the last view is reported as rejected after the second
     * failure, and the reconstruction is the one that there was before it.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenSecondConsecutiveAdjustmentFails_withdrawsLastView() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenAnswer(invocation -> createMovedResult(invocation.getArgument(0)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setNonConvergedAdjustmentDiscarded(true)
                        .setMaxConsecutiveFailedLocalAdjustments(FAILED_ADJUSTMENTS_LIMIT),
                listener, new InMemoryReconstructionStorage(), adjuster);
        reconstructor.processOneView();
        reconstructor.processOneView();
        verify(listener, never()).onSamplesRejected(any(), anyInt(), anyList(), anyList());
        final var before = snapshot(reconstructor);
        final var samples = snapshotSamples(reconstructor);
        final var cameras = reconstructor.getMetricCameras();
        final var points = reconstructor.getMetricPoints();
        final var previousCamera = reconstructor.getPreviousMetricEstimatedCamera();
        final var currentCamera = reconstructor.getCurrentMetricEstimatedCamera();
        final var previousEuclideanCamera = reconstructor.getPreviousEuclideanEstimatedCamera();
        final var currentEuclideanCamera = reconstructor.getCurrentEuclideanEstimatedCamera();
        final var activePoints = reconstructor.getActiveMetricReconstructedPoints();
        final var activeEuclideanPoints = reconstructor.getActiveEuclideanReconstructedPoints();
        final var fundamentalMatrix = reconstructor.getCurrentEstimatedFundamentalMatrix();
        final var previousTracked = reconstructor.getPreviousViewTrackedSamples();
        final var currentTracked = reconstructor.getCurrentViewTrackedSamples();
        final var newlySpawned = reconstructor.getCurrentViewNewlySpawnedSamples();

        assertTrue(reconstructor.processOneView());

        final var order = inOrder(listener);
        order.verify(listener).onSamplesAccepted(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList());
        order.verify(listener).onReconstructionAdjustmentFailed(reconstructor, false);
        order.verify(listener).onSamplesRejected(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList());
        order.verify(listener).onSamplesRejected(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADJUSTMENT_FAILED), isNull());
        order.verify(listener).onViewProcessed(eq(reconstructor), any());
        assertEquals(before, snapshot(reconstructor));
        assertEquals(samples, snapshotSamples(reconstructor));
        assertEquals(cameras, reconstructor.getMetricCameras());
        assertEquals(points, reconstructor.getMetricPoints());
        assertNull(reconstructor.getMetricCamera(THIRD_VIEW));
        assertEquals(2, reconstructor.getViewCount());
        assertSame(previousCamera, reconstructor.getPreviousMetricEstimatedCamera());
        assertSame(currentCamera, reconstructor.getCurrentMetricEstimatedCamera());
        assertSame(previousEuclideanCamera, reconstructor.getPreviousEuclideanEstimatedCamera());
        assertSame(currentEuclideanCamera, reconstructor.getCurrentEuclideanEstimatedCamera());
        assertSame(activePoints, reconstructor.getActiveMetricReconstructedPoints());
        assertSame(activeEuclideanPoints, reconstructor.getActiveEuclideanReconstructedPoints());
        assertSame(fundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
        assertSame(previousTracked, reconstructor.getPreviousViewTrackedSamples());
        assertSame(currentTracked, reconstructor.getCurrentViewTrackedSamples());
        assertSame(newlySpawned, reconstructor.getCurrentViewNewlySpawnedSamples());

        final var statistics = captureStatistics(listener, FOUR_NOTIFICATIONS);
        final var accepted = statistics.get(THIRD_VIEW);
        assertTrue(accepted.accepted());
        assertEquals(new ViewStatistics(THIRD_VIEW, false, accepted.samples(), accepted.matches(),
                accepted.inliers(), accepted.inlierRatio(), accepted.medianReprojectionError(),
                accepted.activeInlierPoints()), statistics.getLast());
    }

    /**
     * The view offered after a withdrawn one gets the same view id and is accepted, and the count of failed adjustments
     * starts again, so that a single failure does not withdraw it.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenViewFollowsWithdrawnOne_acceptsItWithSameId() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var exception = new IllegalStateException();
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(exception);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(FAILED_ADJUSTMENTS_LIMIT),
                listener, new InMemoryReconstructionStorage(), adjuster);
        reconstructor.processOneView();
        reconstructor.processOneView();
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        verify(listener, times(2)).onSamplesAccepted(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(THIRD_VIEW), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADJUSTMENT_FAILED), same(exception));
        verify(listener, times(1)).onSamplesRejected(any(), anyInt(), anyList(), anyList());
        assertEquals(THREE_VIEWS, reconstructor.getViewCount());
        assertNotNull(reconstructor.getMetricCamera(THIRD_VIEW));
    }

    /**
     * Withdrawing the second view leaves only the first one, without cameras or points, waiting for another second
     * view.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenSecondViewWithdrawn_waitsForAnotherSecondView() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(new IllegalStateException())
                .thenAnswer(invocation -> createUnchangedResult(invocation.getArgument(0)));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(1),
                listener, new InMemoryReconstructionStorage(), adjuster);
        reconstructor.processOneView();
        final var samples = reconstructor.getStorage().getViewSamples(0).size();

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADJUSTMENT_FAILED), any(IllegalStateException.class));
        assertEquals(1, reconstructor.getViewCount());
        assertTrue(reconstructor.isSecondView());
        assertTrue(reconstructor.getMetricCameras().isEmpty());
        assertTrue(reconstructor.getMetricPoints().isEmpty());
        assertNull(reconstructor.getCurrentMetricEstimatedCamera());
        assertNull(reconstructor.getActiveMetricReconstructedPoints());
        assertTrue(reconstructor.getStorage().getViewSamples(1).isEmpty());
        assertEquals(samples, reconstructor.getStorage().getViewSamples(0).size());
        assertTrue(reconstructor.getStorage().getViewSamples(0).stream()
                .allMatch(sample -> sample.getPointId() == null));

        assertTrue(reconstructor.processOneView());

        verify(listener, times(2)).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        assertEquals(2, reconstructor.getViewCount());
        assertEquals(2, reconstructor.getMetricCameras().size());
        assertFalse(reconstructor.getMetricPoints().isEmpty());
    }

    /**
     * An adjustment that does not fail between two failed ones sets the count to zero, so that no view is withdrawn.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenAdjustmentSucceedsBetweenFailures_withdrawsNoView() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        final var calls = new AtomicInteger();
        when(adjuster.adjust(any())).thenAnswer(invocation -> {
            if (calls.getAndIncrement() % 2 == 0) {
                throw new IllegalStateException();
            }
            return createUnchangedResult(invocation.getArgument(0));
        });
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(FAILED_ADJUSTMENTS_LIMIT),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        assertEquals(SEQUENCE_VIEWS, reconstructor.getViewCount());
        verify(listener, times(SEQUENCE_VIEWS / 2)).onReconstructionAdjustmentFailed(reconstructor, false);
        verify(listener, never()).onSamplesRejected(any(), anyInt(), anyList(), anyList());
    }

    /**
     * A failed final adjustment does not withdraw any view.
     *
     * @throws Exception never.
     */
    @Test
    void start_whenFinalAdjustmentFails_withdrawsNoView() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(new IllegalStateException());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setFinalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(1),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        assertEquals(SEQUENCE_VIEWS, reconstructor.getViewCount());
        verify(listener).onReconstructionAdjustmentFailed(reconstructor, true);
        verify(listener, never()).onSamplesRejected(any(), anyInt(), anyList(), anyList());
    }

    /**
     * A listener resetting the re-constructor when an adjustment fails leaves nothing to withdraw.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenResetOnFailedAdjustment_withdrawsNoView() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(new IllegalStateException());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(1),
                listener, new InMemoryReconstructionStorage(), adjuster);
        doAnswer(invocation -> {
            reconstructor.reset();
            return null;
        }).when(listener).onReconstructionAdjustmentFailed(any(), anyBoolean());
        reconstructor.processOneView();

        assertTrue(reconstructor.processOneView());

        verify(listener, never()).onSamplesRejected(any(), anyInt(), anyList(), anyList());
        assertEquals(0, reconstructor.getViewCount());
        assertNull(reconstructor.getCurrentMetricEstimatedCamera());
    }

    /**
     * With a limit of 3, three consecutive rejected views notify once that tracking is lost, after the other
     * notifications of the third one, and a fourth rejected view does not notify it again.
     */
    @Test
    void processOneView_whenRejectedViewsReachLimit_notifiesTrackingLostOnce() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var rejected = new AtomicBoolean();
        supplyRejectableViews(listener, scene, rejected);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMaxConsecutiveRejectedViews(REJECTED_VIEWS_LIMIT),
                listener);
        reconstructor.processOneView();
        rejected.set(true);
        reconstructor.processOneView();
        reconstructor.processOneView();
        verify(listener, never()).onTrackingLost(any(), anyInt());

        assertTrue(reconstructor.processOneView());

        final var order = inOrder(listener);
        order.verify(listener, times(REJECTED_VIEWS_LIMIT)).onViewProcessed(eq(reconstructor),
                argThat(statistics -> statistics.viewId() == 1 && !statistics.accepted()));
        order.verify(listener).onTrackingLost(reconstructor, REJECTED_VIEWS_LIMIT);

        assertTrue(reconstructor.processOneView());

        verify(listener, times(REJECTED_VIEWS_LIMIT + 1)).onSamplesRejected(any(), anyInt(), anyList(), anyList());
        verify(listener, times(1)).onTrackingLost(any(), anyInt());
    }

    /**
     * With the default configuration, ten rejected views do not notify that tracking is lost.
     */
    @Test
    void processOneView_whenTenRejectedViewsAndDefaultConfiguration_doesNotNotifyTrackingLost() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        supplyRejectableViews(listener, scene, new AtomicBoolean(true));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene), listener);

        for (var i = 0; i < MANY_REJECTED_VIEWS; i++) {
            assertTrue(reconstructor.processOneView());
        }

        verify(listener, times(MANY_REJECTED_VIEWS)).onSamplesRejected(any(), anyInt(), anyList(), anyList());
        verify(listener, never()).onTrackingLost(any(), anyInt());
    }

    /**
     * An accepted view sets the count of rejected views to zero, so that tracking is lost again after as many more
     * rejected views as the limit.
     */
    @Test
    void processOneView_whenViewAcceptedAfterTrackingLost_notifiesTrackingLostAgain() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var rejected = new AtomicBoolean();
        supplyRejectableViews(listener, scene, rejected);
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMaxConsecutiveRejectedViews(REJECTED_VIEWS_LIMIT),
                listener);
        reconstructor.processOneView();
        rejected.set(true);
        for (var i = 0; i < REJECTED_VIEWS_LIMIT; i++) {
            reconstructor.processOneView();
        }
        rejected.set(false);
        reconstructor.processOneView();
        verify(listener).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        rejected.set(true);
        reconstructor.processOneView();
        reconstructor.processOneView();
        verify(listener, times(1)).onTrackingLost(any(), anyInt());

        assertTrue(reconstructor.processOneView());

        verify(listener, times(2)).onTrackingLost(reconstructor, REJECTED_VIEWS_LIMIT);
    }

    /**
     * Resetting the re-constructor sets the count of rejected views to zero.
     */
    @Test
    void reset_whenViewsRejected_startsCountOfRejectedViewsAgain() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        supplyRejectableViews(listener, scene, new AtomicBoolean(true));
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setMaxConsecutiveRejectedViews(REJECTED_VIEWS_LIMIT),
                listener);
        reconstructor.processOneView();
        reconstructor.processOneView();

        reconstructor.reset();
        reconstructor.processOneView();
        reconstructor.processOneView();

        verify(listener, never()).onTrackingLost(any(), anyInt());
    }

    /**
     * A withdrawn view counts as a rejected one, following those rejected before it, and tracking is lost after the
     * other notifications of its withdrawal.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenWithdrawnViewReachesLimit_notifiesTrackingLost() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(SparseReconstructorListener.class);
        final var rejected = new AtomicBoolean();
        supplyRejectableViews(listener, scene, rejected);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(new IllegalStateException());
        final var reconstructor = new SparseReconstructor(
                SequenceViews.configure(new SparseReconstructorConfiguration(), scene)
                        .setLocalAdjustmentEnabled(true)
                        .setMaxConsecutiveFailedLocalAdjustments(1)
                        .setMaxConsecutiveRejectedViews(REJECTED_VIEWS_LIMIT),
                listener, new InMemoryReconstructionStorage(), adjuster);
        reconstructor.processOneView();
        rejected.set(true);
        reconstructor.processOneView();
        reconstructor.processOneView();
        rejected.set(false);

        assertTrue(reconstructor.processOneView());

        final var order = inOrder(listener);
        order.verify(listener).onSamplesAccepted(eq(reconstructor), eq(1), anyList(), anyList());
        order.verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADJUSTMENT_FAILED), any(IllegalStateException.class));
        order.verify(listener).onViewProcessed(eq(reconstructor), argThat(statistics -> !statistics.accepted()));
        order.verify(listener).onTrackingLost(reconstructor, REJECTED_VIEWS_LIMIT);
    }

    /**
     * Checks that the scene is reconstructed from general points in two views when the initial cameras are estimated
     * using the essential matrix.
     */
    @Test
    void start_whenGeneralPointsEssentialTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate new spawned point in front of camera 2
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);

                // here 3D point is in front of camera 2

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in two views when the initial cameras are estimated
     * using the dual image of the absolute conic.
     */
    @Test
    void start_whenGeneralPointsDiacTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_DIAC, MAX_FOCAL_LENGTH_DIAC);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);
            configuration.setInitialCamerasAspectRatio(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_DIAC, MAX_CAMERA_SEPARATION_DIAC);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!front1 || !front2);

                if (maxTriesReached) {
                    break;
                }

                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (maxTriesReached) {
                continue;
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate new spawned point in front of camera 2
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!front2);

                if (maxTriesReached) {
                    break;
                }

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            if (!finished) {
                continue;
            }

            // check correctness
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that most of the points are in front of both cameras
            var valid = 0;
            var invalid = 0;
            for (var i = 0; i < numPoints1; i++) {
                if (metricReconstructedPoints.get(i).isInlier()) {
                    final var p = metricReconstructedPoints3D.get(i);
                    assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                    assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
                    valid++;
                } else {
                    invalid++;
                }
            }

            assertTrue(valid >= invalid);

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = new InhomogeneousPoint3D(scaledCamera1.getCameraCenter());
            final var scaledCenter2 = new InhomogeneousPoint3D(scaledCamera2.getCameraCenter());

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(
                        scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in two views when the initial cameras are estimated
     * using the dual absolute quadric and the essential matrix, with a zero principal point.
     */
    @Test
    void start_whenGeneralPointsDaqAndEssentialZeroPrincipalPointTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = 0.0;
            final var principalPointY = 0.0;

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    leftFront = camera1.isPointInFrontOfCamera(point3D);
                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!leftFront || !rightFront);

                if (maxTriesReached) {
                    break;
                }

                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!rightFront);

                if (maxTriesReached) {
                    break;
                }

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            if (maxTriesReached) {
                continue;
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = new InhomogeneousPoint3D(scaledCamera1.getCameraCenter());
            final var scaledCenter2 = new InhomogeneousPoint3D(scaledCamera2.getCameraCenter());

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in two views when the initial cameras are estimated
     * using the dual absolute quadric and the essential matrix.
     */
    @Test
    void start_whenGeneralPointsDaqAndEssentialTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    leftFront = camera1.isPointInFrontOfCamera(point3D);
                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!leftFront || !rightFront);

                if (maxTriesReached) {
                    break;
                }

                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (maxTriesReached) {
                continue;
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!rightFront);

                if (maxTriesReached) {
                    break;
                }

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            if (maxTriesReached) {
                continue;
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = new InhomogeneousPoint3D(scaledCamera1.getCameraCenter());
            final var scaledCenter2 = new InhomogeneousPoint3D(scaledCamera2.getCameraCenter());

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in two views when the initial cameras are estimated
     * using the dual absolute quadric.
     */
    @Test
    void start_whenGeneralPointsDaqTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException,
            com.irurueta.geometry.estimators.LockedException, RobustEstimatorException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<Point3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    leftFront = camera1.isPointInFrontOfCamera(point3D);
                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!leftFront || !rightFront);

                if (maxTriesReached) {
                    break;
                }

                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!rightFront);

                if (maxTriesReached) {
                    break;
                }

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            if (maxTriesReached) {
                continue;
            }

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), STRICT_MATRIX_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            final var transformationEstimator = MetricTransformation3DRobustEstimator.create(
                    metricReconstructedPoints3D, points3D1, RobustEstimatorMethod.LMEDS);

            final var transformation = transformationEstimator.estimate();

            final var transformedCamera1 = transformation.transformAndReturnNew(estMetricCam1);
            final var transformedCamera2 = transformation.transformAndReturnNew(estMetricCam2);

            // check cameras intrinsics are correct (rotation, center and points
            // might contain large errors and for that reason we do not checked)
            transformedCamera1.decompose();
            transformedCamera2.decompose();

            final var transformedIntrinsic1 = transformedCamera1.getIntrinsicParameters();
            final var transformedIntrinsic2 = transformedCamera2.getIntrinsicParameters();

            assertEquals(transformedIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    DAQ_INTRINSIC_ERROR);
            assertEquals(transformedIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    DAQ_INTRINSIC_ERROR);
            assertEquals(transformedIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    DAQ_INTRINSIC_ERROR);
            assertEquals(transformedIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    DAQ_INTRINSIC_ERROR);

            assertEquals(transformedIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    DAQ_INTRINSIC_ERROR);
            assertEquals(transformedIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    DAQ_INTRINSIC_ERROR);
            assertEquals(transformedIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    DAQ_INTRINSIC_ERROR);
            assertEquals(transformedIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    DAQ_INTRINSIC_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from points on a plane in two views when the initial cameras are
     * estimated using the essential matrix.
     */
    @Test
    void start_whenPlanarPointsEssentialTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = 0.0;
            final var principalPointY = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<HomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertTrue(reconstructor.getViewCount() > 0);
            if (reconstructor.getCurrentMetricEstimatedCamera() == null) {
                continue;
            }
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            if (estimatedFundamentalMatrix == null || estimatedFundamentalMatrix.getFundamentalMatrix() == null) {
                continue;
            }

            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            if (!scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from points on a plane in two views when the initial cameras are
     * estimated using the dual image of the absolute conic.
     */
    @Test
    void start_whenPlanarPointsDiacTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);
            configuration.setInitialCamerasAspectRatio(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished || failed) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertTrue(reconstructor.getViewCount() > 0);
            if (reconstructor.getCurrentMetricEstimatedCamera() == null) {
                continue;
            }
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());


            // check that estimated fundamental matrix is correct
            if (estimatedFundamentalMatrix == null || estimatedFundamentalMatrix.getFundamentalMatrix() == null) {
                continue;
            }

            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that most of the points are in front of both cameras
            var valid = 0;
            var invalid = 0;
            for (var i = 0; i < numPoints1; i++) {
                if (metricReconstructedPoints.get(i).isInlier()) {
                    final var p = metricReconstructedPoints3D.get(i);
                    assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                    assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
                    valid++;
                } else {
                    invalid++;
                }
            }

            if (valid < invalid) {
                continue;
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = new InhomogeneousPoint3D(scaledCamera1.getCameraCenter());
            final var scaledCenter2 = new InhomogeneousPoint3D(scaledCamera2.getCameraCenter());

            final var scaledRotation1 = scaledCamera1.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from points on a plane in two views when the initial cameras are
     * estimated using the dual absolute quadric and the essential matrix, with a zero principal point.
     */
    @Test
    void start_whenPlanarPointsDaqAndEssentialZeroPrincipalPointTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = 0.0;
            final var principalPointY = 0.0;

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<HomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished || failed) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertTrue(reconstructor.getViewCount() > 0);
            if (reconstructor.getCurrentMetricEstimatedCamera() == null) {
                continue;
            }
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            if (estimatedFundamentalMatrix == null || estimatedFundamentalMatrix.getFundamentalMatrix() == null) {
                continue;
            }

            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            if (metricReconstructedPoints.size() < numPoints1) {
                continue;
            }

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, LARGE_ABSOLUTE_ERROR));

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from points on a plane in two views when the initial cameras are
     * estimated using the dual absolute quadric.
     */
    @Test
    void start_whenPlanarPointsDaqTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            var failedIter = false;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        failedIter = true;
                        break;
                    }
                    numTry++;
                } while (!front1 || !front2);

                if (failedIter) {
                    break;
                }

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (failedIter) {
                continue;
            }

            Point2D projectedPoint2b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        failedIter = true;
                        break;
                    }
                    numTry++;
                } while (!front2);

                if (failedIter) {
                    break;
                }

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            if (failedIter) {
                continue;
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints1; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousViewTrackedSamples.get(i), currentViewTrackedSamples.get(i)
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});
                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    SparseReconstructorTest.this.scale = scale;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    SparseReconstructorTest.this.failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(this.failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished || this.failed) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertTrue(reconstructor.getViewCount() > 0);
            if (reconstructor.getCurrentMetricEstimatedCamera() == null) {
                continue;
            }
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera1, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera1, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrix is correct
            if (estimatedFundamentalMatrix == null || estimatedFundamentalMatrix.getFundamentalMatrix() == null) {
                continue;
            }

            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in three views when the initial cameras are
     * estimated using the essential matrix, adding views by EPnP with additional intrinsic parameters.
     */
    @Test
    void start_whenGeneralPointsEssentialEpnpAdditionalIntrinsicThreeViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);
            configuration.setAdditionalCamerasIntrinsics(intrinsic);
            configuration.setUseEPnPForAdditionalCamerasEstimation(true);
            configuration.setUseUPnPForAdditionalCamerasEstimation(false);
            configuration.setUseDAQForAdditionalCamerasIntrinics(false);
            configuration.setUseDIACForAdditionalCamerasIntrinsics(false);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var alphaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation1 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);
            final var cameraSeparation2 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation1,
                    center1.getInhomY() + cameraSeparation1,
                    center1.getInhomZ() + cameraSeparation1);
            final var center3 = new InhomogeneousPoint3D(
                    center2.getInhomX() + cameraSeparation2,
                    center2.getInhomY() + cameraSeparation2,
                    center2.getInhomZ() + cameraSeparation2);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);
            final var rotation3 = new MatrixRotation3D(alphaEuler3, betaEuler3, gammaEuler3);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);
            final var camera3 = new PinholeCamera(intrinsic, rotation3, center3);

            final var fundamentalMatrix1 = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of 1st two cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var start = randomizer.nextInt(0, numPoints1 - MIN_TRACKED_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            Point2D projectedPoint3;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            final var projectedPoints3 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);

                projectedPoint3 = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3);
                projectedPoints3.add(projectedPoint3);
            }

            final var points3D2 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint2b;
            Point2D projectedPoint3b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            final var projectedPoints3b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);
                points3D2.add(point3D);

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);

                projectedPoint3b = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3b);
                projectedPoints3b.add(projectedPoint3b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < THREE_VIEWS;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else if (estimatedFundamentalMatrix == null) {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    } else {
                        // third view
                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    final var allPreviousPoints = new ArrayList<Point2D>();
                    for (final var sample : allPreviousViewSamples) {
                        allPreviousPoints.add(sample.getPoint());
                    }
                    final var tree = new KDTree2D(allPreviousPoints);

                    // search previous view tracked samples within tree
                    final var numTrackedSamples = previousViewTrackedSamples.size();
                    Point2D point;
                    Point2D nearestPoint;
                    int nearestIndex;
                    MatchedSamples match;
                    for (var i = 0; i < numTrackedSamples; i++) {
                        final var previousSample = previousViewTrackedSamples.get(i);
                        point = previousSample.getPoint();
                        nearestIndex = tree.nearestIndex(point);
                        nearestPoint = allPreviousPoints.get(nearestIndex);
                        final var nearestSample = allPreviousViewSamples.get(nearestIndex);

                        if (point.distanceTo(nearestPoint) > NEAREST_THRESHOLD) {
                            continue;
                        }

                        final var currentSample = currentViewTrackedSamples.get(i);

                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousSample, currentSample
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (SparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        SparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        SparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera3, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera3, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale2, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrices are correct
            fundamentalMatrix1.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            assertNull(estimatedFundamentalMatrix2);

            // matrices are equal up to scale
            if (!fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            final var estMetricCam3 = this.estimatedMetricCamera3.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;
            if (metricReconstructedPoints.size() != numReconstructedPoints) {
                continue;
            }

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 2nd camera
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);
            assertEquals(1.0, scale2, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);
            final var scaledCamera3 = scaleTransformation.transformAndReturnNew(estMetricCam3);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();
            scaledCamera3.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();
            final var scaledCenter3 = scaledCamera3.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();
            final var scaledIntrinsic3 = scaledCamera3.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();
            final var scaledRotation3 = scaledCamera3.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            for (var i = 0; i < numPoints2; i++) {
                if (!points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in three views when the initial cameras are
     * estimated using the essential matrix, adding views by EPnP with the dual absolute quadric.
     */
    @Test
    void start_whenGeneralPointsEssentialEpnpDaqThreeViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);
            configuration.setUseEPnPForAdditionalCamerasEstimation(true);
            configuration.setUseUPnPForAdditionalCamerasEstimation(false);
            configuration.setUseDAQForAdditionalCamerasIntrinics(true);
            configuration.setUseDIACForAdditionalCamerasIntrinsics(false);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var alphaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation1 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);
            final var cameraSeparation2 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation1,
                    center1.getInhomY() + cameraSeparation1,
                    center1.getInhomZ() + cameraSeparation1);
            final var center3 = new InhomogeneousPoint3D(
                    center2.getInhomX() + cameraSeparation2,
                    center2.getInhomY() + cameraSeparation2,
                    center2.getInhomZ() + cameraSeparation2);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);
            final var rotation3 = new MatrixRotation3D(alphaEuler3, betaEuler3, gammaEuler3);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);
            final var camera3 = new PinholeCamera(intrinsic, rotation3, center3);

            final var fundamentalMatrix1 = new FundamentalMatrix(camera1, camera2);
            final var fundamentalMatrix2 = new FundamentalMatrix(camera2, camera3);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of 1st two cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var start = randomizer.nextInt(0, numPoints1 - MIN_TRACKED_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            Point2D projectedPoint3;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            final var projectedPoints3 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);

                projectedPoint3 = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3);
                projectedPoints3.add(projectedPoint3);
            }

            final var points3D2 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint2b;
            Point2D projectedPoint3b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            final var projectedPoints3b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);
                points3D2.add(point3D);

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);

                projectedPoint3b = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3b);
                projectedPoints3b.add(projectedPoint3b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < THREE_VIEWS;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else if (estimatedFundamentalMatrix == null) {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    } else {
                        // third view
                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    final var allPreviousPoints = new ArrayList<Point2D>();
                    for (final var sample : allPreviousViewSamples) {
                        allPreviousPoints.add(sample.getPoint());
                    }
                    final var tree = new KDTree2D(allPreviousPoints);

                    // search previous view tracked samples within tree
                    final var numTrackedSamples = previousViewTrackedSamples.size();
                    Point2D point;
                    Point2D nearestPoint;
                    int nearestIndex;
                    MatchedSamples match;
                    for (var i = 0; i < numTrackedSamples; i++) {
                        final var previousSample = previousViewTrackedSamples.get(i);
                        point = previousSample.getPoint();
                        nearestIndex = tree.nearestIndex(point);
                        nearestPoint = allPreviousPoints.get(nearestIndex);
                        final var nearestSample = allPreviousViewSamples.get(nearestIndex);

                        if (point.distanceTo(nearestPoint) > NEAREST_THRESHOLD) {
                            continue;
                        }

                        final var currentSample = currentViewTrackedSamples.get(i);

                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousSample, currentSample
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (SparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        SparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        SparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera3, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera3, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale2, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrices are correct
            fundamentalMatrix1.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            fundamentalMatrix2.normalize();
            estimatedFundamentalMatrix2.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));
            if (!fundamentalMatrix2.getInternalMatrix().equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix2.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix2.getInternalMatrix().equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix2.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));


            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            final var estMetricCam3 = this.estimatedMetricCamera3.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);
            assertEquals(1.0, scale2, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);
            final var scaledCamera3 = scaleTransformation.transformAndReturnNew(estMetricCam3);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();
            scaledCamera3.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();
            final var scaledCenter3 = scaledCamera3.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();
            final var scaledIntrinsic3 = scaledCamera3.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();
            final var scaledRotation3 = scaledCamera3.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            if (Math.abs(scaledIntrinsic3.getHorizontalFocalLength()
                    - intrinsic.getHorizontalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            if (Math.abs(scaledIntrinsic3.getVerticalFocalLength()
                    - intrinsic.getVerticalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            for (var i = 0; i < numPoints2; i++) {
                if (!points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in three views when the initial cameras are
     * estimated using the essential matrix, adding views by EPnP with the dual image of the absolute conic.
     */
    @Test
    void start_whenGeneralPointsEssentialEpnpDiacThreeViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            reset();

            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_DIAC, MAX_FOCAL_LENGTH_DIAC);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);
            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);
            configuration.setUseEPnPForAdditionalCamerasEstimation(true);
            configuration.setUseUPnPForAdditionalCamerasEstimation(false);
            configuration.setUseDAQForAdditionalCamerasIntrinics(false);
            configuration.setUseDIACForAdditionalCamerasIntrinsics(true);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var alphaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation1 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_DIAC, MAX_CAMERA_SEPARATION_DIAC);
            final var cameraSeparation2 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_DIAC, MAX_CAMERA_SEPARATION_DIAC);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation1,
                    center1.getInhomY() + cameraSeparation1,
                    center1.getInhomZ() + cameraSeparation1);
            final var center3 = new InhomogeneousPoint3D(
                    center2.getInhomX() + cameraSeparation2,
                    center2.getInhomY() + cameraSeparation2,
                    center2.getInhomZ() + cameraSeparation2);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);
            final var rotation3 = new MatrixRotation3D(alphaEuler3, betaEuler3, gammaEuler3);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);
            final var camera3 = new PinholeCamera(intrinsic, rotation3, center3);

            final var fundamentalMatrix1 = new FundamentalMatrix(camera1, camera2);
            final var fundamentalMatrix2 = new FundamentalMatrix(camera2, camera3);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of 1st two cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var start = randomizer.nextInt(0, numPoints1 - MIN_TRACKED_POINTS);

            InhomogeneousPoint3D point3D;
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            Point2D projectedPoint3;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            final var projectedPoints3 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!front1 || !front2);

                if (maxTriesReached) {
                    break;
                }

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);

                projectedPoint3 = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3);
                projectedPoints3.add(projectedPoint3);
            }

            if (maxTriesReached) {
                continue;
            }

            Point2D projectedPoint2b;
            Point2D projectedPoint3b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            final var projectedPoints3b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!front2);

                if (maxTriesReached) {
                    break;
                }

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);

                projectedPoint3b = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3b);
                projectedPoints3b.add(projectedPoint3b);
            }

            if (maxTriesReached) {
                continue;
            }


            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < THREE_VIEWS;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else if (estimatedFundamentalMatrix == null) {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    } else {
                        // third view
                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    final var allPreviousPoints = new ArrayList<Point2D>();
                    for (final var sample : allPreviousViewSamples) {
                        allPreviousPoints.add(sample.getPoint());
                    }
                    final var tree = new KDTree2D(allPreviousPoints);

                    // search previous view tracked samples within tree
                    final var numTrackedSamples = previousViewTrackedSamples.size();
                    Point2D point;
                    Point2D nearestPoint;
                    int nearestIndex;
                    MatchedSamples match;
                    for (var i = 0; i < numTrackedSamples; i++) {
                        final var previousSample = previousViewTrackedSamples.get(i);
                        point = previousSample.getPoint();
                        nearestIndex = tree.nearestIndex(point);
                        nearestPoint = allPreviousPoints.get(nearestIndex);
                        final var nearestSample = allPreviousViewSamples.get(nearestIndex);

                        if (point.distanceTo(nearestPoint) > NEAREST_THRESHOLD) {
                            continue;
                        }

                        final var currentSample = currentViewTrackedSamples.get(i);

                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousSample, currentSample
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (SparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        SparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        SparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            if (estimatedEuclideanCamera3 == null) {
                continue;
            }
            assertSame(estimatedMetricCamera3, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera3, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale2, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrices are correct
            fundamentalMatrix1.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            fundamentalMatrix2.normalize();
            estimatedFundamentalMatrix2.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));
            if (!fundamentalMatrix2.getInternalMatrix().equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix2.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix2.getInternalMatrix().equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix2.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix2.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));


            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            if (estimatedMetricCamera3 == null) {
                continue;
            }
            final var estMetricCam3 = this.estimatedMetricCamera3.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            var failedIter = false;
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                if (!estMetricCam1.isPointInFrontOfCamera(p)
                        || !estMetricCam2.isPointInFrontOfCamera(p)) {
                    failedIter = true;
                    break;
                }
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            if (failedIter) {
                continue;
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);
            assertEquals(1.0, scale2, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);
            final var scaledCamera3 = scaleTransformation.transformAndReturnNew(estMetricCam3);

            scaledCamera1.decompose();
            scaledCamera2.decompose();
            scaledCamera3.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in three views when the initial cameras are
     * estimated using the essential matrix, adding views by UPnP.
     */
    @Test
    void start_whenGeneralPointsEssentialUpnpThreeViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);
            configuration.setUseEPnPForAdditionalCamerasEstimation(false);
            configuration.setUseUPnPForAdditionalCamerasEstimation(true);
            configuration.setUseDAQForAdditionalCamerasIntrinics(false);
            configuration.setUseDIACForAdditionalCamerasIntrinsics(false);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var alphaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation1 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);
            final var cameraSeparation2 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation1,
                    center1.getInhomY() + cameraSeparation1,
                    center1.getInhomZ() + cameraSeparation1);
            final var center3 = new InhomogeneousPoint3D(
                    center2.getInhomX() + cameraSeparation2,
                    center2.getInhomY() + cameraSeparation2,
                    center2.getInhomZ() + cameraSeparation2);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);
            final var rotation3 = new MatrixRotation3D(alphaEuler3, betaEuler3, gammaEuler3);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);
            final var camera3 = new PinholeCamera(intrinsic, rotation3, center3);

            final var fundamentalMatrix1 = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of 1st two cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var start = randomizer.nextInt(0, numPoints1 - MIN_TRACKED_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            Point2D projectedPoint3;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            final var projectedPoints3 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);

                projectedPoint3 = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3);
                projectedPoints3.add(projectedPoint3);
            }

            final var points3D2 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint2b;
            Point2D projectedPoint3b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            final var projectedPoints3b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);
                points3D2.add(point3D);

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);

                projectedPoint3b = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3b);
                projectedPoints3b.add(projectedPoint3b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < THREE_VIEWS;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else if (estimatedFundamentalMatrix == null) {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    } else {
                        // third view
                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    final var allPreviousPoints = new ArrayList<Point2D>();
                    for (final var sample : allPreviousViewSamples) {
                        allPreviousPoints.add(sample.getPoint());
                    }
                    final var tree = new KDTree2D(allPreviousPoints);

                    // search previous view tracked samples within tree
                    final var numTrackedSamples = previousViewTrackedSamples.size();
                    Point2D point;
                    Point2D nearestPoint;
                    int nearestIndex;
                    MatchedSamples match;
                    for (var i = 0; i < numTrackedSamples; i++) {
                        final var previousSample = previousViewTrackedSamples.get(i);
                        point = previousSample.getPoint();
                        nearestIndex = tree.nearestIndex(point);
                        nearestPoint = allPreviousPoints.get(nearestIndex);
                        final var nearestSample = allPreviousViewSamples.get(nearestIndex);

                        if (point.distanceTo(nearestPoint) > NEAREST_THRESHOLD) {
                            continue;
                        }

                        final var currentSample = currentViewTrackedSamples.get(i);

                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousSample, currentSample
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (SparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        SparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        SparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera3, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera3, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale2, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrices are correct
            fundamentalMatrix1.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            assertNull(estimatedFundamentalMatrix2);

            // matrices are equal up to scale
            if (!fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR) &&
                    !fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR) ||
                    fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            final var estMetricCam3 = this.estimatedMetricCamera3.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);
            final var scaledCamera3 = scaleTransformation.transformAndReturnNew(estMetricCam3);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();
            scaledCamera3.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();
            final var scaledCenter3 = scaledCamera3.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();
            final var scaledIntrinsic3 = scaledCamera3.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();
            final var scaledRotation3 = scaledCamera3.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            if (Math.abs(scaledIntrinsic3.getHorizontalFocalLength()
                    - intrinsic.getHorizontalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            if (Math.abs(scaledIntrinsic3.getVerticalFocalLength()
                    - intrinsic.getVerticalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            // the intrinsic parameters are estimated along with the pose, which amplifies the rounding errors of the
            // reconstructed points
            assertEquals(scaledIntrinsic3.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            for (var i = 0; i < numPoints2; i++) {
                if (!points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks that the scene is reconstructed from general points in three views when the initial cameras are
     * estimated using the essential matrix, adding views by DLT.
     */
    @Test
    void start_whenGeneralPointsEssentialDltThreeViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
            com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new SparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);
            configuration.setUseEPnPForAdditionalCamerasEstimation(false);
            configuration.setUseUPnPForAdditionalCamerasEstimation(false);
            configuration.setUseDAQForAdditionalCamerasIntrinics(false);
            configuration.setUseDIACForAdditionalCamerasIntrinsics(false);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var alphaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler3 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation1 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);
            final var cameraSeparation2 = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation1,
                    center1.getInhomY() + cameraSeparation1,
                    center1.getInhomZ() + cameraSeparation1);
            final var center3 = new InhomogeneousPoint3D(
                    center2.getInhomX() + cameraSeparation2,
                    center2.getInhomY() + cameraSeparation2,
                    center2.getInhomZ() + cameraSeparation2);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);
            final var rotation3 = new MatrixRotation3D(alphaEuler3, betaEuler3, gammaEuler3);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);
            final var camera3 = new PinholeCamera(intrinsic, rotation3, center3);

            final var fundamentalMatrix1 = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of 1st two cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints1 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var numPoints2 = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);
            final var start = randomizer.nextInt(0, numPoints1 - MIN_TRACKED_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D1 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            Point2D projectedPoint3;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            final var projectedPoints3 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints1; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D1.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);

                projectedPoint3 = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3);
                projectedPoints3.add(projectedPoint3);
            }

            final var points3D2 = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint2b;
            Point2D projectedPoint3b;
            final var projectedPoints2b = new ArrayList<Point2D>();
            final var projectedPoints3b = new ArrayList<Point2D>();
            for (var i = 0; i < numPoints2; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);
                points3D2.add(point3D);

                // here 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);

                projectedPoint3b = new InhomogeneousPoint2D();
                camera3.project(point3D, projectedPoint3b);
                projectedPoints3b.add(projectedPoint3b);
            }

            final var listener = new SparseReconstructorListener() {
                /**
                 * Reports whether the test has more views to process.
                 *
                 * @param reconstructor reconstructor asking for views.
                 * @return true while not all views of the test have been processed.
                 */
                @Override
                public boolean hasMoreViewsAvailable(final SparseReconstructor reconstructor) {
                    return viewCount < THREE_VIEWS;
                }

                /**
                 * Supplies the projected points of the requested view as samples.
                 *
                 * @param reconstructor reconstructor asking for samples.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousViewTrackedSamples samples tracked in the previous view, filled by this method.
                 * @param currentViewTrackedSamples samples tracked in the current view, filled by this method.
                 * @param currentViewNewlySpawnedSamples samples first seen in the current view, filled by this method.
                 */
                @Override
                public void onRequestSamples(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final List<Sample2D> currentViewNewlySpawnedSamples) {

                    previousViewTrackedSamples.clear();
                    currentViewTrackedSamples.clear();
                    currentViewNewlySpawnedSamples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    } else if (estimatedFundamentalMatrix == null) {
                        // second view
                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        // spawned samples
                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewNewlySpawnedSamples.add(sample);
                        }
                    } else {
                        // third view
                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(previousViewId);
                            previousViewTrackedSamples.add(sample);
                        }

                        for (var i = start; i < numPoints1; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3.get(i));
                            sample.setId(FIRST_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }

                        for (var i = 0; i < numPoints2; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints3b.get(i));
                            sample.setId(SPAWNED_POINTS_ID_PREFIX + i);
                            sample.setViewId(currentViewId);
                            currentViewTrackedSamples.add(sample);
                        }
                    }
                }

                /**
                 * Counts an accepted view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the accepted view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesAccepted(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Counts a rejected view.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param viewId id of the rejected view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 */
                @Override
                public void onSamplesRejected(
                        final SparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /**
                 * Supplies the matches between the samples of the previous and current views.
                 *
                 * @param reconstructor reconstructor asking for matches.
                 * @param allPreviousViewSamples all samples of the previous view.
                 * @param previousViewTrackedSamples samples tracked in the previous view.
                 * @param currentViewTrackedSamples samples tracked in the current view.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param matches list to be filled with the matches.
                 */
                @Override
                public void onRequestMatches(
                        final SparseReconstructor reconstructor, final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples, final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId, final List<MatchedSamples> matches) {
                    matches.clear();

                    final var allPreviousPoints = new ArrayList<Point2D>();
                    for (final var sample : allPreviousViewSamples) {
                        allPreviousPoints.add(sample.getPoint());
                    }
                    final var tree = new KDTree2D(allPreviousPoints);

                    // search previous view tracked samples within tree
                    final var numTrackedSamples = previousViewTrackedSamples.size();
                    Point2D point;
                    Point2D nearestPoint;
                    int nearestIndex;
                    MatchedSamples match;
                    for (var i = 0; i < numTrackedSamples; i++) {
                        final var previousSample = previousViewTrackedSamples.get(i);
                        point = previousSample.getPoint();
                        nearestIndex = tree.nearestIndex(point);
                        nearestPoint = allPreviousPoints.get(nearestIndex);
                        final var nearestSample = allPreviousViewSamples.get(nearestIndex);

                        if (point.distanceTo(nearestPoint) > NEAREST_THRESHOLD) {
                            continue;
                        }

                        final var currentSample = currentViewTrackedSamples.get(i);

                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                previousSample, currentSample
                        });
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /**
                 * Keeps the estimated fundamental matrix.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param estimatedFundamentalMatrix estimated fundamental matrix.
                 */
                @Override
                public void onFundamentalMatrixEstimated(
                        final SparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (SparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        SparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /**
                 * Keeps the estimated metric cameras.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onMetricCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /**
                 * Keeps the points reconstructed in the metric stratum.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param matches matches used for the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /**
                 * Keeps the estimated Euclidean cameras and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param previousViewId id of the previous view.
                 * @param currentViewId id of the current view.
                 * @param scale scale of the reconstruction.
                 * @param previousCamera camera of the previous view.
                 * @param currentCamera camera of the current view.
                 */
                @Override
                public void onEuclideanCameraEstimated(
                        final SparseReconstructor reconstructor, final int previousViewId, final int currentViewId,
                        final double scale, final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        SparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /**
                 * Keeps the points reconstructed in the Euclidean stratum and their scale.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 * @param scale scale of the reconstruction.
                 * @param points reconstructed points.
                 */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final SparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        SparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /**
                 * Records that the reconstruction has started.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onStart(final SparseReconstructor reconstructor) {
                    started = true;
                }

                /**
                 * Records that the reconstruction has finished.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFinish(final SparseReconstructor reconstructor) {
                    finished = true;
                }

                /**
                 * Records that the reconstruction has been cancelled.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onCancel(final SparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /**
                 * Records that the reconstruction has failed.
                 *
                 * @param reconstructor reconstructor notifying the event.
                 */
                @Override
                public void onFail(final SparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new SparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());
            assertFalse(reconstructor.isFirstView());
            assertFalse(reconstructor.isSecondView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.isAdditionalView());
            assertTrue(reconstructor.getViewCount() > 0);
            assertNotNull(reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertSame(estimatedFundamentalMatrix, reconstructor.getCurrentEstimatedFundamentalMatrix());
            assertNotNull(reconstructor.getCurrentMetricEstimatedCamera());
            assertSame(estimatedMetricCamera3, reconstructor.getCurrentMetricEstimatedCamera());
            assertNotNull(reconstructor.getPreviousMetricEstimatedCamera());
            assertSame(estimatedMetricCamera2, reconstructor.getPreviousMetricEstimatedCamera());
            assertNotNull(reconstructor.getCurrentEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera3, reconstructor.getCurrentEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getPreviousEuclideanEstimatedCamera());
            assertSame(estimatedEuclideanCamera2, reconstructor.getPreviousEuclideanEstimatedCamera());
            assertNotNull(reconstructor.getActiveMetricReconstructedPoints());
            assertSame(metricReconstructedPoints, reconstructor.getActiveMetricReconstructedPoints());
            assertNotNull(reconstructor.getActiveEuclideanReconstructedPoints());
            assertSame(euclideanReconstructedPoints, reconstructor.getActiveEuclideanReconstructedPoints());
            assertEquals(scale2, reconstructor.getCurrentScale(), 0.0);
            assertNotNull(reconstructor.getPreviousViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewTrackedSamples());
            assertNotNull(reconstructor.getCurrentViewNewlySpawnedSamples());

            // check that estimated fundamental matrices are correct
            fundamentalMatrix1.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            assertNull(estimatedFundamentalMatrix2);

            // matrices are equal up to scale
            if (!fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR) &&
                    !fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix1.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix1.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            final var estMetricCam3 = this.estimatedMetricCamera3.getCamera();
            assertSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            assertSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(1.0, this.scale, 0.0);

            final var scaleTransformation = new MetricTransformation3D(s);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estMetricCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estMetricCam2);
            final var scaledCamera3 = scaleTransformation.transformAndReturnNew(estMetricCam3);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    metricReconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();
            scaledCamera3.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();
            final var scaledCenter3 = scaledCamera3.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();
            final var scaledIntrinsic3 = scaledCamera3.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();
            final var scaledRotation3 = scaledCamera3.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(scaledCenter3, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            if (Math.abs(scaledIntrinsic3.getHorizontalFocalLength()
                    - intrinsic.getHorizontalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            if (Math.abs(scaledIntrinsic3.getVerticalFocalLength()
                    - intrinsic.getVerticalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            // the intrinsic parameters are estimated along with the pose, which amplifies the rounding errors of the
            // reconstructed points
            assertEquals(scaledIntrinsic3.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            for (var i = 0; i < numPoints2; i++) {
                if (!points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Clears the data collected by the reconstructor listeners before a new attempt.
     */
    private void reset() {
        viewCount = 0;
        estimatedFundamentalMatrix = estimatedFundamentalMatrix2 = null;
        estimatedMetricCamera1 = estimatedMetricCamera2 = estimatedMetricCamera3 = null;
        estimatedEuclideanCamera1 = estimatedEuclideanCamera2 = estimatedEuclideanCamera3 = null;
        metricReconstructedPoints = null;
        euclideanReconstructedPoints = null;
        started = finished = failed = cancelled = false;
        scale = 0.0;
    }

    /**
     * Gets the values of the samples of all points of a reconstruction.
     *
     * @param reconstructor a re-constructor.
     * @return the view id, id and inlier mark of the samples of each point.
     */
    private static List<String> snapshotSamples(final SparseReconstructor reconstructor) {
        return reconstructor.getPointIds().stream()
                .map(id -> id + reconstructor.getPointSamples(id).stream()
                        .map(sample -> sample.getViewId() + ":" + sample.getId() + ":" + sample.isInlier())
                        .toList())
                .toList();
    }

    /**
     * Gets the statistics notified to a listener.
     *
     * @param listener a mock of a listener.
     * @param count    number of views that must have been notified.
     * @return the statistics, in order of notification.
     */
    private static List<ViewStatistics> captureStatistics(
            final SparseReconstructorListener listener, final int count) {
        final var captor = ArgumentCaptor.forClass(ViewStatistics.class);
        verify(listener, times(count)).onViewProcessed(any(), captor.capture());
        return captor.getAllValues();
    }

    /**
     * Makes the listener give the samples and matches of each view, by view id.
     *
     * @param listener a mock of a listener.
     * @param samples  samples of each view.
     * @param matches  matches of each view.
     */
    private static void supplyViews(final SparseReconstructorListener listener,
                                    final IntFunction<List<Sample2D>> samples,
                                    final IntFunction<List<MatchedSamples>> matches) {
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        doAnswer(invocation -> {
            invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT)
                    .addAll(samples.apply(invocation.<Integer>getArgument(SAMPLES_VIEW_ARGUMENT)));
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        doAnswer(invocation -> {
            invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT)
                    .addAll(matches.apply(invocation.<Integer>getArgument(MATCHES_VIEW_ARGUMENT)));
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Makes the listener give the samples and matches of a scene, or samples having a repeated id, which makes the view
     * be rejected.
     *
     * @param listener a mock of a listener.
     * @param scene    scene giving the samples and matches of each view.
     * @param rejected whether the samples of the next views must make them be rejected.
     */
    private static void supplyRejectableViews(final SparseReconstructorListener listener, final SequenceScene scene,
                                              final AtomicBoolean rejected) {
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        doAnswer(invocation -> {
            invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT)
                    .addAll(rejected.get() ? List.of(createIdenticalSample(0), createIdenticalSample(0))
                            : scene.createViewSamples(invocation.<Integer>getArgument(SAMPLES_VIEW_ARGUMENT)));
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        // matches are not requested while every view is rejected
        lenient().doAnswer(invocation -> {
            invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT)
                    .addAll(scene.createMatches(invocation.<Integer>getArgument(MATCHES_VIEW_ARGUMENT)));
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Makes the third view of a scene only see 30 points, 10 of them at wrong positions, and be matched on them only.
     *
     * @param listener a mock of a listener.
     * @param scene    scene whose views all see every point.
     */
    private static void supplyPartialThirdView(final SparseReconstructorListener listener, final SequenceScene scene) {
        supplyViews(listener, view -> view == THIRD_VIEW ? createPartialSamples(scene) : scene.createViewSamples(view),
                view -> scene.createMatches(view).stream()
                        .filter(match -> view != THIRD_VIEW
                                || Integer.parseInt(match.getSamples()[view].getId()) < PARTIAL_VIEW_MATCHES)
                        .toList());
    }

    /**
     * Creates the samples of the third view that only sees part of the points, some of them at wrong positions.
     *
     * @param scene scene whose views all see every point.
     * @return the samples.
     */
    private static List<Sample2D> createPartialSamples(final SequenceScene scene) {
        final var samples = scene.createViewSamples(THIRD_VIEW).subList(0, PARTIAL_VIEW_MATCHES);
        for (var i = PARTIAL_VIEW_INLIERS; i < PARTIAL_VIEW_MATCHES; i++) {
            final var sample = samples.get(i);
            final var offset = WRONG_SAMPLE_OFFSET + WRONG_SAMPLE_STEP * i;
            final var sign = i % 2 == 0 ? 1.0 : -1.0;
            sample.setPoint(new InhomogeneousPoint2D(sample.getPoint().getInhomX() + sign * offset,
                    sample.getPoint().getInhomY() + offset));
        }
        return samples;
    }

    /**
     * Makes the first points of a scene be lost after the second view and found again with another id on the third one,
     * so that a second point is created for each of them. The matches of a later view name both points of each one,
     * which joins them.
     *
     * @param listener a mock of a listener.
     * @param scene    scene whose views all see every point.
     */
    private static void supplyRenamedPoints(final SparseReconstructorListener listener, final SequenceScene scene) {
        supplyViews(listener, view -> {
            final var samples = scene.createViewSamples(view);
            if (view >= THIRD_VIEW) {
                samples.stream().limit(RENAMED_POINTS)
                        .forEach(sample -> sample.setId(RENAMED_PREFIX + sample.getId()));
            }
            return samples;
        }, view -> createRenamedMatches(scene, view));
    }

    /**
     * Creates the matches of a view of a scene whose first points are found again with another id.
     *
     * @param scene scene whose views all see every point.
     * @param view  view.
     * @return the matches.
     */
    private static List<MatchedSamples> createRenamedMatches(final SequenceScene scene, final int view) {
        final var result = new ArrayList<MatchedSamples>();
        for (final var match : scene.createMatches(view)) {
            final var samples = match.getSamples();
            final var id = samples[view].getId();
            if (view < THIRD_VIEW || Integer.parseInt(id) >= RENAMED_POINTS) {
                result.add(match);
                continue;
            }
            if (view == THIRD_VIEW) {
                continue;
            }

            for (var i = THIRD_VIEW; i <= view; i++) {
                samples[i].setId(RENAMED_PREFIX + id);
            }
            // the joining view names both points, while the previous one only knows the new one
            final var viewIds = view == JOINING_VIEW ? new int[]{1, view - 1, view} : new int[]{view - 1, view};
            match.setViewIds(viewIds);
            match.setSamples(IntStream.of(viewIds).mapToObj(viewId -> samples[viewId]).toArray(Sample2D[]::new));
            result.add(match);
        }
        return result;
    }

    /**
     * Makes the listener give, in the order they are requested, the views of the points of a scene seen by some cameras,
     * whether previous views have been accepted or not. Each view is matched with the first one.
     *
     * @param listener a mock of a listener.
     * @param scene    scene giving the points.
     * @param cameras  cameras of the views.
     */
    private static void supplyCameraViews(final SparseReconstructorListener listener, final SequenceScene scene,
                                          final List<PinholeCamera> cameras) {
        final var requestedViews = new AtomicInteger();
        final var points = scene.getTruePoints();
        when(listener.hasMoreViewsAvailable(any()))
                .thenAnswer(invocation -> requestedViews.get() < cameras.size());
        doAnswer(invocation -> {
            final var camera = cameras.get(requestedViews.getAndIncrement());
            final var samples = invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT);
            for (var i = 0; i < points.size(); i++) {
                final var sample = new Sample2D();
                sample.setId(String.valueOf(i));
                sample.setPoint(camera.project(points.get(i)));
                samples.add(sample);
            }
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        doAnswer(invocation -> {
            final var previous = invocation.<List<Sample2D>>getArgument(PREVIOUS_MATCHES_SAMPLES_ARGUMENT).stream()
                    .collect(Collectors.toMap(Sample2D::getId, Function.identity()));
            final var current = invocation.<List<Sample2D>>getArgument(CURRENT_MATCHES_SAMPLES_ARGUMENT);
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            for (final var sample : current) {
                final var match = new MatchedSamples();
                match.setSamples(new Sample2D[]{previous.get(sample.getId()), sample});
                match.setViewIds(new int[]{0, 1});
                matches.add(match);
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Creates a camera having the same centre as another one and turned around its vertical axis.
     *
     * @param camera camera to be turned.
     * @param angle  angle in radians.
     * @return a new camera.
     */
    private static PinholeCamera rotate(final PinholeCamera camera, final double angle) {
        try {
            final var decomposed = camera.copy();
            decomposed.decompose();
            final var turn = new Matrix(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH,
                    Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH);
            turn.setElementAt(0, 0, Math.cos(angle));
            turn.setElementAt(0, 2, Math.sin(angle));
            turn.setElementAt(1, 1, 1.0);
            turn.setElementAt(2, 0, -Math.sin(angle));
            turn.setElementAt(2, 2, Math.cos(angle));
            final var rotation = new MatrixRotation3D(
                    turn.multiplyAndReturnNew(decomposed.getCameraRotation().asInhomogeneousMatrix()));
            return new PinholeCamera(decomposed.getIntrinsicParameters(), rotation, decomposed.getCameraCenter());
        } catch (final AlgebraException | CameraException | NotAvailableException
                       | InvalidRotationMatrixException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates a camera with the orientation of another one, moved to its right so that both see some points with a
     * given median triangulation angle.
     *
     * @param camera camera to be moved.
     * @param points points seen by both cameras.
     * @param angle  median triangulation angle, in radians.
     * @return a new camera.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the camera has no centre or rotation.
     * @throws AlgebraException      never.
     */
    private static PinholeCamera translate(final PinholeCamera camera, final List<Point3D> points, final double angle)
            throws CameraException, NotAvailableException, AlgebraException {
        final var decomposed = camera.copy();
        decomposed.decompose();
        final var rotation = decomposed.getCameraRotation();
        final var matrix = rotation.asInhomogeneousMatrix();
        final var center = decomposed.getCameraCenter();

        var lower = 0.0;
        var upper = MAX_BASELINE;
        var result = camera;
        for (var i = 0; i < BASELINE_ITERATIONS; i++) {
            final var baseline = (lower + upper) / 2.0;
            // the first row of the rotation is the horizontal axis of the camera
            result = new PinholeCamera(decomposed.getIntrinsicParameters(), rotation, new InhomogeneousPoint3D(
                    center.getInhomX() + baseline * matrix.getElementAt(0, 0),
                    center.getInhomY() + baseline * matrix.getElementAt(0, 1),
                    center.getInhomZ() + baseline * matrix.getElementAt(0, 2)));
            if (medianAngle(camera, result, points) < angle) {
                lower = baseline;
            } else {
                upper = baseline;
            }
        }
        return result;
    }

    /**
     * Computes the median of the angles between the rays going from the centres of two cameras to some points.
     *
     * @param camera1 first camera.
     * @param camera2 second camera.
     * @param points  points.
     * @return median angle in radians.
     * @throws CameraException       if a camera cannot be decomposed.
     * @throws NotAvailableException if a camera has no centre.
     */
    private static double medianAngle(final PinholeCamera camera1, final PinholeCamera camera2,
                                      final List<Point3D> points) throws CameraException, NotAvailableException {
        final var copy1 = camera1.copy();
        copy1.decompose();
        final var copy2 = camera2.copy();
        copy2.decompose();
        final var center1 = copy1.getCameraCenter();
        final var center2 = copy2.getCameraCenter();

        final var angles = points.stream().mapToDouble(point -> {
            final var distance1 = center1.distanceTo(point);
            final var distance2 = center2.distanceTo(point);
            final var baseline = center1.distanceTo(center2);
            // law of cosines, written with half angles so that it is accurate for small angles
            return 2.0 * Math.asin(Math.sqrt(Math.max(0.0,
                    (baseline - distance1 + distance2) * (baseline + distance1 - distance2)
                            / (4.0 * distance1 * distance2))));
        }).sorted().toArray();
        final var middle = angles.length / 2;
        return angles.length % 2 == 0 ? (angles[middle - 1] + angles[middle]) / 2.0 : angles[middle];
    }
}
