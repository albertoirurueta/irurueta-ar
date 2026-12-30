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
import com.irurueta.algebra.CholeskyDecomposer;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.ObjDoubleConsumer;
import java.util.stream.IntStream;
import java.util.stream.LongStream;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.argThat;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyBoolean;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.atLeastOnce;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.spy;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

/**
 * Tests of {@link SparseReconstructor} with sequences of many views of a {@link SequenceScene}.
 */
class SparseReconstructorManyViewsTest {

    /**
     * Number of views of most sequences.
     */
    private static final int VIEWS = 10;

    /**
     * Number of views of the sequences used to measure drift.
     */
    private static final int DRIFT_VIEWS = 20;

    /**
     * Number of seeds, starting at 0, used to measure drift.
     */
    private static final int DRIFT_SEEDS = 20;

    /**
     * Threshold, in pixels, of triangulation and camera estimation used to measure drift. Without adjustments the errors
     * of the cameras accumulate, and with the threshold of 3 pixels some sequences cannot be completed.
     */
    private static final double DRIFT_THRESHOLD = 10.0;

    /**
     * Standard deviation, in pixels, of the noise of noisy sequences.
     */
    private static final double NOISE = 0.5;

    /**
     * Fraction of displaced samples of the sequence with outliers.
     */
    private static final double DISPLACED_FRACTION = 0.05;

    /**
     * Displacement, in pixels, of the displaced samples.
     */
    private static final double DISPLACEMENT = 50.0;

    /**
     * Threshold, in pixels, used to decide which samples are outliers.
     */
    private static final double THRESHOLD = 3.0;

    /**
     * Minimum number of views of the points counted when checking outliers.
     */
    private static final int COUNTED_VIEWS = 5;

    /**
     * Minimum fraction of displaced samples that must be marked as outliers.
     */
    private static final double MINIMUM_DETECTED = 0.9;

    /**
     * Maximum fraction of the samples that are not displaced that can be marked as outliers.
     */
    private static final double MAXIMUM_FALSE_OUTLIERS = 0.1;

    /**
     * Number of seeds, starting at 0, of the sequences with outliers.
     */
    private static final int OUTLIER_SEEDS = 20;

    /**
     * Minimum number of sequences with outliers whose marks must be as required. 19 of the 20 were measured.
     */
    private static final int MINIMUM_MARKED_SEQUENCES = 16;

    /**
     * Number of points of the sequences with outliers whose reconstruction uses the local adjustment.
     */
    private static final int OUTLIER_POINTS = 200;

    /**
     * Number of points of the sequences with outliers whose reconstruction uses no adjustment, so that 200 of them are
     * seen by the first pair of views.
     */
    private static final int UNADJUSTED_OUTLIER_POINTS = 1000;

    /**
     * Number of seeds, starting at 0, of the sequences used to measure the accuracy of the first pair.
     */
    private static final int FIRST_PAIR_SEEDS = 20;

    /**
     * Minimum number of sequences whose first pair must be accurate.
     */
    private static final int MINIMUM_ACCURATE_SEQUENCES = 18;

    /**
     * Maximum median reprojection error, in pixels, of an accurate first pair.
     */
    private static final double ACCURATE_ERROR = 1.0;

    /**
     * Id of the second view of a sequence, which completes the first pair.
     */
    private static final int SECOND_VIEW = 1;

    /**
     * Position of the id of the current view when an estimated camera is notified.
     */
    private static final int ESTIMATED_VIEW_ARGUMENT = 2;

    /**
     * Number of views of the local adjustment.
     */
    private static final int WINDOW = 5;

    /**
     * First number of accepted views at which some camera is older than the window.
     */
    private static final int FIRST_HELD_COUNT = 7;

    /**
     * Number of views that is too small to adjust intrinsic parameters per view.
     */
    private static final int FEW_VIEWS = 7;

    /**
     * Focal length, in pixels, of the sequence reconstructed with the Dual Image of Absolute Conic. The estimator of the
     * conic is not numerically reliable with the focal length of the other sequences.
     */
    private static final double DIAC_FOCAL_LENGTH = 100.0;

    /**
     * Coordinate, in pixels, of the principal point of the sequence reconstructed with the Dual Image of Absolute Conic.
     */
    private static final double DIAC_PRINCIPAL_POINT = 10.0;

    /**
     * Number of points of the sequence used to estimate the initial cameras with the Dual Absolute Quadric. All of them
     * are seen by every view, so that the initial pair shares them all.
     */
    private static final int DAQ_POINTS = 500;

    /**
     * Maximum root mean square error of the camera centres of sequences without noise.
     */
    private static final double EXACT_ERROR = 1e-3;

    /**
     * Tolerance to compare intrinsic parameters, in pixels.
     */
    private static final double INTRINSICS_TOLERANCE = 1e-6;

    /**
     * Displacement of the points made by the custom adjuster.
     */
    private static final double ADJUSTER_SHIFT = 1e-6;

    /**
     * Error reported by the custom adjuster before adjusting.
     */
    private static final double INITIAL_ERROR = 1.0;

    /**
     * Error reported by the custom adjuster after adjusting.
     */
    private static final double FINAL_ERROR = 0.5;

    /**
     * Point seen by the first six views of the default sequence.
     */
    private static final int SEEN_POINT = 0;

    /**
     * Last view that sees {@link #SEEN_POINT}.
     */
    private static final int LAST_SEEING_VIEW = 5;

    /**
     * Number of views that see each point in the sequence used to join points.
     */
    private static final int LONG_TRACK = 8;

    /**
     * Point whose track is split into two points, which are joined later. It is seen by views 0 to 7.
     */
    private static final int SPLIT_POINT = 0;

    /**
     * First point of the pair that cannot be joined, seen by views 0 to 7.
     */
    private static final int FIRST_KEPT_POINT = 3;

    /**
     * Second point of the pair that cannot be joined, seen by views 0 to 7.
     */
    private static final int SECOND_KEPT_POINT = 6;

    /**
     * Point whose match of {@link #CONFLICT_VIEW} names an unknown sample. It is seen by views 0 to 7.
     */
    private static final int UNKNOWN_POINT = 9;

    /**
     * First view of the second track of {@link #SPLIT_POINT}.
     */
    private static final int SPLIT_VIEW = 4;

    /**
     * View whose matches try to join two points having a sample in the same view, and name an unknown sample.
     */
    private static final int CONFLICT_VIEW = 5;

    /**
     * View whose matches join both tracks of {@link #SPLIT_POINT}.
     */
    private static final int JOIN_VIEW = 6;

    /**
     * View that gives a repeated sample id the first time it is requested.
     */
    private static final int REPEATED_ID_VIEW = 2;

    /**
     * Suffix of the sample ids of the second track of {@link #SPLIT_POINT}.
     */
    private static final String SECOND_TRACK_SUFFIX = "b";

    /**
     * Id of a sample that does not exist.
     */
    private static final String UNKNOWN_SAMPLE_ID = "unknown";

    /**
     * Position of the id of the view when samples are requested.
     */
    private static final int CURRENT_VIEW_ARGUMENT = 2;

    /**
     * Position of the tracked samples of the view when samples are requested.
     */
    private static final int CURRENT_SAMPLES_ARGUMENT = 4;

    /**
     * Position of the id of the view when matches are requested.
     */
    private static final int MATCHES_VIEW_ARGUMENT = 5;

    /**
     * Position of the list of matches when matches are requested.
     */
    private static final int MATCHES_ARGUMENT = 6;

    /**
     * Position of the matches when points are notified.
     */
    private static final int POINT_MATCHES_ARGUMENT = 1;

    /**
     * Seed of the sequences whose covariances are checked.
     */
    private static final long COVARIANCE_SEED = 0L;

    /**
     * Size of the covariance of a point.
     */
    private static final int POINT_COVARIANCE_SIZE = 3;

    /**
     * Size of the covariance of a camera whose intrinsic parameters are known.
     */
    private static final int POSE_COVARIANCE_SIZE = 6;

    /**
     * Size of the covariance of a camera whose intrinsic parameters are estimated.
     */
    private static final int FULL_COVARIANCE_SIZE = 11;

    /**
     * Position of the first coordinate of the centre in the covariance of a camera.
     */
    private static final int CENTRE_POSITION = 3;

    /**
     * Minimum fraction of the inlier points that must have a covariance.
     */
    private static final double MINIMUM_POINTS_WITH_COVARIANCE = 0.95;

    /**
     * An eigenvalue is negative when it is below minus this times the largest one.
     */
    private static final double NEGATIVE_EIGENVALUE_TOLERANCE = 1e-12;

    /**
     * Maximum variance along the baseline, relative to the largest eigenvalue of the centre block of the second camera.
     */
    private static final double BASELINE_VARIANCE_TOLERANCE = 1e-9;

    /**
     * Number of points whose joint covariance is requested.
     */
    private static final int JOINT_POINTS = 3;

    /**
     * Relative error allowed against the covariances stored by the final adjustment.
     */
    private static final double STORED_COVARIANCE_ERROR = 1e-2;

    /**
     * Relative error allowed between a limited and an unlimited storage.
     */
    private static final double LIMITED_ERROR = 1e-9;

    /**
     * Number of points kept in memory by a limited storage.
     */
    private static final int LIMITED_POINTS = 50;

    /**
     * Factor applied to a focal length to make the intrinsic parameters of a view differ.
     */
    private static final double FOCAL_FACTOR = 1.01;


    /**
     * After ten views all cameras and points are kept in both stratums, with consecutive view ids.
     *
     * @param method method used to estimate the initial pair of cameras.
     * @throws CameraException        if a camera cannot be decomposed.
     * @throws NotAvailableException if a camera centre is not available.
     */
    @ParameterizedTest
    @EnumSource(value = InitialCamerasEstimatorMethod.class,
            names = {"ESSENTIAL_MATRIX", "DUAL_IMAGE_OF_ABSOLUTE_CONIC"})
    void start_whenTenViews_keepsWholeReconstruction(final InitialCamerasEstimatorMethod method)
            throws CameraException, NotAvailableException {
        final var diac = method == InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC;
        final var builder = SequenceScene.builder().views(VIEWS);
        if (diac) {
            builder.intrinsics(new PinholeCameraIntrinsicParameters(DIAC_FOCAL_LENGTH, DIAC_FOCAL_LENGTH,
                    DIAC_PRINCIPAL_POINT, DIAC_PRINCIPAL_POINT, 0.0));
        }
        final var scene = builder.build();
        final var listener = listener(scene);
        final var configuration = configuration(scene).setInitialCamerasEstimatorMethod(method);
        if (diac) {
            configuration.setPrincipalPointX(DIAC_PRINCIPAL_POINT);
            configuration.setPrincipalPointY(DIAC_PRINCIPAL_POINT);
        }
        final var reconstructor = new SparseReconstructor(configuration, listener);

        reconstructor.start();

        final var expectedViewIds = IntStream.range(0, VIEWS).boxed().toList();
        final var pointIds = reconstructor.getPointIds();
        assertAll(
                () -> assertEquals(expectedViewIds,
                        reconstructor.getMetricCameras().stream().map(EstimatedCamera::getViewId).toList()),
                () -> assertEquals(expectedViewIds,
                        reconstructor.getEuclideanCameras().stream().map(EstimatedCamera::getViewId).toList()),
                () -> assertEquals(scene.getNumberOfPoints(), pointIds.size()),
                () -> assertEquals(pointIds, ids(reconstructor.getMetricPoints())),
                () -> assertEquals(pointIds, ids(reconstructor.getEuclideanPoints())));
        assertEquals(0.0, scene.centreError(reconstructor.getMetricCameras()), EXACT_ERROR);
        verify(listener).onFinish(reconstructor);
    }

    /**
     * The points notified for the first pair and for each additional view have their covariances.
     */
    @Test
    void start_whenViewsAccepted_notifiesPointsWithCovariance() {
        final var scene = SequenceScene.builder().views(VIEWS).build();
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);

        reconstructor.start();

        verify(listener, times(VIEWS - 1)).onMetricReconstructedPointsEstimated(eq(reconstructor), anyList(),
                argThat(points -> !points.isEmpty() && points.stream()
                        .allMatch(point -> !point.isInlier() || point.getCovariance() != null)));
    }

    /**
     * A point seen by six views has the same id in all of them and six samples.
     */
    @Test
    void start_whenPointSeenAgain_keepsId() {
        final var scene = SequenceScene.builder().views(VIEWS).build();
        final var listener = listener(scene);
        final var notifiedIds = new ArrayList<String>();
        doAnswer(invocation -> {
            invocation.<List<MatchedSamples>>getArgument(POINT_MATCHES_ARGUMENT).stream()
                    .filter(match -> String.valueOf(SEEN_POINT)
                            .equals(match.getSamples()[match.getSamples().length - 1].getId()))
                    .forEach(match -> notifiedIds.add(match.getReconstructedPoint().getId()));
            return null;
        }).when(listener).onMetricReconstructedPointsEstimated(any(), anyList(), anyList());
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);

        reconstructor.start();

        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        final var pointId = pointId(reconstructor, 0, SEEN_POINT);
        assertNotNull(pointId);
        for (var view = 1; view <= LAST_SEEING_VIEW; view++) {
            assertEquals(pointId, pointId(reconstructor, view, SEEN_POINT));
        }
        assertEquals(LAST_SEEING_VIEW, notifiedIds.size());
        assertEquals(Set.of(pointId), Set.copyOf(notifiedIds));
        assertEquals(LAST_SEEING_VIEW + 1, reconstructor.getPointSamples(pointId).size());
    }

    /**
     * A match that joins two points keeps the oldest one, unless both have a sample in the same view. A match naming an
     * unknown sample is ignored, and a view with a repeated sample id is rejected.
     */
    @Test
    void start_whenMatchJoinsPoints_keepsOldest() {
        final var scene = SequenceScene.builder().views(VIEWS).viewsPerPoint(LONG_TRACK).build();
        final var listener = listener(scene);
        supplySplitTrack(listener, scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);
        final var splitIds = new ArrayList<String>();
        final var keptIds = new ArrayList<String>();
        final var unknownPointIds = new ArrayList<String>();

        while (reconstructor.processOneView()) {
            final var last = reconstructor.getViewCount() - 1;
            if (last == CONFLICT_VIEW && splitIds.isEmpty()) {
                splitIds.add(pointId(reconstructor, 0, SPLIT_POINT));
                splitIds.add(reconstructor.getStorage()
                        .getSample(SPLIT_VIEW, SPLIT_POINT + SECOND_TRACK_SUFFIX).getPointId());
                keptIds.add(pointId(reconstructor, CONFLICT_VIEW, FIRST_KEPT_POINT));
                keptIds.add(pointId(reconstructor, CONFLICT_VIEW, SECOND_KEPT_POINT));
                unknownPointIds.add(pointId(reconstructor, CONFLICT_VIEW, UNKNOWN_POINT));
            }
        }

        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        verify(listener, times(1)).onSamplesRejected(eq(reconstructor), eq(REPEATED_ID_VIEW), anyList(), anyList());

        final var oldest = splitIds.getFirst();
        final var joined = splitIds.getLast();
        assertNotEquals(oldest, joined);
        assertEquals(oldest, reconstructor.getStorage()
                .getSample(SPLIT_VIEW, SPLIT_POINT + SECOND_TRACK_SUFFIX).getPointId());
        assertEquals(IntStream.range(0, LONG_TRACK).boxed().toList(),
                reconstructor.getPointSamples(oldest).stream().map(Sample2D::getViewId).toList());
        assertNull(reconstructor.getStorage().getPoints(List.of(joined)).getFirst());

        assertNotEquals(keptIds.getFirst(), keptIds.getLast());
        assertEquals(LONG_TRACK, reconstructor.getPointSamples(keptIds.getFirst()).size());
        assertEquals(LONG_TRACK, reconstructor.getPointSamples(keptIds.getLast()).size());
        assertEquals(keptIds.getFirst(), pointId(reconstructor, 0, FIRST_KEPT_POINT));
        assertEquals(keptIds.getLast(), pointId(reconstructor, 0, SECOND_KEPT_POINT));

        assertNull(unknownPointIds.getFirst());
    }

    /**
     * The id of a point that was joined into another one gives that other point and its samples.
     */
    @Test
    void getPointSamples_whenPointWasJoined_givesRemainingPoint() {
        final var scene = SequenceScene.builder().views(VIEWS).viewsPerPoint(LONG_TRACK).build();
        final var listener = listener(scene);
        supplySplitTrack(listener, scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);
        final var splitIds = new ArrayList<String>();

        while (reconstructor.processOneView()) {
            if (reconstructor.getViewCount() - 1 == CONFLICT_VIEW && splitIds.isEmpty()) {
                splitIds.add(pointId(reconstructor, 0, SPLIT_POINT));
                splitIds.add(reconstructor.getStorage()
                        .getSample(SPLIT_VIEW, SPLIT_POINT + SECOND_TRACK_SUFFIX).getPointId());
            }
        }

        final var oldest = splitIds.getFirst();
        final var joined = splitIds.getLast();
        assertNotEquals(oldest, joined);
        assertEquals(oldest, reconstructor.getMetricPoints(List.of(joined)).getFirst().getId());
        assertEquals(oldest, reconstructor.getEuclideanPoints(List.of(joined)).getFirst().getId());
        assertEquals(LONG_TRACK, reconstructor.getPointSamples(joined).size());
    }

    /**
     * After a final adjustment that keeps covariances, the diagonal blocks of the joint covariance are those of the
     * points.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenFinallyAdjusted_matchesPointCovariances() throws Exception {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var reconstructor = new SparseReconstructor(
                configuration(scene).setFinalAdjustmentEnabled(true), listener(scene));
        reconstructor.getBundleAdjuster().getConfiguration().setCovariancesKept(true);
        reconstructor.start();
        final var ids = jointIds(reconstructor);

        final var covariance = reconstructor.getPointsJointCovariance(ids);

        final var points = reconstructor.getMetricPoints(ids);
        for (var i = 0; i < ids.size(); i++) {
            final var start = POINT_COVARIANCE_SIZE * i;
            final var end = start + POINT_COVARIANCE_SIZE - 1;
            assertMatrixEquals(points.get(i).getCovariance(), covariance.getSubmatrix(start, start, end, end),
                    STORED_COVARIANCE_ERROR);
        }
    }

    /**
     * The joint covariance of the points of a cancelled reconstruction can be obtained.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenCancelled_returnsCovariance() throws Exception {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);
        doAnswer(invocation -> {
            if (reconstructor.getViewCount() >= COUNTED_VIEWS) {
                reconstructor.cancel();
            }
            return null;
        }).when(listener).onSamplesAccepted(any(), anyInt(), any(), any());
        reconstructor.start();
        verify(listener).onCancel(reconstructor);
        final var ids = jointIds(reconstructor);

        final var covariance = reconstructor.getPointsJointCovariance(ids);

        assertEquals(POINT_COVARIANCE_SIZE * ids.size(), covariance.getRows());
    }

    /**
     * The joint covariance of the points of a failed reconstruction can be obtained.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenFailed_returnsCovariance() throws Exception {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);
        doAnswer(invocation -> {
            if (reconstructor.getViewCount() >= COUNTED_VIEWS) {
                throw new IllegalStateException();
            }
            return null;
        }).when(listener).onSamplesAccepted(any(), anyInt(), any(), any());
        reconstructor.start();
        verify(listener).onFail(reconstructor);
        final var ids = jointIds(reconstructor);

        final var covariance = reconstructor.getPointsJointCovariance(ids);

        assertEquals(POINT_COVARIANCE_SIZE * ids.size(), covariance.getRows());
    }

    /**
     * The id of a point that was joined into another one gives the covariance of that other point.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenPointWasJoined_givesRemainingPoint() throws Exception {
        final var scene = SequenceScene.builder().views(VIEWS).viewsPerPoint(LONG_TRACK).build();
        final var listener = listener(scene);
        supplySplitTrack(listener, scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);
        final var splitIds = new ArrayList<String>();
        while (reconstructor.processOneView()) {
            if (reconstructor.getViewCount() - 1 == CONFLICT_VIEW && splitIds.isEmpty()) {
                splitIds.add(pointId(reconstructor, 0, SPLIT_POINT));
                splitIds.add(reconstructor.getStorage()
                        .getSample(SPLIT_VIEW, SPLIT_POINT + SECOND_TRACK_SUFFIX).getPointId());
            }
        }

        final var joined = reconstructor.getPointsJointCovariance(List.of(splitIds.getLast()));

        assertEquals(reconstructor.getPointsJointCovariance(List.of(splitIds.getFirst())), joined);
    }

    /**
     * A repeated id repeats its covariance.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenIdRepeated_repeatsCovariance() throws Exception {
        final var reconstructor = finished();
        final var id = jointIds(reconstructor).getFirst();

        final var covariance = reconstructor.getPointsJointCovariance(List.of(id, id));

        final var last = 2 * POINT_COVARIANCE_SIZE - 1;
        assertEquals(covariance.getSubmatrix(0, 0, POINT_COVARIANCE_SIZE - 1, POINT_COVARIANCE_SIZE - 1),
                covariance.getSubmatrix(0, POINT_COVARIANCE_SIZE, POINT_COVARIANCE_SIZE - 1, last));
        assertEquals(covariance.getSubmatrix(0, 0, POINT_COVARIANCE_SIZE - 1, POINT_COVARIANCE_SIZE - 1),
                covariance.getSubmatrix(POINT_COVARIANCE_SIZE, POINT_COVARIANCE_SIZE, last, last));
    }

    /**
     * At least one id is required.
     */
    @Test
    void getPointsJointCovariance_whenNoIds_throwsIllegalArgumentException() {
        final var reconstructor = finished();
        final var ids = List.<String>of();

        assertThrows(IllegalArgumentException.class, () -> reconstructor.getPointsJointCovariance(ids));
    }

    /**
     * The list of ids and the ids are required.
     */
    @Test
    void getPointsJointCovariance_whenNull_throwsNullPointerException() {
        final var reconstructor = finished();
        final var ids = Arrays.asList(jointIds(reconstructor).getFirst(), null);

        assertThrows(NullPointerException.class, () -> reconstructor.getPointsJointCovariance(null));
        assertThrows(NullPointerException.class, () -> reconstructor.getPointsJointCovariance(ids));
    }

    /**
     * An outlier point has no covariance.
     */
    @Test
    void getPointsJointCovariance_whenOutlier_throwsNotAvailableException() {
        final var reconstructor = finished();
        final var ids = jointIds(reconstructor);
        final var point = reconstructor.getMetricPoints(ids).getFirst();
        point.setInlier(false);
        reconstructor.getStorage().putPoints(List.of(point));

        assertThrows(NotAvailableException.class, () -> reconstructor.getPointsJointCovariance(ids));
    }

    /**
     * With shared intrinsic parameters, views keep their own different ones.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenSharedIntrinsics_keepsThoseOfViews() throws Exception {
        final var reconstructor = finished();
        final var camera = reconstructor.getMetricCamera(SECOND_VIEW);
        camera.getCamera().decompose();
        final var intrinsics = new PinholeCameraIntrinsicParameters(camera.getCamera().getIntrinsicParameters());
        intrinsics.setHorizontalFocalLength(FOCAL_FACTOR * intrinsics.getHorizontalFocalLength());
        camera.getCamera().setIntrinsicParameters(intrinsics);
        reconstructor.getStorage().putCamera(camera);
        final var before = reconstructor.getMetricCameras().stream()
                .map(estimated -> new Matrix(estimated.getCamera().getInternalMatrix())).toList();
        reconstructor.getBundleAdjuster().getConfiguration()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED);
        final var ids = jointIds(reconstructor);

        final var covariance = reconstructor.getPointsJointCovariance(ids);

        assertEquals(POINT_COVARIANCE_SIZE * ids.size(), covariance.getRows());
        assertEquals(before, reconstructor.getMetricCameras().stream()
                .map(estimated -> estimated.getCamera().getInternalMatrix()).toList());
    }

    /**
     * A storage limiting the data that it keeps in memory gives the same covariance as an unlimited one.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenLimitedStorage_returnsSameCovariance() throws Exception {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var storage = spy(new InMemoryReconstructionStorage());
        final var reconstructor = new SparseReconstructor(
                configuration(scene), listener(scene), storage, new InMemoryBundleAdjuster());
        reconstructor.start();
        final var ids = jointIds(reconstructor);
        final var expected = reconstructor.getPointsJointCovariance(ids);
        doReturn(LIMITED_POINTS).when(storage).getMaxPointsInMemory();

        final var covariance = reconstructor.getPointsJointCovariance(ids);

        assertMatrixEquals(expected, covariance, LIMITED_ERROR);
        verify(storage, atLeastOnce()).getPoints(argThat(block -> block.size() == LIMITED_POINTS));
    }

    /**
     * Views held and points requested by the configuration of the adjuster are ignored, and kept.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenAdjusterConfiguredWithRequest_ignoresIt() throws Exception {
        final var reconstructor = finished();
        final var ids = jointIds(reconstructor);
        final var expected = reconstructor.getPointsJointCovariance(ids);
        final var configuration = reconstructor.getBundleAdjuster().getConfiguration()
                .setHeldViewIds(Set.of(SECOND_VIEW, VIEWS - 1))
                .setJointCovariancePointIds(List.of("unknown"));

        final var covariance = reconstructor.getPointsJointCovariance(ids);

        assertEquals(expected, covariance);
        assertEquals(Set.of(SECOND_VIEW, VIEWS - 1), configuration.getHeldViewIds());
        assertEquals(List.of("unknown"), configuration.getJointCovariancePointIds());
    }

    /**
     * A storage and an adjuster of the caller receive the data of the reconstruction and are used by it, and the storage
     * is empty after a reset.
     */
    @Test
    void start_whenCustomStorageAndAdjuster_usesThem() {
        final var scene = SequenceScene.builder().views(VIEWS).build();
        final var listener = listener(scene);
        final var storage = CopyingStorage.create();
        final var adjuster = new ShiftingBundleAdjuster();
        final var configuration = configuration(scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true);
        final var reconstructor = new SparseReconstructor(configuration, listener, storage, adjuster);

        reconstructor.start();

        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        assertEquals(VIEWS, storage.getViewIds().size());
        assertEquals(storage.getPointIds(), reconstructor.getPointIds());
        assertEquals(scene.getNumberOfPoints(), storage.getPointIds().size());
        verify(storage, atLeastOnce()).putCamera(any());
        verify(storage, atLeastOnce()).putPoints(anyList());
        verify(storage, atLeastOnce()).putSamples(anyList());

        // local adjustments from the second view on, and the final one
        assertEquals(VIEWS, adjuster.inputViews.size());
        assertEquals(VIEWS, adjuster.inputViews.getLast());
        assertEquals(scene.getNumberOfPoints(), adjuster.lastPoints.size());
        final var stored = storage.getPoints(storage.getPointIds());
        for (var i = 0; i < stored.size(); i++) {
            assertEquals(0.0, stored.get(i).getPoint().distanceTo(adjuster.lastPoints.get(i).getPoint()),
                    0.0);
        }
        verify(listener).onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());

        reconstructor.reset();

        assertTrue(storage.getViewIds().isEmpty());
        assertTrue(storage.getPointIds().isEmpty());
        assertTrue(storage.getViewSamples(0).isEmpty());
    }

    /**
     * With enough views per point, displaced samples are marked as outliers and the others are not, in most of the
     * sequences of twenty seeds, when the local adjustment is enabled.
     */
    @Test
    void start_whenOutliers_marksThem() {
        final var marked = LongStream.range(0, OUTLIER_SEEDS)
                .filter(seed -> marksOutliers(seed, OUTLIER_POINTS, true))
                .count();

        assertTrue(marked >= MINIMUM_MARKED_SEQUENCES, "sequences marked as required: " + marked);
    }

    /**
     * The marks of {@link #start_whenOutliers_marksThem()} are also obtained without any adjustment. Sequences have 1000
     * points, 200 of them seen by the first pair of views, since with the 40 points of the first pair of the other
     * sequences even the best relative pose that can be fitted to them is some degrees off, and that error marks correct
     * samples of later views.
     */
    @Test
    void start_whenOutliersAndNoAdjustment_marksThem() {
        final var marked = LongStream.range(0, OUTLIER_SEEDS)
                .filter(seed -> marksOutliers(seed, UNADJUSTED_OUTLIER_POINTS, false))
                .count();

        assertTrue(marked >= MINIMUM_MARKED_SEQUENCES, "sequences marked as required: " + marked);
    }

    /**
     * With 0.5 pixels of noise, the median reprojection error of the points of the first pair is below 1 pixel in most
     * of the sequences of twenty seeds.
     */
    @Test
    void start_whenNoise_estimatesAccurateFirstPair() {
        final var accurate = LongStream.range(0, FIRST_PAIR_SEEDS)
                .filter(seed -> firstPairMedianError(seed) < ACCURATE_ERROR)
                .count();

        assertTrue(accurate >= MINIMUM_ACCURATE_SEQUENCES, "sequences with an accurate first pair: " + accurate);
    }

    /**
     * Without adjustments all views are accepted, and each sample of the first pair is an inlier only when its
     * reprojection error is within the threshold.
     */
    @Test
    void start_whenNoAdjustment_marksFirstPair() {
        final var scene = SequenceScene.builder()
                .views(VIEWS)
                .noise(NOISE)
                .displacedFraction(DISPLACED_FRACTION)
                .displacement(DISPLACEMENT)
                .build();
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);
        final var marks = new ArrayList<Boolean>();
        final var expectedMarks = new ArrayList<Boolean>();
        onFirstPair(listener, () -> forEachFirstPairSample(reconstructor, (sample, error) -> {
            marks.add(sample.isInlier());
            expectedMarks.add(error <= THRESHOLD);
        }));

        reconstructor.start();

        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        assertEquals(Set.of(true, false), Set.copyOf(expectedMarks));
        assertEquals(expectedMarks, marks);
    }

    /**
     * Over twenty sequences, the median error of the camera centres is lower with the final adjustment, and with the
     * local one, than without any adjustment.
     */
    @Test
    void start_whenAdjusted_reducesDrift() {
        final var withoutAdjustment = new double[DRIFT_SEEDS];
        final var withLocal = new double[DRIFT_SEEDS];
        final var withFinal = new double[DRIFT_SEEDS];

        for (var seed = 0; seed < DRIFT_SEEDS; seed++) {
            final var scene = SequenceScene.builder().views(DRIFT_VIEWS).noise(NOISE).seed(seed).build();
            withoutAdjustment[seed] = driftError(scene, false, false);
            withLocal[seed] = driftError(scene, true, false);
            withFinal[seed] = driftError(scene, false, true);
        }

        final var reference = median(withoutAdjustment);
        final var local = median(withLocal);
        final var full = median(withFinal);
        assertTrue(full < reference, "final " + full + ", none " + reference);
        assertTrue(local < reference, "local " + local + ", none " + reference);
    }

    /**
     * Without adjustments the adjuster is not called. With the local one, older cameras and intrinsic parameters do not
     * change, and the listener is told the views of the window. A window of one view is rejected.
     *
     * @throws CameraException        if a camera cannot be decomposed.
     * @throws NotAvailableException if intrinsic parameters are not available.
     * @throws LockedException        if the adjuster is locked.
     * @throws ReconstructionException if the adjuster fails.
     */
    @Test
    void start_whenLocalAdjustment_keepsOlderCameras()
            throws CameraException, NotAvailableException, LockedException,
            ReconstructionException {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();

        final var unused = mock(BundleAdjuster.class);
        final var disabled = new SparseReconstructor(configuration(scene), listener(scene),
                new InMemoryReconstructionStorage(), unused);
        disabled.start();
        assertEquals(VIEWS, disabled.getMetricCameras().size());
        verify(unused, never()).adjust(any());

        final var listener = listener(scene);
        final var configuration = configuration(scene)
                .setLocalAdjustmentEnabled(true)
                .setLocalAdjustmentViews(WINDOW)
                .setFinalAdjustmentEnabled(true);
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED));
        final var reconstructor = new SparseReconstructor(configuration, listener,
                new InMemoryReconstructionStorage(), adjuster);

        var previous = Map.<Integer, Matrix>of();
        var checkedCounts = 0;
        while (reconstructor.processOneView()) {
            final var count = reconstructor.getViewCount();
            final var current = cameraMatrices(reconstructor);
            if (count >= FIRST_HELD_COUNT) {
                for (var viewId = 0; viewId < count - WINDOW; viewId++) {
                    assertEquals(previous.get(viewId), current.get(viewId), "view " + viewId + " of " + count);
                }
                final var window = IntStream.range(count - WINDOW, count).boxed().toList();
                verify(listener).onReconstructionAdjusted(eq(reconstructor), eq(false), eq(window), anyList());
                checkedCounts++;
            }
            for (final var camera : reconstructor.getMetricCameras()) {
                assertIntrinsics(scene.getIntrinsics(), camera);
            }
            previous = current;
        }

        assertEquals(VIEWS - FIRST_HELD_COUNT + 1, checkedCounts);
        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        verify(listener).onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());
        final var adjusted = intrinsics(reconstructor.getMetricCameras().getFirst());
        assertNotEquals(scene.getIntrinsics().getHorizontalFocalLength(), adjusted.getHorizontalFocalLength(),
                INTRINSICS_TOLERANCE);
        final var invalid = new SparseReconstructorConfiguration();
        assertThrows(IllegalArgumentException.class, () -> invalid.setLocalAdjustmentViews(1));
    }

    /**
     * An adjuster that fails leaves the reconstruction as it was and the process finishes, while a storage that fails
     * during the adjustment makes the process fail once.
     *
     * @throws LockedException         if the adjuster is locked.
     * @throws ReconstructionException if the adjuster fails.
     */
    @Test
    void start_whenAdjusterFails_continues() throws LockedException, ReconstructionException {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var unadjusted = new SparseReconstructor(configuration(scene), listener(scene));
        unadjusted.start();
        assertEquals(VIEWS, unadjusted.getMetricCameras().size());

        final var failingAdjuster = adjusterMock(input -> {
            throw new IllegalStateException();
        });
        final var listener = listener(scene);
        final var configuration = configuration(scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true);
        final var reconstructor = new SparseReconstructor(configuration, listener,
                new InMemoryReconstructionStorage(), failingAdjuster);

        reconstructor.start();

        verify(failingAdjuster, atLeastOnce()).adjust(any());
        verify(listener).onFinish(reconstructor);
        verify(listener, never()).onFail(any());
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
        assertEquals(cameraMatrices(unadjusted), cameraMatrices(reconstructor));
        assertEquals(pointCoordinates(unadjusted), pointCoordinates(reconstructor));

        final var storage = CopyingStorage.create();
        final var adjuster = adjusterMock(input -> doAnswer(invocation -> {
            throw new IllegalStateException();
        }).when(storage).getPoints(anyList()));
        final var failedListener = listener(scene);
        final var failed = new SparseReconstructor(configuration(scene).setFinalAdjustmentEnabled(true),
                failedListener, storage, adjuster);

        failed.start();

        verify(adjuster).adjust(any());
        verify(failedListener, times(1)).onFail(failed);
        verify(failedListener, never()).onFinish(any());
    }

    /**
     * An adjuster that fails is notified to the listener for the local and for the final adjustment.
     *
     * @throws LockedException         never thrown.
     * @throws ReconstructionException never thrown.
     */
    @Test
    void start_whenAdjusterFails_notifiesFailedAdjustments() throws LockedException, ReconstructionException {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var failingAdjuster = adjusterMock(input -> {
            throw new IllegalStateException();
        });
        final var listener = listener(scene);
        final var configuration = configuration(scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true);
        final var reconstructor = new SparseReconstructor(configuration, listener,
                new InMemoryReconstructionStorage(), failingAdjuster);

        reconstructor.start();

        verify(listener, atLeastOnce()).onReconstructionAdjustmentFailed(reconstructor, false);
        verify(listener).onReconstructionAdjustmentFailed(reconstructor, true);
        verify(listener).onFinish(reconstructor);
    }

    /**
     * Cancelling while the final adjustment runs ends the process as cancelled.
     */
    @Test
    void cancel_whenAdjusting_stops() {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var listener = listener(scene);
        final var adjusterListener = mock(BundleAdjusterListener.class);
        final var adjuster = new InMemoryBundleAdjuster(adjusterListener);
        final var reconstructor = new SparseReconstructor(configuration(scene).setFinalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);
        doAnswer(invocation -> {
            reconstructor.cancel();
            return null;
        }).when(adjusterListener).onAdjustStart(adjuster);

        reconstructor.start();

        verify(adjusterListener).onAdjustStart(adjuster);
        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        verify(listener).onCancel(reconstructor);
        verify(listener, never()).onFinish(any());
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
    }

    /**
     * Local and final adjustments together leave a lower error than no adjustment.
     */
    @Test
    void start_whenBothAdjustments_reducesError() {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var unadjusted = new SparseReconstructor(configuration(scene), listener(scene));
        unadjusted.start();
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true), listener);

        reconstructor.start();

        assertEquals(VIEWS, unadjusted.getMetricCameras().size());
        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        verify(listener, atLeastOnce())
                .onReconstructionAdjusted(eq(reconstructor), eq(false), anyList(), anyList());
        verify(listener).onFinish(reconstructor);
        assertTrue(scene.centreError(reconstructor.getMetricCameras())
                < scene.centreError(unadjusted.getMetricCameras()));
    }

    /**
     * The final adjustment refines the intrinsic parameters as configured in the adjuster, either the same ones for all
     * cameras or different ones for each of them.
     *
     * @param mode how intrinsic parameters are refined.
     * @throws CameraException        if a camera cannot be decomposed.
     * @throws NotAvailableException if intrinsic parameters are not available.
     */
    @ParameterizedTest
    @EnumSource(value = BundleAdjusterIntrinsicsMode.class, names = {"SHARED", "PER_VIEW"})
    void start_whenFinalAdjustmentRefinesIntrinsics_changesThem(final BundleAdjusterIntrinsicsMode mode)
            throws CameraException, NotAvailableException {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make().setIntrinsicsMode(mode));
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true), listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        assertEquals(VIEWS, reconstructor.getMetricCameras().size());
        verify(listener).onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());
        final var cameras = reconstructor.getMetricCameras();
        final var first = intrinsics(cameras.getFirst()).getHorizontalFocalLength();
        final var last = intrinsics(cameras.getLast()).getHorizontalFocalLength();
        assertNotEquals(scene.getIntrinsics().getHorizontalFocalLength(), first, INTRINSICS_TOLERANCE);
        assertEquals(mode == BundleAdjusterIntrinsicsMode.SHARED, Math.abs(first - last) < INTRINSICS_TOLERANCE);
    }

    /**
     * Intrinsic parameters per view cannot be adjusted with few views, in which case the process finishes with the
     * reconstruction as it was.
     */
    @Test
    void start_whenPerViewIntrinsicsAndFewViews_finishesUnadjusted() {
        final var scene = SequenceScene.builder().views(FEW_VIEWS).noise(NOISE).build();
        final var unadjusted = new SparseReconstructor(configuration(scene), listener(scene));
        unadjusted.start();
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW));
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene).setFinalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        assertEquals(FEW_VIEWS, reconstructor.getMetricCameras().size());
        verify(listener).onFinish(reconstructor);
        verify(listener, never()).onReconstructionAdjusted(any(), anyBoolean(), anyList(), anyList());
        assertEquals(cameraMatrices(unadjusted), cameraMatrices(reconstructor));
    }

    /**
     * Without adjustments and with known intrinsic parameters, inlier points and all cameras but the reference one have
     * a symmetric covariance without negative eigenvalues, and the second camera has no uncertainty along the baseline.
     *
     * @throws AlgebraException      if a matrix cannot be decomposed.
     * @throws CameraException       if a camera cannot be decomposed.
     * @throws NotAvailableException if a camera centre is not available.
     */
    @Test
    void start_whenNoAdjustment_camerasAndPointsHaveCovariance()
            throws AlgebraException, CameraException, NotAvailableException {
        final var scene = covarianceScene();
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(configuration(scene), listener);

        reconstructor.start();

        final var cameras = reconstructor.getMetricCameras();
        assertEquals(VIEWS, cameras.size());
        assertNull(cameras.getFirst().getCovariance());
        for (final var camera : cameras.subList(SECOND_VIEW, VIEWS)) {
            assertCovariance(camera.getCovariance(), POSE_COVARIANCE_SIZE);
        }

        final var inliers = reconstructor.getMetricPoints().stream().filter(ReconstructedPoint3D::isInlier).toList();
        final var covariances = inliers.stream()
                .map(ReconstructedPoint3D::getCovariance)
                .filter(Objects::nonNull)
                .toList();
        assertTrue(covariances.size() >= MINIMUM_POINTS_WITH_COVARIANCE * inliers.size(),
                covariances.size() + " of " + inliers.size());
        for (final var covariance : covariances) {
            assertCovariance(covariance, POINT_COVARIANCE_SIZE);
        }

        final var centreBlock = cameras.get(SECOND_VIEW).getCovariance().getSubmatrix(
                CENTRE_POSITION, CENTRE_POSITION,
                CENTRE_POSITION + POINT_COVARIANCE_SIZE - 1, CENTRE_POSITION + POINT_COVARIANCE_SIZE - 1);
        final var first = centre(cameras.getFirst());
        final var second = centre(cameras.get(SECOND_VIEW));
        final var baseline = Matrix.newFromArray(new double[]{
                second.getInhomX() - first.getInhomX(),
                second.getInhomY() - first.getInhomY(),
                second.getInhomZ() - first.getInhomZ()});
        final var direction = baseline.multiplyByScalarAndReturnNew(1.0 / Utils.normF(baseline));
        final var variance = direction.transposeAndReturnNew()
                .multiplyAndReturnNew(centreBlock)
                .multiplyAndReturnNew(direction)
                .getElementAtIndex(0);
        assertEquals(0.0, variance, BASELINE_VARIANCE_TOLERANCE * Utils.norm2(centreBlock));
    }

    /**
     * With the methods that estimate intrinsic parameters, both cameras of the first pair have a covariance that
     * includes them, and the pose of the reference one has no uncertainty.
     *
     * <p>The Dual Absolute Quadric uses its own sequence, where the 500 points are seen by all views. From only two
     * views it does not always give cameras that have the points in front of them, even with exact samples, and with
     * noise it can largely underestimate the focal length. With the sequence of the other methods every point of the
     * initial pair is behind its cameras, so no camera has a covariance. With this one the focal lengths are within
     * 11 % of the true value.
     *
     * <p>The Dual Image of Absolute Conic uses its own intrinsic parameters, with a focal length of 100 pixels and the
     * principal point at (10, 10), because its estimator is not numerically reliable with the focal length of the other
     * sequences. With every method all the views of the sequence are reconstructed.
     *
     * @param method method used to estimate the initial pair of cameras.
     * @throws AlgebraException if a matrix cannot be decomposed.
     */
    @ParameterizedTest
    @EnumSource(value = InitialCamerasEstimatorMethod.class,
            names = {"DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX", "DUAL_ABSOLUTE_QUADRIC",
                    "DUAL_IMAGE_OF_ABSOLUTE_CONIC"})
    void start_whenIntrinsicsEstimated_firstPairHasIntrinsicsCovariance(final InitialCamerasEstimatorMethod method)
            throws AlgebraException {
        final var diac = method == InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC;
        final var builder = SequenceScene.builder().views(VIEWS).noise(NOISE).seed(COVARIANCE_SEED);
        if (diac) {
            builder.intrinsics(new PinholeCameraIntrinsicParameters(DIAC_FOCAL_LENGTH, DIAC_FOCAL_LENGTH,
                    DIAC_PRINCIPAL_POINT, DIAC_PRINCIPAL_POINT, 0.0));
        }
        if (method == InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC) {
            builder.points(DAQ_POINTS).viewsPerPoint(VIEWS);
        }
        final var scene = builder.build();
        final var configuration = configuration(scene).setInitialCamerasEstimatorMethod(method);
        if (diac) {
            configuration.setPrincipalPointX(DIAC_PRINCIPAL_POINT);
            configuration.setPrincipalPointY(DIAC_PRINCIPAL_POINT);
        }
        final var reconstructor = new SparseReconstructor(configuration, listener(scene));

        reconstructor.start();

        final var cameras = reconstructor.getMetricCameras();
        assertEquals(VIEWS, cameras.size());
        final var reference = cameras.getFirst().getCovariance();
        assertCovariance(reference, FULL_COVARIANCE_SIZE);
        assertCovariance(cameras.get(SECOND_VIEW).getCovariance(), FULL_COVARIANCE_SIZE);
        for (var i = 0; i < POSE_COVARIANCE_SIZE; i++) {
            for (var j = 0; j < POSE_COVARIANCE_SIZE; j++) {
                assertEquals(0.0, reference.getElementAt(i, j), 0.0);
            }
        }
    }

    /**
     * With the final adjustment keeping covariances, the cameras and points that are adjusted have the covariances given
     * by the adjuster.
     *
     * @throws LockedException         if the adjuster is locked.
     * @throws ReconstructionException if the adjuster fails.
     */
    @Test
    void start_whenAdjusted_keepsCovariancesOfAdjuster() throws LockedException, ReconstructionException {
        final var scene = covarianceScene();
        final var listener = listener(scene);
        final var adjuster = spy(new InMemoryBundleAdjuster(
                BundleAdjusterConfiguration.make().setCovariancesKept(true)));
        final var results = new ArrayList<BundleAdjusterResult>();
        doAnswer(invocation -> {
            final var result = (BundleAdjusterResult) invocation.callRealMethod();
            results.add(result);
            return result;
        }).when(adjuster).adjust(any());
        final var reconstructor = new SparseReconstructor(configuration(scene).setFinalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        verify(listener).onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());
        assertEquals(1, results.size());
        final var cameras = reconstructor.getMetricCameras();
        final var adjustedCameras = results.getFirst().getCameras();
        assertEquals(VIEWS, cameras.size());
        assertEquals(VIEWS, adjustedCameras.size());
        for (var i = 0; i < VIEWS; i++) {
            assertEquals(adjustedCameras.get(i).getCovariance(), cameras.get(i).getCovariance(), "view " + i);
        }
        assertTrue(cameras.stream().skip(SECOND_VIEW).allMatch(camera -> camera.getCovariance() != null));

        final var points = new LinkedHashMap<String, ReconstructedPoint3D>();
        reconstructor.getMetricPoints().forEach(point -> points.put(point.getId(), point));
        var compared = 0;
        for (final var adjusted : results.getFirst().getPoints()) {
            final var point = points.get(adjusted.getId());
            // points marked as outliers after the adjustment lose their covariance
            if (point.isInlier()) {
                assertNotNull(adjusted.getCovariance(), "point " + adjusted.getId());
                assertEquals(adjusted.getCovariance(), point.getCovariance(), "point " + adjusted.getId());
                compared++;
            }
        }
        assertTrue(compared >= MINIMUM_POINTS_WITH_COVARIANCE * scene.getNumberOfPoints(), "compared " + compared);
    }

    /**
     * With the final adjustment not keeping covariances, every camera and point that it changes gets a new covariance.
     *
     * @throws LockedException         if the adjuster is locked.
     * @throws ReconstructionException if the adjuster fails.
     */
    @Test
    void start_whenAdjustedWithoutCovariances_recomputesThem() throws LockedException, ReconstructionException {
        final var scene = covarianceScene();
        final var listener = listener(scene);
        final var adjuster = spy(new InMemoryBundleAdjuster(
                BundleAdjusterConfiguration.make().setCovariancesKept(false)));
        final var reconstructor = new SparseReconstructor(configuration(scene).setFinalAdjustmentEnabled(true),
                listener, new InMemoryReconstructionStorage(), adjuster);
        final var previousCameras = new ArrayList<EstimatedCamera>();
        final var previousPoints = new ArrayList<ReconstructedPoint3D>();
        doAnswer(invocation -> {
            previousCameras.addAll(reconstructor.getMetricCameras());
            previousPoints.addAll(reconstructor.getMetricPoints());
            return invocation.callRealMethod();
        }).when(adjuster).adjust(any());

        reconstructor.start();

        verify(listener).onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());
        final var cameras = reconstructor.getMetricCameras();
        assertEquals(VIEWS, previousCameras.size());
        var changedCameras = 0;
        for (var i = 0; i < VIEWS; i++) {
            final var previous = previousCameras.get(i);
            final var camera = cameras.get(i);
            if (!previous.getCamera().getInternalMatrix().equals(camera.getCamera().getInternalMatrix())) {
                assertNotNull(camera.getCovariance(), "view " + i);
                assertNotEquals(previous.getCovariance(), camera.getCovariance(), "view " + i);
                changedCameras++;
            }
        }
        assertTrue(changedCameras > 0);

        final var points = reconstructor.getMetricPoints();
        assertEquals(previousPoints.size(), points.size());
        var changedPoints = 0;
        for (var i = 0; i < points.size(); i++) {
            final var previous = previousPoints.get(i);
            final var point = points.get(i);
            assertEquals(previous.getId(), point.getId());
            // points marked as outliers have no covariance
            if (point.isInlier() && !previous.getPoint().equals(point.getPoint())) {
                assertNotNull(point.getCovariance(), "point " + point.getId());
                assertNotEquals(previous.getCovariance(), point.getCovariance(), "point " + point.getId());
                changedPoints++;
            }
        }
        assertTrue(changedPoints > 0);
    }

    /**
     * Disabling a covariance setting leaves cameras and points identical, removes the covariances of that kind and keeps
     * the remaining ones.
     *
     * @param setting    disabled setting.
     * @param adjustment final adjustment of the reconstruction.
     */
    @ParameterizedTest
    @CsvSource({
            "POINTS, NONE", "POINTS, WITH_COVARIANCES", "POINTS, WITHOUT_COVARIANCES",
            "INITIAL_CAMERAS, NONE", "INITIAL_CAMERAS, WITH_COVARIANCES", "INITIAL_CAMERAS, WITHOUT_COVARIANCES",
            "ADDITIONAL_CAMERAS, NONE", "ADDITIONAL_CAMERAS, WITH_COVARIANCES",
            "ADDITIONAL_CAMERAS, WITHOUT_COVARIANCES"})
    void start_whenCovarianceSettingDisabled_hasNoCovariancesOfThatKind(
            final CovarianceSetting setting, final FinalAdjustment adjustment) {
        final var scene = covarianceScene();
        final var expected = reconstruct(scene, configuration(scene), adjustment);
        final var configuration = configuration(scene);
        setting.disable(configuration);

        final var actual = reconstruct(scene, configuration, adjustment);

        final var expectedCameras = expected.getMetricCameras();
        final var cameras = actual.getMetricCameras();
        assertEquals(VIEWS, expectedCameras.size());
        assertEquals(VIEWS, cameras.size());
        assertEquals(cameraMatrices(expected), cameraMatrices(actual));
        for (var i = 0; i < VIEWS; i++) {
            final var kind = i <= SECOND_VIEW
                    ? CovarianceSetting.INITIAL_CAMERAS : CovarianceSetting.ADDITIONAL_CAMERAS;
            final var kept = expectedCameras.get(i).getCovariance();
            assertEquals(setting == kind ? null : kept, cameras.get(i).getCovariance(), "view " + i);
        }
        // the reference camera can have no covariance, but the remaining ones must have it to be compared
        assertTrue(expectedCameras.stream().skip(SECOND_VIEW).allMatch(camera -> camera.getCovariance() != null));

        final var expectedPoints = expected.getMetricPoints();
        final var points = actual.getMetricPoints();
        assertEquals(expectedPoints.size(), points.size());
        assertEquals(pointCoordinates(expected), pointCoordinates(actual));
        for (var i = 0; i < points.size(); i++) {
            final var expectedPoint = expectedPoints.get(i);
            final var point = points.get(i);
            assertEquals(expectedPoint.getId(), point.getId());
            assertEquals(expectedPoint.isInlier(), point.isInlier());
            assertEquals(setting == CovarianceSetting.POINTS ? null : expectedPoint.getCovariance(),
                    point.getCovariance(), "point " + point.getId());
        }
        assertTrue(expectedPoints.stream().anyMatch(point -> point.getCovariance() != null));
    }

    /**
     * Creates the sequence whose covariances are checked.
     *
     * @return a sequence of views with noise.
     */
    private static SequenceScene covarianceScene() {
        return SequenceScene.builder().views(VIEWS).noise(NOISE).seed(COVARIANCE_SEED).build();
    }

    /**
     * Reconstructs a scene with a final adjustment, if any.
     *
     * @param scene         scene to be reconstructed.
     * @param configuration configuration of the re-constructor, which is modified.
     * @param adjustment    final adjustment of the reconstruction.
     * @return the re-constructor after finishing.
     */
    private static SparseReconstructor reconstruct(
            final SequenceScene scene, final SparseReconstructorConfiguration configuration,
            final FinalAdjustment adjustment) {
        final var listener = listener(scene);
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make()
                .setCovariancesKept(adjustment == FinalAdjustment.WITH_COVARIANCES));
        final var reconstructor = new SparseReconstructor(
                configuration.setFinalAdjustmentEnabled(adjustment != FinalAdjustment.NONE), listener,
                new InMemoryReconstructionStorage(), adjuster);

        reconstructor.start();

        verify(listener, times(adjustment == FinalAdjustment.NONE ? 0 : 1))
                .onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());
        return reconstructor;
    }

    /**
     * Checks that a matrix is a covariance: it has the expected size, it is symmetric and it has no negative eigenvalue.
     *
     * @param covariance matrix to be checked.
     * @param size       expected number of rows and columns.
     * @throws AlgebraException if the matrix cannot be decomposed.
     */
    private static void assertCovariance(final Matrix covariance, final int size) throws AlgebraException {
        assertNotNull(covariance);
        assertEquals(size, covariance.getRows());
        assertEquals(size, covariance.getColumns());
        assertEquals(covariance, covariance.transposeAndReturnNew());

        // the matrix shifted by the tolerance is positive definite only when no eigenvalue is below minus the tolerance
        final var shift = Matrix.identity(size, size);
        shift.multiplyByScalar(NEGATIVE_EIGENVALUE_TOLERANCE * Utils.norm2(covariance));
        final var decomposer = new CholeskyDecomposer(covariance.addAndReturnNew(shift));
        decomposer.decompose();
        assertTrue(decomposer.isSPD(), "negative eigenvalue: " + covariance);
    }

    /**
     * Gets the centre of a camera.
     *
     * @param camera a camera.
     * @return its centre.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the centre is not available.
     */
    private static Point3D centre(final EstimatedCamera camera) throws CameraException, NotAvailableException {
        final var copy = camera.getCamera().copy();
        copy.decompose(false, true);
        return copy.getCameraCenter();
    }

    /**
     * Reconstructs a sequence with noise and displaced samples, and checks its outlier marks.
     *
     * @param seed            seed of the sequence.
     * @param points          number of points of the sequence.
     * @param localAdjustment true to enable the local adjustment.
     * @return true if all views are accepted, and the required fractions of displaced and other samples are marked.
     */
    private static boolean marksOutliers(final long seed, final int points, final boolean localAdjustment) {
        final var scene = SequenceScene.builder()
                .views(VIEWS)
                .points(points)
                .seed(seed)
                .noise(NOISE)
                .displacedFraction(DISPLACED_FRACTION)
                .displacement(DISPLACEMENT)
                .build();
        final var configuration = configuration(scene)
                .setPointTriangulatorThreshold(THRESHOLD)
                .setLocalAdjustmentEnabled(localAdjustment);
        final var reconstructor = new SparseReconstructor(configuration, listener(scene));

        reconstructor.start();

        if (reconstructor.getMetricCameras().size() != VIEWS) {
            return false;
        }
        var displaced = 0;
        var detected = 0;
        var others = 0;
        var falseOutliers = 0;
        for (final var pointId : reconstructor.getPointIds()) {
            final var samples = reconstructor.getPointSamples(pointId);
            if (samples.size() < COUNTED_VIEWS) {
                continue;
            }
            for (final var sample : samples) {
                if (scene.isDisplaced(sample)) {
                    displaced++;
                    detected += sample.isInlier() ? 0 : 1;
                } else {
                    others++;
                    falseOutliers += sample.isInlier() ? 0 : 1;
                }
            }
        }
        return displaced > 0 && (double) detected / displaced >= MINIMUM_DETECTED
                && (double) falseOutliers / others <= MAXIMUM_FALSE_OUTLIERS;
    }

    /**
     * Reconstructs a noisy sequence, estimating the fundamental matrix with RANSAC, and measures the reprojection errors
     * of the points of the first pair when its cameras are notified.
     *
     * @param seed seed of the sequence.
     * @return median reprojection error of the samples of the first pair, in pixels, or infinity if there is no first
     * pair.
     */
    private static double firstPairMedianError(final long seed) {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).seed(seed).build();
        final var listener = listener(scene);
        final var reconstructor = new SparseReconstructor(
                configuration(scene).setRobustFundamentalMatrixEstimatorMethod(RobustEstimatorMethod.RANSAC),
                listener);
        final var errors = new ArrayList<Double>();
        onFirstPair(listener, () -> forEachFirstPairSample(reconstructor, (sample, error) -> errors.add(error)));

        reconstructor.start();

        return errors.isEmpty() ? Double.POSITIVE_INFINITY
                : median(errors.stream().mapToDouble(Double::doubleValue).toArray());
    }

    /**
     * Makes a listener run an action when the cameras of the first pair are notified.
     *
     * @param listener listener to be set up.
     * @param action   action to be run.
     */
    private static void onFirstPair(final SparseReconstructorListener listener, final Runnable action) {
        doAnswer(invocation -> {
            if (invocation.<Integer>getArgument(ESTIMATED_VIEW_ARGUMENT) == SECOND_VIEW) {
                action.run();
            }
            return null;
        }).when(listener).onMetricCameraEstimated(any(), anyInt(), anyInt(), any(), any());
    }

    /**
     * Passes each sample of the points of the first pair, and its reprojection error, to a consumer.
     *
     * @param reconstructor re-constructor having only the first pair of views.
     * @param consumer      receives each sample and the distance, in pixels, to the projection of its point.
     */
    private static void forEachFirstPairSample(
            final SparseReconstructor reconstructor, final ObjDoubleConsumer<Sample2D> consumer) {
        final var cameras = new LinkedHashMap<Integer, PinholeCamera>();
        reconstructor.getMetricCameras().forEach(camera -> cameras.put(camera.getViewId(), camera.getCamera()));
        for (final var point : reconstructor.getMetricPoints()) {
            for (final var sample : reconstructor.getPointSamples(point.getId())) {
                final var projection = cameras.get(sample.getViewId()).project(point.getPoint());
                consumer.accept(sample, projection.distanceTo(sample.getPoint()));
            }
        }
    }

    /**
     * Reconstructs a noisy sequence.
     *
     * @return the finished re-constructor.
     */
    private static SparseReconstructor finished() {
        final var scene = SequenceScene.builder().views(VIEWS).noise(NOISE).build();
        final var reconstructor = new SparseReconstructor(configuration(scene), listener(scene));
        reconstructor.start();
        assertTrue(reconstructor.isFinished());
        return reconstructor;
    }

    /**
     * Gets the ids of the first inlier points that have a covariance.
     *
     * @param reconstructor a re-constructor.
     * @return the ids.
     */
    private static List<String> jointIds(final SparseReconstructor reconstructor) {
        return reconstructor.getMetricPoints().stream()
                .filter(point -> point.isInlier() && point.getCovariance() != null)
                .map(ReconstructedPoint3D::getId)
                .limit(JOINT_POINTS)
                .toList();
    }

    /**
     * Checks that two matrices are equal up to an error relative to the largest element of the expected one.
     *
     * @param expected expected matrix.
     * @param actual   actual matrix.
     * @param error    relative error.
     */
    private static void assertMatrixEquals(final Matrix expected, final Matrix actual, final double error) {
        var largest = 0.0;
        for (final var value : expected.getBuffer()) {
            largest = Math.max(largest, Math.abs(value));
        }
        assertArrayEquals(expected.getBuffer(), actual.getBuffer(), error * largest);
    }

    /**
     * Creates a mocked listener supplying the views of a scene.
     *
     * @param scene scene to be reconstructed.
     * @return the listener.
     */
    private static SparseReconstructorListener listener(final SequenceScene scene) {
        final var listener = mock(SparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        return listener;
    }

    /**
     * Creates the configuration to reconstruct a scene.
     *
     * @param scene scene to be reconstructed.
     * @return the configuration.
     */
    private static SparseReconstructorConfiguration configuration(final SequenceScene scene) {
        return SequenceViews.configure(new SparseReconstructorConfiguration(), scene);
    }

    /**
     * Makes a listener give the second half of the views of {@link #SPLIT_POINT} a different id, so that it becomes
     * two points that are joined at {@link #JOIN_VIEW}. It also adds a match that would join two points with samples in
     * the same view, replaces another by one naming an unknown sample, and repeats a sample id the first time that
     * {@link #REPEATED_ID_VIEW} is requested. Views are supplied until all of them are accepted.
     *
     * @param listener listener to be set up.
     * @param scene    scene to be reconstructed.
     */
    private static void supplySplitTrack(final SparseReconstructorListener listener, final SequenceScene scene) {
        when(listener.hasMoreViewsAvailable(any())).thenAnswer(invocation ->
                invocation.<SparseReconstructor>getArgument(0).getViewCount() < scene.getNumberOfViews());
        final var repeated = new boolean[1];
        doAnswer(invocation -> {
            final var viewId = invocation.<Integer>getArgument(CURRENT_VIEW_ARGUMENT);
            final var samples = invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT);
            samples.addAll(scene.createViewSamples(viewId));
            if (viewId >= SPLIT_VIEW) {
                samples.stream()
                        .filter(sample -> sample.getId().equals(String.valueOf(SPLIT_POINT)))
                        .forEach(sample -> sample.setId(SPLIT_POINT + SECOND_TRACK_SUFFIX));
            }
            if (viewId == REPEATED_ID_VIEW && !repeated[0]) {
                repeated[0] = true;
                final var copy = Sample2D.shallowCopyWithoutPoint(samples.getFirst());
                samples.add(copy);
            }
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        doAnswer(invocation -> {
            final var viewId = invocation.<Integer>getArgument(MATCHES_VIEW_ARGUMENT);
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            for (final var match : scene.createMatches(viewId)) {
                addSplitMatch(matches, match, viewId);
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Adds a match of the scene, altered as required by {@link #supplySplitTrack}.
     *
     * @param matches matches to be given to the re-constructor.
     * @param match   match of the scene.
     * @param viewId  id of the view of the match.
     */
    private static void addSplitMatch(
            final List<MatchedSamples> matches, final MatchedSamples match, final int viewId) {
        final var samples = Arrays.asList(match.getSamples());
        final var point = Integer.parseInt(samples.getLast().getId());
        if (point == SPLIT_POINT && viewId >= SPLIT_VIEW) {
            if (viewId == SPLIT_VIEW) {
                // the second track starts without any match
                return;
            }
            final var secondTrack = new ArrayList<Sample2D>();
            if (viewId == JOIN_VIEW) {
                secondTrack.add(named(SPLIT_VIEW - 1, String.valueOf(point)));
            }
            samples.stream()
                    .filter(sample -> sample.getViewId() >= SPLIT_VIEW)
                    .forEach(sample -> {
                        sample.setId(point + SECOND_TRACK_SUFFIX);
                        secondTrack.add(sample);
                    });
            matches.add(match(secondTrack));
            return;
        }
        if (point == FIRST_KEPT_POINT && viewId == CONFLICT_VIEW) {
            matches.add(match(List.of(
                    named(SPLIT_VIEW - 1, String.valueOf(SECOND_KEPT_POINT)),
                    named(SPLIT_VIEW, String.valueOf(FIRST_KEPT_POINT)),
                    Sample2D.shallowCopyWithoutPoint(samples.getLast()))));
        }
        if (point == UNKNOWN_POINT && viewId == CONFLICT_VIEW) {
            matches.add(match(List.of(named(SPLIT_VIEW, UNKNOWN_SAMPLE_ID), samples.getLast())));
            return;
        }
        matches.add(match);
    }

    /**
     * Creates a sample that only names an earlier one.
     *
     * @param viewId id of its view.
     * @param id     id of the sample.
     * @return the sample.
     */
    private static Sample2D named(final int viewId, final String id) {
        final var sample = new Sample2D();
        sample.setViewId(viewId);
        sample.setId(id);
        return sample;
    }

    /**
     * Creates a match of some samples.
     *
     * @param samples samples ordered by view.
     * @return the match.
     */
    private static MatchedSamples match(final List<Sample2D> samples) {
        final var match = new MatchedSamples();
        match.setSamples(samples.toArray(Sample2D[]::new));
        match.setViewIds(samples.stream().mapToInt(Sample2D::getViewId).toArray());
        return match;
    }

    /**
     * Creates a mocked adjuster.
     *
     * @param adjustment what the adjuster does with its input before failing to return a result.
     * @return the adjuster.
     * @throws LockedException if the adjuster is locked.
     * @throws ReconstructionException             if the adjuster fails.
     */
    private static BundleAdjuster adjusterMock(final Consumer<BundleAdjusterInput> adjustment)
            throws LockedException, ReconstructionException {
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenAnswer(invocation -> {
            final var input = invocation.<BundleAdjusterInput>getArgument(0);
            adjustment.accept(input);
            input.read(0);
            throw new ReconstructionException();
        });
        return adjuster;
    }

    /**
     * Reconstructs a scene and measures the error of its cameras.
     *
     * @param scene      scene to be reconstructed.
     * @param local      true to enable the local adjustment.
     * @param finalOne   true to enable the final adjustment.
     * @return root mean square error of the camera centres.
     */
    private static double driftError(final SequenceScene scene, final boolean local, final boolean finalOne) {
        final var configuration = configuration(scene)
                .setPointTriangulatorThreshold(DRIFT_THRESHOLD)
                .setAdditionalCamerasThreshold(DRIFT_THRESHOLD)
                .setLocalAdjustmentEnabled(local)
                .setFinalAdjustmentEnabled(finalOne);
        final var reconstructor = new SparseReconstructor(configuration, listener(scene));

        reconstructor.start();

        assertEquals(scene.getNumberOfViews(), reconstructor.getMetricCameras().size());
        return scene.centreError(reconstructor.getMetricCameras());
    }

    /**
     * Computes the median of an even number of values.
     *
     * @param values values, which are sorted.
     * @return the median.
     */
    private static double median(final double[] values) {
        Arrays.sort(values);
        return (values[values.length / 2 - 1] + values[values.length / 2]) / 2.0;
    }

    /**
     * Gets the id of the point of a sample.
     *
     * @param reconstructor re-constructor having the sample.
     * @param viewId        id of the view of the sample.
     * @param point         index of the point of the scene that the sample observes.
     * @return id of the reconstructed point, or null if the sample has none.
     */
    private static String pointId(final SparseReconstructor reconstructor, final int viewId, final int point) {
        return reconstructor.getStorage().getSample(viewId, String.valueOf(point)).getPointId();
    }

    /**
     * Gets the ids of some points.
     *
     * @param points points, which must not be null.
     * @return their ids.
     */
    private static List<String> ids(final List<ReconstructedPoint3D> points) {
        return points.stream().map(point -> Objects.requireNonNull(point).getId()).toList();
    }

    /**
     * Gets the matrices of the metric cameras.
     *
     * @param reconstructor a re-constructor.
     * @return matrices by view id.
     */
    private static Map<Integer, Matrix> cameraMatrices(final SparseReconstructor reconstructor) {
        final var result = new LinkedHashMap<Integer, Matrix>();
        reconstructor.getMetricCameras().forEach(
                camera -> result.put(camera.getViewId(), camera.getCamera().getInternalMatrix()));
        return result;
    }

    /**
     * Gets the coordinates of the metric points.
     *
     * @param reconstructor a re-constructor.
     * @return coordinates by point id.
     */
    private static Map<String, InhomogeneousPoint3D> pointCoordinates(final SparseReconstructor reconstructor) {
        final var result = new LinkedHashMap<String, InhomogeneousPoint3D>();
        reconstructor.getMetricPoints().forEach(
                point -> result.put(point.getId(), new InhomogeneousPoint3D(point.getPoint())));
        return result;
    }

    /**
     * Gets the intrinsic parameters of a camera.
     *
     * @param camera a camera.
     * @return its intrinsic parameters.
     * @throws CameraException        if the camera cannot be decomposed.
     * @throws NotAvailableException if the parameters are not available.
     */
    private static PinholeCameraIntrinsicParameters intrinsics(final EstimatedCamera camera)
            throws CameraException, NotAvailableException {
        final var copy = camera.getCamera().copy();
        copy.decompose(true, false);
        return copy.getIntrinsicParameters();
    }

    /**
     * Checks that a camera has some intrinsic parameters.
     *
     * @param expected expected intrinsic parameters.
     * @param camera   camera to be checked.
     * @throws CameraException        if the camera cannot be decomposed.
     * @throws NotAvailableException if the parameters are not available.
     */
    private static void assertIntrinsics(
            final PinholeCameraIntrinsicParameters expected, final EstimatedCamera camera)
            throws CameraException, NotAvailableException {
        final var actual = intrinsics(camera);
        assertAll(
                () -> assertEquals(expected.getHorizontalFocalLength(), actual.getHorizontalFocalLength(),
                        INTRINSICS_TOLERANCE),
                () -> assertEquals(expected.getVerticalFocalLength(), actual.getVerticalFocalLength(),
                        INTRINSICS_TOLERANCE),
                () -> assertEquals(expected.getHorizontalPrincipalPoint(), actual.getHorizontalPrincipalPoint(),
                        INTRINSICS_TOLERANCE),
                () -> assertEquals(expected.getVerticalPrincipalPoint(), actual.getVerticalPrincipalPoint(),
                        INTRINSICS_TOLERANCE),
                () -> assertEquals(expected.getSkewness(), actual.getSkewness(), INTRINSICS_TOLERANCE));
    }

    /**
     * Setting of the configuration that keeps the covariances of some elements.
     */
    private enum CovarianceSetting {

        /**
         * Covariances of points.
         */
        POINTS,

        /**
         * Covariances of the cameras of the first pair of views.
         */
        INITIAL_CAMERAS,

        /**
         * Covariances of the cameras of additional views.
         */
        ADDITIONAL_CAMERAS;

        /**
         * Disables this setting.
         *
         * @param configuration configuration to be modified.
         */
        private void disable(final SparseReconstructorConfiguration configuration) {
            switch (this) {
                case POINTS -> configuration.setPointsCovarianceKept(false);
                case INITIAL_CAMERAS -> configuration.setInitialCamerasCovarianceKept(false);
                case ADDITIONAL_CAMERAS -> configuration.setAdditionalCamerasCovarianceKept(false);
            }
        }
    }

    /**
     * Final adjustment of a reconstruction.
     */
    private enum FinalAdjustment {

        /**
         * No adjustment.
         */
        NONE,

        /**
         * Adjustment giving covariances.
         */
        WITH_COVARIANCES,

        /**
         * Adjustment not giving covariances.
         */
        WITHOUT_COVARIANCES
    }

    /**
     * Adjuster that moves every point a little along the horizontal axis and keeps the cameras, reporting an
     * improvement.
     */
    private static final class ShiftingBundleAdjuster extends BundleAdjuster {

        /**
         * Number of cameras of each input.
         */
        private final List<Integer> inputViews = new ArrayList<>();

        /**
         * Points of the last result.
         */
        private List<ReconstructedPoint3D> lastPoints = List.of();

        @Override
        protected BundleAdjusterResult doAdjust(final BundleAdjusterInput input) throws ReconstructionException {
            final var cameras = input.getCameras();
            inputViews.add(cameras.size());
            final var points = new ArrayList<ReconstructedPoint3D>();
            for (var group = 0; group < input.getNumberOfGroups(); group++) {
                for (final var point : input.read(group).points()) {
                    final var moved = SparseReconstruction.copy(point);
                    moved.setPoint(new InhomogeneousPoint3D(point.getPoint().getInhomX() + ADJUSTER_SHIFT,
                            point.getPoint().getInhomY(), point.getPoint().getInhomZ()));
                    points.add(moved);
                }
            }
            lastPoints = points;
            return new BundleAdjusterResult(cameras, points, List.of(), Set.of(), Set.of(), true, INITIAL_ERROR,
                    FINAL_ERROR, 1, false);
        }
    }
}
