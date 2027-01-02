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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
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
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.stream.DoubleStream;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link KnownBaselineSparseReconstructor}: construction defaults and reconstruction of synthetic scenes
 * observed by cameras separated by a known baseline, using every supported initial cameras estimation method.
 */
@ExtendWith(MockitoExtension.class)
class KnownBaselineSparseReconstructorTest {

    /**
     * Prefix of the ids of the samples of the points seen since the first view, followed by the index of the point.
     */
    private static final String FIRST_POINTS_ID_PREFIX = "first-";
    /**
     * Prefix of the ids of the samples of the points seen since the second view, followed by the index of the point.
     */
    private static final String SPAWNED_POINTS_ID_PREFIX = "spawned-";

    /** Number of views of the sequences reconstructed to check what is kept. */
    private static final int SEQUENCE_VIEWS = 6;
    /** Number of views of the sequences reconstructed to check the baseline after adjustments. */
    private static final int ADJUSTED_VIEWS = 10;
    /** Baseline between the first two cameras of a sequence. */
    private static final double SEQUENCE_BASELINE = 0.1;
    /** Noise, in pixels, of the sequences that are adjusted. */
    private static final double SEQUENCE_NOISE = 0.5;
    /** Seed of a noisy sequence whose initial pair is accurately estimated with the eight points algorithm. */
    private static final long NOISY_SEQUENCE_SEED = 6L;
    /** Seed of the noisy sequence whose covariances are checked, the same as in the many views tests. */
    private static final long COVARIANCE_SEED = 0L;
    /** Error allowed on the baseline and on scaled coordinates. */
    private static final double SEQUENCE_ERROR = 1e-6;

    /** Baseline used to check the relative error of the scale, negative so that its absolute value matters. */
    private static final double NEGATIVE_BASELINE = -2.0;
    /** Standard deviation of the baseline used to check the relative error of the scale. */
    private static final double BASELINE_STANDARD_DEVIATION = 0.02;
    /** Relative error of the scale expected for the previous baseline and standard deviation. */
    private static final double EXPECTED_RELATIVE_SCALE_ERROR = 0.01;

    /** Baseline of the run used as reference to check how covariances are scaled. */
    private static final double UNIT_BASELINE = 1.0;
    /** Baseline twice the previous one. */
    private static final double DOUBLED_BASELINE = 2.0;
    /** Factor expected on the rotation block of a camera covariance when the baseline is doubled. */
    private static final double ROTATION_FACTOR = 1.0;
    /** Factor expected on the centre-rotation blocks of a camera covariance when the baseline is doubled. */
    private static final double CENTRE_ROTATION_FACTOR = 2.0;
    /** Factor expected on the centre block of a camera and on a point covariance when the baseline is doubled. */
    private static final double CENTRE_FACTOR = 4.0;
    /** Relative error allowed on each element of the scaled covariances. */
    private static final double COVARIANCE_RELATIVE_ERROR = 1e-6;
    /** Minimum fraction of the inlier points that must have a covariance. */
    private static final double MINIMUM_COVARIANCE_FRACTION = 0.95;
    /** First row or column of the rotation within a camera covariance. */
    private static final int ROTATION_START = 0;
    /** First row or column of the centre within a camera covariance. */
    private static final int CENTRE_START = 3;
    /** Number of rows or columns of the rotation, and of the centre, within a camera covariance. */
    private static final int BLOCK_SIZE = 3;
    /** Size of the covariance of a camera whose intrinsic parameters are known. */
    private static final int POSE_COVARIANCE_SIZE = 6;

    /** Number of points whose joint covariance is requested. */
    private static final int JOINT_POINTS = 3;
    /** Size of the joint covariance of those points. */
    private static final int JOINT_SIZE = 9;

    /** Minimum number of views expected to be required by the reconstructor. */
    private static final int EXPECTED_MIN_NUMBER_OF_VIEWS = 2;

    /** Number of views processed by the three view reconstruction tests. */
    private static final int NUMBER_OF_VIEWS = 3;

    /** Minimum random coordinate of generated general points. */
    private static final double MIN_RANDOM_VALUE = -100.0;
    /** Maximum random coordinate of generated general points. */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /** Minimum random coordinate of generated planar points. */
    private static final double MIN_RANDOM_VALUE_PLANAR = -1500.0;
    /** Maximum random coordinate of generated planar points. */
    private static final double MAX_RANDOM_VALUE_PLANAR = 1500.0;

    /** Minimum focal length used in essential matrix scenes. */
    private static final double MIN_FOCAL_LENGTH_ESSENTIAL = 750.0;
    /** Maximum focal length used in essential matrix scenes. */
    private static final double MAX_FOCAL_LENGTH_ESSENTIAL = 1500.0;

    /** Minimum focal length used in DIAC and DAQ scenes. */
    private static final double MIN_FOCAL_LENGTH_DIAC = 1.0;
    /** Maximum focal length used in DIAC and DAQ scenes. */
    private static final double MAX_FOCAL_LENGTH_DIAC = 100.0;

    /** Minimum principal point coordinate used in essential matrix scenes. */
    private static final double MIN_PRINCIPAL_POINT_ESSENTIAL = 100.0;
    /** Maximum principal point coordinate used in essential matrix scenes. */
    private static final double MAX_PRINCIPAL_POINT_ESSENTIAL = 400.0;

    /** Minimum principal point coordinate used in DIAC and DAQ scenes. */
    private static final double MIN_PRINCIPAL_POINT_DIAC = 10.0;
    /** Maximum principal point coordinate used in DIAC and DAQ scenes. */
    private static final double MAX_PRINCIPAL_POINT_DIAC = 20.0;

    /** Minimum random camera rotation angle, in degrees. */
    private static final double MIN_ANGLE_DEGREES = -30.0;
    /** Maximum random camera rotation angle, in degrees. */
    private static final double MAX_ANGLE_DEGREES = -15.0;

    /** Minimum separation between cameras in DIAC and DAQ scenes. */
    private static final double MIN_CAMERA_SEPARATION_DIAC = 5.0;
    /** Maximum separation between cameras in DIAC and DAQ scenes. */
    private static final double MAX_CAMERA_SEPARATION_DIAC = 10.0;

    /** Minimum separation between cameras in essential matrix scenes. */
    private static final double MIN_CAMERA_SEPARATION_ESSENTIAL = 500.0;
    /** Maximum separation between cameras in essential matrix scenes. */
    private static final double MAX_CAMERA_SEPARATION_ESSENTIAL = 1000.0;

    /** Minimum number of generated points. */
    private static final int MIN_NUM_POINTS = 30;
    /** Maximum number of generated points. */
    private static final int MAX_NUM_POINTS = 50;

    /** Minimum random offset of points in essential matrix scenes. */
    private static final double MIN_LAMBDA_ESSENTIAL = -1000.0;
    /** Maximum random offset of points in essential matrix scenes. */
    private static final double MAX_LAMBDA_ESSENTIAL = 1000.0;

    /** Minimum random offset of points in DIAC and DAQ scenes. */
    private static final double MIN_LAMBDA_DIAC = 100.0;
    /** Maximum random offset of points in DIAC and DAQ scenes. */
    private static final double MAX_LAMBDA_DIAC = 500.0;

    /** Maximum number of attempts to obtain a successful reconstruction. */
    private static final int TIMES = 500;
    /** Maximum number of attempts to generate a point in front of the cameras. */
    private static final int MAX_TRIES = 5000;

    /** Tolerance used in comparisons. */
    private static final double ABSOLUTE_ERROR = 1e-6;
    /** Relaxed tolerance used in comparisons. */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-3;

    /** Minimum number of points tracked between consecutive views. */
    private static final int MIN_TRACKED_POINTS = 10;
    /** Position of the first camera when the initial metric cameras are notified. */
    private static final int PREVIOUS_CAMERA_ARGUMENT = 3;
    /** Position of the second camera when the initial metric cameras are notified. */
    private static final int CURRENT_CAMERA_ARGUMENT = 4;
    /** Maximum distance to consider two image points to be the same one. */
    private static final double NEAREST_THRESHOLD = 1e-6;

    /** Listener used to check the construction of the reconstructor. */
    @Mock
    private KnownBaselineSparseReconstructorListener listener;

    /** Number of views processed by the listener of the current test. */
    private int viewCount = 0;
    /** First estimated fundamental matrix. */
    private EstimatedFundamentalMatrix estimatedFundamentalMatrix;
    /** Second estimated fundamental matrix. */
    private EstimatedFundamentalMatrix estimatedFundamentalMatrix2;
    /** First camera estimated in the metric stratum. */
    private EstimatedCamera estimatedMetricCamera1;
    /** Second camera estimated in the metric stratum. */
    private EstimatedCamera estimatedMetricCamera2;
    /** Third camera estimated in the metric stratum. */
    private EstimatedCamera estimatedMetricCamera3;
    /** First camera estimated in the Euclidean stratum. */
    private EstimatedCamera estimatedEuclideanCamera1;
    /** Second camera estimated in the Euclidean stratum. */
    private EstimatedCamera estimatedEuclideanCamera2;
    /** Third camera estimated in the Euclidean stratum. */
    private EstimatedCamera estimatedEuclideanCamera3;
    /** Points reconstructed in the metric stratum. */
    private List<ReconstructedPoint3D> metricReconstructedPoints;
    /** Points reconstructed in the Euclidean stratum. */
    private List<ReconstructedPoint3D> euclideanReconstructedPoints;

    /** First estimated scale. */
    private double scale;
    /** Second estimated scale. */
    private double scale2;

    /** Whether the reconstruction has been notified as started. */
    private boolean started;
    /** Whether the reconstruction has been notified as finished. */
    private boolean finished;
    /** Whether the reconstruction has been notified as failed. */
    private boolean failed;
    /** Whether the reconstruction has been notified as cancelled. */
    private boolean cancelled;

    /** Resets the state collected by the listeners before each test. */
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

    /** Checks that the constructor receiving a listener sets default values. */
    @Test
    void constructor_whenListener_setsDefaultValues() {
        assertEquals(EXPECTED_MIN_NUMBER_OF_VIEWS, KnownBaselineSparseReconstructor.MIN_NUMBER_OF_VIEWS);

        final var reconstructor = new KnownBaselineSparseReconstructor(listener);

        // check default values
        assertNotNull(reconstructor.getConfiguration());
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
        assertEquals(BaseSparseReconstructor.DEFAULT_SCALE, reconstructor.getCurrentScale(), 0.0);
        assertNull(reconstructor.getPreviousViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewTrackedSamples());
        assertNull(reconstructor.getCurrentViewNewlySpawnedSamples());
        assertTrue(reconstructor.isFirstView());
        assertFalse(reconstructor.isSecondView());
        assertFalse(reconstructor.isAdditionalView());
    }

    /** Checks that the constructor receiving a configuration and a listener sets them and default values. */
    @Test
    void constructor_whenConfigurationAndListener_setsDefaultValues() {
        final var configuration = new KnownBaselineSparseReconstructorConfiguration();

        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

        // check default values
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

        final var reconstructor = new KnownBaselineSparseReconstructor(
                new KnownBaselineSparseReconstructorConfiguration(),
                mock(KnownBaselineSparseReconstructorListener.class), storage);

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
            final var reconstructor = new KnownBaselineSparseReconstructor(
                    new KnownBaselineSparseReconstructorConfiguration(),
                    mock(KnownBaselineSparseReconstructorListener.class), storage);

            assertSame(storage, reconstructor.getStorage());
            assertInstanceOf(TemporaryFileBundleAdjuster.class, reconstructor.getBundleAdjuster());
        }
    }

    /**
     * Checks that a storage is required.
     */
    @Test
    void constructor_whenStorageIsNull_throwsNullPointerException() {
        final var configuration = new KnownBaselineSparseReconstructorConfiguration();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);

        assertThrows(NullPointerException.class,
                () -> new KnownBaselineSparseReconstructor(configuration, listener, null));
    }

    /**
     * Checks that the given storage and adjuster are used.
     */
    @Test
    void constructor_whenStorageAndAdjuster_keepsThem() {
        final var configuration = new KnownBaselineSparseReconstructorConfiguration();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        final var storage = new InMemoryReconstructionStorage();
        final var adjuster = new InMemoryBundleAdjuster();

        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener, storage, adjuster);

        assertSame(configuration, reconstructor.getConfiguration());
        assertSame(listener, reconstructor.getListener());
        assertSame(storage, reconstructor.getStorage());
        assertSame(adjuster, reconstructor.getBundleAdjuster());
    }

    /**
     * Checks that the relative error of the scale is zero when the baseline is taken as exact.
     */
    @Test
    void getRelativeScaleError_whenDefaultConfiguration_returnsZero() {
        final var reconstructor = new KnownBaselineSparseReconstructor(listener);

        assertEquals(0.0, reconstructor.getRelativeScaleError(), 0.0);
    }

    /**
     * Checks that the relative error of the scale is the standard deviation of the baseline divided by the absolute
     * value of the baseline.
     */
    @Test
    void getRelativeScaleError_whenBaselineStandardDeviation_returnsRatioToAbsoluteBaseline() {
        final var configuration = new KnownBaselineSparseReconstructorConfiguration()
                .setBaseline(NEGATIVE_BASELINE)
                .setBaselineStandardDeviation(BASELINE_STANDARD_DEVIATION);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

        assertEquals(EXPECTED_RELATIVE_SCALE_ERROR, reconstructor.getRelativeScaleError(), ABSOLUTE_ERROR);
    }

    /**
     * Checks that doubling the baseline of the same seeded sequence multiplies by 4 the covariances of the points and
     * the centre blocks of the cameras, keeps the rotation blocks, and multiplies by 2 the blocks that relate the
     * centre with the rotation.
     *
     * @param finalAdjustment whether the final adjustment is enabled.
     * @throws AlgebraException if a block of a covariance cannot be extracted.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void start_whenScaled_scalesCovariances(final boolean finalAdjustment) throws AlgebraException {
        final var scene = SequenceScene.builder().views(ADJUSTED_VIEWS).seed(COVARIANCE_SEED)
                .noise(SEQUENCE_NOISE).build();

        final var reference = reconstruct(scene, UNIT_BASELINE, 0.0, finalAdjustment);
        final var scaled = reconstruct(scene, DOUBLED_BASELINE, 0.0, finalAdjustment);

        final var cameras = reference.getEuclideanCameras();
        final var scaledCameras = scaled.getEuclideanCameras();
        assertEquals(ADJUSTED_VIEWS, cameras.size());
        assertEquals(ADJUSTED_VIEWS, scaledCameras.size());
        // the first camera defines the reference frame and has no uncertainty
        assertNull(cameras.getFirst().getCovariance());
        assertNull(scaledCameras.getFirst().getCovariance());
        for (var i = 1; i < ADJUSTED_VIEWS; i++) {
            final var covariance = cameras.get(i).getCovariance();
            final var scaledCovariance = scaledCameras.get(i).getCovariance();
            assertNotNull(covariance);
            assertNotNull(scaledCovariance);
            assertEquals(POSE_COVARIANCE_SIZE, covariance.getRows());
            assertEquals(POSE_COVARIANCE_SIZE, scaledCovariance.getRows());
            assertScaledBlock(covariance, scaledCovariance, ROTATION_START, ROTATION_START, ROTATION_FACTOR);
            assertScaledBlock(covariance, scaledCovariance, CENTRE_START, CENTRE_START, CENTRE_FACTOR);
            assertScaledBlock(covariance, scaledCovariance, CENTRE_START, ROTATION_START,
                    CENTRE_ROTATION_FACTOR);
            assertScaledBlock(covariance, scaledCovariance, ROTATION_START, CENTRE_START,
                    CENTRE_ROTATION_FACTOR);
        }

        final var points = reference.getEuclideanPoints();
        final var scaledPoints = scaled.getEuclideanPoints();
        assertEquals(points.size(), scaledPoints.size());
        var inliers = 0;
        var covariances = 0;
        for (var i = 0; i < points.size(); i++) {
            final var point = points.get(i);
            final var scaledPoint = scaledPoints.get(i);
            assertEquals(point.isInlier(), scaledPoint.isInlier());
            if (point.isInlier()) {
                inliers++;
            }
            if (point.getCovariance() == null) {
                assertNull(scaledPoint.getCovariance());
                continue;
            }
            covariances++;
            assertNotNull(scaledPoint.getCovariance());
            assertScaledBlock(point.getCovariance(), scaledPoint.getCovariance(), 0, 0, CENTRE_FACTOR);
        }
        assertTrue(inliers > 0);
        assertTrue(covariances >= MINIMUM_COVARIANCE_FRACTION * inliers);
    }

    /**
     * Checks that the standard deviation of the baseline leaves the covariances of cameras and points identical, and is
     * reported as the relative error of the scale.
     */
    @Test
    void start_whenBaselineStandardDeviation_reportsRelativeScaleError() {
        final var scene = SequenceScene.builder().views(ADJUSTED_VIEWS).seed(COVARIANCE_SEED)
                .noise(SEQUENCE_NOISE).build();

        final var exact = reconstruct(scene, DOUBLED_BASELINE, 0.0, false);
        final var uncertain = reconstruct(scene, DOUBLED_BASELINE, BASELINE_STANDARD_DEVIATION, false);

        assertEquals(0.0, exact.getRelativeScaleError(), 0.0);
        assertEquals(EXPECTED_RELATIVE_SCALE_ERROR, uncertain.getRelativeScaleError(), 0.0);

        final var cameras = exact.getEuclideanCameras();
        final var uncertainCameras = uncertain.getEuclideanCameras();
        assertEquals(ADJUSTED_VIEWS, cameras.size());
        assertEquals(ADJUSTED_VIEWS, uncertainCameras.size());
        assertNull(cameras.getFirst().getCovariance());
        assertNull(uncertainCameras.getFirst().getCovariance());
        for (var i = 1; i < ADJUSTED_VIEWS; i++) {
            assertNotNull(cameras.get(i).getCovariance());
            assertEquals(cameras.get(i).getCovariance(), uncertainCameras.get(i).getCovariance());
        }

        final var points = exact.getEuclideanPoints();
        final var uncertainPoints = uncertain.getEuclideanPoints();
        assertEquals(points.size(), uncertainPoints.size());
        assertTrue(points.stream().anyMatch(point -> point.getCovariance() != null));
        for (var i = 0; i < points.size(); i++) {
            assertEquals(points.get(i).getCovariance(), uncertainPoints.get(i).getCovariance());
        }
    }

    /**
     * Checks that a baseline that is not finite and greater than zero makes the process fail because of it, without
     * delivering any Euclidean camera or point.
     *
     * @param baseline invalid baseline.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY})
    void start_whenInvalidBaseline_failsWithoutEuclideanReconstruction(final double baseline) {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new KnownBaselineSparseReconstructor(
                SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                        .setBaseline(baseline), listener);

        reconstructor.start();

        assertInvalidScaleFailure(reconstructor, listener);
    }

    /**
     * Checks that an estimated baseline equal to zero, because both initial cameras are the same one, makes the process
     * fail because of the scale, without delivering any Euclidean camera or point.
     */
    @Test
    void start_whenEstimatedBaselineIsZero_failsWithoutEuclideanReconstruction() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        doAnswer(invocation -> {
            final var previousCamera = invocation.<EstimatedCamera>getArgument(PREVIOUS_CAMERA_ARGUMENT);
            invocation.<EstimatedCamera>getArgument(CURRENT_CAMERA_ARGUMENT).setCamera(previousCamera.getCamera());
            return null;
        }).when(listener).onMetricCameraEstimated(any(), anyInt(), anyInt(), any(), any());
        final var reconstructor = new KnownBaselineSparseReconstructor(
                SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                        .setBaseline(UNIT_BASELINE), listener);

        reconstructor.start();

        assertInvalidScaleFailure(reconstructor, listener);
    }

    /**
     * Checks that each reconstruction has its own scale, which the getters of the re-constructor and of the previous
     * reconstruction use.
     */
    @Test
    void startNewReconstruction_whenDifferentBaselines_keepsScaleOfEachReconstruction() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var configuration = SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                .setBaseline(UNIT_BASELINE);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);
        reconstructor.processOneView();
        reconstructor.processOneView();
        reconstructor.processOneView();
        final var previousCentres = centres(reconstructor.getEuclideanCameras());
        final var previousScale = reconstructor.getCurrentScale();
        configuration.setBaseline(DOUBLED_BASELINE);
        firstViewId.set(reconstructor.getViewCount());

        reconstructor.startNewReconstruction();
        reconstructor.start();

        final var previous = reconstructor.getPreviousReconstructions().getFirst();
        final var previousPoints = previous.getEuclideanPoints();
        final var currentCentres = centres(reconstructor.getEuclideanCameras());
        assertEquals(previousScale, previous.getScale(), 0.0);
        assertNotEquals(previousScale, reconstructor.getCurrentScale(), SEQUENCE_ERROR);
        assertEquals(UNIT_BASELINE, previousCentres.get(0).distanceTo(previousCentres.get(1)), SEQUENCE_ERROR);
        assertEquals(DOUBLED_BASELINE, currentCentres.get(0).distanceTo(currentCentres.get(1)), SEQUENCE_ERROR);
        assertEquals(previousCentres, centres(previous.getEuclideanCameras()));
        assertEquals(previousCentres.getFirst(), centres(List.of(reconstructor.getEuclideanCamera(0))).getFirst());
        assertFalse(previousPoints.isEmpty());
        assertArrayEquals(coordinates(previousPoints),
                coordinates(reconstructor.getEuclideanPoints(previous.getPointIds())), 0.0);
    }

    /**
     * Checks that when a new reconstruction cannot be given a scale, no Euclidean data of it is delivered, and the one
     * of the previous reconstruction remains.
     */
    @Test
    void startNewReconstruction_whenBaselineOfNewOneInvalid_keepsEuclideanDataOfPreviousOne() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        final var firstViewId = new AtomicInteger();
        SequenceViews.supplyReconstructions(listener, scene, firstViewId::get);
        final var configuration = SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                .setBaseline(UNIT_BASELINE);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);
        reconstructor.processOneView();
        reconstructor.processOneView();
        final var previousIds = reconstructor.getPointIds();
        configuration.setBaseline(Double.NaN);
        firstViewId.set(reconstructor.getViewCount());

        reconstructor.startNewReconstruction();
        reconstructor.start();

        final var previous = reconstructor.getPreviousReconstructions().getFirst();
        assertEquals(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, reconstructor.getFailureReason());
        assertEquals(EXPECTED_MIN_NUMBER_OF_VIEWS, previous.getEuclideanCameras().size());
        assertEquals(previousIds.size(), previous.getEuclideanPoints().size());
        assertNotNull(reconstructor.getEuclideanCamera(0));
        assertTrue(reconstructor.getEuclideanPoints(previousIds).stream().allMatch(Objects::nonNull));
        assertTrue(reconstructor.getEuclideanCameras().isEmpty());
        assertNull(reconstructor.getEuclideanCamera(EXPECTED_MIN_NUMBER_OF_VIEWS));
        assertTrue(reconstructor.getEuclideanPoints().isEmpty());
        final var currentIds = reconstructor.getPointIds();
        assertFalse(currentIds.isEmpty());
        assertTrue(reconstructor.getEuclideanPoints(currentIds).stream().allMatch(Objects::isNull));
    }

    /**
     * Checks that the process fails without closing the reconstruction when its final adjustment cannot be
     * post-processed.
     */
    @Test
    void startNewReconstruction_whenFinalAdjustmentCannotBePostProcessed_fails() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).noise(SEQUENCE_NOISE)
                .seed(NOISY_SEQUENCE_SEED).build();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new KnownBaselineSparseReconstructor(
                SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                        .setBaseline(UNIT_BASELINE)
                        .setFinalAdjustmentEnabled(true), listener);
        reconstructor.processOneView();
        reconstructor.processOneView();
        reconstructor.processOneView();
        reconstructor.startNewReconstruction();

        try (final var euclidean = mockStatic(EuclideanReconstruction.class)) {
            euclidean.when(() -> EuclideanReconstruction.createCamera(any(), any(), anyDouble()))
                    .thenThrow(new IllegalStateException());

            assertFalse(reconstructor.processOneView());
        }

        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
        assertTrue(reconstructor.getPreviousReconstructions().isEmpty());
    }

    /**
     * Checks that when scaling a valid baseline raises an exception, the process fails keeping the exception as its
     * cause, which is cleared by resetting together with the reason.
     */
    @Test
    void start_whenPostProcessingFails_failsWithPostProcessingFailed() {
        final var scene = SequenceScene.builder().views(ADJUSTED_VIEWS).build();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new KnownBaselineSparseReconstructor(
                SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                        .setBaseline(UNIT_BASELINE), listener);
        final var exception = new IllegalStateException();

        try (final var euclidean = mockStatic(EuclideanReconstruction.class)) {
            euclidean.when(() -> EuclideanReconstruction.createCamera(any(), any(), anyDouble()))
                    .thenThrow(exception);

            reconstructor.start();
        }

        assertTrue(reconstructor.hasFailed());
        assertEquals(ReconstructionFailureReason.POST_PROCESSING_FAILED, reconstructor.getFailureReason());
        assertSame(exception, reconstructor.getFailureCause());
        verify(listener).onFail(reconstructor);
        verify(listener).onFail(eq(reconstructor), eq(ReconstructionFailureReason.POST_PROCESSING_FAILED),
                same(exception));

        reconstructor.reset();

        assertNull(reconstructor.getFailureReason());
        assertNull(reconstructor.getFailureCause());
    }

    /**
     * Checks that the joint covariance of some points is scaled by the square of the baseline, is symmetric, and that
     * requesting it changes neither cameras nor points.
     *
     * @throws Exception if the covariance cannot be computed.
     */
    @Test
    void getPointsJointCovariance_whenFinished_returnsScaledCovariance() throws Exception {
        final var scene = SequenceScene.builder().views(ADJUSTED_VIEWS).seed(COVARIANCE_SEED)
                .noise(SEQUENCE_NOISE).build();
        final var unit = reconstruct(scene, UNIT_BASELINE, 0.0, false);
        final var doubled = reconstruct(scene, DOUBLED_BASELINE, 0.0, false);
        final var ids = jointIds(doubled);
        final var matrices = doubled.getMetricCameras().stream()
                .map(camera -> new Matrix(camera.getCamera().getInternalMatrix())).toList();
        final var coordinates = coordinates(doubled.getMetricPoints());

        final var reference = unit.getPointsJointCovariance(ids);
        final var covariance = doubled.getPointsJointCovariance(ids);

        assertEquals(JOINT_SIZE, covariance.getRows());
        assertEquals(JOINT_SIZE, covariance.getColumns());
        for (var row = 0; row < JOINT_SIZE; row++) {
            for (var column = 0; column < JOINT_SIZE; column++) {
                assertEquals(covariance.getElementAt(row, column), covariance.getElementAt(column, row), 0.0);
                final var expected = CENTRE_FACTOR * reference.getElementAt(row, column);
                assertEquals(expected, covariance.getElementAt(row, column),
                        COVARIANCE_RELATIVE_ERROR * Math.abs(expected));
            }
        }
        assertEquals(matrices, doubled.getMetricCameras().stream()
                .map(camera -> camera.getCamera().getInternalMatrix()).toList());
        assertArrayEquals(coordinates, coordinates(doubled.getMetricPoints()), 0.0);
    }

    /**
     * Checks that the joint covariance cannot be requested while the reconstruction runs, neither from a listener nor
     * between two views.
     */
    @Test
    void getPointsJointCovariance_whenRunning_throwsLockedException() {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new KnownBaselineSparseReconstructor(
                SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                        .setBaseline(UNIT_BASELINE), listener);
        final var ids = List.<String>of();
        doAnswer(invocation -> {
            assertThrows(LockedException.class, () -> reconstructor.getPointsJointCovariance(ids));
            return null;
        }).when(listener).onSamplesAccepted(any(), anyInt(), any(), any());

        assertTrue(reconstructor.processOneView());

        assertThrows(LockedException.class, () -> reconstructor.getPointsJointCovariance(ids));
        reconstructor.start();
        assertTrue(reconstructor.isFinished());
        verify(listener, atLeastOnce()).onSamplesAccepted(any(), anyInt(), any(), any());
    }

    /**
     * Checks that an unknown point is rejected.
     */
    @Test
    void getPointsJointCovariance_whenUnknownId_throwsIllegalArgumentException() {
        final var reconstructor = reconstruct(
                SequenceScene.builder().views(SEQUENCE_VIEWS).build(), UNIT_BASELINE, 0.0, false);
        final var ids = List.of(reconstructor.getPointIds().getFirst(), "unknown");

        assertThrows(IllegalArgumentException.class, () -> reconstructor.getPointsJointCovariance(ids));
    }

    /**
     * Checks that an outlier point has no joint covariance.
     */
    @Test
    void getPointsJointCovariance_whenNotComputable_throwsNotAvailableException() {
        final var reconstructor = reconstruct(
                SequenceScene.builder().views(SEQUENCE_VIEWS).build(), UNIT_BASELINE, 0.0, false);
        final var ids = jointIds(reconstructor);
        final var point = reconstructor.getMetricPoints(ids).getFirst();
        point.setInlier(false);
        reconstructor.getStorage().putPoints(List.of(point));

        assertThrows(com.irurueta.geometry.NotAvailableException.class,
                () -> reconstructor.getPointsJointCovariance(ids));
    }

    /**
     * Checks that the Euclidean cameras and points have the scale given by the baseline, while the metric ones are
     * kept.
     *
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.NotAvailableException if a camera center is not available.
     */
    @Test
    void getEuclideanCameras_whenSequence_hasScaleOfBaseline()
            throws CameraException, com.irurueta.geometry.NotAvailableException {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).seed(NOISY_SEQUENCE_SEED)
                .noise(SEQUENCE_NOISE).build();
        final var configuration = SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                .setBaseline(SEQUENCE_BASELINE)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true)
                .setNonRobustFundamentalMatrixEstimatorMethod(
                        com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        final var cameras = reconstructor.getEuclideanCameras();
        assertEquals(SEQUENCE_VIEWS, cameras.size());
        final var camera1 = cameras.get(0).getCamera();
        final var camera2 = cameras.get(1).getCamera();
        camera1.decompose();
        camera2.decompose();
        assertEquals(SEQUENCE_BASELINE, camera1.getCameraCenter().distanceTo(camera2.getCameraCenter()),
                SEQUENCE_ERROR * SEQUENCE_BASELINE);
        assertEquals(1, reconstructor.getEuclideanCamera(1).getViewId());

        final var ids = List.of(reconstructor.getPointIds().getFirst(), "unknown");
        final var metricPoints = reconstructor.getMetricPoints(ids);
        final var euclideanPoints = reconstructor.getEuclideanPoints(ids);
        assertNull(euclideanPoints.get(1));
        final var metricPoint = metricPoints.getFirst().getPoint();
        final var euclideanPoint = euclideanPoints.getFirst().getPoint();
        final var scale = reconstructor.getCurrentScale();
        assertEquals(scale * metricPoint.getInhomX(), euclideanPoint.getInhomX(), SEQUENCE_ERROR);
        assertEquals(scale * metricPoint.getInhomY(), euclideanPoint.getInhomY(), SEQUENCE_ERROR);
        assertEquals(scale * metricPoint.getInhomZ(), euclideanPoint.getInhomZ(), SEQUENCE_ERROR);
    }

    /**
     * Withdrawing the second view, whose adjustment fails, also undoes the scale and the Euclidean reconstruction.
     *
     * @throws Exception never.
     */
    @Test
    void processOneView_whenSecondViewWithdrawn_restoresScaleAndEuclideanReconstruction() throws Exception {
        final var scene = SequenceScene.builder().views(SEQUENCE_VIEWS).build();
        final var configuration = SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                .setBaseline(SEQUENCE_BASELINE)
                .setLocalAdjustmentEnabled(true)
                .setMaxConsecutiveFailedLocalAdjustments(1);
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        when(adjuster.getConfiguration()).thenReturn(BundleAdjusterConfiguration.make());
        when(adjuster.adjust(any())).thenThrow(new IllegalStateException());
        final var reconstructor = new KnownBaselineSparseReconstructor(
                configuration, listener, new InMemoryReconstructionStorage(), adjuster);
        reconstructor.processOneView();
        final var scale = reconstructor.getCurrentScale();

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(), anyList(),
                eq(ReconstructionFailureReason.ADJUSTMENT_FAILED), any(IllegalStateException.class));
        verify(listener).onEuclideanCameraEstimated(any(), anyInt(), anyInt(), anyDouble(), any(), any());
        assertEquals(scale, reconstructor.getCurrentScale());
        assertNull(reconstructor.getCurrentEuclideanEstimatedCamera());
        assertNull(reconstructor.getPreviousEuclideanEstimatedCamera());
        assertNull(reconstructor.getActiveEuclideanReconstructedPoints());
        assertTrue(reconstructor.getEuclideanCameras().isEmpty());
    }

    /**
     * Checks that the first two Euclidean cameras are still separated by the baseline after the local adjustment, the
     * final one or both, with and without noise.
     *
     * @param local         whether the local adjustment is enabled.
     * @param finalEnabled  whether the final adjustment is enabled.
     * @param noise         standard deviation of the noise of the samples, in pixels.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.NotAvailableException if a camera center is not available.
     */
    @ParameterizedTest
    @CsvSource({"true,false,0.0", "false,true,0.0", "true,true,0.0",
            "true,false,0.5", "false,true,0.5", "true,true,0.5"})
    void start_whenAdjusted_keepsBaseline(final boolean local, final boolean finalEnabled, final double noise)
            throws CameraException, com.irurueta.geometry.NotAvailableException {
        final var scene = SequenceScene.builder().views(ADJUSTED_VIEWS).seed(NOISY_SEQUENCE_SEED)
                .noise(noise).build();
        final var configuration = SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                .setBaseline(SEQUENCE_BASELINE)
                .setLocalAdjustmentEnabled(local)
                .setFinalAdjustmentEnabled(finalEnabled)
                .setNonRobustFundamentalMatrixEstimatorMethod(
                        com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        final var cameras = reconstructor.getEuclideanCameras();
        assertEquals(ADJUSTED_VIEWS, cameras.size());
        verify(listener, local ? atLeastOnce() : never())
                .onReconstructionAdjusted(eq(reconstructor), eq(false), anyList(), anyList());
        verify(listener, finalEnabled ? times(1) : never())
                .onReconstructionAdjusted(eq(reconstructor), eq(true), anyList(), anyList());
        final var camera1 = cameras.get(0).getCamera();
        final var camera2 = cameras.get(1).getCamera();
        camera1.decompose();
        camera2.decompose();
        assertEquals(SEQUENCE_BASELINE, camera1.getCameraCenter().distanceTo(camera2.getCameraCenter()),
                SEQUENCE_ERROR * SEQUENCE_BASELINE);
    }

    /**
     * Checks that when scaling the initial cameras fails, the process fails once, nothing is adjusted and no more views
     * are requested.
     */
    @Test
    void start_whenFailed_stops() {
        final var scene = SequenceScene.builder().views(ADJUSTED_VIEWS).build();
        final var configuration = SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                .setBaseline(SEQUENCE_BASELINE)
                .setLocalAdjustmentEnabled(true)
                .setFinalAdjustmentEnabled(true);
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var adjuster = mock(BundleAdjuster.class);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener,
                new InMemoryReconstructionStorage(), adjuster);

        try (final var euclidean = mockStatic(EuclideanReconstruction.class)) {
            euclidean.when(() -> EuclideanReconstruction.createCamera(any(), any(), anyDouble()))
                    .thenThrow(new IllegalStateException());

            reconstructor.start();
            assertFalse(reconstructor.processOneView());
        }

        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isFinished());
        verify(listener).onMetricCameraEstimated(eq(reconstructor), eq(0), eq(1), any(), any());
        verify(listener).onFail(reconstructor);
        verify(listener, never()).onFinish(reconstructor);
        verify(listener, never()).onCancel(reconstructor);
        verify(listener, times(EXPECTED_MIN_NUMBER_OF_VIEWS)).hasMoreViewsAvailable(reconstructor);
        verify(listener, times(EXPECTED_MIN_NUMBER_OF_VIEWS))
                .onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        verifyNoInteractions(adjuster);
    }

    /**
     * Checks reconstruction of general points in two views using the essential matrix.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenGeneralPointsAndEssentialMatrixWithTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

                    point3D = new InhomogeneousPoint3D(centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY, centralCommonPoint.getInhomZ() + lambdaZ);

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
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY, centralCommonPoint.getInhomZ() + lambdaZ);

                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front2);
                points3D1.add(point3D);

                // heret 3D point is in front of both cameras

                projectedPoint2b = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2b);
                projectedPoints2b.add(projectedPoint2b);
            }

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final double scale, final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(this.scale, baseline, LARGE_ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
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
     * Checks reconstruction of general points in two views using the DIAC.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenGeneralPointsAndDIACWithTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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
            Point2D projectedPoint1, projectedPoint2;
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
            }

            if (maxTriesReached) {
                continue;
            }

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final double scale, final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            if (!finished || failed) {
                continue;
            }

            // check correctness
            assertTrue(started);
            assertFalse(cancelled);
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
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that most of the points are in front of both cameras
            var valid = 0;
            var invalid = 0;
            for (var i = 0; i < numPoints1; i++) {
                if (metricReconstructedPoints.get(i).isInlier()) {
                    final var p = metricReconstructedPoints3D.get(i);
                    final var pe = euclideanReconstructedPoints3D.get(i);

                    assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                    assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                    assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                    assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
                    valid++;
                } else {
                    invalid++;
                }
            }

            assertTrue(valid >= invalid);

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(this.scale, baseline, LARGE_ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(
                        scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(
                        euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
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
     * Checks reconstruction of general points in two views using the DAQ and essential matrix with a zero principal
     * point.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenGeneralPointsAndDAQWithEssentialAndZeroPrincipalPointInTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera,
                        final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final double scale, final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(this.scale, baseline, LARGE_ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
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
     * Checks reconstruction of general points in two views using the DAQ and the essential matrix.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenGeneralPointsAndDAQWithEssentialInTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(
                    MIN_PRINCIPAL_POINT_ESSENTIAL, MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(
                    MIN_PRINCIPAL_POINT_ESSENTIAL, MAX_PRINCIPAL_POINT_ESSENTIAL);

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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            if (Math.abs(this.scale - baseline) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(this.scale, baseline, ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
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
     * Checks reconstruction of general points in two views using the DAQ.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     * @throws com.irurueta.geometry.estimators.LockedException if an estimator is locked.
     * @throws RobustEstimatorException if robust estimation fails.
     */
    @Test
    void start_whenGeneralPointsAndDAQWithTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException,
                    com.irurueta.geometry.estimators.LockedException, RobustEstimatorException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            final var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            if (maxTriesReached) {
                continue;
            }

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estMetricCam1 = this.estimatedMetricCamera1.getCamera();
            final var estMetricCam2 = this.estimatedMetricCamera2.getCamera();
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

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

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            final var transformedIntrinsic1 = transformedCamera1.getIntrinsicParameters();
            final var transformedIntrinsic2 = transformedCamera2.getIntrinsicParameters();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();

            if (Math.abs(transformedIntrinsic1.getHorizontalFocalLength() -
                    intrinsic.getHorizontalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(transformedIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(transformedIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks reconstruction of planar points in two views using the essential matrix.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenPlanarPointsAndEssentialMatrixWithTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            if (Math.abs(this.scale - baseline) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(this.scale, baseline, ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            if (!scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            if (!euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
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
     * Checks reconstruction of planar points in two views using the DIAC.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenPlanarPointsAndDIACWithTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final double scale, final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that most of the points are in front of both cameras
            var valid = 0;
            var invalid = 0;
            for (var i = 0; i < numPoints1; i++) {
                if (metricReconstructedPoints.get(i).isInlier()) {
                    final var p = metricReconstructedPoints3D.get(i);
                    final var pe = euclideanReconstructedPoints3D.get(i);

                    assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                    assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                    assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                    assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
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
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(this.scale, baseline, LARGE_ABSOLUTE_ERROR);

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
     * Checks reconstruction of planar points in two views using the DAQ and essential matrix with a zero principal
     * point.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenPlanarPointsAndDAQWithEssentialAndZeroPrincipalPointInTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final double scale, final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints1; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints1; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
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
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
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
     * Checks reconstruction of planar points in two views using the DAQ.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenPlanarPointsAndDAQWithTwoViews_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            final var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedMetricCamera1 = previousCamera;
                    estimatedMetricCamera2 = currentCamera;
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    estimatedEuclideanCamera1 = previousCamera;
                    estimatedEuclideanCamera2 = currentCamera;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    euclideanReconstructedPoints = points;
                    KnownBaselineSparseReconstructorTest.this.scale = scale;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    KnownBaselineSparseReconstructorTest.this.failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks reconstruction of general points in three views using the essential matrix, then EPnP with additional
     * camera intrinsics.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenThreeViewsWithEPnPAndAdditionalCameraIntrinsics_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < NUMBER_OF_VIEWS;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix =
                                estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertNotSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();
            final var estEuclideanCam3 = this.estimatedEuclideanCamera3.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();
            estEuclideanCam3.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;
            if (metricReconstructedPoints.size() != numReconstructedPoints) {
                continue;
            }

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();
            final var euclideanCenter3 = estEuclideanCam3.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();
            final var euclideanIntrinsic3 = estEuclideanCam3.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();
            final var euclideanRotation3 = estEuclideanCam3.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            if (Math.abs(this.scale - baseline) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(this.scale, baseline, ABSOLUTE_ERROR);
            if (Math.abs(scale2 - baseline) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scale2, baseline, ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start),
                        LARGE_ABSOLUTE_ERROR));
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
                if (!points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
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
     * Checks reconstruction of general points in three views using the essential matrix, then EPnP and the DAQ.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenThreeViewsWithEPnPAndDAQ_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < NUMBER_OF_VIEWS;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix =
                                estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertEquals(reconstructor.getCurrentScale(), scale2, 0.0);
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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertNotSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();
            final var estEuclideanCam3 = this.estimatedEuclideanCamera3.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();
            estEuclideanCam3.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();
            final var euclideanCenter3 = estEuclideanCam3.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();
            final var euclideanIntrinsic3 = estEuclideanCam3.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();
            final var euclideanRotation3 = estEuclideanCam3.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            if (Math.abs(this.scale - baseline) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(this.scale, baseline, ABSOLUTE_ERROR);
            if (Math.abs(scale2 - baseline) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scale2, baseline, ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            if (Math.abs(euclideanIntrinsic3.getHorizontalFocalLength()
                    - intrinsic.getHorizontalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(euclideanIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            if (Math.abs(euclideanIntrinsic3.getVerticalFocalLength()
                    - intrinsic.getVerticalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(euclideanIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start),
                        LARGE_ABSOLUTE_ERROR));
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
                if (!points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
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
     * Checks reconstruction of general points in three views using the essential matrix, then EPnP and the DIAC.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenThreeViewsWithEPnPAndDIAC_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            reset();

            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < NUMBER_OF_VIEWS;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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
                        match.setSamples(new Sample2D[]{previousSample, currentSample});
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix =
                                estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            if (estimatedMetricCamera3 == null) {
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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertNotSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();
            final var estEuclideanCam3 = this.estimatedEuclideanCamera3.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();
            estEuclideanCam3.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            var failedIter = false;
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                if (!estMetricCam1.isPointInFrontOfCamera(p)
                        || !estMetricCam2.isPointInFrontOfCamera(p)) {
                    failedIter = true;
                    break;
                }
                if (!estEuclideanCam1.isPointInFrontOfCamera(p)
                        || !estEuclideanCam2.isPointInFrontOfCamera(p)) {
                    failedIter = true;
                    break;
                }

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            if (failedIter) {
                continue;
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(this.scale, baseline, LARGE_ABSOLUTE_ERROR);
            assertEquals(scale2, baseline, ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Checks reconstruction of general points in three views using the essential matrix, then UPnP.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenThreeViewsWithUPnP_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

                // check that 3D point is in front of both cameras
                // noinspection all
                assertTrue(front1);
                // noinspection all
                assertTrue(front2);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < NUMBER_OF_VIEWS;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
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
                        match.setSamples(new Sample2D[]{previousSample, currentSample});
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix
                                = estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final int previousViewId,
                        final int currentViewId, final EstimatedCamera previousCamera,
                        final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertNotSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();
            final var estEuclideanCam3 = this.estimatedEuclideanCamera3.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();
            estEuclideanCam3.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();
            final var euclideanCenter3 = estEuclideanCam3.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();
            final var euclideanIntrinsic3 = estEuclideanCam3.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();
            final var euclideanRotation3 = estEuclideanCam3.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(this.scale, baseline, LARGE_ABSOLUTE_ERROR);
            assertEquals(scale2, baseline, LARGE_ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            if (Math.abs(euclideanIntrinsic3.getHorizontalFocalLength()
                    - intrinsic.getHorizontalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(euclideanIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            if (Math.abs(euclideanIntrinsic3.getVerticalFocalLength()
                    - intrinsic.getVerticalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(euclideanIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start),
                        LARGE_ABSOLUTE_ERROR));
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
                if (!points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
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
     * Checks reconstruction of general points in three views using the essential matrix, then DLT.
     *
     * @throws InvalidPairOfCamerasException if the pair of cameras is degenerate.
     * @throws AlgebraException if a numerical operation fails.
     * @throws CameraException if a camera cannot be decomposed.
     * @throws com.irurueta.geometry.estimators.NotReadyException if an estimator is not ready.
     * @throws com.irurueta.geometry.NotAvailableException if camera data is not available.
     */
    @Test
    void start_whenThreeViewsWithDLT_reconstructsScene()
            throws InvalidPairOfCamerasException, AlgebraException, CameraException,
                    com.irurueta.geometry.estimators.NotReadyException, com.irurueta.geometry.NotAvailableException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new KnownBaselineSparseReconstructorConfiguration();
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

            var baseline = center1.distanceTo(center2);
            configuration.setBaseline(baseline);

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

            final var listener = new KnownBaselineSparseReconstructorListener() {
                /** Reports whether there are still views of the synthetic scene to be processed. */
                @Override
                public boolean hasMoreViewsAvailable(final KnownBaselineSparseReconstructor reconstructor) {
                    return viewCount < NUMBER_OF_VIEWS;
                }

                /** Supplies the samples of the current view obtained by projecting the scene. */
                @Override
                public void onRequestSamples(
                        final KnownBaselineSparseReconstructor reconstructor,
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

                /** Moves to the next view once the samples are accepted. */
                @Override
                public void onSamplesAccepted(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Moves to the next view once the samples are rejected. */
                @Override
                public void onSamplesRejected(
                        final KnownBaselineSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples) {
                    viewCount++;
                }

                /** Supplies the matches between the samples of the previous and current views. */
                @Override
                public void onRequestMatches(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<Sample2D> allPreviousViewSamples,
                        final List<Sample2D> previousViewTrackedSamples,
                        final List<Sample2D> currentViewTrackedSamples,
                        final int previousViewId, final int currentViewId,
                        final List<MatchedSamples> matches) {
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
                        match.setSamples(new Sample2D[]{previousSample, currentSample});
                        match.setViewIds(new int[]{previousViewId, currentViewId});

                        match.setReconstructedPoint(nearestSample.getReconstructedPoint());

                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    if (KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix == null) {
                        KnownBaselineSparseReconstructorTest.this.estimatedFundamentalMatrix =
                                estimatedFundamentalMatrix;
                    } else if (estimatedFundamentalMatrix2 == null) {
                        estimatedFundamentalMatrix2 = estimatedFundamentalMatrix;
                    }
                }

                /** Keeps the cameras estimated in the metric stratum. */
                @Override
                public void onMetricCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedMetricCamera2 == null) {
                        estimatedMetricCamera1 = previousCamera;
                        estimatedMetricCamera2 = currentCamera;
                    } else if (estimatedMetricCamera3 == null) {
                        estimatedMetricCamera2 = previousCamera;
                        estimatedMetricCamera3 = currentCamera;
                    }
                }

                /** Keeps the points reconstructed in the metric stratum. */
                @Override
                public void onMetricReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    metricReconstructedPoints = points;
                }

                /** Keeps the cameras estimated in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanCameraEstimated(
                        final KnownBaselineSparseReconstructor reconstructor,
                        final int previousViewId, final int currentViewId, final double scale,
                        final EstimatedCamera previousCamera, final EstimatedCamera currentCamera) {
                    if (estimatedEuclideanCamera2 == null) {
                        estimatedEuclideanCamera1 = previousCamera;
                        estimatedEuclideanCamera2 = currentCamera;
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else if (estimatedEuclideanCamera3 == null) {
                        estimatedEuclideanCamera2 = previousCamera;
                        estimatedEuclideanCamera3 = currentCamera;
                        scale2 = scale;
                    }
                }

                /** Keeps the points reconstructed in the Euclidean stratum and the scale. */
                @Override
                public void onEuclideanReconstructedPointsEstimated(
                        final KnownBaselineSparseReconstructor reconstructor, final double scale,
                        final List<ReconstructedPoint3D> points) {
                    if (euclideanReconstructedPoints == null) {
                        KnownBaselineSparseReconstructorTest.this.scale = scale;
                    } else {
                        scale2 = scale;
                    }

                    euclideanReconstructedPoints = points;
                }

                /** Records that the reconstruction has started. */
                @Override
                public void onStart(final KnownBaselineSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that the reconstruction has finished. */
                @Override
                public void onFinish(final KnownBaselineSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that the reconstruction has been cancelled. */
                @Override
                public void onCancel(final KnownBaselineSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that the reconstruction has failed. */
                @Override
                public void onFail(final KnownBaselineSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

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
            assertNotSame(this.estimatedMetricCamera1, estimatedEuclideanCamera1);
            assertNotSame(this.estimatedMetricCamera2, estimatedEuclideanCamera2);
            assertNotSame(this.estimatedMetricCamera3, estimatedEuclideanCamera3);

            final var estEuclideanCam1 = this.estimatedEuclideanCamera1.getCamera();
            final var estEuclideanCam2 = this.estimatedEuclideanCamera2.getCamera();
            final var estEuclideanCam3 = this.estimatedEuclideanCamera3.getCamera();

            estMetricCam1.decompose();
            estMetricCam2.decompose();
            estMetricCam3.decompose();

            estEuclideanCam1.decompose();
            estEuclideanCam2.decompose();
            estEuclideanCam3.decompose();

            assertNotSame(metricReconstructedPoints, euclideanReconstructedPoints);

            final var numReconstructedPoints = numPoints1 - start + numPoints2;

            final var metricReconstructedPoints3D = new ArrayList<Point3D>();
            final var euclideanReconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numReconstructedPoints; i++) {
                metricReconstructedPoints3D.add(metricReconstructedPoints.get(i).getPoint());
                euclideanReconstructedPoints3D.add(euclideanReconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of at least 1st two cameras
            for (var i = 0; i < numReconstructedPoints; i++) {
                final var p = metricReconstructedPoints3D.get(i);
                final var pe = euclideanReconstructedPoints3D.get(i);

                assertTrue(estMetricCam1.isPointInFrontOfCamera(p));
                assertTrue(estMetricCam2.isPointInFrontOfCamera(p));

                assertTrue(estEuclideanCam1.isPointInFrontOfCamera(pe));
                assertTrue(estEuclideanCam2.isPointInFrontOfCamera(pe));
            }

            final var estimatedCenter1 = estMetricCam1.getCameraCenter();
            final var estimatedCenter2 = estMetricCam2.getCameraCenter();

            final var euclideanCenter1 = estEuclideanCam1.getCameraCenter();
            final var euclideanCenter2 = estEuclideanCam2.getCameraCenter();
            final var euclideanCenter3 = estEuclideanCam3.getCameraCenter();

            final var euclideanIntrinsic1 = estEuclideanCam1.getIntrinsicParameters();
            final var euclideanIntrinsic2 = estEuclideanCam2.getIntrinsicParameters();
            final var euclideanIntrinsic3 = estEuclideanCam3.getIntrinsicParameters();

            final var euclideanRotation1 = estEuclideanCam1.getCameraRotation();
            final var euclideanRotation2 = estEuclideanCam2.getCameraRotation();
            final var euclideanRotation3 = estEuclideanCam3.getCameraRotation();

            // transform points and cameras to account for scale change
            baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var s = baseline / estimatedBaseline;
            assertEquals(this.scale, baseline, LARGE_ABSOLUTE_ERROR);
            assertEquals(scale2, baseline, LARGE_ABSOLUTE_ERROR);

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
            assertTrue(center1.equals(euclideanCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(euclideanCenter2, LARGE_ABSOLUTE_ERROR));
            if (!center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center3.equals(euclideanCenter3, LARGE_ABSOLUTE_ERROR));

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

            assertEquals(euclideanIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(euclideanIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            if (Math.abs(euclideanIntrinsic3.getHorizontalFocalLength()
                    - intrinsic.getHorizontalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(euclideanIntrinsic3.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            if (Math.abs(euclideanIntrinsic3.getVerticalFocalLength()
                    - intrinsic.getVerticalFocalLength()) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(euclideanIntrinsic3.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(euclideanIntrinsic3.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            assertTrue(euclideanRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(euclideanRotation3.asInhomogeneousMatrix().equals(rotation3.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = start; i < numPoints1; i++) {
                if (!points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                if (!points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D1.get(i).equals(scaledReconstructionPoints3D.get(i - start), LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D1.get(i).equals(euclideanReconstructedPoints3D.get(i - start),
                        LARGE_ABSOLUTE_ERROR));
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
                if (!points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D2.get(i).equals(scaledReconstructionPoints3D.get(i + numPoints1 - start),
                        LARGE_ABSOLUTE_ERROR));
                assertTrue(points3D2.get(i).equals(euclideanReconstructedPoints3D.get(i + numPoints1 - start),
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
     * Reconstructs a sequence.
     *
     * @param scene             scene to be reconstructed.
     * @param baseline          baseline between the first two cameras.
     * @param standardDeviation standard deviation of the baseline.
     * @param finalAdjustment   whether the final adjustment is enabled.
     * @return the re-constructor, once it has finished.
     */
    private static KnownBaselineSparseReconstructor reconstruct(
            final SequenceScene scene, final double baseline, final double standardDeviation,
            final boolean finalAdjustment) {
        final var configuration = SequenceViews.configure(new KnownBaselineSparseReconstructorConfiguration(), scene)
                .setBaseline(baseline)
                .setBaselineStandardDeviation(standardDeviation)
                .setFinalAdjustmentEnabled(finalAdjustment);
        final var listener = mock(KnownBaselineSparseReconstructorListener.class);
        SequenceViews.supply(listener, scene);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration, listener);

        reconstructor.start();

        assertTrue(reconstructor.isFinished());
        return reconstructor;
    }

    /**
     * Gets the ids of the first inlier points that have a covariance.
     *
     * @param reconstructor finished re-constructor.
     * @return the ids.
     */
    private static List<String> jointIds(final KnownBaselineSparseReconstructor reconstructor) {
        return reconstructor.getMetricPoints().stream()
                .filter(point -> point.isInlier() && point.getCovariance() != null)
                .map(ReconstructedPoint3D::getId)
                .limit(JOINT_POINTS)
                .toList();
    }

    /**
     * Gets the coordinates of some points.
     *
     * @param points points.
     * @return the inhomogeneous coordinates of all points, one after another.
     */
    private static double[] coordinates(final List<ReconstructedPoint3D> points) {
        return points.stream()
                .flatMapToDouble(point -> DoubleStream.of(point.getPoint().getInhomX(),
                        point.getPoint().getInhomY(), point.getPoint().getInhomZ()))
                .toArray();
    }

    /**
     * Checks that a block of 3 x 3 elements of a covariance is the same block of a reference one multiplied by a factor.
     * The error of each element is relative to the absolute value of its expected one.
     *
     * @param reference   reference covariance.
     * @param actual      covariance being checked.
     * @param startRow    first row of the block.
     * @param startColumn first column of the block.
     * @param factor      expected factor.
     * @throws AlgebraException if the block cannot be extracted.
     */
    private static void assertScaledBlock(
            final Matrix reference, final Matrix actual, final int startRow, final int startColumn,
            final double factor) throws AlgebraException {
        final var expected = reference.getSubmatrix(startRow, startColumn, startRow + BLOCK_SIZE - 1,
                startColumn + BLOCK_SIZE - 1).multiplyByScalarAndReturnNew(factor).getBuffer();
        final var block = actual.getSubmatrix(startRow, startColumn, startRow + BLOCK_SIZE - 1,
                startColumn + BLOCK_SIZE - 1).getBuffer();
        for (var i = 0; i < expected.length; i++) {
            assertEquals(expected[i], block[i], COVARIANCE_RELATIVE_ERROR * Math.abs(expected[i]));
        }
    }

    /**
     * Gets the centres of some cameras.
     *
     * @param cameras estimated cameras, which are decomposed.
     * @return their centres.
     */
    private static List<Point3D> centres(final List<EstimatedCamera> cameras) {
        return cameras.stream()
                .map(camera -> {
                    try {
                        final var copy = camera.getCamera().copy();
                        copy.decompose();
                        return (Point3D) new InhomogeneousPoint3D(copy.getCameraCenter());
                    } catch (final CameraException | com.irurueta.geometry.NotAvailableException e) {
                        throw new IllegalStateException(e);
                    }
                })
                .toList();
    }

    /**
     * Checks that the process has failed because of an invalid scale or baseline, and that no Euclidean camera or point
     * has been delivered.
     *
     * @param reconstructor re-constructor that has been started.
     * @param listener      mocked listener of the re-constructor.
     */
    private static void assertInvalidScaleFailure(
            final KnownBaselineSparseReconstructor reconstructor,
            final KnownBaselineSparseReconstructorListener listener) {
        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isFinished());
        assertEquals(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, reconstructor.getFailureReason());
        assertNull(reconstructor.getFailureCause());
        assertEquals(UNIT_BASELINE, reconstructor.getCurrentScale(), 0.0);
        assertNull(reconstructor.getPreviousEuclideanEstimatedCamera());
        assertNull(reconstructor.getCurrentEuclideanEstimatedCamera());
        assertNull(reconstructor.getActiveEuclideanReconstructedPoints());
        // the metric reconstruction remains, but there is no Euclidean one
        final var pointIds = reconstructor.getPointIds();
        assertFalse(pointIds.isEmpty());
        assertEquals(EXPECTED_MIN_NUMBER_OF_VIEWS, reconstructor.getMetricCameras().size());
        assertTrue(reconstructor.getEuclideanCameras().isEmpty());
        assertNull(reconstructor.getEuclideanCamera(0));
        assertNull(reconstructor.getEuclideanCamera(1));
        assertTrue(reconstructor.getEuclideanPoints().isEmpty());
        assertTrue(reconstructor.getEuclideanPoints(pointIds).stream().allMatch(Objects::isNull));
        verify(listener).onFail(reconstructor);
        verify(listener).onFail(reconstructor, ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, null);
        verify(listener, never()).onEuclideanCameraEstimated(any(), anyInt(), anyInt(), anyDouble(), any(), any());
        verify(listener, never()).onEuclideanReconstructedPointsEstimated(any(), anyDouble(), any());
        verify(listener, never()).onFinish(reconstructor);
    }

    /** Clears the lifecycle flags collected by the listeners. */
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
}
