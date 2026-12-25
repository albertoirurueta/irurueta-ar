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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.junit.jupiter.api.function.Executable;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.ArgumentCaptor;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;
import java.util.Set;
import java.util.function.Supplier;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.Mockito.atLeastOnce;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;

/**
 * Tests {@link InMemoryBundleAdjuster}.
 */
class InMemoryBundleAdjusterTest {

    /**
     * Tolerance of recovered values without noise.
     */
    private static final double RECOVERY_TOLERANCE = 1e-6;

    /**
     * Tolerance of values that must be kept.
     */
    private static final double KEPT_TOLERANCE = 1e-9;

    /**
     * Noise of each coordinate of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Minimum initial error of a noisy scene, in pixels.
     */
    private static final double MIN_INITIAL_ERROR = 5.0;

    /**
     * Minimum final error of a noisy scene, in pixels.
     */
    private static final double MIN_FINAL_ERROR = 0.39;

    /**
     * Maximum final error of a noisy scene, in pixels.
     */
    private static final double MAX_FINAL_ERROR = 0.44;

    /**
     * Error of an adjustment of a scene without noise, in pixels.
     */
    private static final double NULL_ERROR = 1e-6;

    /**
     * Factor applied to the initial focal lengths when they are refined.
     */
    private static final double FOCAL_LENGTH_FACTOR = 1.05;

    /**
     * Skewness used by the tests of skewness.
     */
    private static final double SKEWNESS = 3.0;

    /**
     * Fraction of displaced samples.
     */
    private static final double DISPLACED_FRACTION = 0.05;

    /**
     * Minimum fraction of displaced samples reported as outliers.
     */
    private static final double MIN_DETECTION_RATE = 0.95;

    /**
     * Maximum fraction of other samples reported as outliers.
     */
    private static final double MAX_FALSE_RATE = 0.02;

    /**
     * Number of cameras of the default scene.
     */
    private static final int VIEWS = 5;

    /**
     * Number of points of the default scene.
     */
    private static final int POINTS = 200;

    /**
     * Number of points shared by a pair of cameras that are not connected to the rest.
     */
    private static final int ISOLATED_POINTS = 10;

    /**
     * Number of points observed by a camera that shares its centre with another one.
     */
    private static final int SHARED_CENTRE_POINTS = 20;

    /**
     * Number of coincident points that leave a camera partially undetermined.
     */
    private static final int COINCIDENT_POINTS = 6;

    /**
     * Held point.
     */
    private static final int HELD_POINT = 7;

    /**
     * Displacement of the coordinates of a single displaced sample, in pixels.
     */
    private static final double DISPLACEMENT = 40.0;

    /**
     * Tiny outlier factor, which makes almost every noisy sample an outlier.
     */
    private static final double TINY_OUTLIER_FACTOR = 1e-9;

    /**
     * Focal length very different from the exact one.
     */
    private static final double WRONG_FOCAL_LENGTH = 500.0;

    /**
     * Half of the progress.
     */
    private static final float HALF_PROGRESS = 0.5f;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int COORDINATES = 3;

    /**
     * Position of the camera held by the caller.
     */
    private static final int HELD_VIEW = 3;

    /**
     * Position of the camera following the held one.
     */
    private static final int NEXT_VIEW = 4;

    /**
     * Number of points held in the test of held points.
     */
    private static final int HELD_POINTS = 3;

    /**
     * Size of the covariance of the pose of a camera.
     */
    private static final int POSE_COVARIANCE_SIZE = 6;

    /**
     * Size of the covariance of a camera with refined intrinsics.
     */
    private static final int FULL_COVARIANCE_SIZE = 11;

    /**
     * Maximum duration of the adjustment of the large scene, in seconds.
     */
    private static final int TIMEOUT_SECONDS = 30;

    /**
     * Number of views of the large scene.
     */
    private static final int LARGE_VIEWS = 20;

    /**
     * Number of points of the large scene.
     */
    private static final int LARGE_POINTS = 2000;

    /**
     * Number of views of each point of the large scene.
     */
    private static final int LARGE_VIEWS_PER_POINT = 5;

    /**
     * Number of views which is too low to refine intrinsics per view.
     */
    private static final int TOO_FEW_VIEWS_PER_VIEW = 7;

    /**
     * Number of views which is enough to refine intrinsics per view.
     */
    private static final int ENOUGH_VIEWS_PER_VIEW = 10;

    /**
     * Number of points giving as many coordinates as parameters with 2 views.
     */
    private static final int TIGHT_POINTS = 5;

    /**
     * Number of points of the scene used to measure the dispersion of a point.
     */
    private static final int DISPERSION_POINTS = 30;

    /**
     * Number of noisy repetitions used to measure the dispersion of a point.
     */
    private static final int REPETITIONS = 300;

    /**
     * Maximum ratio between a covariance and the measured dispersion.
     */
    private static final double MAX_DISPERSION_RATIO = 1.5;

    /**
     * Number of points seen only by the cameras of a separate group.
     */
    private static final int SEPARATE_POINTS = 40;

    /**
     * Smallest number of points that two views can adjust.
     */
    private static final int MINIMAL_POINTS = 6;

    /**
     * Number of samples kept in the second view, of which some are displaced.
     */
    private static final int KEPT_SAMPLES = 8;

    /**
     * Number of displaced samples of the second view, which leave it with too few samples.
     */
    private static final int DISPLACED_SAMPLES = 3;

    /**
     * Displacement, in pixels, of the displaced samples of the second view.
     */
    private static final double LARGE_DISPLACEMENT = 50.0;

    /**
     * Checks that a new adjuster has the default configuration, no listener and is not locked.
     */
    @Test
    void constructor_whenNoArguments_setsDefaults() {
        final var adjuster = new InMemoryBundleAdjuster();

        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_ITERATIONS,
                adjuster.getConfiguration().getMaxIterations());
        assertNull(adjuster.getListener());
        assertFalse(adjuster.isLocked());
    }

    /**
     * Checks that the given configuration is set.
     */
    @Test
    void constructor_whenConfiguration_setsIt() {
        final var configuration = BundleAdjusterConfiguration.make();

        final var adjuster = new InMemoryBundleAdjuster(configuration);

        assertSame(configuration, adjuster.getConfiguration());
        assertNull(adjuster.getListener());
    }

    /**
     * Checks that the given listener is set, together with a default configuration.
     */
    @Test
    void constructor_whenListener_setsIt() {
        final var listener = mock(BundleAdjusterListener.class);

        final var adjuster = new InMemoryBundleAdjuster(listener);

        assertSame(listener, adjuster.getListener());
        assertNotNull(adjuster.getConfiguration());
    }

    /**
     * Checks that the given configuration and listener are set.
     */
    @Test
    void constructor_whenConfigurationAndListener_setsThem() {
        final var configuration = BundleAdjusterConfiguration.make();
        final var listener = mock(BundleAdjusterListener.class);

        final var adjuster = new InMemoryBundleAdjuster(configuration, listener);

        assertSame(configuration, adjuster.getConfiguration());
        assertSame(listener, adjuster.getListener());
    }

    /**
     * Checks that a scene without noise is recovered exactly, without modifying the input.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenNoNoise_recoversGroundTruth() throws Exception {
        final var scene = BundleAdjustmentScene.builder().build();
        final var input = scene.createInput();
        final var copy = scene.createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertTrue(result.isConverged());
        assertPoints(scene.getTruePoints(), result, RECOVERY_TOLERANCE);
        assertCentres(scene.getTrueCentres(), result, RECOVERY_TOLERANCE);
        assertInputUnchanged(copy, input);
    }

    /**
     * Checks that the error of a noisy scene is reduced to the level of its noise.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenNoise_reachesNoiseLevel() throws Exception {
        final var input = noisyScene().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertTrue(result.isConverged());
        assertNoiseErrors(result);
        assertFalse(result.isCovarianceAvailable());
        assertTrue(result.getOutliers().isEmpty());
        assertTrue(result.getUndeterminedViewIds().isEmpty());
        assertTrue(result.getUndeterminedPoints().isEmpty());
    }

    /**
     * Checks that a sample with zero weight has no effect on the result.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenZeroWeight_ignoresSample() throws Exception {
        final var scene = noisyScene();
        final var weighted = scene.createInput();
        weighted.samples().forEach(sample -> sample.setQualityScore(1.0));
        final var ignored = weighted.samples().getFirst();
        ignored.setQualityScore(0.0);
        move(ignored, DISPLACEMENT, DISPLACEMENT);
        final var reduced = scene.createInput();
        final var configuration = BundleAdjusterConfiguration.make().setQualityScoresUsed(true);
        reduced.samples().forEach(sample -> sample.setQualityScore(1.0));

        final var result = adjust(configuration, weighted);
        final var expected = new InMemoryBundleAdjuster(configuration).adjust(new InMemoryBundleAdjusterInput(
                reduced.cameras(), reduced.points(), reduced.samples().subList(1, reduced.samples().size())));

        assertPoints(expected.getPoints().stream().map(ReconstructedPoint3D::getPoint).toList(), result,
                RECOVERY_TOLERANCE);
        assertEquals(expected.getFinalError(), result.getFinalError(), RECOVERY_TOLERANCE);
        for (var i = 0; i < VIEWS; i++) {
            assertCameraEquals(expected.getCameras().get(i).getCamera(), result.getCameras().get(i).getCamera(),
                    RECOVERY_TOLERANCE);
        }
    }

    /**
     * Checks that refined intrinsic parameters recover the exact focal length.
     *
     * @param mode      how intrinsic parameters are refined.
     * @param views     number of views of the scene.
     * @param scattered whether the targets of the scene are scattered.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @CsvSource({"SHARED,5,false", "PER_VIEW,10,true"})
    void adjust_whenIntrinsicsRefined_recoversFocalLength(
            final BundleAdjusterIntrinsicsMode mode, final int views, final boolean scattered) throws Exception {
        final var builder = BundleAdjustmentScene.builder().views(views).focalLengthFactor(FOCAL_LENGTH_FACTOR);
        final var scene = (scattered ? builder.scatteredTargets() : builder).build();

        final var result = adjust(BundleAdjusterConfiguration.make().setIntrinsicsMode(mode), scene.createInput());

        assertTrue(result.isConverged());
        for (final var camera : result.getCameras()) {
            final var intrinsics = intrinsics(camera.getCamera());
            assertEquals(1.0, intrinsics.getHorizontalFocalLength() / BundleAdjustmentScene.FOCAL_LENGTH,
                    RECOVERY_TOLERANCE);
            assertEquals(1.0, intrinsics.getVerticalFocalLength() / BundleAdjustmentScene.FOCAL_LENGTH,
                    RECOVERY_TOLERANCE);
            assertEquals(0.0, intrinsics.getSkewness(), KEPT_TOLERANCE);
        }
    }

    /**
     * Checks that fixed intrinsic parameters are not modified.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenIntrinsicsFixed_keepsThem() throws Exception {
        final var scene = BundleAdjustmentScene.builder().focalLengthFactor(FOCAL_LENGTH_FACTOR).build();

        final var result = adjust(BundleAdjusterConfiguration.make(), scene.createInput());

        for (final var camera : result.getCameras()) {
            final var intrinsics = intrinsics(camera.getCamera());
            assertEquals(FOCAL_LENGTH_FACTOR * BundleAdjustmentScene.FOCAL_LENGTH,
                    intrinsics.getHorizontalFocalLength(), RECOVERY_TOLERANCE);
            assertEquals(0.0, intrinsics.getSkewness(), KEPT_TOLERANCE);
        }
    }

    /**
     * Checks that a refined skewness recovers its exact value.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenSkewnessRefined_recoversIt() throws Exception {
        final var scene = BundleAdjustmentScene.builder().skewness(SKEWNESS).build();

        final var result = adjust(BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setSkewnessRefined(true), scene.createInput());

        assertTrue(result.isConverged());
        for (final var camera : result.getCameras()) {
            assertEquals(SKEWNESS, intrinsics(camera.getCamera()).getSkewness(), RECOVERY_TOLERANCE);
        }
    }

    /**
     * Checks that each camera keeps its own skewness when it is not refined.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenSharedSkewnessNotRefined_keepsEachOwnSkewness() throws Exception {
        final var scene = BundleAdjustmentScene.builder().initialSkewness(SKEWNESS).build();
        final var input = scene.createInput();
        final var first = input.cameras().getFirst().getCamera();
        final var intrinsics = intrinsics(first);
        intrinsics.setSkewness(2.0 * SKEWNESS);
        first.setIntrinsicParameters(intrinsics);

        final var result = adjust(BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED), input);

        assertEquals(2.0 * SKEWNESS, intrinsics(result.getCameras().getFirst().getCamera()).getSkewness(),
                KEPT_TOLERANCE);
        assertEquals(SKEWNESS, intrinsics(result.getCameras().get(1).getCamera()).getSkewness(), KEPT_TOLERANCE);
    }

    /**
     * Checks that the adjustment starts from the given intrinsic parameters.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenInitialIntrinsicsGiven_startsFromThem() throws Exception {
        final var scene = BundleAdjustmentScene.builder().initialSkewness(SKEWNESS).build();
        final var exact = new PinholeCameraIntrinsicParameters(BundleAdjustmentScene.FOCAL_LENGTH,
                BundleAdjustmentScene.FOCAL_LENGTH, BundleAdjustmentScene.PRINCIPAL_POINT_X,
                BundleAdjustmentScene.PRINCIPAL_POINT_Y, 0.0);

        final var result = adjust(BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setInitialIntrinsics(exact),
                scene.createInput());

        assertTrue(result.isConverged());
        assertEquals(0.0, result.getFinalError(), NULL_ERROR);
        for (final var camera : result.getCameras()) {
            assertEquals(0.0, intrinsics(camera.getCamera()).getSkewness(), KEPT_TOLERANCE);
        }
    }

    /**
     * Checks that the reference camera and the scale of the reconstruction are kept.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenFinished_keepsReference() throws Exception {
        final var input = noisyScene().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertCameraEquals(input.cameras().getFirst().getCamera(), result.getCameras().getFirst().getCamera(),
                KEPT_TOLERANCE);
        assertDistanceKept(input, result, 0, 1);
    }

    /**
     * Checks that a held camera is not modified.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenCameraHeld_keepsIt() throws Exception {
        final var input = noisyScene().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make()
                .setHeldViewIds(Set.of(BundleAdjustmentScene.viewId(HELD_VIEW))), input);

        assertCameraEquals(input.cameras().get(HELD_VIEW).getCamera(), result.getCameras().get(HELD_VIEW).getCamera(),
                KEPT_TOLERANCE);
        assertDistanceKept(input, result, HELD_VIEW, NEXT_VIEW);
        assertTrue(result.isConverged());
    }

    /**
     * Checks that a held point is not modified.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenPointHeld_keepsIt() throws Exception {
        final var input = noisyScene().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make().setHeldPoints(Set.of(HELD_POINT)), input);

        assertKept(input.points().get(HELD_POINT), result.getPoints().get(HELD_POINT));
        assertCameraEquals(input.cameras().getFirst().getCamera(), result.getCameras().getFirst().getCamera(),
                KEPT_TOLERANCE);
    }

    /**
     * Checks that the first camera is also held when only points are held.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenOnlyPointsHeld_holdsFirstCameraAndPoints() throws Exception {
        final var input = noisyScene().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make().setHeldPoints(Set.of(0, 1, 2)), input);

        assertTrue(result.isConverged());
        for (var i = 0; i < HELD_POINTS; i++) {
            assertKept(input.points().get(i), result.getPoints().get(i));
        }
        assertCameraEquals(input.cameras().getFirst().getCamera(), result.getCameras().getFirst().getCamera(),
                KEPT_TOLERANCE);
        assertTrue(result.getFinalError() < result.getInitialError());
    }

    /**
     * Checks that only points are refined when every camera is held.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenAllCamerasHeld_refinesOnlyPoints() throws Exception {
        final var input = noisyScene().createInput();
        final var viewIds = Set.of(BundleAdjustmentScene.viewId(0), BundleAdjustmentScene.viewId(1),
                BundleAdjustmentScene.viewId(2), BundleAdjustmentScene.viewId(3), BundleAdjustmentScene.viewId(4));

        final var result = adjust(BundleAdjusterConfiguration.make().setHeldViewIds(viewIds)
                .setCovariancesKept(true), input);

        assertTrue(result.isConverged());
        assertTrue(result.getFinalError() < result.getInitialError());
        assertTrue(result.isCovarianceAvailable());
        for (var i = 0; i < VIEWS; i++) {
            assertCameraEquals(input.cameras().get(i).getCamera(), result.getCameras().get(i).getCamera(), 0.0);
            assertNull(result.getCameras().get(i).getCovariance());
        }
    }

    /**
     * Checks that displaced samples are detected as outliers.
     *
     * @param seed seed of the scene.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @CsvSource({"1", "2", "3", "4", "5"})
    void adjust_whenOutliers_leavesThemOut(final long seed) throws Exception {
        final var input = BundleAdjustmentScene.builder().seed(seed).noise(NOISE)
                .displacedFraction(DISPLACED_FRACTION).build().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make().setOutliersIgnored(true), input);

        final var displaced = input.displacedSamples().size();
        final var detected = result.getOutliers().stream().filter(input.displacedSamples()::contains).count();
        final var others = input.samples().size() - displaced;
        assertTrue(detected >= MIN_DETECTION_RATE * displaced);
        assertTrue(result.getOutliers().size() - detected <= MAX_FALSE_RATE * others);
    }

    /**
     * Checks that no outliers are reported when they are not ignored.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenOutliersNotIgnored_reportsNone() throws Exception {
        final var input = BundleAdjustmentScene.builder().noise(NOISE).displacedFraction(DISPLACED_FRACTION).build()
                .createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertTrue(result.getOutliers().isEmpty());
    }

    /**
     * Checks that no outliers are reported for a scene without noise.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenNoNoiseAndOutliersIgnored_reportsNone() throws Exception {
        final var input = BundleAdjustmentScene.builder().build().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make().setOutliersIgnored(true), input);

        assertTrue(result.getOutliers().isEmpty());
        assertTrue(result.isConverged());
    }

    /**
     * Checks that a point left undetermined by its outliers keeps its initial value.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenOutliersLeavePointUndetermined_keepsItsInitialValue() throws Exception {
        final var scene = BundleAdjustmentScene.builder().build();
        final var point = scene.addPoint(0, 1);
        final var input = scene.createInput();
        final var displaced = input.samples().getLast();
        move(displaced, DISPLACEMENT, DISPLACEMENT);

        final var result = adjust(BundleAdjusterConfiguration.make().setOutliersIgnored(true), input);

        assertTrue(result.getOutliers().contains(displaced));
        assertEquals(Set.of(point), result.getUndeterminedPoints());
        assertKept(input.points().get(point), result.getPoints().get(point));
        assertTrue(result.isConverged());
    }

    /**
     * Checks that the result is not converged when too few samples remain after removing outliers.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenNotEnoughDataAfterOutliers_isNotConverged() throws Exception {
        final var input = noisyScene().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make().setOutliersIgnored(true)
                .setOutlierFactor(TINY_OUTLIER_FACTOR).setCovariancesKept(true), input);

        assertFalse(result.isConverged());
        assertFalse(result.isCovarianceAvailable());
        assertTrue(result.getOutliers().isEmpty());
        assertNoiseErrors(result);
        assertTrue(result.getNumberOfPasses() > 0);
    }

    /**
     * Checks that initial values are returned when there is not enough data.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenNotEnoughData_returnsInitialValues() throws Exception {
        final var input = BundleAdjustmentScene.builder().views(2).sharedReferenceCentre().build().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertFalse(result.isConverged());
        assertTrue(Double.isNaN(result.getInitialError()));
        assertTrue(Double.isNaN(result.getFinalError()));
        assertEquals(0, result.getNumberOfPasses());
        assertEquals(Set.of(BundleAdjustmentScene.viewId(0), BundleAdjustmentScene.viewId(1)),
                result.getUndeterminedViewIds());
        assertEquals(POINTS, result.getUndeterminedPoints().size());
        assertKept(input.points().getFirst(), result.getPoints().getFirst());
        assertCameraEquals(input.cameras().get(1).getCamera(), result.getCameras().get(1).getCamera(), 0.0);
    }

    /**
     * Checks that the next two views are the reference when the first one is left out.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenFirstViewLeftOut_usesTheNextTwoAsReference() throws Exception {
        final var input = noisyScene().createInput();
        final var samples = new ArrayList<>(input.samples());
        final var firstViewId = BundleAdjustmentScene.viewId(0);
        final var ofFirstView = samples.stream().filter(sample -> sample.getViewId() == firstViewId).toList();
        samples.removeAll(ofFirstView.subList(2, ofFirstView.size()));

        final var result = new InMemoryBundleAdjuster().adjust(
                new InMemoryBundleAdjusterInput(input.cameras(), input.points(), samples));

        assertEquals(Set.of(firstViewId), result.getUndeterminedViewIds());
        assertCameraEquals(input.cameras().get(1).getCamera(), result.getCameras().get(1).getCamera(),
                KEPT_TOLERANCE);
        assertDistanceKept(input, result, 1, 2);
        assertTrue(result.isConverged());
    }

    /**
     * Checks that the next view fixes the scale when the reference views share their centre.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenReferenceViewsShareCentre_usesTheNextViewForScale() throws Exception {
        final var input = BundleAdjustmentScene.builder().sharedReferenceCentre().build().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertTrue(result.isConverged());
        assertEquals(0.0, result.getFinalError(), NULL_ERROR);
        assertDistanceKept(input, result, 0, 2);
    }

    /**
     * Checks that a group of cameras that shares no points with the reference, and has a single held camera, is left
     * out, because nothing would keep its scale, and that the scale of the rest is kept.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenHeldViewsShareNoPoints_leavesOutTheGroupWithoutScale() throws Exception {
        final var scene = BundleAdjustmentScene.builder().build();
        final var held = scene.addCamera(-0.4, 0.2, 0.0);
        final var other1 = scene.addCamera(0.4, -0.2, 0.0);
        final var other2 = scene.addCamera(0.1, 0.3, 0.2);
        for (var i = 0; i < SEPARATE_POINTS; i++) {
            scene.addPoint(held, other1, other2);
        }
        final var input = scene.createInput();
        final var configuration = BundleAdjusterConfiguration.make().setCovariancesKept(true)
                .setHeldViewIds(Set.of(BundleAdjustmentScene.viewId(0), BundleAdjustmentScene.viewId(held)));

        final var result = adjust(configuration, input);

        assertTrue(result.isConverged());
        assertTrue(result.isCovarianceAvailable());
        assertEquals(Set.of(BundleAdjustmentScene.viewId(other1), BundleAdjustmentScene.viewId(other2)),
                result.getUndeterminedViewIds());
        assertEquals(SEPARATE_POINTS, result.getUndeterminedPoints().size());
        assertDistanceKept(input, result, 0, 1);
        assertPoints(scene.getTruePoints().subList(0, POINTS), result, RECOVERY_TOLERANCE);
    }

    /**
     * Checks that a camera without samples does not make the input invalid: it is reported as undetermined.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenCameraHasNoSamples_reportsItUndetermined() throws Exception {
        final var scene = BundleAdjustmentScene.builder().views(2).points(MINIMAL_POINTS).build();
        final var withoutSamples = scene.addCamera(0.3, 0.1, 0.0);
        final var input = scene.createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertTrue(result.isConverged());
        assertEquals(Set.of(BundleAdjustmentScene.viewId(withoutSamples)), result.getUndeterminedViewIds());
        assertCameraEquals(input.cameras().get(withoutSamples).getCamera(),
                result.getCameras().get(withoutSamples).getCamera(), 0.0);
    }

    /**
     * Checks that, when outliers leave the second view without enough samples, the next view keeps the scale with the
     * initial distance between its centre and the one of the first view.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenScaleViewLeftOutAfterOutliers_keepsInitialDistanceOfNewPair() throws Exception {
        final var input = noisyScene().createInput();
        final var secondViewId = BundleAdjustmentScene.viewId(1);
        final var ofSecondView = input.samples().stream().filter(sample -> sample.getViewId() == secondViewId)
                .toList();
        final var samples = new ArrayList<>(input.samples());
        samples.removeAll(ofSecondView.subList(KEPT_SAMPLES, ofSecondView.size()));
        ofSecondView.subList(0, DISPLACED_SAMPLES)
                .forEach(sample -> move(sample, LARGE_DISPLACEMENT, -LARGE_DISPLACEMENT));

        final var result = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make().setOutliersIgnored(true))
                .adjust(new InMemoryBundleAdjusterInput(input.cameras(), input.points(), samples));

        assertTrue(result.isConverged());
        assertEquals(Set.of(secondViewId), result.getUndeterminedViewIds());
        assertTrue(result.getOutliers().containsAll(ofSecondView.subList(0, DISPLACED_SAMPLES)));
        assertCameraEquals(input.cameras().getFirst().getCamera(), result.getCameras().getFirst().getCamera(),
                KEPT_TOLERANCE);
        assertCameraEquals(input.cameras().get(1).getCamera(), result.getCameras().get(1).getCamera(), 0.0);
        assertDistanceKept(input, result, 0, 2);
    }

    /**
     * Checks that undetermined cameras and points keep their initial values.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenUnderDetermined_keepsInitialValue() throws Exception {
        final var scene = BundleAdjustmentScene.builder().build();
        final var singleSamplePoint = scene.addPoint(0);
        final var sharedCentreCamera = scene.addCameraWithCentreOf(0);
        for (var i = 0; i < SHARED_CENTRE_POINTS; i++) {
            scene.addSample(sharedCentreCamera, i);
        }
        final var noParallaxPoint = scene.addPoint(0, sharedCentreCamera);
        final var twoSamplesCamera = scene.addCamera(0.3, 0.1, 0.0);
        scene.addSample(twoSamplesCamera, 0);
        scene.addSample(twoSamplesCamera, 1);
        final var isolated1 = scene.addCamera(-0.4, 0.2, 0.0);
        final var isolated2 = scene.addCamera(0.4, -0.2, 0.0);
        final var expectedPoints = new ArrayList<>(List.of(singleSamplePoint, noParallaxPoint));
        for (var i = 0; i < ISOLATED_POINTS; i++) {
            expectedPoints.add(scene.addPoint(isolated1, isolated2));
        }
        final var input = scene.createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertTrue(result.isConverged());
        assertEquals(0.0, result.getFinalError(), NULL_ERROR);
        assertEquals(Set.of(BundleAdjustmentScene.viewId(twoSamplesCamera), BundleAdjustmentScene.viewId(isolated1),
                BundleAdjustmentScene.viewId(isolated2)), result.getUndeterminedViewIds());
        assertEquals(Set.copyOf(expectedPoints), result.getUndeterminedPoints());
        for (final var point : expectedPoints) {
            assertKept(input.points().get(point), result.getPoints().get(point));
        }
        for (final var camera : List.of(twoSamplesCamera, isolated1, isolated2)) {
            assertCameraEquals(input.cameras().get(camera).getCamera(), result.getCameras().get(camera).getCamera(),
                    0.0);
        }
        assertPoints(scene.getTruePoints().subList(0, POINTS), result, RECOVERY_TOLERANCE);
    }

    /**
     * Checks that a point at infinity, which cannot be adjusted, keeps its value.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenPointAtInfinity_keepsItsInitialValue() throws Exception {
        final var input = noisyScene().createInput();
        input.points().get(HELD_POINT).setPoint(new HomogeneousPoint3D(1.0, 0.0, 0.0, 0.0));

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertEquals(Set.of(HELD_POINT), result.getUndeterminedPoints());
        final var point = (HomogeneousPoint3D) result.getPoints().get(HELD_POINT).getPoint();
        assertEquals(1.0, point.getHomX(), 0.0);
        assertEquals(0.0, point.getHomW(), 0.0);
        assertTrue(result.isConverged());
    }

    /**
     * Checks that the best solution found is kept when the adjustment does not converge.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenNotConverged_keepsBest() throws Exception {
        final var input = noisyScene().createInput();

        final var result = adjust(BundleAdjusterConfiguration.make().setMaxIterations(1), input);

        assertFalse(result.isConverged());
        assertTrue(result.getFinalError() <= result.getInitialError());
    }

    /**
     * Checks that initial values are returned when a non converged solution is worse.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenNotConvergedAndWorse_returnsInitialValues() throws Exception {
        final var input = noisyScene().createInput();
        final var wrong = new PinholeCameraIntrinsicParameters(WRONG_FOCAL_LENGTH, WRONG_FOCAL_LENGTH, 0.0, 0.0,
                0.0);

        final var result = adjust(BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setInitialIntrinsics(wrong)
                .setMaxIterations(1), input);

        assertFalse(result.isConverged());
        assertEquals(result.getInitialError(), result.getFinalError(), 0.0);
        assertKept(input.points().getFirst(), result.getPoints().getFirst());
        assertCameraEquals(input.cameras().get(2).getCamera(), result.getCameras().get(2).getCamera(), 0.0);
    }

    /**
     * Checks that covariances are available when requested, without changing the solution.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenCovarianceRequested_isAvailable() throws Exception {
        final var input = noisyScene().createInput();
        final var expected = adjust(BundleAdjusterConfiguration.make(), noisyScene().createInput());

        final var result = adjust(BundleAdjusterConfiguration.make().setCovariancesKept(true), input);

        assertTrue(result.isCovarianceAvailable());
        assertNoiseErrors(result);
        assertTrue(result.getNumberOfPasses() >= 1);
        assertEquals(expected.getNumberOfPasses(), result.getNumberOfPasses());
        assertEquals(expected.getInitialError(), result.getInitialError(), 0.0);
        assertEquals(expected.getFinalError(), result.getFinalError(), KEPT_TOLERANCE);
        for (final var point : result.getPoints()) {
            assertCovariance(point.getCovariance(), COORDINATES);
        }
        // the reference camera is held, so it has no covariance
        assertNull(result.getCameras().getFirst().getCovariance());
        for (final var camera : result.getCameras().subList(1, VIEWS)) {
            assertNotNull(camera.getCovariance());
            assertEquals(POSE_COVARIANCE_SIZE, camera.getCovariance().getRows());
            assertSymmetric(camera.getCovariance());
        }
    }

    /**
     * Checks that no covariance is returned when it is not requested.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenCovarianceNotRequested_hasNone() throws Exception {
        final var input = noisyScene().createInput();
        final var covariance = Matrix.identity(COORDINATES, COORDINATES);
        input.points().forEach(point -> point.setCovariance(covariance));
        input.cameras().forEach(camera -> camera.setCovariance(covariance));

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertFalse(result.isCovarianceAvailable());
        result.getPoints().forEach(point -> assertNull(point.getCovariance()));
        result.getCameras().forEach(camera -> assertNull(camera.getCovariance()));
    }

    /**
     * Checks that a held camera with shared intrinsics has a covariance with a null pose block.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenHeldCameraWithSharedIntrinsics_hasCovarianceWithNullPose() throws Exception {
        final var result = adjust(BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setCovariancesKept(true),
                noisyScene().createInput());

        final var covariance = result.getCameras().getFirst().getCovariance();
        assertEquals(FULL_COVARIANCE_SIZE, covariance.getRows());
        assertSymmetric(covariance);
        for (var i = 0; i < POSE_COVARIANCE_SIZE; i++) {
            assertEquals(0.0, covariance.getElementAt(i, i), 0.0);
        }
        assertTrue(covariance.getElementAt(POSE_COVARIANCE_SIZE, POSE_COVARIANCE_SIZE) > 0.0);
    }

    /**
     * Checks that the solution is kept when its covariance cannot be computed.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenCovarianceCannotBeComputed_keepsSolution() throws Exception {
        final var scene = noisyScene();
        final var input = degenerateInput();
        final var configuration = BundleAdjusterConfiguration.make().setCovariancesKept(true);
        final var adjuster = new InMemoryBundleAdjuster(configuration);

        final var result = adjuster.adjust(input);

        assertTrue(result.isConverged());
        assertFalse(result.isCovarianceAvailable());
        result.getPoints().forEach(point -> assertNull(point.getCovariance()));
        result.getCameras().forEach(camera -> assertNull(camera.getCovariance()));

        final var reused = adjuster.adjust(scene.createInput().toInput());
        assertTrue(reused.isCovarianceAvailable());
    }

    /**
     * Checks that the covariance of a point matches its dispersion over repeated noise.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenRepeatedNoise_covarianceMatchesDispersion() throws Exception {
        final var scene = BundleAdjustmentScene.builder().points(DISPERSION_POINTS).build();
        final var samples = new double[REPETITIONS][];
        final var covariances = new double[COORDINATES];
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make().setCovariancesKept(true));
        for (var repetition = 0; repetition < REPETITIONS; repetition++) {
            final var input = scene.createInput();
            final var randomizer = new GaussianRandomizer(new Random(repetition));
            input.samples().forEach(sample ->
                    move(sample, NOISE * randomizer.nextDouble(), NOISE * randomizer.nextDouble()));

            final var point = adjuster.adjust(input.toInput()).getPoints().getFirst();

            samples[repetition] = new double[]{point.getPoint().getInhomX(), point.getPoint().getInhomY(),
                    point.getPoint().getInhomZ()};
            for (var i = 0; i < COORDINATES; i++) {
                covariances[i] += point.getCovariance().getElementAt(i, i) / REPETITIONS;
            }
        }

        for (var i = 0; i < COORDINATES; i++) {
            final var coordinate = i;
            final var mean = Arrays.stream(samples).mapToDouble(sample -> sample[coordinate]).average().orElseThrow();
            final var variance = Arrays.stream(samples)
                    .mapToDouble(sample -> (sample[coordinate] - mean) * (sample[coordinate] - mean)).sum()
                    / (REPETITIONS - 1);
            final var ratio = covariances[i] / variance;
            assertTrue(ratio < MAX_DISPERSION_RATIO && ratio > 1.0 / MAX_DISPERSION_RATIO,
                    "coordinate " + i + " ratio " + ratio);
        }
    }

    /**
     * Checks that the listener is notified of the start, increasing progress and end.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenFinished_notifiesIncreasingProgress() throws Exception {
        final var listener = mock(BundleAdjusterListener.class);
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make().setOutliersIgnored(true)
                .setCovariancesKept(true), listener);

        adjuster.adjust(BundleAdjustmentScene.builder().noise(NOISE).displacedFraction(DISPLACED_FRACTION).build()
                .createInput().toInput());

        final var captor = ArgumentCaptor.forClass(Float.class);
        verify(listener, atLeastOnce()).onAdjustProgressChange(any(), captor.capture());
        final var values = captor.getAllValues();
        for (var i = 1; i < values.size(); i++) {
            assertTrue(values.get(i) > values.get(i - 1));
        }
        assertEquals(1.0f, values.getLast(), 0.0f);
        assertTrue(values.get(values.size() - 2) < 1.0f);
        verify(listener, times(1)).onAdjustStart(adjuster);
        verify(listener, times(1)).onAdjustEnd(adjuster);
    }

    /**
     * Checks that cancelling on progress stops the adjustment.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenCancelled_stops() throws Exception {
        final var listener = mock(BundleAdjusterListener.class);
        final var adjuster = new InMemoryBundleAdjuster(listener);
        cancelOnProgressOver(listener, 0.0f);
        final var input = noisyScene().createInput().toInput();

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));

        verify(listener, never()).onAdjustEnd(any());
        verify(listener, times(1)).onAdjustProgressChange(any(), anyFloat());
        assertFalse(adjuster.isLocked());
    }

    /**
     * Checks that cancelling on start stops the adjustment before any progress.
     */
    @Test
    void adjust_whenCancelledOnStart_stops() {
        final var listener = mock(BundleAdjusterListener.class);
        final var adjuster = new InMemoryBundleAdjuster(listener);
        doAnswer(invocation -> {
            adjuster.cancel();
            return null;
        }).when(listener).onAdjustStart(adjuster);
        final var input = noisyScene().createInput().toInput();

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));

        verify(listener, never()).onAdjustProgressChange(any(), anyFloat());
    }

    /**
     * Checks that a cancelled adjuster can be used again.
     *
     * @param outliers whether outliers are ignored.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void adjust_whenCancelledAfterFirstFit_stopsAndCanBeUsedAgain(final boolean outliers) throws Exception {
        // the progress of the first fit is below one half, and the following fits are above it
        final var listener = mock(BundleAdjusterListener.class);
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make()
                .setOutliersIgnored(outliers).setCovariancesKept(!outliers), listener);
        cancelOnProgressOver(listener, HALF_PROGRESS);
        final var scene = BundleAdjustmentScene.builder().noise(NOISE).displacedFraction(DISPLACED_FRACTION).build();
        final var input = scene.createInput().toInput();

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));
        verify(listener, never()).onAdjustEnd(any());

        adjuster.setListener(null);
        assertNotNull(adjuster.adjust(input));
    }

    /**
     * Checks that an invalid input is rejected.
     *
     * @param cause      cause that makes the input invalid.
     * @param adjustment adjustment of the invalid input.
     */
    @ParameterizedTest(name = "{0}")
    @MethodSource("invalidInputs")
    void adjust_whenInvalidInput_throwsException(final String cause, final Executable adjustment) {
        assertThrows(IllegalArgumentException.class, adjustment, cause);
    }

    /**
     * Checks that a scene of twenty views is adjusted within the time limit.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    @Timeout(TIMEOUT_SECONDS)
    void adjust_whenTwentyViews_finishesInTime() throws Exception {
        final var input = BundleAdjustmentScene.builder().views(LARGE_VIEWS).points(LARGE_POINTS)
                .viewsPerPoint(LARGE_VIEWS_PER_POINT).noise(NOISE).build()
                .createInput();

        final var result = adjust(BundleAdjusterConfiguration.make(), input);

        assertTrue(result.isConverged());
        assertNoiseErrors(result);
    }

    /**
     * Provides the invalid inputs of an adjustment.
     *
     * @return the cause and the adjustment of each case.
     */
    private static Stream<Arguments> invalidInputs() {
        final var defaults = BundleAdjusterConfiguration.make();
        final var perView = BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW);
        final var perViewSkewness = BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW).setSkewnessRefined(true);
        final var scene = BundleAdjustmentScene.builder().build();
        final var input = scene.createInput();
        final var repeatedIds = scene.createInput();
        repeatedIds.cameras().get(1).setViewId(repeatedIds.cameras().getFirst().getViewId());
        final var unknownView = scene.createInput();
        unknownView.samples().getFirst().setViewId(-1);
        final var unknownPoint = scene.createInput();
        unknownPoint.samples().getFirst().setReconstructedPoint(new ReconstructedPoint3D());

        return Stream.of(
                Arguments.of("one view", invalid(defaults, () -> new InMemoryBundleAdjusterInput(
                        input.cameras().subList(0, 1), input.points(), input.samples()))),
                Arguments.of("no points", invalid(defaults, () -> new InMemoryBundleAdjusterInput(
                        input.cameras(), List.of(), List.of()))),
                Arguments.of("unknown view", invalid(defaults, unknownView::toInput)),
                Arguments.of("unknown point", invalid(defaults, unknownPoint::toInput)),
                Arguments.of("repeated view id", invalid(defaults, repeatedIds::toInput)),
                Arguments.of("intrinsics per view with 7 views", invalid(perView,
                        () -> BundleAdjustmentScene.builder().views(TOO_FEW_VIEWS_PER_VIEW).build()
                                .createInput().toInput())),
                Arguments.of("intrinsics per view with skewness", invalid(perViewSkewness,
                        () -> BundleAdjustmentScene.builder().views(ENOUGH_VIEWS_PER_VIEW).build()
                                .createInput().toInput())),
                Arguments.of("as many coordinates as parameters", invalid(defaults,
                        () -> BundleAdjustmentScene.builder().views(2).points(TIGHT_POINTS).build()
                                .createInput().toInput())));
    }

    /**
     * Creates the adjustment of an invalid input.
     *
     * @param configuration configuration of the adjustment.
     * @param input         supplier of the input, whose creation may already fail.
     * @return the adjustment.
     */
    private static Executable invalid(
            final BundleAdjusterConfiguration configuration,
            final Supplier<BundleAdjusterInput> input) {
        return () -> new InMemoryBundleAdjuster(configuration).adjust(input.get());
    }

    /**
     * Creates the default scene with noise.
     *
     * @return the scene.
     */
    private static BundleAdjustmentScene noisyScene() {
        return BundleAdjustmentScene.builder().noise(NOISE).build();
    }

    /**
     * Creates an input whose last camera only observes coincident points, so that its pose is partially undetermined.
     *
     * @return the input.
     * @throws CameraException if a point cannot be projected.
     */
    private static BundleAdjusterInput degenerateInput() throws CameraException {
        final var scene = BundleAdjustmentScene.builder().build();
        final var camera = scene.addCamera(0.2, 0.1, 0.0);
        final var input = scene.createInput();
        final var points = new ArrayList<>(input.points());
        final var samples = new ArrayList<>(input.samples());
        final var trueCameras = scene.getTrueCameras();
        final var truth = scene.getTruePoints().getFirst();
        for (var i = 0; i < COINCIDENT_POINTS; i++) {
            final var point = new ReconstructedPoint3D();
            point.setPoint(new InhomogeneousPoint3D(truth.getInhomX(), truth.getInhomY(), truth.getInhomZ()));
            points.add(point);
            for (final var view : new int[]{0, 1, camera}) {
                final var projection = new InhomogeneousPoint2D();
                trueCameras.get(view).project(truth, projection);
                final var sample = new Sample2D();
                sample.setViewId(BundleAdjustmentScene.viewId(view));
                sample.setPoint(projection);
                sample.setReconstructedPoint(point);
                samples.add(sample);
            }
        }
        return new InMemoryBundleAdjusterInput(input.cameras(), points, samples);
    }

    /**
     * Adjusts the input of a scene.
     *
     * @param configuration configuration of the adjustment.
     * @param input         input of the scene.
     * @return the result.
     * @throws Exception if the adjustment fails.
     */
    private static BundleAdjusterResult adjust(
            final BundleAdjusterConfiguration configuration, final BundleAdjustmentScene.SceneInput input)
            throws Exception {
        return new InMemoryBundleAdjuster(configuration).adjust(input.toInput());
    }

    /**
     * Makes a listener cancel the adjustment when the progress exceeds a value.
     *
     * @param listener  mocked listener.
     * @param threshold progress to be exceeded.
     */
    private static void cancelOnProgressOver(final BundleAdjusterListener listener, final float threshold) {
        doAnswer(invocation -> {
            if (invocation.<Float>getArgument(1) > threshold) {
                invocation.<BundleAdjuster>getArgument(0).cancel();
            }
            return null;
        }).when(listener).onAdjustProgressChange(any(), anyFloat());
    }

    /**
     * Moves a sample.
     *
     * @param sample sample to be moved.
     * @param dx     horizontal displacement.
     * @param dy     vertical displacement.
     */
    private static void move(final Sample2D sample, final double dx, final double dy) {
        final Point2D point = sample.getPoint();
        sample.setPoint(new InhomogeneousPoint2D(point.getInhomX() + dx, point.getInhomY() + dy));
    }

    /**
     * Gets the intrinsic parameters of a camera.
     *
     * @param camera a camera, which is not modified.
     * @return its intrinsic parameters.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException never.
     */
    private static PinholeCameraIntrinsicParameters intrinsics(final PinholeCamera camera)
            throws CameraException, NotAvailableException {
        final var copy = camera.copy();
        copy.decompose();
        return copy.getIntrinsicParameters();
    }

    /**
     * Gets the centre of a camera.
     *
     * @param camera a camera, which is not modified.
     * @return its centre.
     * @throws CameraException if it cannot be computed.
     */
    private static Point3D centre(final PinholeCamera camera) throws CameraException {
        return camera.copy().computeCameraCenterFiniteCamera();
    }

    /**
     * Checks the errors of an adjustment of the noisy scene.
     *
     * @param result result of the adjustment.
     */
    private static void assertNoiseErrors(final BundleAdjusterResult result) {
        assertTrue(result.getInitialError() > MIN_INITIAL_ERROR);
        assertTrue(result.getFinalError() >= MIN_FINAL_ERROR && result.getFinalError() <= MAX_FINAL_ERROR,
                "final error " + result.getFinalError());
    }

    /**
     * Checks the adjusted points against the expected ones, which can be only the first ones.
     *
     * @param expected  expected points.
     * @param result    result of the adjustment.
     * @param tolerance maximum distance.
     */
    private static void assertPoints(
            final List<? extends Point3D> expected, final BundleAdjusterResult result, final double tolerance) {
        for (var i = 0; i < expected.size(); i++) {
            assertEquals(0.0, expected.get(i).distanceTo(result.getPoints().get(i).getPoint()), tolerance);
        }
    }

    /**
     * Checks the centres of the adjusted cameras.
     *
     * @param expected  expected centres.
     * @param result    result of the adjustment.
     * @param tolerance maximum distance.
     * @throws CameraException if a centre cannot be computed.
     */
    private static void assertCentres(
            final List<Point3D> expected, final BundleAdjusterResult result, final double tolerance)
            throws CameraException {
        for (var i = 0; i < expected.size(); i++) {
            assertEquals(0.0, expected.get(i).distanceTo(centre(result.getCameras().get(i).getCamera())), tolerance);
        }
    }

    /**
     * Checks that a point has not changed.
     *
     * @param expected input point.
     * @param actual   resulting point.
     */
    private static void assertKept(final ReconstructedPoint3D expected, final ReconstructedPoint3D actual) {
        assertEquals(expected.getId(), actual.getId());
        assertEquals(0.0, expected.getPoint().distanceTo(actual.getPoint()), 0.0);
    }

    /**
     * Checks that two cameras are equal.
     *
     * @param expected  expected camera.
     * @param actual    actual camera.
     * @param tolerance tolerance of each element of the camera matrices.
     */
    private static void assertCameraEquals(
            final PinholeCamera expected, final PinholeCamera actual, final double tolerance) {
        assertArrayEquals(expected.getInternalMatrix().getBuffer(), actual.getInternalMatrix().getBuffer(),
                tolerance);
    }

    /**
     * Checks that the distance between two camera centres has been kept.
     *
     * @param input  input of the adjustment.
     * @param result result of the adjustment.
     * @param first  position of a camera.
     * @param second position of another camera.
     * @throws CameraException if a centre cannot be computed.
     */
    private static void assertDistanceKept(
            final BundleAdjustmentScene.SceneInput input, final BundleAdjusterResult result, final int first,
            final int second) throws CameraException {
        final var expected = centre(input.cameras().get(first).getCamera())
                .distanceTo(centre(input.cameras().get(second).getCamera()));
        final var actual = centre(result.getCameras().get(first).getCamera())
                .distanceTo(centre(result.getCameras().get(second).getCamera()));
        assertEquals(1.0, actual / expected, KEPT_TOLERANCE);
    }

    /**
     * Checks that every input object is equal to its copy.
     *
     * @param expected copy made before the adjustment.
     * @param actual   input after the adjustment.
     */
    private static void assertInputUnchanged(
            final BundleAdjustmentScene.SceneInput expected, final BundleAdjustmentScene.SceneInput actual) {
        for (var i = 0; i < expected.cameras().size(); i++) {
            final var camera = actual.cameras().get(i);
            assertEquals(expected.cameras().get(i).getId(), camera.getId());
            assertEquals(expected.cameras().get(i).getViewId(), camera.getViewId());
            assertEquals(expected.cameras().get(i).getQualityScore(), camera.getQualityScore(), 0.0);
            assertNull(camera.getCovariance());
            assertCameraEquals(expected.cameras().get(i).getCamera(), camera.getCamera(), 0.0);
        }
        for (var i = 0; i < expected.points().size(); i++) {
            final var point = actual.points().get(i);
            assertKept(expected.points().get(i), point);
            assertEquals(expected.points().get(i).isInlier(), point.isInlier());
            assertEquals(expected.points().get(i).getQualityScore(), point.getQualityScore(), 0.0);
            assertNull(point.getCovariance());
        }
        for (var i = 0; i < expected.samples().size(); i++) {
            final var sample = actual.samples().get(i);
            assertEquals(expected.samples().get(i).getViewId(), sample.getViewId());
            assertEquals(expected.samples().get(i).getQualityScore(), sample.getQualityScore(), 0.0);
            assertEquals(0.0, expected.samples().get(i).getPoint().distanceTo(sample.getPoint()), 0.0);
        }
    }

    /**
     * Checks that a covariance exists, is symmetric and has a positive diagonal.
     *
     * @param covariance covariance.
     * @param size       expected size.
     */
    private static void assertCovariance(final Matrix covariance, final int size) {
        assertNotNull(covariance);
        assertEquals(size, covariance.getRows());
        assertEquals(size, covariance.getColumns());
        assertSymmetric(covariance);
        for (var i = 0; i < size; i++) {
            assertTrue(covariance.getElementAt(i, i) > 0.0);
        }
    }

    /**
     * Checks that a matrix is exactly symmetric.
     *
     * @param matrix a square matrix.
     */
    private static void assertSymmetric(final Matrix matrix) {
        for (var i = 0; i < matrix.getRows(); i++) {
            for (var j = 0; j < i; j++) {
                assertEquals(matrix.getElementAt(i, j), matrix.getElementAt(j, i), 0.0);
            }
        }
    }
}
