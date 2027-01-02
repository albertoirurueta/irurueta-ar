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
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.stubbing.Answer;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Function;
import java.util.function.UnaryOperator;
import java.util.stream.Collectors;
import java.util.stream.IntStream;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.atLeast;
import static org.mockito.AdditionalAnswers.answersWithDelay;
import static org.mockito.ArgumentMatchers.argThat;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.inOrder;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.spy;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link ReconstructionAdjustment}, using a storage that copies all data.
 */
class ReconstructionAdjustmentTest {

    /**
     * Number of views of the scene.
     */
    private static final int VIEWS = 10;

    /**
     * First view which is not one of the initial pair.
     */
    private static final int FIRST_ADDITIONAL_VIEW = 2;

    /**
     * Number of points of the scene.
     */
    private static final int POINTS = 200;

    /**
     * Maximum number of points in memory of a limited storage.
     */
    private static final int LIMITED_BLOCK = 7;

    /**
     * Number of consecutive views that see each point.
     */
    private static final int VIEWS_PER_POINT = 3;

    /**
     * Number of views of the window of local adjustments.
     */
    private static final int WINDOW = 5;

    /**
     * Number of views with which there are 2 older cameras seeing the points of the window.
     */
    private static final int VIEWS_WITH_HELD = 7;

    /**
     * Number of views with which only 1 older camera sees the points of the window.
     */
    private static final int VIEWS_WITH_ONE_OLDER = 6;

    /**
     * Views changed by a local adjustment when older cameras are held, which are those of the window.
     */
    private static final List<Integer> VIEWS_CHANGED_WITH_HELD = List.of(2, 3, 4, 5, 6);

    /**
     * Views changed by a local adjustment with a single older camera, which are those of the window except the first
     * one.
     */
    private static final List<Integer> VIEWS_CHANGED_WITH_ONE_OLDER = List.of(2, 3, 4, 5);

    /**
     * Standard deviation of the noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Initial error of a result that improves.
     */
    private static final double INITIAL_ERROR = 2.0;

    /**
     * Final error of a result that improves.
     */
    private static final double FINAL_ERROR = 1.0;

    /**
     * Displacement applied to adjusted cameras and points.
     */
    private static final double SHIFT = 1e-3;

    /**
     * Quality score of a camera and of a point.
     */
    private static final double QUALITY_SCORE = 0.5;

    /**
     * Size of the covariance of a camera.
     */
    private static final int CAMERA_COVARIANCE_SIZE = 6;

    /**
     * Size of the covariance of a point.
     */
    private static final int POINT_COVARIANCE_SIZE = 3;

    /**
     * Size of the covariance of a camera whose intrinsic parameters are estimated.
     */
    private static final int FULL_COVARIANCE_SIZE = 11;

    /**
     * Value of the diagonal of the covariances that the elements have before an adjustment.
     */
    private static final double PREVIOUS_VARIANCE = 7.0;

    /**
     * Value of the diagonal of the covariances given by the adjuster.
     */
    private static final double ADJUSTED_VARIANCE = 3.0;

    /**
     * Time budget of an adjustment without limit.
     */
    private static final int NO_LIMIT = Integer.MAX_VALUE;

    /**
     * Time budget that slow adjusters exceed, in milliseconds.
     */
    private static final int SHORT_LIMIT = 1;

    /**
     * Time budget that adjustments do not exceed, in milliseconds.
     */
    private static final int LONG_LIMIT = 60_000;

    /**
     * Time taken by a slow adjuster, in milliseconds.
     */
    private static final long SLOW_MILLIS = 100;

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().views(VIEWS).points(POINTS)
            .viewsPerPoint(VIEWS_PER_POINT).noise(NOISE).build();

    /**
     * Storage that copies all data.
     */
    private ReconstructionStorage storage;

    /**
     * Reconstruction being adjusted.
     */
    private SparseReconstruction reconstruction;

    /**
     * Configuration of the re-constructor, whose covariance settings are read by the reconstruction.
     */
    private SparseReconstructorConfiguration reconstructorConfiguration;

    /**
     * Configuration of the caller.
     */
    private BundleAdjusterConfiguration configuration;

    /**
     * Adjuster, which can be stubbed.
     */
    private BundleAdjuster adjuster;

    /**
     * Indicates whether the reconstruction is cancelled.
     */
    private AtomicBoolean cancelled;

    /**
     * Instance under test.
     */
    private ReconstructionAdjustment adjustment;

    /**
     * Creates the instance under test.
     */
    @BeforeEach
    void setUp() {
        storage = CopyingStorage.create();
        reconstructorConfiguration = new SparseReconstructorConfiguration();
        reconstruction = new SparseReconstruction(storage, new PointEstimation(reconstructorConfiguration),
                reconstructorConfiguration);
        configuration = BundleAdjusterConfiguration.make();
        adjuster = spy(new InMemoryBundleAdjuster(configuration));
        cancelled = new AtomicBoolean();
        adjustment = new ReconstructionAdjustment(adjuster, reconstruction, cancelled::get);
    }

    /**
     * The window is made of the last views, and older cameras are held when there are 2 or more.
     *
     * @param numberOfViews number of views of the reconstruction.
     * @param expectedViews ids of the views taking part.
     * @param expectedHeld  ids of the held views.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @MethodSource("windows")
    void adjustLocal_whenViewsStored_usesWindowAndHeldViews(
            final int numberOfViews, final List<Integer> expectedViews, final Set<Integer> expectedHeld)
            throws Exception {
        load(numberOfViews);
        final var used = captureInput(input -> echo(input, UnaryOperator.identity(), UnaryOperator.identity()));

        adjustment.adjustLocal(WINDOW, NO_LIMIT, false);

        assertEquals(expectedViews, used.get().viewIds());
        assertEquals(expectedHeld, used.get().configuration().getHeldViewIds());
    }

    /**
     * The points of a local adjustment are the inlier points with an inlier sample in the window.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustLocal_whenOutliersAndOldPoints_usesInlierPointsOfWindow() throws Exception {
        load(VIEWS);
        final var expected = storage.getPointIds().stream()
                .filter(id -> point(id).isInlier())
                .filter(id -> samples(id).stream()
                        .anyMatch(sample -> sample.isInlier() && sample.getViewId() >= VIEWS - WINDOW))
                .collect(Collectors.toList());
        final var outlier = point(expected.removeFirst());
        outlier.setInlier(false);
        storage.putPoints(List.of(outlier));
        final var used = captureInput(input -> echo(input, UnaryOperator.identity(), UnaryOperator.identity()));

        adjustment.adjustLocal(WINDOW, NO_LIMIT, false);

        assertEquals(Set.copyOf(expected), Set.copyOf(used.get().pointIds()));
        assertEquals(expected.size(), used.get().pointIds().size());
    }

    /**
     * Local adjustments keep intrinsic parameters fixed, replace the held elements and restore the configuration.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustLocal_whenCallerRefinesIntrinsics_usesFixedIntrinsicsAndRestores() throws Exception {
        load(VIEWS_WITH_HELD);
        configuration.setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setSkewnessRefined(true)
                .setHeldViewIds(Set.of(VIEWS_WITH_HELD - 1)).setHeldPoints(Set.of(0));
        final var used = captureInput(input -> echo(input, UnaryOperator.identity(), UnaryOperator.identity()));

        adjustment.adjustLocal(WINDOW, NO_LIMIT, false);

        assertEquals(BundleAdjusterIntrinsicsMode.FIXED, used.get().configuration().getIntrinsicsMode());
        assertFalse(used.get().configuration().isSkewnessRefined());
        assertEquals(Set.of(0, 1), used.get().configuration().getHeldViewIds());
        assertEquals(Set.of(), used.get().configuration().getHeldPoints());
        assertSame(configuration, adjuster.getConfiguration());
        assertEquals(BundleAdjusterIntrinsicsMode.SHARED, configuration.getIntrinsicsMode());
        assertEquals(Set.of(VIEWS_WITH_HELD - 1), configuration.getHeldViewIds());
    }

    /**
     * The final adjustment uses all views and inlier points, holds nothing and keeps the intrinsics mode.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenViewsStored_usesEverythingWithoutHeldElements() throws Exception {
        load(VIEWS);
        configuration.setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED)
                .setHeldViewIds(Set.of(1)).setHeldPoints(Set.of(1));
        final var expected = storage.getPointIds().stream()
                .filter(id -> point(id).isInlier())
                .collect(Collectors.toList());
        final var outlier = point(expected.removeLast());
        outlier.setInlier(false);
        storage.putPoints(List.of(outlier));
        final var used = captureInput(input -> echo(input, UnaryOperator.identity(), UnaryOperator.identity()));

        adjustment.adjustAll(NO_LIMIT, false);

        assertEquals(IntStream.range(0, VIEWS).boxed().toList(), used.get().viewIds());
        assertEquals(expected, used.get().pointIds());
        assertEquals(Set.of(), used.get().configuration().getHeldViewIds());
        assertEquals(Set.of(), used.get().configuration().getHeldPoints());
        assertEquals(BundleAdjusterIntrinsicsMode.SHARED, used.get().configuration().getIntrinsicsMode());
        assertSame(configuration, adjuster.getConfiguration());
    }

    /**
     * Without points the adjuster is not called.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenNoPoints_doesNotCallAdjuster() throws Exception {
        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        verify(adjuster, never()).adjust(any());
    }

    /**
     * Points are read and written in blocks of the size allowed by the storage.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenStorageIsLimited_usesBlocksWithinLimit() throws Exception {
        load(VIEWS);
        doReturn(LIMITED_BLOCK).when(storage).getMaxPointsInMemory();
        captureInput(input -> echo(input, UnaryOperator.identity(), point -> shift(point)));
        clearInvocations(storage);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertFalse(changes.failed());
        assertFalse(changes.pointIds().isEmpty());
        verify(storage, atLeast(POINTS / LIMITED_BLOCK)).getPoints(anyList());
        verify(storage, never()).getPoints(argThat(ids -> ids.size() > LIMITED_BLOCK));
        verify(storage, never()).getPointSamples(argThat(ids -> ids.size() > LIMITED_BLOCK));
        verify(storage, never()).putPoints(argThat(points -> points.size() > LIMITED_BLOCK));
    }

    /**
     * Only changed cameras and points are stored, keeping the rest of their data.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenResultImproves_storesChangedElements() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var camera = storage.getCamera(1);
        camera.setId("camera");
        camera.setQualityScore(QUALITY_SCORE);
        storage.putCamera(camera);
        final var firstId = storage.getPointIds().getFirst();
        final var point = point(firstId);
        point.setQualityScore(QUALITY_SCORE);
        point.setColorData(mock(PointColorData.class));
        storage.putPoints(List.of(point));
        final var before = point(firstId).getPoint();
        captureInput(input -> echo(input, adjusted -> adjusted.getViewId() == 1 ? shift(adjusted) : adjusted,
                adjusted -> adjusted.getId().equals(firstId) ? shift(adjusted) : adjusted));
        clearInvocations(storage);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertEquals(List.of(1), changes.viewIds());
        assertTrue(changes.pointIds().contains(firstId));
        assertFalse(changes.isEmpty());
        assertEquals("camera", storage.getCamera(1).getId());
        assertEquals(QUALITY_SCORE, storage.getCamera(1).getQualityScore(), 0.0);
        assertEquals(before.getInhomX() + SHIFT, point(firstId).getPoint().getInhomX(), 0.0);
        assertEquals(QUALITY_SCORE, point(firstId).getQualityScore(), 0.0);
        assertSame(point.getColorData(), point(firstId).getColorData());
        assertEquals(firstId, point(firstId).getId());
    }

    /**
     * Covariances of the result replace the previous ones of changed cameras and points.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenResultHasCovariances_replacesPreviousOnes() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        final var cameraCovariance = Matrix.identity(CAMERA_COVARIANCE_SIZE, CAMERA_COVARIANCE_SIZE);
        final var pointCovariance = Matrix.identity(POINT_COVARIANCE_SIZE, POINT_COVARIANCE_SIZE);
        captureInput(input -> echo(input, camera -> {
            final var result = shift(camera);
            result.setCovariance(cameraCovariance);
            return result;
        }, point -> {
            final var result = shift(point);
            result.setCovariance(pointCovariance);
            return result;
        }));

        adjustment.adjustAll(NO_LIMIT, false);

        assertEquals(cameraCovariance, storage.getCamera(0).getCovariance());
        assertEquals(pointCovariance, point(storage.getPointIds().getFirst()).getCovariance());
    }

    /**
     * Covariances of the result are stored for unchanged cameras and points, which are not reported as changed.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenUnchangedElementsHaveCovariances_storesThemWithoutReportingChanges() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        final var before = matrices();
        captureInput(input -> echo(input, ReconstructionAdjustmentTest::withCovariance,
                ReconstructionAdjustmentTest::withCovariance));

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        assertEquals(before, matrices());
        storage.getViewIds().forEach(viewId -> assertEquals(
                diagonal(CAMERA_COVARIANCE_SIZE, ADJUSTED_VARIANCE), storage.getCamera(viewId).getCovariance()));
        inlierPointIds().forEach(id -> assertEquals(
                diagonal(POINT_COVARIANCE_SIZE, ADJUSTED_VARIANCE), point(id).getCovariance()));
    }

    /**
     * Unchanged cameras and points keep their covariances when the result has none.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenUnchangedElementsHaveNoCovariances_keepsPreviousOnes() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        captureInput(input -> echo(input, ReconstructionAdjustmentTest::withoutCovariance,
                ReconstructionAdjustmentTest::withoutCovariance));
        clearInvocations(storage);

        adjustment.adjustAll(NO_LIMIT, false);

        verifyNothingStored();
    }

    /**
     * Changed cameras and points without a covariance in the result get a new one.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenChangedElementsHaveNoCovariances_computesThemAgain() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        captureInput(input -> echo(input, camera -> withoutCovariance(shift(camera)),
                point -> shift(point)));

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        // the focal lengths of the first camera are estimated, but its pose is the reference
        final var first = storage.getCamera(0).getCovariance();
        assertEquals(FULL_COVARIANCE_SIZE, first.getRows());
        assertEquals(0.0, first.getElementAt(0, 0), 0.0);
        // additional cameras are estimated with UPnP, along with their intrinsic parameters
        changes.viewIds().stream().filter(viewId -> viewId > 1).forEach(
                viewId -> assertEquals(FULL_COVARIANCE_SIZE, storage.getCamera(viewId).getCovariance().getRows()));
        inlierPointIds().forEach(id -> {
            final var covariance = point(id).getCovariance();
            assertEquals(POINT_COVARIANCE_SIZE, covariance.getRows());
            assertNotEquals(diagonal(POINT_COVARIANCE_SIZE, PREVIOUS_VARIANCE), covariance);
        });
    }

    /**
     * Only the points that the adjustment moves are recorded as adjusted.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenOnePointMoves_marksOnlyThatPointAsAdjusted() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var firstId = inlierPointIds().getFirst();
        final var spied = spy(reconstruction);
        captureInput(input -> echo(input, UnaryOperator.identity(),
                adjusted -> adjusted.getId().equals(firstId) ? shift(adjusted) : adjusted));

        new ReconstructionAdjustment(adjuster, spied, cancelled::get).adjustAll(NO_LIMIT, false);

        verify(spied).markAdjusted(Set.of(firstId));
    }

    /**
     * A point whose sample marks change without its coordinates changing gets a new covariance.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenSampleRecovered_computesPointCovarianceAgain() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        final var pointId = storage.getPointIds().stream()
                .filter(id -> point(id).isInlier() && samples(id).stream().allMatch(Sample2D::isInlier))
                .findFirst()
                .orElseThrow();
        final var sample = samples(pointId).getFirst();
        sample.setInlier(false);
        storage.putSamples(List.of(sample));
        captureInput(input -> echo(input, ReconstructionAdjustmentTest::withoutCovariance,
                ReconstructionAdjustmentTest::withoutCovariance));

        adjustment.adjustAll(NO_LIMIT, false);

        assertNotNull(point(pointId).getCovariance());
        assertNotEquals(diagonal(POINT_COVARIANCE_SIZE, PREVIOUS_VARIANCE), point(pointId).getCovariance());
    }

    /**
     * An outlier point that becomes an inlier gets a covariance.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenPointBecomesInlier_computesItsCovariance() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var pointId = inlierPointIds().getFirst();
        final var outlier = point(pointId);
        outlier.setInlier(false);
        outlier.setCovariance(null);
        storage.putPoints(List.of(outlier));
        captureInput(input -> echo(input, UnaryOperator.identity(), UnaryOperator.identity()));

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertEquals(List.of(pointId), changes.pointIds());
        assertNotNull(point(pointId).getCovariance());
    }

    /**
     * Held cameras keep their covariances, even when the result has other ones.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustLocal_whenViewsHeld_keepsTheirCovariances() throws Exception {
        load(VIEWS_WITH_HELD);
        setPreviousCovariances();
        captureInput(input -> echo(input, camera -> withCovariance(shift(camera)), UnaryOperator.identity()));

        adjustment.adjustLocal(WINDOW, NO_LIMIT, false);

        assertEquals(diagonal(CAMERA_COVARIANCE_SIZE, PREVIOUS_VARIANCE), storage.getCamera(0).getCovariance());
        assertEquals(diagonal(CAMERA_COVARIANCE_SIZE, PREVIOUS_VARIANCE), storage.getCamera(1).getCovariance());
        assertEquals(diagonal(CAMERA_COVARIANCE_SIZE, ADJUSTED_VARIANCE),
                storage.getCamera(FIRST_ADDITIONAL_VIEW).getCovariance());
    }

    /**
     * Disabling the covariances of points stores null ones, whether the result has covariances or not.
     *
     * @param given true if the result has covariances.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void adjustAll_whenPointsCovarianceDisabled_storesNullPointCovariances(final boolean given) throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        reconstructorConfiguration.setPointsCovarianceKept(false);
        captureMovedInput(given);

        adjustment.adjustAll(NO_LIMIT, false);

        inlierPointIds().forEach(id -> assertNull(point(id).getCovariance()));
        storage.getViewIds().stream().filter(viewId -> viewId > 0)
                .forEach(viewId -> assertNotNull(storage.getCamera(viewId).getCovariance()));
    }

    /**
     * Disabling the covariances of the first pair stores null ones, whether the result has covariances or not.
     *
     * @param given true if the result has covariances.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void adjustAll_whenInitialCamerasCovarianceDisabled_storesNullCovariances(final boolean given)
            throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        reconstructorConfiguration.setInitialCamerasCovarianceKept(false);
        captureMovedInput(given);

        adjustment.adjustAll(NO_LIMIT, false);

        assertNull(storage.getCamera(0).getCovariance());
        assertNull(storage.getCamera(1).getCovariance());
        assertNotNull(storage.getCamera(FIRST_ADDITIONAL_VIEW).getCovariance());
        inlierPointIds().forEach(id -> assertNotNull(point(id).getCovariance()));
    }

    /**
     * Disabling the covariances of additional cameras stores null ones, whether the result has covariances or not.
     *
     * @param given true if the result has covariances.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void adjustAll_whenAdditionalCamerasCovarianceDisabled_storesNullCovariances(final boolean given)
            throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        setPreviousCovariances();
        reconstructorConfiguration.setAdditionalCamerasCovarianceKept(false);
        captureMovedInput(given);

        adjustment.adjustAll(NO_LIMIT, false);

        storage.getViewIds().stream().filter(viewId -> viewId > 1)
                .forEach(viewId -> assertNull(storage.getCamera(viewId).getCovariance()));
        assertNotNull(storage.getCamera(1).getCovariance());
        inlierPointIds().forEach(id -> assertNotNull(point(id).getCovariance()));
    }

    /**
     * Cameras whose intrinsic parameters are refined without covariances get an 11 x 11 one.
     *
     * @param skewnessRefined true if the skewness is refined.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void adjustAll_whenIntrinsicsRefinedWithoutCovariances_computesFullCovariances(final boolean skewnessRefined)
            throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        configuration.setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setSkewnessRefined(skewnessRefined);
        captureMovedInput(false);

        adjustment.adjustAll(NO_LIMIT, false);

        storage.getViewIds().forEach(viewId -> {
            final var covariance = storage.getCamera(viewId).getCovariance();
            assertEquals(FULL_COVARIANCE_SIZE, covariance.getRows());
            assertEquals(FULL_COVARIANCE_SIZE, covariance.getColumns());
        });
    }

    /**
     * Held cameras are not written even if the adjuster changes them.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustLocal_whenAdjusterMovesHeldCamera_doesNotStoreIt() throws Exception {
        load(VIEWS_WITH_HELD);
        final var held = storage.getCamera(0).getCamera().getInternalMatrix();
        captureInput(input -> echo(input, ReconstructionAdjustmentTest::shift, UnaryOperator.identity()));

        final var changes = adjustment.adjustLocal(WINDOW, NO_LIMIT, false);

        assertEquals(VIEWS_CHANGED_WITH_HELD, changes.viewIds());
        assertEquals(held, storage.getCamera(0).getCamera().getInternalMatrix());
    }

    /**
     * Marks are evaluated again after an adjustment, so that a sample can be recovered.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenSampleMarkedAsOutlier_recoversIt() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var pointId = storage.getPointIds().stream()
                .filter(id -> point(id).isInlier() && samples(id).stream().allMatch(Sample2D::isInlier))
                .findFirst()
                .orElseThrow();
        final var sample = samples(pointId).getFirst();
        sample.setInlier(false);
        storage.putSamples(List.of(sample));
        captureInput(input -> echo(input, UnaryOperator.identity(), UnaryOperator.identity()));

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertEquals(List.of(pointId), changes.pointIds());
        assertEquals(List.of(), changes.viewIds());
        assertTrue(samples(pointId).getFirst().isInlier());
    }

    /**
     * Results that cannot be used change nothing.
     *
     * @param unusable creates an unusable result from the input.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @MethodSource("unusableResults")
    void adjustAll_whenResultIsUnusable_changesNothing(final Function<BundleAdjusterInput, BundleAdjusterResult>
            unusable) throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        captureInput(unusable::apply);
        clearInvocations(storage);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        verifyNothingStored();
        assertSame(configuration, adjuster.getConfiguration());
    }

    /**
     * A failing adjuster changes nothing and its configuration is restored.
     *
     * @param exception exception thrown by the adjuster.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @MethodSource("adjusterFailures")
    void adjustAll_whenAdjusterFails_changesNothing(final Exception exception) throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        doThrow(exception).when(adjuster).adjust(any());
        clearInvocations(storage);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        verifyNothingStored();
        assertSame(configuration, adjuster.getConfiguration());
    }

    /**
     * A failing adjuster is reported as a failed adjustment.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenAdjusterFails_reportsFailure() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        doThrow(new IllegalArgumentException()).when(adjuster).adjust(any());

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.failed());
    }

    /**
     * Having nothing to change is not a failure, and a failure changes nothing.
     */
    @Test
    void failed_whenNoneOrFailed_tellsThemApart() {
        assertFalse(ReconstructionAdjustment.Changes.NONE.failed());
        final var failed = ReconstructionAdjustment.Changes.failed(null, null);
        assertTrue(failed.failed());
        assertTrue(failed.isEmpty());
    }

    /**
     * An adjustment that changes the reconstruction gives the result of the adjuster and no cause.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenResultImproves_givesResultWithoutCause() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var given = captureResult(input -> moved(input, INITIAL_ERROR, FINAL_ERROR));

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertFalse(changes.isEmpty());
        assertFalse(changes.failed());
        assertSame(given.get(), changes.result());
        assertNull(changes.cause());
    }

    /**
     * An adjustment that does not reduce the error gives the result of the adjuster and does not fail.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenResultDoesNotImprove_givesResultWithoutFailure() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var given = captureResult(input -> moved(input, FINAL_ERROR, INITIAL_ERROR));

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        assertFalse(changes.failed());
        assertSame(given.get(), changes.result());
        assertNull(changes.cause());
    }

    /**
     * An unusable result is given with the failure, which has no cause.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenResultIsUnusable_givesResultWithFailure() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var given = captureResult(input -> moved(input, INITIAL_ERROR, Double.NaN));
        doAnswer(invocation -> {
            final var input = invocation.<BundleAdjusterInput>getArgument(0);
            final var result = result(cameras(input).subList(1, cameras(input).size()), points(input),
                    INITIAL_ERROR, FINAL_ERROR);
            given.set(result);
            return result;
        }).when(adjuster).adjust(any());

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.failed());
        assertSame(given.get(), changes.result());
        assertNull(changes.cause());
    }

    /**
     * A runtime exception of the adjuster is the cause of the failure.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenRuntimeException_givesItAsCause() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var exception = new IllegalArgumentException();
        doThrow(exception).when(adjuster).adjust(any());

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.failed());
        assertNull(changes.result());
        assertSame(exception, changes.cause());
    }

    /**
     * A checked exception of the adjuster is given wrapped as the cause of the failure.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenCheckedException_givesWrappedCause() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var exception = new ReconstructionException();
        doThrow(exception).when(adjuster).adjust(any());

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.failed());
        assertNull(changes.result());
        assertInstanceOf(ReconstructionStepException.class, changes.cause());
        assertSame(exception, changes.cause().getCause());
    }

    /**
     * A cancelled adjustment is not a failure, and gives the result of the adjuster.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenCancelled_givesResultWithoutFailure() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var given = captureResult(input -> {
            final var result = moved(input, INITIAL_ERROR, FINAL_ERROR);
            cancelled.set(true);
            return result;
        });

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertFalse(changes.failed());
        assertSame(given.get(), changes.result());
        assertNull(changes.cause());
    }

    /**
     * Without points, the adjuster is not run and there is neither result nor cause.
     */
    @Test
    void adjustAll_whenNoPoints_givesNeitherResultNorCause() {
        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertFalse(changes.failed());
        assertNull(changes.result());
        assertNull(changes.cause());
    }

    /**
     * An adjuster that does not accept a configuration changes nothing.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenAdjusterIsLocked_changesNothing() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        doThrow(new LockedException()).when(adjuster).setConfiguration(any());

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        verify(adjuster, never()).adjust(any());
    }

    /**
     * A storage exception thrown through the adjuster is thrown, and the configuration is restored.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenStorageExceptionThrown_throwsIt() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var exception = new ReconstructionStorageException("failure");
        doThrow(exception).when(adjuster).adjust(any());

        assertSame(exception, assertThrows(ReconstructionStorageException.class,
                () -> adjustment.adjustAll(NO_LIMIT, false)));
        assertSame(configuration, adjuster.getConfiguration());
    }

    /**
     * A failure of the storage that the adjuster hides is thrown.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenAdjusterHidesStorageFailure_throwsIt() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        captureInput(input -> {
            final var result = echo(input, ReconstructionAdjustmentTest::shift, UnaryOperator.identity());
            doThrow(new IllegalStateException()).when(storage).getPoints(anyList());
            assertThrows(ReconstructionStorageException.class, () -> input.read(0));
            return result;
        });
        clearInvocations(storage);

        assertThrows(ReconstructionStorageException.class, () -> adjustment.adjustAll(NO_LIMIT, false));
        verifyNothingStored();
    }

    /**
     * A cancellation of the reconstructor during the adjustment changes nothing.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenCancelled_changesNothing() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        captureInput(input -> {
            final var result = echo(input, ReconstructionAdjustmentTest::shift, UnaryOperator.identity());
            cancelled.set(true);
            return result;
        });
        clearInvocations(storage);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        verifyNothingStored();
    }

    /**
     * With the in-memory adjuster, a local adjustment changes the window and not the held cameras.
     */
    @Test
    void adjustLocal_whenInMemoryAdjusterAndHeldViews_changesOnlyWindow() {
        load(VIEWS_WITH_HELD);
        final var before = matrices();
        final var inliers = inlierSamples();
        final var error = reprojectionError(inliers);

        final var changes = adjustment.adjustLocal(WINDOW, NO_LIMIT, false);

        assertEquals(VIEWS_CHANGED_WITH_HELD, changes.viewIds());
        assertFalse(changes.pointIds().isEmpty());
        assertEquals(before.subList(0, 2), matrices().subList(0, 2));
        assertTrue(reprojectionError(inliers) < error);
    }

    /**
     * With the in-memory adjuster and a single older camera, that camera and the first of the window are kept.
     */
    @Test
    void adjustLocal_whenInMemoryAdjusterAndOneOlderView_keepsOlderAndFirstOfWindow() {
        load(VIEWS_WITH_ONE_OLDER);
        final var before = matrices();

        final var changes = adjustment.adjustLocal(WINDOW, NO_LIMIT, false);

        assertEquals(before.subList(0, 2), matrices().subList(0, 2));
        assertEquals(VIEWS_CHANGED_WITH_ONE_OLDER, changes.viewIds());
    }

    /**
     * With the in-memory adjuster, the final adjustment reduces the reprojection error.
     */
    @Test
    void adjustAll_whenInMemoryAdjuster_reducesError() {
        load(VIEWS);
        final var first = storage.getCamera(0).getCamera().getInternalMatrix();
        final var inliers = inlierSamples();
        final var error = reprojectionError(inliers);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertNotEquals(List.of(), changes.viewIds());
        assertEquals(first, storage.getCamera(0).getCamera().getInternalMatrix());
        assertTrue(reprojectionError(inliers) < error);
    }

    /**
     * An adjuster configured with ids of its own, which are not in the reconstruction, still adjusts and keeps them.
     */
    @Test
    void adjustAll_whenAdjusterRequestsJointCovariance_clearsItOnlyForTheAdjustment() {
        load(VIEWS);
        configuration.setJointCovariancePointIds(List.of("unknown"));
        final var inliers = inlierSamples();
        final var error = reprojectionError(inliers);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertFalse(changes.failed());
        assertTrue(reprojectionError(inliers) < error);
        assertSame(configuration, adjuster.getConfiguration());
        assertEquals(List.of("unknown"), configuration.getJointCovariancePointIds());
    }

    /**
     * A result that did not converge is a failure that changes nothing when such results are discarded, in local and
     * final adjustments.
     *
     * @param finalAdjustment true to run a final adjustment, false to run a local one.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void adjust_whenNotConvergedAndDiscarded_failsWithoutChanges(final boolean finalAdjustment) throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var given = captureResult(ReconstructionAdjustmentTest::notConverged);
        clearInvocations(storage);

        final var changes = finalAdjustment ? adjustment.adjustAll(NO_LIMIT, true)
                : adjustment.adjustLocal(WINDOW, NO_LIMIT, true);

        assertTrue(changes.failed());
        assertTrue(changes.isEmpty());
        assertSame(given.get(), changes.result());
        assertNull(changes.cause());
        verifyNothingStored();
    }

    /**
     * A result that did not converge is stored when such results are not discarded.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenNotConvergedAndKept_storesChanges() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        captureInput(ReconstructionAdjustmentTest::notConverged);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertFalse(changes.failed());
        assertFalse(changes.isEmpty());
    }

    /**
     * A converged result is stored when results that did not converge are discarded.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenConvergedAndDiscardingNotConverged_storesChanges() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        captureInput(input -> moved(input, INITIAL_ERROR, FINAL_ERROR));

        final var changes = adjustment.adjustAll(NO_LIMIT, true);

        assertFalse(changes.failed());
        assertFalse(changes.isEmpty());
    }

    /**
     * A result arriving after the time budget, from an adjuster that does not check cancellation, is a failure that
     * changes nothing.
     *
     * @param finalAdjustment true to run a final adjustment, false to run a local one.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void adjust_whenResultArrivesAfterTimeBudget_failsWithoutChanges(final boolean finalAdjustment)
            throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var given = new AtomicReference<BundleAdjusterResult>();
        doAnswer(answersWithDelay(SLOW_MILLIS, invocation -> {
            given.set(moved(invocation.getArgument(0), INITIAL_ERROR, FINAL_ERROR));
            return given.get();
        })).when(adjuster).adjust(any());
        clearInvocations(storage);

        final var changes = finalAdjustment ? adjustment.adjustAll(SHORT_LIMIT, false)
                : adjustment.adjustLocal(WINDOW, SHORT_LIMIT, false);

        assertTrue(changes.failed());
        assertTrue(changes.isEmpty());
        assertSame(given.get(), changes.result());
        assertInstanceOf(CancelledReconstructionException.class, changes.cause().getCause());
        verifyNothingStored();
    }

    /**
     * A result within the time budget is stored.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenResultWithinTimeBudget_storesChanges() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        captureInput(input -> moved(input, INITIAL_ERROR, FINAL_ERROR));

        final var changes = adjustment.adjustAll(LONG_LIMIT, false);

        assertFalse(changes.failed());
        assertFalse(changes.isEmpty());
    }

    /**
     * An adjuster that checks for cancellation is stopped by the time budget, which is a failure.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenInMemoryAdjusterExceedsTimeBudget_failsWithoutChanges() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        final var slow = spy(new InMemoryBundleAdjuster(configuration));
        final var listener = mock(BundleAdjusterListener.class);
        doAnswer(answersWithDelay(SLOW_MILLIS, invocation -> null)).when(listener).onAdjustStart(any());
        slow.setListener(listener);
        clearInvocations(storage);

        final var changes = new ReconstructionAdjustment(slow, reconstruction, cancelled::get)
                .adjustAll(SHORT_LIMIT, false);

        assertTrue(changes.failed());
        assertNull(changes.result());
        assertInstanceOf(CancelledReconstructionException.class, changes.cause().getCause());
        verifyNothingStored();
    }

    /**
     * A cancellation of the reconstruction is not a failure, also when the time budget is exceeded and the result did
     * not converge.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenCancelledAfterTimeBudget_doesNotFail() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        doAnswer(answersWithDelay(SLOW_MILLIS, invocation -> {
            cancelled.set(true);
            return moved(invocation.getArgument(0), INITIAL_ERROR, FINAL_ERROR);
        })).when(adjuster).adjust(any());

        final var changes = adjustment.adjustAll(SHORT_LIMIT, true);

        assertFalse(changes.failed());
        assertTrue(changes.isEmpty());
    }

    /**
     * The adjuster gets the time budget before running, and the limit is removed afterwards, also if it fails.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenAdjusterFails_setsAndRemovesTimeLimit() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        doThrow(new IllegalStateException()).when(adjuster).adjust(any());

        adjustment.adjustAll(LONG_LIMIT, false);

        final var order = inOrder(adjuster);
        order.verify(adjuster).setMaxMilliseconds(LONG_LIMIT);
        order.verify(adjuster).adjust(any());
        order.verify(adjuster).setMaxMilliseconds(NO_LIMIT);
    }

    /**
     * Only the views and points of the current reconstruction are adjusted.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenPreviousReconstructionClosed_usesOnlyCurrentOne() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
        reconstruction.closeCurrent(VIEWS_WITH_ONE_OLDER, 1.0);

        final var changes = adjustment.adjustAll(NO_LIMIT, false);

        assertTrue(changes.isEmpty());
        assertFalse(changes.failed());
        verify(adjuster, never()).adjust(any());
    }

    /**
     * Changes without views and points are empty.
     */
    @Test
    void isEmpty_whenOnlyViews_returnsFalse() {
        assertFalse(new ReconstructionAdjustment.Changes(List.of(0), List.of(), false, null, null).isEmpty());
        assertFalse(new ReconstructionAdjustment.Changes(List.of(), List.of("0"), false, null, null).isEmpty());
        assertTrue(ReconstructionAdjustment.Changes.NONE.isEmpty());
    }

    /**
     * Creates the views taking part for several numbers of views.
     *
     * @return number of views, views taking part and held views.
     */
    private static Stream<Object[]> windows() {
        return Stream.of(
                new Object[]{2, List.of(0, 1), Set.of()},
                new Object[]{WINDOW, List.of(0, 1, 2, 3, 4), Set.of()},
                new Object[]{VIEWS_WITH_ONE_OLDER, List.of(1, 2, 3, 4, 5), Set.of()},
                new Object[]{VIEWS_WITH_HELD, List.of(0, 1, 2, 3, 4, 5, 6), Set.of(0, 1)},
                new Object[]{VIEWS, List.of(3, 4, 5, 6, 7, 8, 9), Set.of(3, 4)});
    }

    /**
     * Creates the results that cannot be used.
     *
     * @return functions creating a result from an input.
     */
    private static Stream<Function<BundleAdjusterInput, BundleAdjusterResult>> unusableResults() {
        return Stream.of(
                input -> null,
                input -> moved(input, FINAL_ERROR, FINAL_ERROR),
                input -> moved(input, FINAL_ERROR, INITIAL_ERROR),
                input -> moved(input, INITIAL_ERROR, Double.NaN),
                input -> moved(input, Double.NaN, FINAL_ERROR),
                input -> result(cameras(input).subList(1, cameras(input).size()), points(input),
                        INITIAL_ERROR, FINAL_ERROR),
                input -> result(cameras(input), points(input).subList(1, points(input).size()),
                        INITIAL_ERROR, FINAL_ERROR),
                input -> echo(input, camera -> new EstimatedCamera(), UnaryOperator.identity()),
                input -> echo(input, ReconstructionAdjustmentTest::notFinite, UnaryOperator.identity()),
                input -> echo(input, UnaryOperator.identity(), point -> new ReconstructedPoint3D()),
                input -> echo(input, UnaryOperator.identity(), point -> {
                    final var result = shift(point);
                    result.setPoint(new InhomogeneousPoint3D(Double.POSITIVE_INFINITY, 0.0, 0.0));
                    return result;
                }));
    }

    /**
     * Creates the failures of an adjuster.
     *
     * @return exceptions that the adjuster can throw.
     */
    private static Stream<Exception> adjusterFailures() {
        return Stream.of(new ReconstructionException(), new CancelledReconstructionException(),
                new LockedException(), new IllegalArgumentException());
    }

    /**
     * Stores the first views of the scene, using the true cameras.
     *
     * @param numberOfViews number of views.
     */
    private void load(final int numberOfViews) {
        final var cameras = SCENE.getTrueCameras();
        for (var view = 0; view < numberOfViews; view++) {
            final var camera = new EstimatedCamera();
            camera.setViewId(view);
            camera.setCamera(cameras.get(view));
            final var samples = SCENE.createViewSamples(view);
            reconstruction.acceptView(camera, samples);
            final var byId = samples.stream().collect(Collectors.toMap(Sample2D::getId, Function.identity()));
            for (final var match : SCENE.createMatches(view)) {
                reconstruction.applyMatch(match, view, byId);
            }
        }
        reconstruction.reclassify(IntStream.range(0, numberOfViews).boxed().toList());
    }

    /**
     * Replaces the adjustment of the adjuster, recording what it is given.
     *
     * @param results creates the result from the input.
     * @return a reference to what was given to the adjuster.
     * @throws Exception never thrown.
     */
    private AtomicReference<Used> captureInput(final ResultFactory results) throws Exception {
        final var used = new AtomicReference<Used>();
        final Answer<BundleAdjusterResult> answer = invocation -> {
            final var input = invocation.<BundleAdjusterInput>getArgument(0);
            used.set(new Used(input.getCameras().stream().map(EstimatedCamera::getViewId).toList(),
                    points(input).stream().map(ReconstructedPoint3D::getId).toList(), adjuster.getConfiguration()));
            return results.create(input);
        };
        doAnswer(answer).when(adjuster).adjust(any());
        return used;
    }

    /**
     * Replaces the adjustment of the adjuster, keeping the result that it gives.
     *
     * @param results creates the result from the input.
     * @return a reference to the given result.
     * @throws Exception never thrown.
     */
    private AtomicReference<BundleAdjusterResult> captureResult(final ResultFactory results) throws Exception {
        final var given = new AtomicReference<BundleAdjusterResult>();
        captureInput(input -> {
            given.set(results.create(input));
            return given.get();
        });
        return given;
    }

    /**
     * Verifies that no camera, point or sample has been written.
     */
    private void verifyNothingStored() {
        verify(storage, never()).putCamera(any());
        verify(storage, never()).putPoints(anyList());
        verify(storage, never()).putSamples(anyList());
        verify(storage, never()).removePoint(any());
        verify(storage, never()).clear();
    }

    /**
     * Gives all stored cameras and points a known covariance.
     */
    private void setPreviousCovariances() {
        storage.getViewIds().forEach(viewId -> {
            final var camera = storage.getCamera(viewId);
            camera.setCovariance(diagonal(CAMERA_COVARIANCE_SIZE, PREVIOUS_VARIANCE));
            storage.putCamera(camera);
        });
        storage.putPoints(storage.getPointIds().stream().map(id -> {
            final var point = point(id);
            point.setCovariance(diagonal(POINT_COVARIANCE_SIZE, PREVIOUS_VARIANCE));
            return point;
        }).toList());
    }

    /**
     * Replaces the adjustment of the adjuster by one that moves all cameras and points.
     *
     * @param given true to give covariances in the result.
     * @throws Exception never thrown.
     */
    private void captureMovedInput(final boolean given) throws Exception {
        captureInput(input -> echo(input,
                camera -> given ? withCovariance(shift(camera)) : withoutCovariance(shift(camera)),
                point -> given ? withCovariance(shift(point)) : shift(point)));
    }

    /**
     * Gets the ids of the inlier points.
     *
     * @return the ids.
     */
    private List<String> inlierPointIds() {
        return storage.getPointIds().stream().filter(id -> point(id).isInlier()).toList();
    }

    /**
     * Gets a stored point.
     *
     * @param pointId id of the point.
     * @return the point.
     */
    private ReconstructedPoint3D point(final String pointId) {
        return storage.getPoints(List.of(pointId)).getFirst();
    }

    /**
     * Gets the stored samples of a point.
     *
     * @param pointId id of the point.
     * @return the samples.
     */
    private List<Sample2D> samples(final String pointId) {
        return storage.getPointSamples(List.of(pointId)).getFirst();
    }

    /**
     * Gets the matrices of the stored cameras.
     *
     * @return the matrices, by view.
     */
    private List<Matrix> matrices() {
        return storage.getViewIds().stream()
                .map(viewId -> storage.getCamera(viewId).getCamera().getInternalMatrix())
                .toList();
    }

    /**
     * Gets the inlier samples of the inlier points, which are the ones used by adjustments.
     *
     * @return the samples.
     */
    private List<Sample2D> inlierSamples() {
        return storage.getPointIds().stream()
                .filter(id -> point(id).isInlier())
                .flatMap(id -> samples(id).stream())
                .filter(Sample2D::isInlier)
                .toList();
    }

    /**
     * Computes the sum of squared reprojection errors of some samples.
     *
     * @param samples samples belonging to points.
     * @return the error.
     */
    private double reprojectionError(final List<Sample2D> samples) {
        var sum = 0.0;
        for (final var sample : samples) {
            final var camera = storage.getCamera(sample.getViewId()).getCamera();
            final var distance = camera.project(point(sample.getPointId()).getPoint()).distanceTo(sample.getPoint());
            sum += distance * distance;
        }
        return sum;
    }

    /**
     * Gets the cameras of an input.
     *
     * @param input input of an adjustment.
     * @return the cameras.
     */
    private static List<EstimatedCamera> cameras(final BundleAdjusterInput input) {
        return input.getCameras();
    }

    /**
     * Gets the points of an input.
     *
     * @param input input of an adjustment.
     * @return the points of all groups.
     */
    private static List<ReconstructedPoint3D> points(final BundleAdjusterInput input) {
        return IntStream.range(0, input.getNumberOfGroups())
                .mapToObj(group -> {
                    try {
                        return input.read(group).points();
                    } catch (final ReconstructionException e) {
                        throw new IllegalStateException(e);
                    }
                })
                .flatMap(List::stream)
                .toList();
    }

    /**
     * Creates a result.
     *
     * @param cameras      cameras.
     * @param points       points.
     * @param initialError initial error.
     * @param finalError   final error.
     * @return the result.
     */
    private static BundleAdjusterResult result(
            final List<EstimatedCamera> cameras, final List<ReconstructedPoint3D> points,
            final double initialError, final double finalError) {
        return new BundleAdjusterResult(cameras, points, List.of(), new HashSet<>(), new HashSet<>(), true,
                initialError, finalError, 1, false);
    }

    /**
     * Creates a result that improves the error, from an input.
     *
     * @param input  input of an adjustment.
     * @param camera changes each camera.
     * @param point  changes each point.
     * @return the result.
     */
    private static BundleAdjusterResult echo(
            final BundleAdjusterInput input, final UnaryOperator<EstimatedCamera> camera,
            final UnaryOperator<ReconstructedPoint3D> point) {
        return result(cameras(input).stream().map(camera).toList(), points(input).stream().map(point).toList(),
                INITIAL_ERROR, FINAL_ERROR);
    }

    /**
     * Creates a result with all cameras and points moved.
     *
     * @param input        input of an adjustment.
     * @param initialError initial error.
     * @param finalError   final error.
     * @return the result.
     */
    private static BundleAdjusterResult moved(
            final BundleAdjusterInput input, final double initialError, final double finalError) {
        return result(cameras(input).stream().map(ReconstructionAdjustmentTest::shift).toList(),
                points(input).stream().map(ReconstructionAdjustmentTest::shift).toList(), initialError, finalError);
    }

    /**
     * Creates a result that did not converge, although it moves all cameras and points and improves the error.
     *
     * @param input input of an adjustment.
     * @return the result.
     */
    private static BundleAdjusterResult notConverged(final BundleAdjusterInput input) {
        final var moved = moved(input, INITIAL_ERROR, FINAL_ERROR);
        return new BundleAdjusterResult(moved.getCameras(), moved.getPoints(), List.of(), new HashSet<>(),
                new HashSet<>(), false, INITIAL_ERROR, FINAL_ERROR, 1, false);
    }

    /**
     * Creates a camera slightly different from another one.
     *
     * @param camera a camera.
     * @return the new camera.
     */
    private static EstimatedCamera shift(final EstimatedCamera camera) {
        return withElement(camera, camera.getCamera().getInternalMatrix().getElementAt(0, 3) + SHIFT);
    }

    /**
     * Creates a point slightly different from another one.
     *
     * @param point a point.
     * @return the new point.
     */
    private static ReconstructedPoint3D shift(final ReconstructedPoint3D point) {
        final var coordinates = point.getPoint();
        final var result = new ReconstructedPoint3D();
        result.setId(point.getId());
        final Point3D shifted = new InhomogeneousPoint3D(
                coordinates.getInhomX() + SHIFT, coordinates.getInhomY(), coordinates.getInhomZ());
        result.setPoint(shifted);
        return result;
    }

    /**
     * Creates a copy of a camera having the covariance given by the adjuster.
     *
     * @param camera a camera.
     * @return the new camera.
     */
    private static EstimatedCamera withCovariance(final EstimatedCamera camera) {
        final var result = new EstimatedCamera();
        result.setViewId(camera.getViewId());
        result.setCamera(camera.getCamera());
        result.setCovariance(diagonal(CAMERA_COVARIANCE_SIZE, ADJUSTED_VARIANCE));
        return result;
    }

    /**
     * Creates a copy of a point having the covariance given by the adjuster.
     *
     * @param point a point.
     * @return the new point.
     */
    private static ReconstructedPoint3D withCovariance(final ReconstructedPoint3D point) {
        final var result = SparseReconstruction.copy(point);
        result.setCovariance(diagonal(POINT_COVARIANCE_SIZE, ADJUSTED_VARIANCE));
        return result;
    }

    /**
     * Creates a copy of a camera without covariance, as returned by an adjuster that does not give covariances.
     *
     * @param camera a camera.
     * @return the new camera.
     */
    private static EstimatedCamera withoutCovariance(final EstimatedCamera camera) {
        final var result = new EstimatedCamera();
        result.setViewId(camera.getViewId());
        result.setCamera(camera.getCamera());
        return result;
    }

    /**
     * Creates a copy of a point without covariance, as returned by an adjuster that does not give covariances.
     *
     * @param point a point.
     * @return the new point.
     */
    private static ReconstructedPoint3D withoutCovariance(final ReconstructedPoint3D point) {
        final var result = SparseReconstruction.copy(point);
        result.setCovariance(null);
        return result;
    }

    /**
     * Creates a diagonal matrix.
     *
     * @param size  number of rows and columns.
     * @param value value of the diagonal.
     * @return the matrix.
     */
    private static Matrix diagonal(final int size, final double value) {
        try {
            final var result = Matrix.identity(size, size);
            result.multiplyByScalar(value);
            return result;
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates a camera whose matrix is not finite.
     *
     * @param camera a camera.
     * @return the new camera.
     */
    private static EstimatedCamera notFinite(final EstimatedCamera camera) {
        return withElement(camera, Double.NaN);
    }

    /**
     * Creates a camera with another value of an element of its matrix.
     *
     * @param camera a camera.
     * @param value  value of the last element of the first row.
     * @return the new camera.
     */
    private static EstimatedCamera withElement(final EstimatedCamera camera, final double value) {
        try {
            final var matrix = new Matrix(camera.getCamera().getInternalMatrix());
            matrix.setElementAt(0, 3, value);
            final var result = new EstimatedCamera();
            result.setViewId(camera.getViewId());
            result.setCamera(new PinholeCamera(matrix));
            return result;
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates the result of an adjustment from its input.
     */
    private interface ResultFactory {

        /**
         * Creates a result.
         *
         * @param input input of the adjustment.
         * @return the result.
         * @throws Exception if it cannot be created.
         */
        BundleAdjusterResult create(BundleAdjusterInput input) throws Exception;
    }

    /**
     * What has been given to the adjuster.
     *
     * @param viewIds       ids of the views.
     * @param pointIds      ids of the points.
     * @param configuration configuration of the adjuster during the adjustment.
     */
    private record Used(List<Integer> viewIds, List<String> pointIds, BundleAdjusterConfiguration configuration) {
    }
}
