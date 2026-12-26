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
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.atLeast;
import static org.mockito.ArgumentMatchers.argThat;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.spy;
import static org.mockito.Mockito.verify;

/**
 * Tests for {@link ReconstructionAdjustment}, using a storage that copies all data.
 */
class ReconstructionAdjustmentTest {

    /**
     * Number of views of the scene.
     */
    private static final int VIEWS = 10;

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
        reconstruction = new SparseReconstruction(storage,
                new PointEstimation(new SparseReconstructorConfiguration()));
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

        adjustment.adjustLocal(WINDOW);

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

        adjustment.adjustLocal(WINDOW);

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

        adjustment.adjustLocal(WINDOW);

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

        adjustment.adjustAll();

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
        final var changes = adjustment.adjustAll();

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

        final var changes = adjustment.adjustAll();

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

        final var changes = adjustment.adjustAll();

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
     * Covariances of the result are stored with changed cameras and points.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjustAll_whenResultHasCovariances_storesThem() throws Exception {
        load(VIEWS_WITH_ONE_OLDER);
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

        adjustment.adjustAll();

        assertEquals(cameraCovariance, storage.getCamera(0).getCovariance());
        assertEquals(pointCovariance, point(storage.getPointIds().getFirst()).getCovariance());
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

        final var changes = adjustment.adjustLocal(WINDOW);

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

        final var changes = adjustment.adjustAll();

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

        final var changes = adjustment.adjustAll();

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

        final var changes = adjustment.adjustAll();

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

        final var changes = adjustment.adjustAll();

        assertTrue(changes.failed());
    }

    /**
     * Having nothing to change is not a failure, and a failure changes nothing.
     */
    @Test
    void failed_whenNoneOrFailed_tellsThemApart() {
        assertFalse(ReconstructionAdjustment.Changes.NONE.failed());
        assertTrue(ReconstructionAdjustment.Changes.FAILED.failed());
        assertTrue(ReconstructionAdjustment.Changes.FAILED.isEmpty());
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

        final var changes = adjustment.adjustAll();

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

        assertSame(exception, assertThrows(ReconstructionStorageException.class, adjustment::adjustAll));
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

        assertThrows(ReconstructionStorageException.class, adjustment::adjustAll);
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

        final var changes = adjustment.adjustAll();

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

        final var changes = adjustment.adjustLocal(WINDOW);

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

        final var changes = adjustment.adjustLocal(WINDOW);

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

        final var changes = adjustment.adjustAll();

        assertNotEquals(List.of(), changes.viewIds());
        assertEquals(first, storage.getCamera(0).getCamera().getInternalMatrix());
        assertTrue(reprojectionError(inliers) < error);
    }

    /**
     * Changes without views and points are empty.
     */
    @Test
    void isEmpty_whenOnlyViews_returnsFalse() {
        assertFalse(new ReconstructionAdjustment.Changes(List.of(0), List.of(), false).isEmpty());
        assertFalse(new ReconstructionAdjustment.Changes(List.of(), List.of("0"), false).isEmpty());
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
