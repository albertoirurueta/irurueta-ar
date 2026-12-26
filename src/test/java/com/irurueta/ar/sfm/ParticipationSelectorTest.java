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

import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Set;
import java.util.function.BiPredicate;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link ParticipationSelector}.
 */
class ParticipationSelectorTest {

    /**
     * Number of views of the base scene.
     */
    private static final int VIEWS = 3;

    /**
     * Number of points of the base scene, all of them seen by all views.
     */
    private static final int POINTS = 12;

    /**
     * Number of views of the scenes with intrinsics per view.
     */
    private static final int PER_VIEW_VIEWS = 8;

    /**
     * Number of points of the scene with intrinsics per view and few samples.
     */
    private static final int PER_VIEW_POINTS = 24;

    /**
     * Minimum number of samples of a view.
     */
    private static final int MIN_SAMPLES = ParticipationSelector.MIN_SAMPLES_PER_VIEW;

    /**
     * Third view.
     */
    private static final int THIRD = 2;

    /**
     * Elevation of an added camera, in radians.
     */
    private static final double ELEVATION = 0.2;

    /**
     * Azimuth of an added camera, in radians.
     */
    private static final double AZIMUTH = 0.4;

    /**
     * Azimuth of a second added camera, in radians.
     */
    private static final double OTHER_AZIMUTH = -0.6;

    /**
     * Offset from a camera centre that is considered to be the centre itself.
     */
    private static final double TINY_OFFSET = 1e-12;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int COORDINATES = 3;

    /**
     * All samples of enough views and points are selected, and references are the first two views.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenEnoughData_usesEverythingAndTheFirstTwoViewsAreTheReferences() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());

        final var selection = select(problem);

        assertTrue(selection.isEnoughData());
        assertArrayEquals(new boolean[]{true, true, true}, selection.getUsedViews());
        assertTrue(IntStream.range(0, POINTS).allMatch(selection::isPointUsed));
        assertTrue(IntStream.range(0, problem.getNumberOfSamples()).allMatch(selection::isSampleUsed));
        assertEquals(0, selection.getReferenceView());
        assertEquals(1, selection.getSphereView());
        assertEquals(AdjustedView.NUM_SPHERE_POSE_PARAMETERS + AdjustedView.NUM_FREE_POSE_PARAMETERS,
                selection.getNumberOfCommonParameters());
        assertEquals(AdjustedView.PoseKind.HELD, problem.getView(0).getPoseKind());
        assertEquals(AdjustedView.PoseKind.ON_SPHERE, problem.getView(1).getPoseKind());
        assertEquals(AdjustedView.PoseKind.FREE, problem.getView(THIRD).getPoseKind());
        assertArrayEquals(new int[]{0, 1, 2, 3, 4}, problem.getView(1).getCommonParameterPositions());
        assertArrayEquals(new int[]{5, 6, 7, 8, 9, 10}, problem.getView(THIRD).getCommonParameterPositions());
    }

    /**
     * A null array of excluded samples is rejected.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenNullExcludedSamples_throwsIllegalArgumentException() throws ReconstructionException {
        final var selector = new ParticipationSelector(problem(scene(), BundleAdjusterConfiguration.make()));

        assertThrows(IllegalArgumentException.class, () -> selector.select(null));
    }

    /**
     * An array of excluded samples of the wrong length is rejected.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenWrongNumberOfExcludedSamples_throwsIllegalArgumentException() throws ReconstructionException {
        final var selector = new ParticipationSelector(problem(scene(), BundleAdjusterConfiguration.make()));
        final var excluded = new boolean[1];

        assertThrows(IllegalArgumentException.class, () -> selector.select(excluded));
    }

    /**
     * A view with fewer than 6 usable samples does not take part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenViewHasFiveSamples_leavesItOut() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());

        final var selection = select(problem,
                (view, point) -> view == THIRD && point >= MIN_SAMPLES - 1);

        assertArrayEquals(new boolean[]{true, true, false}, selection.getUsedViews());
        assertFalse(selection.isSampleUsed(sample(problem, THIRD, 0)));
        assertEquals(AdjustedView.PoseKind.HELD, problem.getView(THIRD).getPoseKind());
        assertEquals(0, problem.getView(THIRD).getCommonParameterPositions().length);
    }

    /**
     * A view with 6 usable samples takes part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenViewHasSixSamples_usesIt() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());

        final var selection = select(problem, (view, point) -> view == THIRD && point >= MIN_SAMPLES);

        assertTrue(selection.isViewUsed(THIRD));
        assertFalse(selection.isSampleUsed(sample(problem, THIRD, MIN_SAMPLES)));
    }

    /**
     * Samples of the same point count only once for a view.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenViewSamplesAreOfOnePoint_leavesItOut() throws ReconstructionException {
        final var scene = scene();
        final var camera = scene.addCamera(AZIMUTH, ELEVATION, 0.0);
        IntStream.range(0, MIN_SAMPLES).forEach(i -> scene.addSample(camera, 0));

        final var selection = select(problem(scene, BundleAdjusterConfiguration.make()));

        assertFalse(selection.isViewUsed(camera));
        assertTrue(selection.isPointUsed(0));
    }

    /**
     * A point with one sample does not take part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenPointHasOneSample_leavesItOut() throws ReconstructionException {
        final var scene = scene();
        final var point = scene.addPoint(0);

        final var selection = select(problem(scene, BundleAdjusterConfiguration.make()));

        assertFalse(selection.isPointUsed(point));
        assertTrue(selection.isEnoughData());
    }

    /**
     * A point seen only by two cameras with the same centre has no parallax and does not take part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenPointHasNoParallax_leavesItOut() throws ReconstructionException {
        final var scene = scene();
        final var camera = scene.addCameraWithCentreOf(0);
        IntStream.range(0, MIN_SAMPLES).forEach(point -> scene.addSample(camera, point));
        final var point = scene.addPoint(0, camera);

        final var selection = select(problem(scene, BundleAdjusterConfiguration.make()));

        assertTrue(selection.isViewUsed(camera));
        assertFalse(selection.isPointUsed(point));
    }

    /**
     * A point at infinity does not take part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenPointAtInfinity_leavesItOut() throws ReconstructionException {
        final var input = scene().createInput();
        input.points().getFirst().setPoint(new HomogeneousPoint3D(1.0, 0.0, 0.0, 0.0));

        final var selection = select(createProblem(input.toInput(), BundleAdjusterConfiguration.make()));

        assertFalse(selection.isPointUsed(0));
        assertTrue(selection.isPointUsed(1));
    }

    /**
     * A sample whose projection is not finite is not usable.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenProjectionNotFinite_doesNotUseTheSample() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());
        moveToCentre(problem, 0, 0, 0.0);

        final var selection = select(problem);

        assertFalse(selection.isSampleUsed(sample(problem, 0, 0)));
        assertTrue(selection.isSampleUsed(sample(problem, 1, 0)));
        assertTrue(selection.isPointUsed(0));
    }

    /**
     * A camera centre that is the point itself does not give parallax.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenPointIsAtACentre_skipsThatRay() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());
        moveToCentre(problem, 0, 0, TINY_OFFSET);

        final var selection = select(problem, (view, point) -> view == THIRD && point == 0);

        assertFalse(selection.isPointUsed(0));
    }

    /**
     * A removal causes other removals.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenARemovalCausesAnother_removesBoth() throws ReconstructionException {
        final var scene = scene();
        final var first = scene.addCamera(AZIMUTH, ELEVATION, 0.0);
        final var second = scene.addCamera(OTHER_AZIMUTH, ELEVATION, 0.0);
        IntStream.range(0, MIN_SAMPLES - 2).forEach(point -> scene.addSample(first, point));
        IntStream.range(0, MIN_SAMPLES - 1).forEach(point -> scene.addSample(second, point));
        final var point = scene.addPoint(first, second);

        final var selection = select(problem(scene, BundleAdjusterConfiguration.make()));

        assertFalse(selection.isViewUsed(first));
        assertFalse(selection.isPointUsed(point));
        assertFalse(selection.isViewUsed(second));
        assertTrue(selection.isEnoughData());
    }

    /**
     * A group of views that shares no point with the reference does not take part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSeparateGroup_leavesItOut() throws ReconstructionException {
        final var scene = scene();
        final var first = scene.addCamera(AZIMUTH, ELEVATION, 0.0);
        final var second = scene.addCamera(OTHER_AZIMUTH, ELEVATION, 0.0);
        final var points = IntStream.range(0, MIN_SAMPLES).map(i -> scene.addPoint(first, second)).toArray();

        final var selection = select(problem(scene, BundleAdjusterConfiguration.make()));

        assertFalse(selection.isViewUsed(first));
        assertFalse(selection.isViewUsed(second));
        assertTrue(Arrays.stream(points).noneMatch(selection::isPointUsed));
        assertTrue(selection.isViewUsed(0));
    }

    /**
     * A separate group of views with a single held view does not take part, because nothing would keep its scale.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSeparateGroupHasOneHeldView_leavesItOut() throws ReconstructionException {
        final var scene = scene();
        final var first = scene.addCamera(AZIMUTH, ELEVATION, 0.0);
        final var second = scene.addCamera(OTHER_AZIMUTH, ELEVATION, 0.0);
        final var points = IntStream.range(0, MIN_SAMPLES).map(i -> scene.addPoint(first, second)).toArray();

        final var selection = select(problem(scene, holding(0, first)));

        assertFalse(selection.isViewUsed(first));
        assertFalse(selection.isViewUsed(second));
        assertTrue(Arrays.stream(points).noneMatch(selection::isPointUsed));
        assertTrue(selection.isViewUsed(THIRD));
        // the held view of the other group does not fix the scale of the reference group
        assertEquals(1, selection.getSphereView());
    }

    /**
     * A separate group of views takes part when two of its views, with different centres, are held.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSeparateGroupHasTwoHeldViews_keepsIt() throws ReconstructionException {
        final var scene = scene();
        final var first = scene.addCamera(AZIMUTH, ELEVATION, 0.0);
        final var second = scene.addCamera(OTHER_AZIMUTH, ELEVATION, 0.0);
        final var points = IntStream.range(0, MIN_SAMPLES).map(i -> scene.addPoint(first, second)).toArray();

        final var selection = select(problem(scene, holding(0, first, second)));

        assertTrue(selection.isViewUsed(first));
        assertTrue(selection.isViewUsed(second));
        assertTrue(Arrays.stream(points).allMatch(selection::isPointUsed));
        assertTrue(selection.isViewUsed(THIRD));
        assertEquals(0, selection.getReferenceView());
        assertEquals(1, selection.getSphereView());
    }

    /**
     * When the first view does not take part, the following two are the references.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenFirstViewLeftOut_usesTheNextTwo() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());

        final var selection = select(problem, (view, point) -> view == 0);

        assertEquals(1, selection.getReferenceView());
        assertEquals(THIRD, selection.getSphereView());
    }

    /**
     * When the second view does not take part, the third one is on the sphere.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSecondViewLeftOut_usesTheThirdOne() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());

        final var selection = select(problem, (view, point) -> view == 1);

        assertEquals(0, selection.getReferenceView());
        assertEquals(THIRD, selection.getSphereView());
    }

    /**
     * A second view with the centre of the first one cannot keep the scale.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSecondViewSharesCentre_skipsIt() throws ReconstructionException {
        final var scene = BundleAdjustmentScene.builder().views(VIEWS).points(POINTS).sharedReferenceCentre().build();

        final var selection = select(problem(scene, BundleAdjusterConfiguration.make()));

        assertEquals(THIRD, selection.getSphereView());
        assertTrue(selection.isViewUsed(1));
    }

    /**
     * Two held views with different centres fix the scale.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenTwoViewsHeld_hasNoSphereView() throws ReconstructionException {
        final var problem = problem(scene(), holding(1, THIRD));

        final var selection = select(problem);

        assertEquals(1, selection.getReferenceView());
        assertEquals(-1, selection.getSphereView());
        assertEquals(AdjustedView.PoseKind.FREE, problem.getView(0).getPoseKind());
        assertEquals(AdjustedView.PoseKind.HELD, problem.getView(THIRD).getPoseKind());
    }

    /**
     * With one held view, the next one, starting again after the last, keeps its distance.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenLastViewHeld_usesTheFirstOneForTheScale() throws ReconstructionException {
        final var selection = select(problem(scene(), holding(THIRD)));

        assertEquals(THIRD, selection.getReferenceView());
        assertEquals(0, selection.getSphereView());
    }

    /**
     * A view held by the caller needs only one sample.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenHeldViewHasOneSample_usesIt() throws ReconstructionException {
        final var problem = problem(scene(), holding(THIRD));

        final var selection = select(problem, (view, point) -> view == THIRD && point > 0);

        assertTrue(selection.isViewUsed(THIRD));
        assertEquals(THIRD, selection.getReferenceView());
    }

    /**
     * A held view without samples does not take part, so the first view is held too.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenHeldViewHasNoSamples_holdsTheFirstOne() throws ReconstructionException {
        final var problem = problem(scene(), holding(THIRD));

        final var selection = select(problem, (view, point) -> view == THIRD);

        assertFalse(selection.isViewUsed(THIRD));
        assertEquals(0, selection.getReferenceView());
        assertEquals(1, selection.getSphereView());
    }

    /**
     * A view held by the caller whose own intrinsics are refined needs 6 samples.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenHeldViewRefinesOwnIntrinsics_needsSixSamples() throws ReconstructionException {
        final var problem = problem(perViewScene(PER_VIEW_VIEWS + 1),
                holding(THIRD).setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW));

        final var selection = select(problem, (view, point) -> view == THIRD && point >= MIN_SAMPLES - 1);

        assertFalse(selection.isViewUsed(THIRD));
        assertTrue(selection.isEnoughData());
    }

    /**
     * Held points fix the scale, and the first view is held too.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenOnlyPointsHeld_holdsTheFirstView() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make().setHeldPoints(Set.of(0)));

        final var selection = select(problem);

        assertEquals(0, selection.getReferenceView());
        assertEquals(-1, selection.getSphereView());
        assertEquals(AdjustedView.PoseKind.HELD, problem.getView(0).getPoseKind());
        assertEquals(AdjustedView.PoseKind.FREE, problem.getView(1).getPoseKind());
    }

    /**
     * A held view and a held point fix the scale.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenViewAndPointHeld_hasNoSphereView() throws ReconstructionException {
        final var selection = select(problem(scene(), holding(1).setHeldPoints(Set.of(0))));

        assertEquals(1, selection.getReferenceView());
        assertEquals(-1, selection.getSphereView());
    }

    /**
     * A held point needs one sample and no parallax.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenHeldPointHasOneSample_usesIt() throws ReconstructionException {
        final var scene = scene();
        final var point = scene.addPoint(0);

        final var selection = select(problem(scene, BundleAdjusterConfiguration.make().setHeldPoints(Set.of(point))));

        assertTrue(selection.isPointUsed(point));
    }

    /**
     * Shared intrinsics come before the poses and are used by all views.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSharedIntrinsics_placesThemFirst() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setSkewnessRefined(true));

        final var selection = select(problem);

        assertEquals(AdjustedView.NUM_INTRINSICS + AdjustedView.NUM_SPHERE_POSE_PARAMETERS
                + AdjustedView.NUM_FREE_POSE_PARAMETERS, selection.getNumberOfCommonParameters());
        assertArrayEquals(new int[]{0, 1, 2, 3, 4}, problem.getView(0).getCommonParameterPositions());
        assertArrayEquals(new int[]{0, 1, 2, 3, 4, 5, 6, 7, 8, 9},
                problem.getView(1).getCommonParameterPositions());
    }

    /**
     * Intrinsics per view follow the pose of each view.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenIntrinsicsPerView_placesThemAfterEachPose() throws ReconstructionException {
        final var problem = problem(perViewScene(PER_VIEW_VIEWS),
                BundleAdjusterConfiguration.make().setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW));

        final var selection = select(problem);

        assertTrue(selection.isEnoughData());
        assertArrayEquals(new int[]{0, 1, 2, 3}, problem.getView(0).getCommonParameterPositions());
        assertArrayEquals(new int[]{9, 10, 11, 12, 4, 5, 6, 7, 8},
                problem.getView(1).getCommonParameterPositions());
    }

    /**
     * A single view taking part is not enough.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenOneViewLeft_reportsNotEnoughData() throws ReconstructionException {
        final var allPoints = Set.copyOf(IntStream.range(0, POINTS).boxed().toList());
        final var problem = problem(scene(), holding(0).setHeldPoints(allPoints));

        final var selection = select(problem, (view, point) -> view != 0);

        assertNotEnoughData(selection);
        assertTrue(selection.isViewUsed(0));
    }

    /**
     * Without any usable sample nothing takes part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenAllSamplesExcluded_reportsNotEnoughData() throws ReconstructionException {
        final var problem = problem(scene(), BundleAdjusterConfiguration.make());

        final var selection = select(problem, (view, point) -> true);

        assertNotEnoughData(selection);
        assertFalse(selection.isViewUsed(0));
        assertFalse(selection.isPointUsed(0));
        assertEquals(AdjustedView.PoseKind.HELD, problem.getView(1).getPoseKind());
    }

    /**
     * Without a view away from the centre of the reference, and with held points at that centre, there is no scale.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenNoViewCanKeepTheScale_reportsNotEnoughData() throws ReconstructionException {
        final var scene = BundleAdjustmentScene.builder().views(2).points(MIN_SAMPLES + 1).sharedReferenceCentre()
                .build();
        final var held = Set.copyOf(IntStream.rangeClosed(0, MIN_SAMPLES).boxed().toList());
        final var problem = problem(scene, BundleAdjusterConfiguration.make().setHeldPoints(held));
        held.forEach(point -> moveToCentre(problem, 0, point, TINY_OFFSET));

        final var selection = select(problem);

        assertNotEnoughData(selection);
    }

    /**
     * Fewer than 8 views taking part are not enough with intrinsics per view.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSevenViewsWithIntrinsicsPerView_reportsNotEnoughData() throws ReconstructionException {
        final var problem = problem(perViewScene(PER_VIEW_VIEWS),
                BundleAdjusterConfiguration.make().setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW));

        final var selection = select(problem, (view, point) -> view == THIRD);

        assertNotEnoughData(selection);
    }

    /**
     * Not having more coordinates than parameters is not enough.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenNotMoreCoordinatesThanParameters_reportsNotEnoughData() throws ReconstructionException {
        final var scene = BundleAdjustmentScene.builder().views(PER_VIEW_VIEWS).points(PER_VIEW_POINTS).build();
        final var problem = problem(scene,
                BundleAdjusterConfiguration.make().setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW));

        // each point is seen by two consecutive views, so each view has 6 samples
        final var selection = select(problem, (view, point) -> view != point % PER_VIEW_VIEWS
                && view != (point + 1) % PER_VIEW_VIEWS);

        assertNotEnoughData(selection);
        assertTrue(selection.isViewUsed(0));
        assertTrue(selection.isPointUsed(0));
    }

    /**
     * Without common parameters the dummy one of the solver is counted.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenOnlyOnePointToRefine_countsTheDummyParameter() throws ReconstructionException {
        final var scene = BundleAdjustmentScene.builder().views(2).points(1).build();

        final var selection = select(problem(scene, holding(0, 1)));

        assertNotEnoughData(selection);
    }

    /**
     * With all views held only points are refined.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenAllViewsHeld_hasNoCommonParameters() throws ReconstructionException {
        final var scene = BundleAdjustmentScene.builder().views(2).points(2).build();

        final var selection = select(problem(scene, holding(0, 1)));

        assertTrue(selection.isEnoughData());
        assertEquals(0, selection.getNumberOfCommonParameters());
    }

    /**
     * Creates the base scene.
     *
     * @return a new scene.
     */
    private static BundleAdjustmentScene scene() {
        return BundleAdjustmentScene.builder().views(VIEWS).points(POINTS).build();
    }

    /**
     * Creates a scene large enough to refine intrinsics per view.
     *
     * @param views number of views.
     * @return a new scene.
     */
    private static BundleAdjustmentScene perViewScene(final int views) {
        return BundleAdjustmentScene.builder().views(views).points(PER_VIEW_POINTS * 2).build();
    }

    /**
     * Creates the problem under test. Subclasses create it in another mode.
     *
     * @param input         input of the problem.
     * @param configuration configuration of the adjustment.
     * @return the problem.
     * @throws ReconstructionException if the input cannot be read.
     */
    BundleAdjustmentProblem createProblem(
            final BundleAdjusterInput input, final BundleAdjusterConfiguration configuration)
            throws ReconstructionException {
        return new BundleAdjustmentProblem(input, configuration);
    }

    /**
     * Creates a problem from a scene.
     *
     * @param scene         the scene.
     * @param configuration configuration of the adjustment.
     * @return the problem.
     * @throws ReconstructionException if the input cannot be read.
     */
    private BundleAdjustmentProblem problem(
            final BundleAdjustmentScene scene, final BundleAdjusterConfiguration configuration)
            throws ReconstructionException {
        return createProblem(scene.createInput().toInput(), configuration);
    }

    /**
     * Creates a configuration that holds some views.
     *
     * @param views positions of the held views.
     * @return a new configuration.
     */
    private static BundleAdjusterConfiguration holding(final int... views) {
        return BundleAdjusterConfiguration.make().setHeldViewIds(Set.copyOf(
                Arrays.stream(views).mapToObj(BundleAdjustmentScene::viewId).toList()));
    }

    /**
     * Selects without excluding any sample.
     *
     * @param problem the problem.
     * @return the selection.
     */
    private static ParticipationSelector.Selection select(final BundleAdjustmentProblem problem) {
        return select(problem, (view, point) -> false);
    }

    /**
     * Selects excluding some samples.
     *
     * @param problem  the problem.
     * @param excluded indicates, from the positions of its view and point, whether a sample is excluded.
     * @return the selection.
     */
    private static ParticipationSelector.Selection select(
            final BundleAdjustmentProblem problem, final BiPredicate<Integer, Integer> excluded) {
        final var samples = new boolean[problem.getNumberOfSamples()];
        for (var i = 0; i < samples.length; i++) {
            samples[i] = excluded.test(problem.getSampleView(i), problem.getSamplePoint(i));
        }
        return new ParticipationSelector(problem).select(samples);
    }

    /**
     * Finds a sample.
     *
     * @param problem the problem.
     * @param view    position of its view.
     * @param point   position of its point.
     * @return position of the sample.
     */
    private static int sample(final BundleAdjustmentProblem problem, final int view, final int point) {
        return IntStream.range(problem.getFirstSample(point), problem.getEndSample(point))
                .filter(i -> problem.getSampleView(i) == view)
                .findFirst()
                .orElseThrow();
    }

    /**
     * Moves a point next to the centre of a view.
     *
     * @param problem the problem.
     * @param view    position of the view.
     * @param point   position of the point.
     * @param offset  offset added to each coordinate of the centre.
     */
    private static void moveToCentre(
            final BundleAdjustmentProblem problem, final int view, final int point, final double offset) {
        final var centre = problem.getView(view).getCenter();
        problem.setPoint(point, new InhomogeneousPoint3D(
                centre.getInhomX() + offset, centre.getInhomY() + offset, centre.getInhomZ() + offset));
    }

    /**
     * Asserts that there is not enough data.
     *
     * @param selection the selection.
     */
    private static void assertNotEnoughData(final ParticipationSelector.Selection selection) {
        assertFalse(selection.isEnoughData());
        assertEquals(-1, selection.getReferenceView());
        assertEquals(-1, selection.getSphereView());
        assertEquals(0, selection.getNumberOfCommonParameters());
    }
}
