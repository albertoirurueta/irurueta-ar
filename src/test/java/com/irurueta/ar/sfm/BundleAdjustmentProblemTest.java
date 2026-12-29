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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link BundleAdjustmentProblem}.
 */
class BundleAdjustmentProblemTest {

    /**
     * Focal length of the cameras of the hand computed scene.
     */
    private static final double FOCAL_LENGTH = 100.0;

    /**
     * Number of points of the hand computed scene.
     */
    private static final int NUMBER_OF_POINTS = 6;

    /**
     * Number of samples of the hand computed scene.
     */
    private static final int NUMBER_OF_SAMPLES = 2 * NUMBER_OF_POINTS;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int COORDINATES = 3;

    /**
     * Position of the second sample of the second point of the hand computed scene.
     */
    private static final int SAMPLE = 3;

    /**
     * Number of samples used to compute an error by hand.
     */
    private static final int SELECTED_SAMPLES = 3;

    /**
     * Depth of the first point of the hand computed scene.
     */
    private static final double DEPTH = 5.0;

    /**
     * Horizontal displacement of the first sample.
     */
    private static final double DISPLACEMENT_X = 3.0;

    /**
     * Vertical displacement of the first sample.
     */
    private static final double DISPLACEMENT_Y = 4.0;

    /**
     * Quality score of the first sample.
     */
    private static final double FIRST_QUALITY_SCORE = 2.0;

    /**
     * Quality score of the second sample.
     */
    private static final double SECOND_QUALITY_SCORE = 4.0;

    /**
     * Id of a view that does not exist.
     */
    private static final int UNKNOWN_VIEW_ID = 999;

    /**
     * Number of views of the generated scenes with intrinsics per view.
     */
    private static final int PER_VIEW_VIEWS = 8;

    /**
     * Number of intrinsic parameters.
     */
    private static final int INTRINSICS = 5;

    /**
     * Tolerance of computed values.
     */
    private static final double TOLERANCE = 1e-8;

    /**
     * Number of points of the generated scene whose points are requested.
     */
    private static final int SCENE_POINTS = 12;

    /**
     * Number of points of each group of that scene.
     */
    private static final int SCENE_POINTS_PER_GROUP = 4;

    /**
     * Id of a requested point.
     */
    private static final String POINT_ID = "requested";

    /**
     * Nothing is requested by default.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getJointCovariancePoints_whenNotRequested_returnsEmpty() throws ReconstructionException {
        final var problem = createProblem(new HandScene().input(), BundleAdjusterConfiguration.make());

        assertArrayEquals(new int[0], problem.getJointCovariancePoints());
    }

    /**
     * The positions of the requested points are returned in the order requested, with repetitions.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getJointCovariancePoints_whenRequested_returnsPositionsInOrder() throws ReconstructionException {
        final var input = sceneInput(SCENE_POINTS);
        final var configuration = BundleAdjusterConfiguration.make()
                .setJointCovariancePointIds(List.of("point-9", "point-1", "point-9"));

        final var problem = createProblem(GroupedBundleAdjusterInputs.split(input, SCENE_POINTS_PER_GROUP),
                configuration);

        assertArrayEquals(new int[]{9, 1, 9}, problem.getJointCovariancePoints());
    }

    /**
     * An id that no point has is rejected.
     */
    @Test
    void constructor_whenUnknownJointCovariancePoint_throwsIllegalArgumentException() {
        assertRejected(new HandScene().input(),
                BundleAdjusterConfiguration.make().setJointCovariancePointIds(List.of("unknown")),
                "unknown point of joint covariance");
    }

    /**
     * An id that several points have is rejected.
     */
    @Test
    void constructor_whenAmbiguousJointCovariancePoint_throwsIllegalArgumentException() {
        final var scene = new HandScene();
        scene.points.getFirst().setId(POINT_ID);
        scene.points.getLast().setId(POINT_ID);

        assertRejected(scene.input(),
                BundleAdjusterConfiguration.make().setJointCovariancePointIds(List.of(POINT_ID)),
                "several points have the id");
    }

    /**
     * The id of a held point is rejected.
     */
    @Test
    void constructor_whenHeldJointCovariancePoint_throwsIllegalArgumentException() {
        final var scene = new HandScene();
        scene.points.getFirst().setId(POINT_ID);

        assertRejected(scene.input(), BundleAdjusterConfiguration.make().setHeldPoints(Set.of(0))
                .setJointCovariancePointIds(List.of(POINT_ID)), "held point");
    }

    /**
     * A valid input is copied into arrays.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void constructor_whenValidInput_copiesData() throws ReconstructionException {
        final var scene = new HandScene();
        // holding a camera and a point fixes the scale, so one more point is needed to have enough coordinates
        scene.addPoint(new InhomogeneousPoint3D(0.0, 0.0, DEPTH), 2);
        final var configuration = BundleAdjusterConfiguration.make()
                .setHeldViewIds(Set.of(BundleAdjustmentScene.viewId(1))).setHeldPoints(Set.of(2));

        final var problem = createProblem(scene.input(), configuration);

        assertSame(configuration, problem.getConfiguration());
        assertEquals(2, problem.getNumberOfViews());
        assertEquals(BundleAdjustmentScene.viewId(1), problem.getView(1).getViewId());
        assertFalse(problem.isViewHeld(0));
        assertTrue(problem.isViewHeld(1));
        assertEquals(NUMBER_OF_POINTS + 1, problem.getNumberOfPoints());
        assertTrue(problem.isPointHeld(2));
        assertFalse(problem.isPointHeld(1));
        assertFalse(problem.isUndetermined(1));
        assertSame(scene.points.get(1), problem.getSourcePoint(1));
        assertEquals(NUMBER_OF_SAMPLES + 2, problem.getNumberOfSamples());
        assertEquals(2, problem.getFirstSample(1));
        final var secondPointEnd = 4;
        assertEquals(secondPointEnd, problem.getEndSample(1));
        assertSame(scene.samples.get(SAMPLE), problem.getSample(SAMPLE));
        assertEquals(1, problem.getSampleView(SAMPLE));
        assertEquals(1, problem.getSamplePoint(SAMPLE));
        assertEquals(1.0, problem.getWeight(SAMPLE));
        final var observation = problem.getObservation(SAMPLE);
        assertArrayEquals(new double[]{scene.samples.get(SAMPLE).getPoint().getInhomX(),
                scene.samples.get(SAMPLE).getPoint().getInhomY()},
                new double[]{observation.getInhomX(), observation.getInhomY()});
        assertArrayEquals(coordinates(scene.points.get(1)), coordinates(problem.getInitialPoint(1)));
    }

    /**
     * Points of several groups are numbered consecutively.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void constructor_whenSeveralGroups_numbersPointsConsecutively() throws ReconstructionException {
        final var scene = new HandScene();
        final var half = NUMBER_OF_POINTS / 2;
        final var input = mock(BundleAdjusterInput.class);
        when(input.getCameras()).thenReturn(scene.cameras);
        when(input.getNumberOfGroups()).thenReturn(2);
        for (var group = 0; group < 2; group++) {
            final var points = scene.points.subList(half * group, half * (group + 1));
            final var samples = points.stream().map(point -> scene.samples.stream()
                    .filter(sample -> sample.getReconstructedPoint() == point).toList()).toList();
            when(input.getNumberOfPoints(group)).thenReturn(half);
            when(input.getNumberOfSamples(group)).thenReturn(2 * half);
            when(input.read(group)).thenReturn(new BundleAdjusterPointGroup(points, samples));
        }

        final var problem = createProblem(input, BundleAdjusterConfiguration.make());

        assertEquals(NUMBER_OF_POINTS, problem.getNumberOfPoints());
        assertEquals(NUMBER_OF_SAMPLES, problem.getNumberOfSamples());
        assertSame(scene.points.get(half), problem.getSourcePoint(half));
        assertEquals(half, problem.getSamplePoint(2 * half));
    }

    /**
     * A group that does not match the declared sizes is rejected.
     *
     * @param points  declared number of points.
     * @param samples declared number of samples.
     * @throws ReconstructionException if the input cannot be read.
     */
    @ParameterizedTest
    @CsvSource({"7, 12", "6, 13"})
    void constructor_whenGroupDoesNotMatchSizes_throwsIllegalArgumentException(
            final int points, final int samples) throws ReconstructionException {
        final var scene = new HandScene();
        final var input = mock(BundleAdjusterInput.class);
        when(input.getCameras()).thenReturn(scene.cameras);
        when(input.getNumberOfGroups()).thenReturn(1);
        when(input.getNumberOfPoints(0)).thenReturn(points);
        when(input.getNumberOfSamples(0)).thenReturn(samples);
        when(input.read(0)).thenReturn(scene.input().read(0));

        assertRejected(input, BundleAdjusterConfiguration.make(), "declared number");
    }

    /**
     * A group that is not returned is rejected.
     */
    @Test
    void constructor_whenNullGroup_throwsIllegalArgumentException() {
        final var input = mock(BundleAdjusterInput.class);
        when(input.getCameras()).thenReturn(new HandScene().cameras);
        when(input.getNumberOfGroups()).thenReturn(1);
        when(input.getNumberOfPoints(0)).thenReturn(1);

        assertRejected(input, BundleAdjusterConfiguration.make(), "declared number");
    }

    /**
     * A single view is rejected.
     */
    @Test
    void constructor_whenOneView_throwsIllegalArgumentException() {
        final var input = mock(BundleAdjusterInput.class);
        when(input.getCameras()).thenReturn(new HandScene().cameras.subList(0, 1));

        assertRejected(input, BundleAdjusterConfiguration.make(), "2 views");
    }

    /**
     * An input without cameras is rejected.
     */
    @Test
    void constructor_whenNullCameras_throwsIllegalArgumentException() {
        final var input = mock(BundleAdjusterInput.class);
        when(input.getCameras()).thenReturn(null);

        assertRejected(input, BundleAdjusterConfiguration.make(), "2 views");
    }

    /**
     * An input without points is rejected.
     */
    @Test
    void constructor_whenNoPoints_throwsIllegalArgumentException() {
        final var scene = new HandScene();
        scene.points.clear();
        scene.samples.clear();

        assertRejected(scene.input(), BundleAdjusterConfiguration.make(), "no points");
    }

    /**
     * Two cameras with the same view id are rejected.
     */
    @Test
    void constructor_whenRepeatedViewId_throwsIllegalArgumentException() {
        final var scene = new HandScene();
        scene.cameras.get(1).setViewId(BundleAdjustmentScene.viewId(0));

        assertRejected(scene.input(), BundleAdjusterConfiguration.make(), "repeated view id");
    }

    /**
     * A sample of a view without a camera is rejected.
     */
    @Test
    void constructor_whenSampleOfUnknownView_throwsIllegalArgumentException() {
        final var scene = new HandScene();
        scene.samples.getFirst().setViewId(UNKNOWN_VIEW_ID);

        assertRejected(scene.input(), BundleAdjusterConfiguration.make(), "unknown view");
    }

    /**
     * A sample without a point is rejected.
     */
    @Test
    void constructor_whenSampleWithoutCoordinates_throwsIllegalArgumentException() {
        final var scene = new HandScene();
        scene.samples.getFirst().setPoint(null);

        assertRejected(scene.input(), BundleAdjusterConfiguration.make(), "finite coordinates");
    }

    /**
     * A sample with non-finite coordinates is rejected.
     *
     * @param x horizontal coordinate.
     * @param y vertical coordinate.
     */
    @ParameterizedTest
    @CsvSource({"NaN, 0.0", "0.0, Infinity"})
    void constructor_whenSampleNotFinite_throwsIllegalArgumentException(final double x, final double y) {
        final var scene = new HandScene();
        scene.samples.getFirst().setPoint(new InhomogeneousPoint2D(x, y));

        assertRejected(scene.input(), BundleAdjusterConfiguration.make(), "finite coordinates");
    }

    /**
     * A negative or non-finite quality score is rejected when quality scores are used.
     *
     * @param qualityScore rejected quality score.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-1.0, Double.NaN, Double.POSITIVE_INFINITY})
    void constructor_whenInvalidWeight_throwsIllegalArgumentException(final double qualityScore) {
        final var scene = new HandScene();
        scene.samples.getFirst().setQualityScore(qualityScore);

        assertRejected(scene.input(), BundleAdjusterConfiguration.make().setQualityScoresUsed(true), "weight");
    }

    /**
     * A point without coordinates is rejected.
     */
    @Test
    void constructor_whenPointWithoutCoordinates_throwsIllegalArgumentException() {
        final var scene = new HandScene();
        scene.points.getFirst().setPoint(null);

        assertRejected(scene.input(), BundleAdjusterConfiguration.make(), "has no coordinates");
    }

    /**
     * A held view without a camera is rejected.
     */
    @Test
    void constructor_whenUnknownHeldView_throwsIllegalArgumentException() {
        assertRejected(new HandScene().input(),
                BundleAdjusterConfiguration.make().setHeldViewIds(Set.of(UNKNOWN_VIEW_ID)), "unknown held view");
    }

    /**
     * A held point out of the input is rejected.
     */
    @Test
    void constructor_whenUnknownHeldPoint_throwsIllegalArgumentException() {
        assertRejected(new HandScene().input(),
                BundleAdjusterConfiguration.make().setHeldPoints(Set.of(NUMBER_OF_POINTS)), "unknown held point");
    }

    /**
     * Intrinsics per view require 8 views.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void constructor_whenPerViewWithSevenViews_throwsIllegalArgumentException() throws ReconstructionException {
        final var configuration = BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW);
        final var rejected = BundleAdjustmentScene.builder().views(PER_VIEW_VIEWS - 1).build().createInput()
                .toInput();
        final var accepted = BundleAdjustmentScene.builder().views(PER_VIEW_VIEWS).build().createInput().toInput();

        assertRejected(rejected, configuration, "8 views");
        assertEquals(PER_VIEW_VIEWS,
                createProblem(accepted, configuration).getNumberOfViews());
    }

    /**
     * Skewness can only be refined with shared intrinsics.
     *
     * @param mode mode rejecting the refinement of skewness.
     */
    @ParameterizedTest
    @EnumSource(value = BundleAdjusterIntrinsicsMode.class, names = {"FIXED", "PER_VIEW"})
    void constructor_whenSkewnessRefinedWithoutShared_throwsIllegalArgumentException(
            final BundleAdjusterIntrinsicsMode mode) {
        assertRejected(new HandScene().input(),
                BundleAdjusterConfiguration.make().setIntrinsicsMode(mode).setSkewnessRefined(true),
                "skewness");
    }

    /**
     * Two views need more than 5 points with fixed intrinsics, more than 9 with shared ones, and more than 10 with
     * skewness.
     *
     * @param mode     intrinsics mode.
     * @param skewness whether skewness is refined.
     * @param points   largest number of points that is rejected.
     */
    @ParameterizedTest
    @CsvSource({"FIXED, false, 5", "SHARED, false, 9", "SHARED, true, 10"})
    void constructor_whenCoordinatesNotMoreThanParameters_throwsIllegalArgumentException(
            final BundleAdjusterIntrinsicsMode mode, final boolean skewness, final int points) {
        final var configuration = BundleAdjusterConfiguration.make().setIntrinsicsMode(mode)
                .setSkewnessRefined(skewness);

        assertRejected(sceneInput(points), configuration, "more coordinates than parameters");
        assertDoesNotThrow(() -> createProblem(sceneInput(points + 1), configuration));
    }

    /**
     * Points seen once are counted neither as coordinates nor as parameters.
     */
    @Test
    void constructor_whenPointsSeenOnce_doesNotCountThem() {
        final var scene = new HandScene();
        for (var i = 0; i < NUMBER_OF_POINTS; i++) {
            scene.addPoint(new InhomogeneousPoint3D(0.0, 0.0, DEPTH), 1);
        }

        assertDoesNotThrow(() -> createProblem(scene.input(), BundleAdjusterConfiguration.make()));
    }

    /**
     * Two held cameras with different centres have no parameters.
     */
    @Test
    void constructor_whenBothViewsHeld_countsNoPoseParameters() {
        final var configuration = BundleAdjusterConfiguration.make().setHeldViewIds(
                Set.of(BundleAdjustmentScene.viewId(0), BundleAdjustmentScene.viewId(1)));

        assertDoesNotThrow(() -> createProblem(sceneInput(1), configuration));
    }

    /**
     * A held point fixes the scale, so the second camera has 6 parameters.
     */
    @Test
    void constructor_whenHeldPointFixesScale_countsFreeSecondView() {
        final var configuration = BundleAdjusterConfiguration.make().setHeldPoints(Set.of(0));

        assertRejected(sceneInput(NUMBER_OF_POINTS), configuration, "24 coordinates and 24 parameters");
        assertDoesNotThrow(() -> createProblem(sceneInput(NUMBER_OF_POINTS),
                BundleAdjusterConfiguration.make()));
    }

    /**
     * A held point is counted even if it is seen once.
     */
    @Test
    void constructor_whenHeldPointSeenOnce_countsIt() {
        final var scene = new HandScene();
        scene.addPoint(new InhomogeneousPoint3D(0.0, 0.0, DEPTH), 1);
        final var configuration = BundleAdjusterConfiguration.make().setHeldPoints(Set.of(NUMBER_OF_POINTS));

        assertRejected(scene.input(), configuration, "26 coordinates and 27 parameters");
    }

    /**
     * Without quality scores every sample weighs 1, and quality scores are ignored.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getWeight_whenQualityScoresNotUsed_returnsOne() throws ReconstructionException {
        final var scene = new HandScene();
        scene.samples.getFirst().setQualityScore(0.0);

        final var problem = createProblem(scene.input(), BundleAdjusterConfiguration.make());

        assertEquals(NUMBER_OF_SAMPLES, problem.getNumberOfSamples());
        assertEquals(1.0, problem.getWeight(0));
    }

    /**
     * With quality scores, weights are the quality scores and samples of weight 0 are left out.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getWeight_whenQualityScoresUsed_leavesZeroWeightsOut() throws ReconstructionException {
        final var scene = new HandScene();
        scene.samples.getFirst().setQualityScore(0.0);
        scene.samples.get(1).setQualityScore(SECOND_QUALITY_SCORE);
        // the first point is left with a single sample, so another point is needed to have enough coordinates
        scene.addPoint(new InhomogeneousPoint3D(0.0, 0.0, DEPTH), 2);

        final var problem = createProblem(scene.input(),
                BundleAdjusterConfiguration.make().setQualityScoresUsed(true));

        assertEquals(NUMBER_OF_SAMPLES + 1, problem.getNumberOfSamples());
        assertSame(scene.samples.get(1), problem.getSample(0));
        assertEquals(SECOND_QUALITY_SCORE, problem.getWeight(0));
        assertEquals(1, problem.getEndSample(0));
    }

    /**
     * A point at infinity is undetermined.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void isUndetermined_whenPointAtInfinity_returnsTrue() throws ReconstructionException {
        final var scene = new HandScene();
        scene.addPoint(new InhomogeneousPoint3D(0.0, 0.0, DEPTH), 2);
        scene.points.getLast().setPoint(new HomogeneousPoint3D(1.0, 1.0, 1.0, 0.0));

        final var problem = createProblem(scene.input(), BundleAdjusterConfiguration.make());

        assertTrue(problem.isUndetermined(NUMBER_OF_POINTS));
    }

    /**
     * Distances are computed with the initial and the current values.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void currentDistance_whenPointReplaced_keepsInitialDistance() throws ReconstructionException {
        final var problem = createProblem(new HandScene().input(),
                BundleAdjusterConfiguration.make());
        final var expected = Math.hypot(DISPLACEMENT_X, DISPLACEMENT_Y);
        assertEquals(expected, problem.initialDistance(0), TOLERANCE);
        assertEquals(expected, problem.currentDistance(0), TOLERANCE);

        final var coordinates = coordinates(problem.getPoint(0));
        coordinates[0] += DISPLACEMENT_X * coordinates[2] / FOCAL_LENGTH;
        coordinates[1] += DISPLACEMENT_Y * coordinates[2] / FOCAL_LENGTH;
        problem.setPoint(0, new InhomogeneousPoint3D(coordinates));

        assertEquals(0.0, problem.currentDistance(0), TOLERANCE);
        assertEquals(expected, problem.initialDistance(0), TOLERANCE);
    }

    /**
     * A point that cannot be projected is at an infinite distance.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void currentDistance_whenProjectionNotFinite_returnsInfinity() throws ReconstructionException {
        final var problem = createProblem(new HandScene().input(),
                BundleAdjusterConfiguration.make());

        problem.setPoint(0, new InhomogeneousPoint3D());

        assertEquals(Double.POSITIVE_INFINITY, problem.currentDistance(0));
    }

    /**
     * Sums and errors are weighted over the selected samples.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void currentError_whenWeighted_matchesHandComputedValue() throws ReconstructionException {
        final var scene = new HandScene();
        scene.samples.getFirst().setQualityScore(FIRST_QUALITY_SCORE);
        final var second = scene.samples.get(1);
        second.setQualityScore(SECOND_QUALITY_SCORE);
        second.setPoint(new InhomogeneousPoint2D(second.getPoint().getInhomX() + 1.0,
                second.getPoint().getInhomY()));
        final var problem = createProblem(scene.input(),
                BundleAdjusterConfiguration.make().setQualityScoresUsed(true));
        final var selected = new boolean[NUMBER_OF_SAMPLES];
        Arrays.fill(selected, 0, SELECTED_SAMPLES, true);

        // 2 * (3^2 + 4^2) + 4 * 1^2 + 1 * 0 = 54, and the sum of weights is 2 + 4 + 1 = 7
        final var expectedSum = 54.0;
        final var expectedError = Math.sqrt(expectedSum / 14.0);

        assertEquals(expectedSum, problem.initialSumOfSquares(selected), TOLERANCE);
        assertEquals(expectedSum, problem.currentSumOfSquares(selected), TOLERANCE);
        assertEquals(expectedError, problem.initialError(selected), TOLERANCE);
        assertEquals(expectedError, problem.currentError(selected), TOLERANCE);
    }

    /**
     * The error of no samples is 0.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void currentError_whenNothingSelected_returnsZero() throws ReconstructionException {
        final var problem = createProblem(new HandScene().input(),
                BundleAdjusterConfiguration.make());

        assertEquals(0.0, problem.currentError(new boolean[NUMBER_OF_SAMPLES]));
    }

    /**
     * Initial values are restored.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void reset_whenPointReplaced_restoresInitialValue() throws ReconstructionException {
        final var scene = new HandScene();
        final var problem = createProblem(scene.input(), BundleAdjusterConfiguration.make());
        problem.setPoint(0, new InhomogeneousPoint3D());

        problem.reset();

        assertArrayEquals(coordinates(scene.points.getFirst()), coordinates(problem.getPoint(0)));
    }

    /**
     * The returned points are copies, so changing them does not change the problem.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getPoint_whenResultModified_keepsState() throws ReconstructionException {
        final var scene = new HandScene();
        final var problem = createProblem(scene.input(), BundleAdjusterConfiguration.make());

        problem.getPoint(0).setInhomogeneousCoordinate(0, DISPLACEMENT_X);
        problem.getInitialPoint(0).setInhomogeneousCoordinate(0, DISPLACEMENT_X);
        problem.getObservation(0).setInhomogeneousCoordinates(0.0, 0.0);

        assertArrayEquals(coordinates(scene.points.getFirst()), coordinates(problem.getPoint(0)));
        assertArrayEquals(coordinates(scene.points.getFirst()), coordinates(problem.getInitialPoint(0)));
        assertEquals(scene.samples.getFirst().getPoint().getInhomX(), problem.getObservation(0).getInhomX());
    }

    /**
     * Shared intrinsics are the average of the views taking part.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void initialSharedIntrinsics_whenNotGiven_returnsAverage() throws ReconstructionException {
        final var scene = new HandScene();
        scene.cameras.get(0).setCamera(camera(new PinholeCameraIntrinsicParameters(
                100.0, 110.0, 10.0, 20.0, 1.0), 0.0));
        scene.cameras.get(1).setCamera(camera(new PinholeCameraIntrinsicParameters(
                200.0, 210.0, 30.0, 40.0, 3.0), 1.0));
        final var problem = createProblem(scene.input(), BundleAdjusterConfiguration.make());

        assertArrayEquals(new double[]{150.0, 160.0, 20.0, 30.0, 2.0},
                values(problem.initialSharedIntrinsics(new boolean[]{true, true})), TOLERANCE);
        assertArrayEquals(new double[]{200.0, 210.0, 30.0, 40.0, 3.0},
                values(problem.initialSharedIntrinsics(new boolean[]{false, true})), TOLERANCE);

        final var none = new boolean[2];
        assertThrows(IllegalArgumentException.class, () -> problem.initialSharedIntrinsics(none));
    }

    /**
     * Shared intrinsics of the configuration are preferred.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void initialSharedIntrinsics_whenGiven_returnsThem() throws ReconstructionException {
        final var configuration = BundleAdjusterConfiguration.make()
                .setInitialIntrinsics(new PinholeCameraIntrinsicParameters(1.0, 2.0, 3.0, 4.0, 5.0));
        final var problem = createProblem(new HandScene().input(), configuration);

        final var result = values(problem.initialSharedIntrinsics(new boolean[2]));

        assertArrayEquals(new double[]{1.0, 2.0, 3.0, 4.0, 5.0}, result);
    }

    /**
     * Centres and points are compared.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void fixesScale_whenHeldElementsVary_detectsFixedScale() throws ReconstructionException {
        final var scene = new HandScene();
        final var problem = createProblem(scene.input(), BundleAdjusterConfiguration.make());
        final var noPoints = new boolean[NUMBER_OF_POINTS];
        final var onePoint = new boolean[NUMBER_OF_POINTS];
        onePoint[0] = true;

        assertFalse(problem.isSameCentre(0, 1));
        assertTrue(problem.isSameCentre(1, 1));
        assertFalse(problem.fixesScale(new boolean[2], onePoint));
        assertFalse(problem.fixesScale(new boolean[]{true, false}, noPoints));
        assertTrue(problem.fixesScale(new boolean[]{true, true}, noPoints));
        assertTrue(problem.fixesScale(new boolean[]{false, true}, onePoint));

        problem.setPoint(0, new InhomogeneousPoint3D());
        assertTrue(problem.isPointAtCentre(0, 0));
        assertFalse(problem.isPointAtCentre(1, 0));
        assertFalse(problem.fixesScale(new boolean[]{true, false}, onePoint));
    }

    /**
     * Parameters depend on the intrinsics mode.
     *
     * @param mode       intrinsics mode.
     * @param skewness   whether skewness is refined.
     * @param shared     expected number of shared intrinsics.
     * @param perView    expected number of intrinsics of each view.
     * @param parameters expected number of parameters of 6 free views, 1 on the sphere, 8 views and 10 points.
     * @throws ReconstructionException if the input cannot be read.
     */
    @ParameterizedTest
    @CsvSource({"FIXED, false, 0, 0, 71", "SHARED, false, 4, 0, 75", "SHARED, true, 5, 0, 76",
            "PER_VIEW, false, 0, 4, 103"})
    void countParameters_whenModeChanges_countsIntrinsics(
            final BundleAdjusterIntrinsicsMode mode, final boolean skewness, final int shared, final int perView,
            final int parameters) throws ReconstructionException {
        final var input = BundleAdjustmentScene.builder().views(PER_VIEW_VIEWS).build().createInput().toInput();
        final var problem = createProblem(input,
                BundleAdjusterConfiguration.make().setIntrinsicsMode(mode).setSkewnessRefined(skewness));
        final var freeViews = 6;
        final var points = 10;

        assertEquals(shared, problem.getNumberOfSharedIntrinsics());
        assertEquals(perView, problem.getNumberOfViewIntrinsics());
        assertEquals(parameters, problem.countParameters(freeViews, 1, PER_VIEW_VIEWS, points));
    }

    /**
     * The input objects are not modified.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void reset_whenValuesChanged_keepsInputUnchanged() throws ReconstructionException {
        final var scene = new HandScene();
        final var point = scene.points.getFirst();
        final var coordinates = coordinates(point);
        final var camera = scene.cameras.getFirst().getCamera();
        final var matrix = camera.getInternalMatrix().getBuffer().clone();
        final var problem = createProblem(scene.input(), BundleAdjusterConfiguration.make());

        problem.setPoint(0, new InhomogeneousPoint3D());
        problem.reset();

        assertArrayEquals(coordinates, coordinates(point));
        assertSame(camera, scene.cameras.getFirst().getCamera());
        assertArrayEquals(matrix, camera.getInternalMatrix().getBuffer());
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
     * Checks that an input is rejected.
     *
     * @param input         input to read.
     * @param configuration configuration of the adjustment.
     * @param cause         text that the message must contain.
     */
    private void assertRejected(
            final BundleAdjusterInput input, final BundleAdjusterConfiguration configuration, final String cause) {
        final var exception = assertThrows(IllegalArgumentException.class,
                () -> createProblem(input, configuration));
        assertTrue(exception.getMessage().contains(cause), exception.getMessage());
    }

    /**
     * Creates the input of a generated scene of 2 views.
     *
     * @param points number of points.
     * @return the input.
     */
    private static BundleAdjusterInput sceneInput(final int points) {
        return BundleAdjustmentScene.builder().views(2).points(points).build().createInput().toInput();
    }

    /**
     * Creates a camera without rotation on the horizontal axis.
     *
     * @param intrinsics intrinsic parameters.
     * @param position   horizontal position of its centre.
     * @return the camera.
     */
    private static PinholeCamera camera(final PinholeCameraIntrinsicParameters intrinsics, final double position) {
        return new PinholeCamera(intrinsics, new MatrixRotation3D(),
                new InhomogeneousPoint3D(position, 0.0, 0.0));
    }

    /**
     * Gets the inhomogeneous coordinates of a point.
     *
     * @param point a point.
     * @return its coordinates.
     */
    private static double[] coordinates(final ReconstructedPoint3D point) {
        return coordinates(point.getPoint());
    }

    /**
     * Gets the inhomogeneous coordinates of a point.
     *
     * @param point a point.
     * @return its coordinates.
     */
    private static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * Gets the values of intrinsic parameters.
     *
     * @param intrinsics intrinsic parameters.
     * @return focal lengths, principal point and skewness.
     */
    private static double[] values(final PinholeCameraIntrinsicParameters intrinsics) {
        return new double[]{intrinsics.getHorizontalFocalLength(), intrinsics.getVerticalFocalLength(),
                intrinsics.getHorizontalPrincipalPoint(), intrinsics.getVerticalPrincipalPoint(),
                intrinsics.getSkewness()};
    }

    /**
     * Scene with 2 cameras without rotation, with centres at (0, 0, 0) and (1, 0, 0), whose projections are computed by
     * hand. All samples are exact except the first one.
     */
    private static final class HandScene {

        /**
         * Cameras of the scene.
         */
        private final List<EstimatedCamera> cameras = new ArrayList<>();

        /**
         * Points of the scene.
         */
        private final List<ReconstructedPoint3D> points = new ArrayList<>();

        /**
         * Samples of the scene, ordered by point and view.
         */
        private final List<Sample2D> samples = new ArrayList<>();

        /**
         * Creates the scene.
         */
        private HandScene() {
            for (var view = 0; view < 2; view++) {
                final var camera = new EstimatedCamera();
                camera.setViewId(BundleAdjustmentScene.viewId(view));
                camera.setCamera(camera(
                        new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, 0.0, 0.0, 0.0), view));
                cameras.add(camera);
            }
            for (var i = 0; i < NUMBER_OF_POINTS; i++) {
                addPoint(new InhomogeneousPoint3D(0.5 * i - 1.0, 0.5 * (i % 2), DEPTH + 0.2 * i), 2);
            }
            final var first = samples.getFirst();
            first.setPoint(new InhomogeneousPoint2D(first.getPoint().getInhomX() + DISPLACEMENT_X,
                    first.getPoint().getInhomY() + DISPLACEMENT_Y));
        }

        /**
         * Adds a point seen by the first cameras.
         *
         * @param coordinates   coordinates of the point.
         * @param numberOfViews number of cameras seeing it.
         */
        private void addPoint(final InhomogeneousPoint3D coordinates, final int numberOfViews) {
            final var point = new ReconstructedPoint3D();
            point.setPoint(coordinates);
            points.add(point);
            for (var view = 0; view < numberOfViews; view++) {
                final var sample = new Sample2D();
                sample.setViewId(BundleAdjustmentScene.viewId(view));
                sample.setPoint(new InhomogeneousPoint2D(
                        FOCAL_LENGTH * (coordinates.getInhomX() - view) / coordinates.getInhomZ(),
                        FOCAL_LENGTH * coordinates.getInhomY() / coordinates.getInhomZ()));
                sample.setReconstructedPoint(point);
                samples.add(sample);
            }
        }

        /**
         * Creates the input of the scene.
         *
         * @return the input.
         */
        private InMemoryBundleAdjusterInput input() {
            return new InMemoryBundleAdjusterInput(cameras, points, samples);
        }
    }
}
