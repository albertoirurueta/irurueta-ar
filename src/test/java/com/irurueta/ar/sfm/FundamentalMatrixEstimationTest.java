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

import com.irurueta.ar.epipolar.estimators.EightPointsFundamentalMatrixEstimator;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorMethod;
import com.irurueta.ar.epipolar.estimators.SevenPointsFundamentalMatrixEstimator;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.estimators.ProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests {@link FundamentalMatrixEstimation}.
 */
class FundamentalMatrixEstimationTest {

    /**
     * Number of points of the synthetic scenes.
     */
    private static final int NUM_POINTS = 100;

    /**
     * Half width of the cube containing the synthetic points.
     */
    private static final double RANGE = 100.0;

    /**
     * Focal length of both cameras.
     */
    private static final double FOCAL_LENGTH = 1000.0;

    /**
     * Principal point coordinate of both cameras.
     */
    private static final double PRINCIPAL_POINT = 200.0;

    /**
     * Depth coordinate of both camera centers.
     */
    private static final double CAMERA_DEPTH = -1000.0;

    /**
     * Horizontal separation between both camera centers.
     */
    private static final double CAMERA_SEPARATION = 500.0;

    /**
     * Rotation angle of the second camera, in radians.
     */
    private static final double ANGLE = -0.2;

    /**
     * Identifier of the first view.
     */
    private static final int VIEW_ID_1 = 3;

    /**
     * Identifier of the second view.
     */
    private static final int VIEW_ID_2 = 7;

    /**
     * First view identifier of the lookup test.
     */
    private static final int FIRST_VIEW_ID = 4;

    /**
     * Middle view identifier of the lookup test.
     */
    private static final int MIDDLE_VIEW_ID = 8;

    /**
     * Last view identifier of the lookup test.
     */
    private static final int LAST_VIEW_ID = 15;

    /**
     * View identifier which is not contained in the looked up identifiers.
     */
    private static final int MISSING_VIEW_ID = 16;

    /**
     * The principal point is used by the methods based on the dual absolute quadric.
     */
    @Test
    void isPrincipalPointUsed_whenDualAbsoluteQuadricMethod_returnsTrue() {
        assertTrue(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC));
        assertTrue(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX));
    }

    /**
     * The principal point is ignored by the remaining methods.
     */
    @Test
    void isPrincipalPointUsed_whenOtherMethod_returnsFalse() {
        assertFalse(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC));
        assertFalse(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX));
    }

    /**
     * The position of a contained view identifier is returned.
     */
    @Test
    void getPositionForViewId_whenViewIdIsContained_returnsItsPosition() {
        final var viewIds = new int[]{FIRST_VIEW_ID, MIDDLE_VIEW_ID, LAST_VIEW_ID};

        assertEquals(0, FundamentalMatrixEstimation.getPositionForViewId(viewIds, FIRST_VIEW_ID));
        assertEquals(2, FundamentalMatrixEstimation.getPositionForViewId(viewIds, LAST_VIEW_ID));
    }

    /**
     * A negative position is returned for a view identifier which is not contained.
     */
    @Test
    void getPositionForViewId_whenViewIdIsMissing_returnsMinusOne() {
        final var viewIds = new int[]{FIRST_VIEW_ID, MIDDLE_VIEW_ID, LAST_VIEW_ID};

        assertEquals(-1, FundamentalMatrixEstimation.getPositionForViewId(viewIds, MISSING_VIEW_ID));
    }

    /**
     * General scenes require the minimum number of points of the 8 points algorithm.
     */
    @Test
    void hasEnoughSamplesOrMatches_whenEightPointsAlgorithm_requiresItsMinimumPoints() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        // general scenes using the 8 points algorithm
        configuration.setGeneralSceneAllowed(true);
        configuration.setPlanarSceneAllowed(true);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                EightPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS - 1));
        assertTrue(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                EightPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS));
    }

    /**
     * General scenes require the minimum number of points of the 7 points algorithm.
     */
    @Test
    void hasEnoughSamplesOrMatches_whenSevenPointsAlgorithm_requiresItsMinimumPoints() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(true);
        configuration.setPlanarSceneAllowed(true);

        // general scenes using the 7 points algorithm
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                SevenPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS - 1));
        assertTrue(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                SevenPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS));
    }

    /**
     * No amount of points is enough for general scenes using any other algorithm.
     */
    @Test
    void hasEnoughSamplesOrMatches_whenOtherAlgorithm_returnsFalse() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(true);
        configuration.setPlanarSceneAllowed(true);

        // general scenes using any other algorithm
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration, NUM_POINTS));
    }

    /**
     * Planar scenes require the minimum number of points of the homography estimator.
     */
    @Test
    void hasEnoughSamplesOrMatches_whenPlanarScenesOnly_requiresHomographyMinimumSize() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setPlanarSceneAllowed(true);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM);

        // planar scenes only
        configuration.setGeneralSceneAllowed(false);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                ProjectiveTransformation2DRobustEstimator.MINIMUM_SIZE - 1));
        assertTrue(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                ProjectiveTransformation2DRobustEstimator.MINIMUM_SIZE));
    }

    /**
     * No amount of points is enough when no scene is allowed.
     */
    @Test
    void hasEnoughSamplesOrMatches_whenNoSceneAllowed_returnsFalse() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(false);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM);

        // no scenes allowed
        configuration.setPlanarSceneAllowed(false);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration, NUM_POINTS));
    }

    /**
     * Missing or empty samples are not enough.
     */
    @Test
    void hasEnoughSamples_whenSamplesAreNullOrEmpty_returnsFalse() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(true);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        final var samples = new ArrayList<Sample2D>();
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamples(configuration, null));
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamples(configuration, samples));
    }

    /**
     * Missing or empty matches are not enough.
     */
    @Test
    void hasEnoughMatches_whenMatchesAreNullOrEmpty_returnsFalse() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(true);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        final var matches = new ArrayList<MatchedSamples>();
        assertFalse(FundamentalMatrixEstimation.hasEnoughMatches(configuration, null));
        assertFalse(FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches));
    }

    /**
     * The minimum number of samples is enough.
     */
    @Test
    void hasEnoughSamples_whenMinimumNumberOfSamples_returnsTrue() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(true);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        final var samples = new ArrayList<Sample2D>();
        for (var i = 0; i < EightPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS; i++) {
            samples.add(new Sample2D());
        }

        assertTrue(FundamentalMatrixEstimation.hasEnoughSamples(configuration, samples));
    }

    /**
     * The minimum number of matches is enough.
     */
    @Test
    void hasEnoughMatches_whenMinimumNumberOfMatches_returnsTrue() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(true);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        final var matches = new ArrayList<MatchedSamples>();
        for (var i = 0; i < EightPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS; i++) {
            matches.add(new MatchedSamples());
        }

        assertTrue(FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches));
    }

    /**
     * All matches between both views are collected.
     */
    @Test
    void collect_whenViewsAreMatched_returnsInput() throws Exception {
        final var scene = new Scene(new Random(1L), false);

        // all matches are used
        final var input = FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1, VIEW_ID_2, 0.0, 0.0);
        assertNotNull(input);
    }

    /**
     * Nothing is collected without matches.
     */
    @Test
    void collect_whenMatchesAreNull_returnsNull() throws Exception {
        assertNull(FundamentalMatrixEstimation.collect(null, VIEW_ID_1, VIEW_ID_2, 0.0, 0.0));
    }

    /**
     * Nothing is collected for a view which is not matched.
     */
    @Test
    void collect_whenViewIsNotFound_returnsNull() throws Exception {
        final var scene = new Scene(new Random(1L), false);

        assertNull(FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1, VIEW_ID_2 + 1, 0.0, 0.0));
        assertNull(FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1 + 1, VIEW_ID_2, 0.0, 0.0));
    }

    /**
     * Nothing is collected from matches having too few samples.
     */
    @Test
    void collect_whenTooFewSamples_returnsNull() throws Exception {
        final var match = new MatchedSamples();
        match.setSamples(new Sample2D[]{new Sample2D()});
        match.setViewIds(new int[]{VIEW_ID_1});
        assertNull(FundamentalMatrixEstimation.collect(List.of(match), VIEW_ID_1, VIEW_ID_2, 0.0, 0.0));
    }

    /**
     * Pairs are collected from matches having two samples.
     */
    @Test
    void collectPairs_whenMatchesHaveTwoSamples_returnsInput() throws Exception {
        final var scene = new Scene(new Random(2L), false);

        assertNotNull(FundamentalMatrixEstimation.collectPairs(scene.matches, 1.0, 2.0));
    }

    /**
     * Nothing is collected without matches.
     */
    @Test
    void collectPairs_whenMatchesAreNull_returnsNull() {
        assertNull(FundamentalMatrixEstimation.collectPairs(null, 1.0, 2.0));
    }

    /**
     * Nothing is collected unless every match has exactly two samples.
     */
    @Test
    void collectPairs_whenMatchHasOneSample_returnsNull() {
        final var match = new MatchedSamples();
        match.setSamples(new Sample2D[]{new Sample2D()});
        assertNull(FundamentalMatrixEstimation.collectPairs(List.of(match), 1.0, 2.0));
    }

    /**
     * Every robust method estimates the fundamental matrix of a general scene.
     */
    @Test
    void estimateGeneral_whenGeneralScene_estimatesFundamentalMatrix() throws Exception {
        final var scene = new Scene(new Random(3L), false);
        final var input = FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1, VIEW_ID_2, 0.0, 0.0);

        for (final var method : RobustEstimatorMethod.values()) {
            final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
            configuration.setRobustFundamentalMatrixEstimatorMethod(method);
            configuration.setFundamentalMatrixComputeAndKeepInliers(true);
            configuration.setFundamentalMatrixComputeAndKeepResiduals(true);

            final var estimated = FundamentalMatrixEstimation.estimateGeneral(configuration, input, VIEW_ID_1,
                    VIEW_ID_2);

            assertNotNull(estimated, method.name());
            assertNotNull(estimated.getFundamentalMatrix());
            assertEquals(VIEW_ID_1, estimated.getViewId1());
            assertEquals(VIEW_ID_2, estimated.getViewId2());
            assertEquals(NUM_POINTS, estimated.getLeftSamples().size());
            assertEquals(NUM_POINTS, estimated.getRightSamples().size());
        }
    }

    /**
     * Estimation of a general scene fails when data is missing.
     */
    @Test
    void estimateGeneral_whenDataIsMissing_returnsNull() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        // data is missing, so estimation fails
        assertNull(FundamentalMatrixEstimation.estimateGeneral(configuration,
                FundamentalMatrixEstimation.collectPairs(new ArrayList<>(), 0.0, 0.0), VIEW_ID_1, VIEW_ID_2));
    }

    /**
     * Every robust method either fails or provides a complete estimation of a planar scene.
     */
    @Test
    void estimatePlanar_whenAnyIntrinsicsAreKnown_returnsConsistentResultOrNull() throws Exception {
        final var scene = new Scene(new Random(4L), true);
        final var input = FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1, VIEW_ID_2, 0.0, 0.0);

        for (final var method : RobustEstimatorMethod.values()) {
            final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
            configuration.setRobustPlanarHomographyEstimatorMethod(method);
            configuration.setPlanarHomographyComputeAndKeepInliers(true);
            configuration.setPlanarHomographyComputeAndKeepResiduals(true);

            // estimation is attempted with all combinations of known intrinsic parameters
            final var intrinsics = scene.intrinsic;
            for (final var known : List.of(new PinholeCameraIntrinsicParameters[]{intrinsics, intrinsics},
                    new PinholeCameraIntrinsicParameters[]{null, intrinsics},
                    new PinholeCameraIntrinsicParameters[]{intrinsics, null},
                    new PinholeCameraIntrinsicParameters[]{null, null})) {
                final var estimated = FundamentalMatrixEstimation.estimatePlanar(configuration, input, VIEW_ID_1,
                        VIEW_ID_2, () -> known);

                if (estimated != null) {
                    assertNotNull(estimated.getFundamentalMatrix());
                    assertEquals(VIEW_ID_1, estimated.getViewId1());
                    assertEquals(VIEW_ID_2, estimated.getViewId2());
                    assertEquals(NUM_POINTS, estimated.getLeftSamples().size());
                    assertEquals(NUM_POINTS, estimated.getRightSamples().size());
                }
            }
        }

    }

    /**
     * With known intrinsic parameters, the fundamental matrix of a planar scene can be estimated.
     */
    @Test
    void estimatePlanar_whenIntrinsicsAreKnown_estimatesFundamentalMatrix() throws Exception {
        final var scene = new Scene(new Random(4L), true);
        final var input = FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1, VIEW_ID_2, 0.0, 0.0);

        // with known intrinsic parameters in a planar scene, fundamental matrix can be estimated
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setRobustPlanarHomographyEstimatorMethod(RobustEstimatorMethod.RANSAC);
        assertNotNull(FundamentalMatrixEstimation.estimatePlanar(configuration, input, VIEW_ID_1, VIEW_ID_2,
                () -> new PinholeCameraIntrinsicParameters[]{scene.intrinsic, scene.intrinsic}));
    }

    /**
     * Estimation of a planar scene fails when data is missing.
     */
    @Test
    void estimatePlanar_whenDataIsMissing_returnsNull() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        // data is missing, so estimation fails
        assertNull(FundamentalMatrixEstimation.estimatePlanar(configuration,
                FundamentalMatrixEstimation.collectPairs(new ArrayList<>(), 0.0, 0.0), VIEW_ID_1, VIEW_ID_2,
                () -> new PinholeCameraIntrinsicParameters[2]));
    }

    /**
     * Synthetic scene seen by two views.
     */
    private static class Scene {

        /**
         * Intrinsic parameters of both cameras.
         */
        private final PinholeCameraIntrinsicParameters intrinsic = new PinholeCameraIntrinsicParameters(
                FOCAL_LENGTH, FOCAL_LENGTH, PRINCIPAL_POINT, PRINCIPAL_POINT, 0.0);

        /**
         * Matches between both views.
         */
        private final List<MatchedSamples> matches = new ArrayList<>();

        /**
         * Creates a scene projecting random points into both cameras.
         *
         * @param random generator of the points and quality scores.
         * @param planar true to place all points in a plane.
         * @throws Exception if a camera cannot be created.
         */
        private Scene(final Random random, final boolean planar) throws Exception {
            final var camera1 = new PinholeCamera(intrinsic, new Quaternion(),
                    new InhomogeneousPoint3D(0.0, 0.0, CAMERA_DEPTH));
            final var camera2 = new PinholeCamera(intrinsic, new Quaternion(0.0, 1.0, 0.0, ANGLE),
                    new InhomogeneousPoint3D(CAMERA_SEPARATION, 0.0, CAMERA_DEPTH));

            for (var i = 0; i < NUM_POINTS; i++) {
                final var point = new InhomogeneousPoint3D(randomValue(random), randomValue(random),
                        planar ? 0.0 : randomValue(random));

                final var match = new MatchedSamples();
                match.setSamples(new Sample2D[]{createSample(camera1, point, VIEW_ID_1),
                        createSample(camera2, point, VIEW_ID_2)});
                match.setViewIds(new int[]{VIEW_ID_1, VIEW_ID_2});
                match.setQualityScore(random.nextDouble());
                matches.add(match);
            }
        }

        /**
         * Draws a coordinate within the configured range.
         *
         * @param random random generator.
         * @return coordinate value.
         */
        private static double randomValue(final Random random) {
            return (2.0 * random.nextDouble() - 1.0) * RANGE;
        }

        /**
         * Creates the sample of a point seen by a camera.
         *
         * @param camera camera projecting the point.
         * @param point  point to project.
         * @param viewId identifier of the view.
         * @return sample containing the projected point.
         */
        private static Sample2D createSample(final PinholeCamera camera, final Point3D point, final int viewId) {
            final var projected = camera.project(point);
            final var sample = new Sample2D();
            sample.setPoint(projected);
            sample.setViewId(viewId);
            return sample;
        }
    }
}
