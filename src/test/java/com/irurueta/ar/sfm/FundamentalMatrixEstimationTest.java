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

class FundamentalMatrixEstimationTest {

    private static final int NUM_POINTS = 100;

    private static final double RANGE = 100.0;

    private static final double FOCAL_LENGTH = 1000.0;

    private static final double PRINCIPAL_POINT = 200.0;

    private static final double CAMERA_DEPTH = -1000.0;

    private static final double CAMERA_SEPARATION = 500.0;

    private static final double ANGLE = -0.2;

    private static final int VIEW_ID_1 = 3;

    private static final int VIEW_ID_2 = 7;

    @Test
    void testIsPrincipalPointUsed() {
        assertTrue(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC));
        assertTrue(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX));
        assertFalse(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC));
        assertFalse(FundamentalMatrixEstimation.isPrincipalPointUsed(
                InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX));
    }

    @Test
    void testGetPositionForViewId() {
        final var viewIds = new int[]{4, 8, 15};

        assertEquals(0, FundamentalMatrixEstimation.getPositionForViewId(viewIds, 4));
        assertEquals(2, FundamentalMatrixEstimation.getPositionForViewId(viewIds, 15));
        assertEquals(-1, FundamentalMatrixEstimation.getPositionForViewId(viewIds, 16));
    }

    @Test
    void testHasEnoughSamplesOrMatches() {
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

        // general scenes using the 7 points algorithm
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                SevenPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS - 1));
        assertTrue(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                SevenPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS));

        // general scenes using any other algorithm
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration, NUM_POINTS));

        // planar scenes only
        configuration.setGeneralSceneAllowed(false);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                ProjectiveTransformation2DRobustEstimator.MINIMUM_SIZE - 1));
        assertTrue(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration,
                ProjectiveTransformation2DRobustEstimator.MINIMUM_SIZE));

        // no scenes allowed
        configuration.setPlanarSceneAllowed(false);
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration, NUM_POINTS));
    }

    @Test
    void testHasEnoughSamplesAndMatches() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setGeneralSceneAllowed(true);
        configuration.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        final var samples = new ArrayList<Sample2D>();
        final var matches = new ArrayList<MatchedSamples>();
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamples(configuration, null));
        assertFalse(FundamentalMatrixEstimation.hasEnoughSamples(configuration, samples));
        assertFalse(FundamentalMatrixEstimation.hasEnoughMatches(configuration, null));
        assertFalse(FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches));

        for (var i = 0; i < EightPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS; i++) {
            samples.add(new Sample2D());
            matches.add(new MatchedSamples());
        }

        assertTrue(FundamentalMatrixEstimation.hasEnoughSamples(configuration, samples));
        assertTrue(FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches));
    }

    @Test
    void testCollect() throws Exception {
        final var scene = new Scene(new Random(1L), false);

        // all matches are used
        final var input = FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1, VIEW_ID_2, 0.0, 0.0);
        assertNotNull(input);

        // null matches
        assertNull(FundamentalMatrixEstimation.collect(null, VIEW_ID_1, VIEW_ID_2, 0.0, 0.0));

        // view not found
        assertNull(FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1, VIEW_ID_2 + 1, 0.0, 0.0));
        assertNull(FundamentalMatrixEstimation.collect(scene.matches, VIEW_ID_1 + 1, VIEW_ID_2, 0.0, 0.0));

        // too few samples
        final var match = new MatchedSamples();
        match.setSamples(new Sample2D[]{new Sample2D()});
        match.setViewIds(new int[]{VIEW_ID_1});
        assertNull(FundamentalMatrixEstimation.collect(List.of(match), VIEW_ID_1, VIEW_ID_2, 0.0, 0.0));
    }

    @Test
    void testCollectPairs() throws Exception {
        final var scene = new Scene(new Random(2L), false);

        assertNotNull(FundamentalMatrixEstimation.collectPairs(scene.matches, 1.0, 2.0));
        assertNull(FundamentalMatrixEstimation.collectPairs(null, 1.0, 2.0));

        // matches must have exactly 2 samples
        final var match = new MatchedSamples();
        match.setSamples(new Sample2D[]{new Sample2D()});
        assertNull(FundamentalMatrixEstimation.collectPairs(List.of(match), 1.0, 2.0));
    }

    @Test
    void testEstimateGeneral() throws Exception {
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

    @Test
    void testEstimateGeneralFails() {
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        // data is missing, so estimation fails
        assertNull(FundamentalMatrixEstimation.estimateGeneral(configuration,
                FundamentalMatrixEstimation.collectPairs(new ArrayList<>(), 0.0, 0.0), VIEW_ID_1, VIEW_ID_2));
    }

    @Test
    void testEstimatePlanar() throws Exception {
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

        // with known intrinsic parameters in a planar scene, fundamental matrix can be estimated
        final var configuration = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
        configuration.setRobustPlanarHomographyEstimatorMethod(RobustEstimatorMethod.RANSAC);
        assertNotNull(FundamentalMatrixEstimation.estimatePlanar(configuration, input, VIEW_ID_1, VIEW_ID_2,
                () -> new PinholeCameraIntrinsicParameters[]{scene.intrinsic, scene.intrinsic}));
    }

    @Test
    void testEstimatePlanarFails() {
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

        private final PinholeCameraIntrinsicParameters intrinsic = new PinholeCameraIntrinsicParameters(
                FOCAL_LENGTH, FOCAL_LENGTH, PRINCIPAL_POINT, PRINCIPAL_POINT, 0.0);

        private final List<MatchedSamples> matches = new ArrayList<>();

        private Scene(final Random random, final boolean planar) throws Exception {
            final var camera1 = new PinholeCamera(intrinsic, new Quaternion(),
                    new InhomogeneousPoint3D(0.0, 0.0, CAMERA_DEPTH));
            final var camera2 = new PinholeCamera(intrinsic, new Quaternion(0.0, 1.0, 0.0, ANGLE),
                    new InhomogeneousPoint3D(CAMERA_SEPARATION, 0.0, CAMERA_DEPTH));

            for (var i = 0; i < NUM_POINTS; i++) {
                final Point3D point = new InhomogeneousPoint3D(randomValue(random), randomValue(random),
                        planar ? 0.0 : randomValue(random));

                final var match = new MatchedSamples();
                match.setSamples(new Sample2D[]{createSample(camera1, point, VIEW_ID_1),
                        createSample(camera2, point, VIEW_ID_2)});
                match.setViewIds(new int[]{VIEW_ID_1, VIEW_ID_2});
                match.setQualityScore(random.nextDouble());
                matches.add(match);
            }
        }

        private static double randomValue(final Random random) {
            return (2.0 * random.nextDouble() - 1.0) * RANGE;
        }

        private static Sample2D createSample(final PinholeCamera camera, final Point3D point, final int viewId) {
            final Point2D projected = camera.project(point);
            final var sample = new Sample2D();
            sample.setPoint(projected);
            sample.setViewId(viewId);
            return sample;
        }
    }
}
