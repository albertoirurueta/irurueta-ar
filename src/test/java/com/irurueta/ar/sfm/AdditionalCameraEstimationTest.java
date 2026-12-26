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

import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

/**
 * Tests for {@link AdditionalCameraEstimation}.
 */
class AdditionalCameraEstimationTest {

    /**
     * View whose camera is estimated.
     */
    private static final int VIEW = 2;

    /**
     * Seed of the robust estimators.
     */
    private static final long SEED = 1L;

    /**
     * Maximum error, in pixels, of the projection of a point with an estimated camera.
     */
    private static final double MAXIMUM_ERROR = 1e-2;

    /**
     * Coordinates of the principal point of the cameras of the scene.
     */
    private static final double PRINCIPAL_POINT = 0.0;

    /**
     * Number of correspondences that are not enough to estimate a camera.
     */
    private static final int TOO_FEW_CORRESPONDENCES = 3;

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().build();

    /**
     * EPnP estimates the camera with every robust method.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void estimate_whenEPnP_returnsCamera(final RobustEstimatorMethod method) {
        assertCameraEstimated(configuration(method, true, false), SCENE.getIntrinsics());
    }

    /**
     * UPnP estimates the camera with every robust method.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void estimate_whenUPnP_returnsCamera(final RobustEstimatorMethod method) {
        assertCameraEstimated(configuration(method, false, true), null);
    }

    /**
     * DLT estimates the camera with every robust method.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void estimate_whenDLT_returnsCamera(final RobustEstimatorMethod method) {
        assertCameraEstimated(configuration(method, false, false), null);
    }

    /**
     * EPnP cannot estimate a camera without intrinsic parameters.
     */
    @Test
    void estimate_whenEPnPWithoutIntrinsics_returnsNull() {
        assertNull(AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false), points3D(), points2D(), null, null));
    }

    /**
     * No camera is estimated by EPnP when there are too few correspondences.
     */
    @Test
    void estimate_whenEPnPWithoutEnoughPoints_returnsNull() {
        assertNotEstimatedWithTooFewPoints(true, false, SCENE.getIntrinsics());
    }

    /**
     * No camera is estimated by UPnP when there are too few correspondences.
     */
    @Test
    void estimate_whenUPnPWithoutEnoughPoints_returnsNull() {
        assertNotEstimatedWithTooFewPoints(false, true, null);
    }

    /**
     * No camera is estimated by DLT when there are too few correspondences.
     */
    @Test
    void estimate_whenDLTWithoutEnoughPoints_returnsNull() {
        assertNotEstimatedWithTooFewPoints(false, false, null);
    }

    /**
     * A camera cannot be estimated when the points of the view are not finite.
     */
    @Test
    void estimate_whenPointsAreNotFinite_returnsNull() {
        final var points2D = points2D().stream()
                .<Point2D>map(point -> new InhomogeneousPoint2D(Double.NaN, Double.NaN))
                .toList();

        assertNull(AdditionalCameraEstimation.estimate(configuration(RobustEstimatorMethod.RANSAC, false, false),
                points3D(), points2D, null, null));
    }

    /**
     * The intrinsic parameters estimated with the Dual Image of Absolute Conic have the configured principal point
     * and aspect ratio.
     *
     * @throws EpipolarException if the fundamental matrix cannot be computed.
     */
    @Test
    void estimateIntrinsicsDIAC_whenValid_returnsIntrinsics() throws EpipolarException {
        final var intrinsics = AdditionalCameraEstimation.estimateIntrinsicsDIAC(
                new SparseReconstructorConfiguration(), fundamentalMatrix());

        assertNotNull(intrinsics);
        assertEquals(PRINCIPAL_POINT, intrinsics.getHorizontalPrincipalPoint(), MAXIMUM_ERROR);
        assertEquals(PRINCIPAL_POINT, intrinsics.getVerticalPrincipalPoint(), MAXIMUM_ERROR);
        assertEquals(intrinsics.getHorizontalFocalLength(), intrinsics.getVerticalFocalLength(), MAXIMUM_ERROR);
    }

    /**
     * No intrinsic parameters are estimated with the Dual Image of Absolute Conic without a fundamental matrix.
     */
    @Test
    void estimateIntrinsicsDIAC_whenNoFundamentalMatrix_returnsNull() {
        assertNull(AdditionalCameraEstimation.estimateIntrinsicsDIAC(new SparseReconstructorConfiguration(),
                new EstimatedFundamentalMatrix()));
    }

    /**
     * The intrinsic parameters are estimated with the Dual Absolute Quadric.
     *
     * @throws EpipolarException if the fundamental matrix cannot be computed.
     */
    @Test
    void estimateIntrinsicsDAQ_whenValid_returnsIntrinsics() throws EpipolarException {
        final var intrinsics = AdditionalCameraEstimation.estimateIntrinsicsDAQ(
                new SparseReconstructorConfiguration(), fundamentalMatrix());

        assertNotNull(intrinsics);
    }

    /**
     * No intrinsic parameters are estimated with the Dual Absolute Quadric without a fundamental matrix.
     */
    @Test
    void estimateIntrinsicsDAQ_whenNoFundamentalMatrix_returnsNull() {
        assertNull(AdditionalCameraEstimation.estimateIntrinsicsDAQ(new SparseReconstructorConfiguration(),
                new EstimatedFundamentalMatrix()));
    }

    /**
     * Creates a configuration.
     *
     * @param method  robust method of the camera estimation.
     * @param useEPnP whether EPnP is used.
     * @param useUPnP whether UPnP is used.
     * @return the configuration.
     */
    private static SparseReconstructorConfiguration configuration(
            final RobustEstimatorMethod method, final boolean useEPnP, final boolean useUPnP) {
        return new SparseReconstructorConfiguration()
                .setAdditionalCamerasRobustEstimationMethod(method)
                .setUseEPnPForAdditionalCamerasEstimation(useEPnP)
                .setUseUPnPForAdditionalCamerasEstimation(useUPnP)
                .setSeed(SEED);
    }

    /**
     * Gets the exact points seen by the view.
     *
     * @return 3D points.
     */
    private static List<Point3D> points3D() {
        final var points = SCENE.getTruePoints();
        return SCENE.getPointIndices(VIEW).stream().map(points::get).toList();
    }

    /**
     * Gets the exact projections on the view.
     *
     * @return 2D points.
     */
    private static List<Point2D> points2D() {
        return SCENE.createViewSamples(VIEW).stream().map(Sample2D::getPoint).toList();
    }

    /**
     * Creates the exact fundamental matrix of the view and the previous one.
     *
     * @return estimated fundamental matrix.
     * @throws EpipolarException if it cannot be computed.
     */
    private static EstimatedFundamentalMatrix fundamentalMatrix() throws EpipolarException {
        final var cameras = SCENE.getTrueCameras();
        final var result = new EstimatedFundamentalMatrix();
        result.setFundamentalMatrix(new FundamentalMatrix(cameras.get(VIEW - 1), cameras.get(VIEW)));
        return result;
    }

    /**
     * Checks that the camera of the view is estimated.
     *
     * @param configuration configuration of the estimation.
     * @param intrinsics    intrinsic parameters given to the estimation.
     */
    private static void assertCameraEstimated(
            final SparseReconstructorConfiguration configuration,
            final PinholeCameraIntrinsicParameters intrinsics) {
        final var points3D = points3D();
        final var points2D = points2D();
        final var qualityScores = new double[points3D.size()];
        Arrays.fill(qualityScores, 1.0);

        final var result = AdditionalCameraEstimation.estimate(configuration, points3D, points2D, qualityScores,
                intrinsics);

        assertNotNull(result);
        assertProjections(result.camera(), points3D, points2D);
    }

    /**
     * Checks the projections of a camera.
     *
     * @param camera   camera.
     * @param points3D 3D points.
     * @param points2D expected projections.
     */
    private static void assertProjections(
            final PinholeCamera camera, final List<Point3D> points3D, final List<Point2D> points2D) {
        for (var i = 0; i < points3D.size(); i++) {
            assertEquals(0.0, camera.project(points3D.get(i)).distanceTo(points2D.get(i)), MAXIMUM_ERROR);
        }
    }

    /**
     * Checks that no camera is estimated from too few correspondences.
     *
     * @param useEPnP    whether EPnP is used.
     * @param useUPnP    whether UPnP is used.
     * @param intrinsics intrinsic parameters given to the estimation.
     */
    private static void assertNotEstimatedWithTooFewPoints(
            final boolean useEPnP, final boolean useUPnP, final PinholeCameraIntrinsicParameters intrinsics) {
        final var points3D = new ArrayList<>(points3D().subList(0, TOO_FEW_CORRESPONDENCES));
        final var points2D = new ArrayList<>(points2D().subList(0, TOO_FEW_CORRESPONDENCES));

        assertNull(AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, useEPnP, useUPnP), points3D, points2D, null,
                intrinsics));
    }
}
