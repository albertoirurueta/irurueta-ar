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
import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.EPnPPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.PinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.ArgumentMatchers.isNull;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockStatic;
import static org.mockito.Mockito.when;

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
     * Standard deviation, in pixels, of the noise of the noisy samples.
     */
    private static final double NOISE = 0.5;

    /**
     * Displacement, in pixels, of the displaced samples along each axis.
     */
    private static final double DISPLACEMENT = 40.0;

    /**
     * One of every this number of samples is displaced.
     */
    private static final int DISPLACED_PERIOD = 5;

    /**
     * Maximum error, in pixels, of a refined camera with respect to the exact projections.
     */
    private static final double MAXIMUM_REFINED_ERROR = 0.5;

    /**
     * Maximum difference of an intrinsic parameter that has not changed.
     */
    private static final double INTRINSICS_ERROR = 1e-6;

    /**
     * Number of correspondences that are enough to estimate a camera with EPnP but not with DLT.
     */
    private static final int TOO_FEW_DLT_CORRESPONDENCES = 5;

    /**
     * Number of parameters of the pose of a camera, which is the size of its covariance.
     */
    private static final int POSE_PARAMETERS = 6;

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().build();

    /**
     * Scene with noisy samples, whose cameras and points are those of the exact scene.
     */
    private static final SequenceScene NOISY_SCENE = SequenceScene.builder().noise(NOISE).build();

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
     * With noisy samples, a refined EPnP camera has a lower reprojection error than one that is not refined.
     */
    @Test
    void estimate_whenNoisySamples_refinementReducesReprojectionError() {
        final var points3D = points3D();
        final var points2D = noisyPoints2D();

        final var refined = estimateWithEPnP(true, points2D);
        final var notRefined = estimateWithEPnP(false, points2D);

        assertTrue(meanSquaredError(refined, points3D, points2D) < meanSquaredError(notRefined, points3D, points2D));
    }

    /**
     * The refinement does not change the intrinsic parameters.
     *
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the intrinsic parameters are not available.
     */
    @Test
    void estimate_whenRefined_keepsIntrinsics() throws CameraException, NotAvailableException {
        final var camera = estimateWithEPnP(true, noisyPoints2D());

        camera.decompose();
        final var expected = SCENE.getIntrinsics();
        final var actual = camera.getIntrinsicParameters();
        assertEquals(expected.getHorizontalFocalLength(), actual.getHorizontalFocalLength(), INTRINSICS_ERROR);
        assertEquals(expected.getVerticalFocalLength(), actual.getVerticalFocalLength(), INTRINSICS_ERROR);
        assertEquals(expected.getSkewness(), actual.getSkewness(), INTRINSICS_ERROR);
        assertEquals(expected.getHorizontalPrincipalPoint(), actual.getHorizontalPrincipalPoint(),
                INTRINSICS_ERROR);
        assertEquals(expected.getVerticalPrincipalPoint(), actual.getVerticalPrincipalPoint(), INTRINSICS_ERROR);
    }

    /**
     * A refined camera has the covariance of its refined pose, which is a 6 x 6 matrix with positive variances.
     */
    @Test
    void estimate_whenRefinedAndCovarianceKept_returnsCovarianceOfRefinedPose() {
        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false), points3D(), noisyPoints2D(), null,
                SCENE.getIntrinsics());

        assertNotNull(result);
        assertPoseCovariance(result.covariance());
    }

    /**
     * A refined camera has no covariance when the configuration does not keep it.
     */
    @Test
    void estimate_whenRefinedAndCovarianceNotKept_returnsNoCovariance() {
        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false).setAdditionalCamerasCovarianceKept(false),
                points3D(), noisyPoints2D(), null, SCENE.getIntrinsics());

        assertNotNull(result);
        assertNull(result.covariance());
    }

    /**
     * A camera that is not refined keeps the covariance of the robust estimator.
     *
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @Test
    void estimate_whenRefinementDisabled_returnsCovarianceOfEstimator()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var points2D = noisyPoints2D();
        final var estimator = estimator(false, points2D);
        estimator.setCovarianceKept(true);
        estimator.estimate();

        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false).setAdditionalCamerasRefined(false),
                points3D(), points2D, null, SCENE.getIntrinsics());

        assertNotNull(result);
        assertEquals(estimator.getCovariance(), result.covariance());
    }

    /**
     * Displaced samples are not used to refine the camera.
     */
    @Test
    void estimate_whenDisplacedSamples_ignoresThem() {
        final var noisy = noisyPoints2D();
        final var points2D = IntStream.range(0, noisy.size())
                .<Point2D>mapToObj(i -> i % DISPLACED_PERIOD == 0
                        ? new InhomogeneousPoint2D(noisy.get(i).getInhomX() + DISPLACEMENT,
                        noisy.get(i).getInhomY() + DISPLACEMENT)
                        : noisy.get(i))
                .toList();

        final var camera = estimateWithEPnP(true, points2D);

        final var points3D = points3D();
        final var exact = points2D();
        for (var i = 0; i < points3D.size(); i++) {
            assertEquals(0.0, camera.project(points3D.get(i)).distanceTo(exact.get(i)), MAXIMUM_REFINED_ERROR);
        }
    }

    /**
     * When refinement is disabled, the camera of the robust estimator is returned unchanged.
     *
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @Test
    void estimate_whenRefinementDisabled_returnsCameraOfEstimator()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var points2D = noisyPoints2D();

        final var camera = estimateWithEPnP(false, points2D);

        assertEquals(robustEstimate(false, false, points2D).getInternalMatrix(), camera.getInternalMatrix());
    }

    /**
     * When a value is suggested, the robust estimator refines the camera and it is not refined again.
     *
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @Test
    void estimate_whenValueSuggested_returnsCameraOfEstimator()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var points2D = noisyPoints2D();
        final var configuration = configuration(RobustEstimatorMethod.RANSAC, true, false)
                .setAdditionalCamerasSuggestSkewnessValueEnabled(true);

        final var result = AdditionalCameraEstimation.estimate(configuration, points3D(), points2D, null,
                SCENE.getIntrinsics());

        assertNotNull(result);
        assertEquals(robustEstimate(true, true, points2D).getInternalMatrix(), result.camera().getInternalMatrix());
    }

    /**
     * When any intrinsic value is suggested, the robust estimator refines the camera and it is not refined again.
     *
     * @param suggestion suggested value.
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @ParameterizedTest
    @EnumSource(Suggestion.class)
    void estimate_whenIntrinsicValueSuggested_returnsCameraOfEstimator(final Suggestion suggestion)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var points2D = noisyPoints2D();
        final var configuration = configuration(RobustEstimatorMethod.RANSAC, true, false);
        suggestion.enable(configuration, SCENE.getIntrinsics());

        final var result = AdditionalCameraEstimation.estimate(configuration, points3D(), points2D, null,
                SCENE.getIntrinsics());

        final var estimator = estimator(true, points2D);
        suggestion.enable(estimator, SCENE.getIntrinsics());
        assertNotNull(result);
        assertEquals(estimator.estimate().getInternalMatrix(), result.camera().getInternalMatrix());
    }

    /**
     * When the EPnP camera has the points behind it, the refinement starts at the DLT pose, keeping the intrinsic
     * parameters.
     *
     * @throws Exception if the camera cannot be created or decomposed.
     */
    @Test
    void estimate_whenPointsAreBehindEPnPCamera_startsFromDLTPose() throws Exception {
        final var points3D = points3D();
        final var points2D = noisyPoints2D();

        final var result = estimateWithMockedEPnP(cameraFacingAway(), points3D, points2D);

        assertPoseCovariance(result.covariance());
        final var camera = result.camera();
        final var exact = points2D();
        for (var i = 0; i < points3D.size(); i++) {
            assertTrue(camera.isPointInFrontOfCamera(points3D.get(i)));
            assertEquals(0.0, camera.project(points3D.get(i)).distanceTo(exact.get(i)), MAXIMUM_REFINED_ERROR);
        }
        camera.decompose();
        assertEquals(SCENE.getIntrinsics().getHorizontalFocalLength(),
                camera.getIntrinsicParameters().getHorizontalFocalLength(), INTRINSICS_ERROR);
    }

    /**
     * When the EPnP camera has the points behind it and DLT cannot estimate a camera, the EPnP one is kept.
     *
     * @throws Exception if the camera cannot be created.
     */
    @Test
    void estimate_whenPointsAreBehindEPnPCameraAndDLTFails_keepsEPnPCamera() throws Exception {
        final var away = cameraFacingAway();

        final var result = estimateWithMockedEPnP(away, points3D().subList(0, TOO_FEW_DLT_CORRESPONDENCES),
                noisyPoints2D().subList(0, TOO_FEW_DLT_CORRESPONDENCES));

        assertSame(away, result.camera());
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
     * Gets the noisy projections on the view.
     *
     * @return 2D points.
     */
    private static List<Point2D> noisyPoints2D() {
        return NOISY_SCENE.createViewSamples(VIEW).stream().map(Sample2D::getPoint).toList();
    }

    /**
     * Asserts that a matrix is the covariance of the pose of a camera.
     *
     * @param covariance covariance to check.
     */
    private static void assertPoseCovariance(final Matrix covariance) {
        assertNotNull(covariance);
        assertEquals(POSE_PARAMETERS, covariance.getRows());
        assertEquals(POSE_PARAMETERS, covariance.getColumns());
        for (var i = 0; i < POSE_PARAMETERS; i++) {
            assertTrue(covariance.getElementAt(i, i) > 0.0);
        }
    }

    /**
     * Estimates the camera of the view with RANSAC and EPnP.
     *
     * @param refined  whether additional cameras are refined.
     * @param points2D projections on the view.
     * @return estimated camera.
     */
    private static PinholeCamera estimateWithEPnP(final boolean refined, final List<Point2D> points2D) {
        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false).setAdditionalCamerasRefined(refined),
                points3D(), points2D, null, SCENE.getIntrinsics());

        assertNotNull(result);
        return result.camera();
    }

    /**
     * Estimates the camera of the view directly with the robust estimator, set up as the configuration does.
     *
     * @param refined           whether the estimator refines its result.
     * @param skewnessSuggested whether a skewness value is suggested.
     * @param points2D          projections on the view.
     * @return estimated camera.
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    private static PinholeCamera robustEstimate(
            final boolean refined, final boolean skewnessSuggested, final List<Point2D> points2D)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = estimator(refined, points2D);
        estimator.setSuggestSkewnessValueEnabled(skewnessSuggested);
        return estimator.estimate();
    }

    /**
     * Creates the robust estimator of the camera of the view, set up as the configuration does.
     *
     * @param refined  whether the estimator refines its result.
     * @param points2D projections on the view.
     * @return the estimator.
     * @throws LockedException if the estimator is locked.
     */
    private static RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator estimator(
            final boolean refined, final List<Point2D> points2D) throws LockedException {
        final var configuration = configuration(RobustEstimatorMethod.RANSAC, true, false);
        final var estimator = (RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator)
                EPnPPointCorrespondencePinholeCameraRobustEstimator.create(SCENE.getIntrinsics(), points3D(),
                        points2D, RobustEstimatorMethod.RANSAC);
        estimator.setPlanarConfigurationAllowed(configuration.getAdditionalCamerasAllowPlanarConfiguration());
        estimator.setNullspaceDimension2Allowed(configuration.getAdditionalCamerasAllowNullspaceDimension2());
        estimator.setNullspaceDimension3Allowed(configuration.getAdditionalCamerasAllowNullspaceDimension3());
        estimator.setPlanarThreshold(configuration.getAdditionalCamerasPlanarThreshold());
        estimator.setThreshold(configuration.getAdditionalCamerasThreshold());
        estimator.setResultRefined(refined);
        estimator.setFastRefinementUsed(configuration.getAdditionalCamerasUseFastRefinement());
        estimator.setConfidence(configuration.getAdditionalCamerasConfidence());
        estimator.setMaxIterations(configuration.getAdditionalCamerasMaxIterations());
        estimator.setSeed(configuration.getSeed());
        estimator.setSuggestedSkewnessValue(configuration.getAdditionalCamerasSuggestedSkewnessValue());
        return estimator;
    }

    /**
     * Creates the camera of the view turned half a turn around its vertical axis, so that the points are behind it.
     *
     * @return the camera.
     * @throws Exception if the camera of the scene cannot be decomposed.
     */
    private static PinholeCamera cameraFacingAway() throws Exception {
        final var camera = new PinholeCamera(SCENE.getTrueCameras().get(VIEW).getInternalMatrix());
        camera.decompose();
        final var halfTurn = Matrix.diagonal(new double[]{-1.0, 1.0, -1.0});
        final var rotation = halfTurn.multiplyAndReturnNew(camera.getCameraRotation().asInhomogeneousMatrix());

        return new PinholeCamera(SCENE.getIntrinsics(), new MatrixRotation3D(rotation), camera.getCameraCenter());
    }

    /**
     * Estimates the camera of the view with an EPnP estimator that gives a fixed camera.
     *
     * @param camera   camera given by the EPnP estimator.
     * @param points3D 3D points.
     * @param points2D observed projections.
     * @return result of the estimation.
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    private static AdditionalCameraEstimation.Result estimateWithMockedEPnP(
            final PinholeCamera camera, final List<Point3D> points3D, final List<Point2D> points2D)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = mock(RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator.class);
        when(estimator.estimate()).thenReturn(camera);

        try (final var factory = mockStatic(EPnPPointCorrespondencePinholeCameraRobustEstimator.class)) {
            factory.when(() -> EPnPPointCorrespondencePinholeCameraRobustEstimator.create(
                    any(PinholeCameraIntrinsicParameters.class), eq(points3D), eq(points2D), (double[]) isNull(),
                    eq(RobustEstimatorMethod.RANSAC)))
                    .thenReturn(estimator);

            final var result = AdditionalCameraEstimation.estimate(
                    configuration(RobustEstimatorMethod.RANSAC, true, false), points3D, points2D, null,
                    SCENE.getIntrinsics());

            assertNotNull(result);
            return result;
        }
    }

    /**
     * Computes the mean squared reprojection error of a camera.
     *
     * @param camera   camera.
     * @param points3D 3D points.
     * @param points2D observed projections.
     * @return mean squared error.
     */
    private static double meanSquaredError(
            final PinholeCamera camera, final List<Point3D> points3D, final List<Point2D> points2D) {
        return IntStream.range(0, points3D.size())
                .mapToDouble(i -> Math.pow(camera.project(points3D.get(i)).distanceTo(points2D.get(i)), 2.0))
                .average()
                .orElseThrow();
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

    /**
     * Intrinsic values that can be suggested to the estimation of a camera, other than the skewness.
     */
    private enum Suggestion {
        /**
         * Horizontal focal length.
         */
        HORIZONTAL_FOCAL_LENGTH,

        /**
         * Vertical focal length.
         */
        VERTICAL_FOCAL_LENGTH,

        /**
         * Aspect ratio.
         */
        ASPECT_RATIO,

        /**
         * Principal point.
         */
        PRINCIPAL_POINT;

        /**
         * Suggests the true value in a configuration.
         *
         * @param configuration configuration.
         * @param intrinsics    true intrinsic parameters.
         */
        void enable(final SparseReconstructorConfiguration configuration,
                    final PinholeCameraIntrinsicParameters intrinsics) {
            switch (this) {
                case HORIZONTAL_FOCAL_LENGTH -> configuration
                        .setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(true)
                        .setAdditionalCamerasSuggestedHorizontalFocalLengthValue(
                                intrinsics.getHorizontalFocalLength());
                case VERTICAL_FOCAL_LENGTH -> configuration
                        .setAdditionalCamerasSuggestVerticalFocalLengthEnabled(true)
                        .setAdditionalCamerasSuggestedVerticalFocalLengthValue(
                                intrinsics.getVerticalFocalLength());
                case ASPECT_RATIO -> configuration
                        .setAdditionalCamerasSuggestAspectRatioEnabled(true)
                        .setAdditionalCamerasSuggestedAspectRatioValue(aspectRatio(intrinsics));
                case PRINCIPAL_POINT -> configuration
                        .setAdditionalCamerasSuggestPrincipalPointEnabled(true)
                        .setAdditionalCamerasSuggestedPrincipalPointValue(principalPoint(intrinsics));
            }
        }

        /**
         * Suggests the true value to an estimator.
         *
         * @param estimator  estimator.
         * @param intrinsics true intrinsic parameters.
         * @throws LockedException if the estimator is locked.
         */
        void enable(final PinholeCameraRobustEstimator estimator,
                    final PinholeCameraIntrinsicParameters intrinsics) throws LockedException {
            switch (this) {
                case HORIZONTAL_FOCAL_LENGTH -> {
                    estimator.setSuggestHorizontalFocalLengthEnabled(true);
                    estimator.setSuggestedHorizontalFocalLengthValue(intrinsics.getHorizontalFocalLength());
                }
                case VERTICAL_FOCAL_LENGTH -> {
                    estimator.setSuggestVerticalFocalLengthEnabled(true);
                    estimator.setSuggestedVerticalFocalLengthValue(intrinsics.getVerticalFocalLength());
                }
                case ASPECT_RATIO -> {
                    estimator.setSuggestAspectRatioEnabled(true);
                    estimator.setSuggestedAspectRatioValue(aspectRatio(intrinsics));
                }
                case PRINCIPAL_POINT -> {
                    estimator.setSuggestPrincipalPointEnabled(true);
                    estimator.setSuggestedPrincipalPointValue(principalPoint(intrinsics));
                }
            }
        }

        /**
         * Gets the aspect ratio of intrinsic parameters.
         *
         * @param intrinsics intrinsic parameters.
         * @return the aspect ratio.
         */
        private static double aspectRatio(final PinholeCameraIntrinsicParameters intrinsics) {
            return intrinsics.getVerticalFocalLength() / intrinsics.getHorizontalFocalLength();
        }

        /**
         * Gets the principal point of intrinsic parameters.
         *
         * @param intrinsics intrinsic parameters.
         * @return the principal point.
         */
        private static InhomogeneousPoint2D principalPoint(final PinholeCameraIntrinsicParameters intrinsics) {
            return new InhomogeneousPoint2D(
                    intrinsics.getHorizontalPrincipalPoint(), intrinsics.getVerticalPrincipalPoint());
        }
    }
}
