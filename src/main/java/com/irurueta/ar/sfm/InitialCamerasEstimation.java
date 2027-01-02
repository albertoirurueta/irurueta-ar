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

import com.irurueta.ar.epipolar.Corrector;
import com.irurueta.ar.epipolar.CorrectorType;
import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.EssentialMatrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.ArrayList;
import java.util.List;

/**
 * Estimates the initial pair of cameras and the reconstructed points of two views from an estimated fundamental
 * matrix, using any of the strategies supported by the sparse re-constructors.
 * Estimators do not write any field of the re-constructors. Instead, they return an outcome holding a result object,
 * which each re-constructor stores where it needs to, or the cause of the failure.
 */
final class InitialCamerasEstimation {
    /**
     * Constructor.
     */
    private InitialCamerasEstimation() {
    }

    /**
     * Estimates initial cameras and reconstructed points using the Dual Absolute Quadric to estimate intrinsic
     * parameters and then use those intrinsic parameters with the essential matrix.
     * The fundamental matrix is fixed to account for the principal point.
     *
     * @param estimatedFundamentalMatrix estimated fundamental matrix, which is updated.
     * @param settings                   settings of the estimation.
     * @param wiring                     indicates where the result is wired to.
     * @return outcome holding the result, or failing with the exception raised by the estimation.
     */
    static StepOutcome<Result> estimateDAQAndEssential(final EstimatedFundamentalMatrix estimatedFundamentalMatrix,
                                          final Settings settings, final Wiring wiring) {
        try {
            final var fundamentalMatrix = estimatedFundamentalMatrix.getFundamentalMatrix();

            final var cameras = estimateCamerasWithZeroPrincipalPoint(fundamentalMatrix, settings);
            final var intrinsicZeroPrincipalPoint1 = cameras.intrinsicZeroPrincipalPoint1();
            final var intrinsicZeroPrincipalPoint2 = cameras.intrinsicZeroPrincipalPoint2();
            final var intrinsic1 = cameras.intrinsic1();
            final var intrinsic2 = cameras.intrinsic2();

            // fix fundamental matrix to account for principal point different
            // from zero
            fixFundamentalMatrix(estimatedFundamentalMatrix, intrinsicZeroPrincipalPoint1,
                    intrinsicZeroPrincipalPoint2, intrinsic1, intrinsic2);

            return estimateEssential(estimatedFundamentalMatrix, intrinsic1, intrinsic2, settings, wiring);
        } catch (final LockedException | EpipolarException | NotReadyException | InitialCamerasEstimationFailedException
                | CameraException | NotAvailableException | RuntimeException e) {
            return StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, e);
        }
    }

    /**
     * Estimates initial cameras and reconstructed points using the Dual Absolute Quadric.
     * The fundamental matrix is normalized and fixed to account for the principal point.
     *
     * @param estimatedFundamentalMatrix estimated fundamental matrix, which is updated.
     * @param settings                   settings of the estimation.
     * @param wiring                     indicates where the result is wired to.
     * @return outcome holding the result, or failing with the exception raised by the estimation.
     */
    static StepOutcome<Result> estimateDAQ(final EstimatedFundamentalMatrix estimatedFundamentalMatrix,
                              final Settings settings, final Wiring wiring) {
        try {
            final var fundamentalMatrix = estimatedFundamentalMatrix.getFundamentalMatrix();
            fundamentalMatrix.normalize();

            final var daqCameras = estimateCamerasWithZeroPrincipalPoint(fundamentalMatrix, settings);
            final var camera1 = daqCameras.camera1();
            final var camera2 = daqCameras.camera2();
            final var intrinsicZeroPrincipalPoint1 = daqCameras.intrinsicZeroPrincipalPoint1();
            final var intrinsicZeroPrincipalPoint2 = daqCameras.intrinsicZeroPrincipalPoint2();
            final var intrinsic1 = daqCameras.intrinsic1();
            final var intrinsic2 = daqCameras.intrinsic2();
            camera1.setIntrinsicParameters(intrinsic1);
            camera2.setIntrinsicParameters(intrinsic2);

            final var previousCamera = createEstimatedCamera(camera1, wiring.previousViewId());
            final var currentCamera = createEstimatedCamera(camera2, wiring.currentViewId());

            // fix fundamental matrix to account for principal point different
            // from zero
            fixFundamentalMatrix(estimatedFundamentalMatrix, intrinsicZeroPrincipalPoint1,
                    intrinsicZeroPrincipalPoint2, intrinsic1, intrinsic2);

            // triangulate points
            Corrector corrector = null;
            if (settings.correctorType() != null) {
                corrector = Corrector.create(fundamentalMatrix, settings.correctorType());
            }

            // use all points used for fundamental matrix estimation
            final var points1 = new ArrayList<Point2D>();
            final var points2 = new ArrayList<Point2D>();
            gatherPoints(estimatedFundamentalMatrix, points1, points2);

            // correct points if needed
            final List<Point2D> correctedPoints1;
            final List<Point2D> correctedPoints2;
            if (corrector != null) {
                corrector.setLeftAndRightPoints(points1, points2);
                corrector.correct();

                correctedPoints1 = corrector.getLeftCorrectedPoints();
                correctedPoints2 = corrector.getRightCorrectedPoints();
            } else {
                correctedPoints1 = points1;
                correctedPoints2 = points2;
            }

            // triangulate points
            final SinglePoint3DTriangulator triangulator;
            if (settings.useHomogeneousPointTriangulator()) {
                triangulator = SinglePoint3DTriangulator.create(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);
            } else {
                triangulator = SinglePoint3DTriangulator.create(
                        Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);
            }

            final var cameras = new ArrayList<PinholeCamera>();
            cameras.add(camera1);
            cameras.add(camera2);

            final var reconstructedPoints = new ArrayList<ReconstructedPoint3D>();
            final var points = new ArrayList<Point2D>();
            final var numPoints = correctedPoints1.size();

            Point3D triangulatedPoint;
            ReconstructedPoint3D reconstructedPoint;
            for (var i = 0; i < numPoints; i++) {
                points.clear();
                points.add(correctedPoints1.get(i));
                points.add(correctedPoints2.get(i));

                triangulator.setPointsAndCameras(points, cameras);
                triangulatedPoint = triangulator.triangulate();

                reconstructedPoint = new ReconstructedPoint3D();
                reconstructedPoint.setPoint(triangulatedPoint);

                // only points reconstructed in front of both cameras are
                // considered valid
                final var front1 = camera1.isPointInFrontOfCamera(triangulatedPoint);
                final var front2 = camera2.isPointInFrontOfCamera(triangulatedPoint);
                final var inlier = front1 && front2;
                reconstructedPoint.setInlier(inlier);

                reconstructedPoints.add(reconstructedPoint);

                if (inlier && wiring.matches() != null) {
                    wiring.matches().get(i).setReconstructedPoint(reconstructedPoint);
                }
            }

            return StepOutcome.success(new Result(previousCamera, currentCamera, reconstructedPoints));
        } catch (final NotReadyException | LockedException | CameraException | EpipolarException
                | InitialCamerasEstimationFailedException | Point3DTriangulationException | NotAvailableException
                | RuntimeException e) {
            return StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, e);
        }
    }

    /**
     * Estimates initial cameras and reconstructed points using Dual Image of Absolute Conic.
     * Estimated cameras get the view ids of the wiring, when provided.
     *
     * @param estimatedFundamentalMatrix estimated fundamental matrix.
     * @param settings                   settings of the estimation.
     * @param wiring                     indicates where the result is wired to.
     * @return outcome holding the result, or failing with the exception raised by the estimation.
     */
    static StepOutcome<Result> estimateDIAC(final EstimatedFundamentalMatrix estimatedFundamentalMatrix,
                               final Settings settings, final Wiring wiring) {
        final var fundamentalMatrix = estimatedFundamentalMatrix.getFundamentalMatrix();

        // use inlier points used for fundamental matrix estimation
        final var points1 = new ArrayList<Point2D>();
        final var points2 = new ArrayList<Point2D>();
        gatherPoints(estimatedFundamentalMatrix, points1, points2);

        try {
            final var estimator = new DualImageOfAbsoluteConicInitialCamerasEstimator(fundamentalMatrix, points1,
                    points2);
            estimator.setPrincipalPoint(settings.principalPointX(), settings.principalPointY());
            estimator.setAspectRatio(settings.aspectRatio());
            estimateTriangulated(estimator, settings);

            // store cameras
            final var previousCamera = createEstimatedCamera(estimator.getEstimatedLeftCamera(),
                    wiring.previousViewId());
            final var currentCamera = createEstimatedCamera(estimator.getEstimatedRightCamera(),
                    wiring.currentViewId());

            // store points
            final var triangulatedPoints = estimator.getTriangulatedPoints();
            final var validTriangulatedPoints = estimator.getValidTriangulatedPoints();

            final var reconstructedPoints = new ArrayList<ReconstructedPoint3D>();
            final var triangulatedPointsSize = triangulatedPoints.size();
            for (var i = 0; i < triangulatedPointsSize; i++) {
                final var reconstructedPoint = new ReconstructedPoint3D();
                reconstructedPoint.setPoint(triangulatedPoints.get(i));
                reconstructedPoint.setInlier(validTriangulatedPoints.get(i));
                reconstructedPoints.add(reconstructedPoint);

                if (validTriangulatedPoints.get(i) && wiring.matches() != null) {
                    wiring.matches().get(i).setReconstructedPoint(reconstructedPoint);
                }
            }

            return StepOutcome.success(new Result(previousCamera, currentCamera, reconstructedPoints));
        } catch (final LockedException | NotReadyException | InitialCamerasEstimationFailedException
                | RuntimeException e) {
            return StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, e);
        }
    }

    /**
     * Estimates initial cameras and reconstructed points using the essential matrix and provided intrinsic
     * parameters that must have been set during offline calibration.
     *
     * @param estimatedFundamentalMatrix estimated fundamental matrix.
     * @param intrinsic1                 intrinsic parameters of 1st camera.
     * @param intrinsic2                 intrinsic parameters of 2nd camera.
     * @param settings                   settings of the estimation.
     * @param wiring                     indicates where the result is wired to.
     * @return outcome holding the result, or failing with the exception raised by the estimation.
     */
    static StepOutcome<Result> estimateEssential(final EstimatedFundamentalMatrix estimatedFundamentalMatrix,
                                    final PinholeCameraIntrinsicParameters intrinsic1,
                                    final PinholeCameraIntrinsicParameters intrinsic2,
                                    final Settings settings, final Wiring wiring) {
        final var fundamentalMatrix = estimatedFundamentalMatrix.getFundamentalMatrix();

        // use all points used for fundamental matrix estimation
        final var points1 = new ArrayList<Point2D>();
        final var points2 = new ArrayList<Point2D>();
        gatherPoints(estimatedFundamentalMatrix, points1, points2);

        try {
            final var estimator = new EssentialMatrixInitialCamerasEstimator(fundamentalMatrix, intrinsic1, intrinsic2,
                    points1, points2);

            estimateTriangulated(estimator, settings);

            // store cameras
            final var previousCamera = createEstimatedCamera(estimator.getEstimatedLeftCamera(),
                    wiring.previousViewId());
            final var currentCamera = createEstimatedCamera(estimator.getEstimatedRightCamera(),
                    wiring.currentViewId());

            // store points
            final var triangulatedPoints = estimator.getTriangulatedPoints();
            final var validTriangulatedPoints = estimator.getValidTriangulatedPoints();

            final var reconstructedPoints = new ArrayList<ReconstructedPoint3D>();
            final var triangulatedPointsSize = triangulatedPoints.size();
            final var matches = wiring.matches();
            if (matches != null) {
                final var matchesSize = matches.size();
                var j = 0;
                for (var i = 0; i < triangulatedPointsSize && j < matchesSize; i++, j++) {
                    if (!validTriangulatedPoints.get(i)) {
                        continue;
                    }

                    final var reconstructedPoint = new ReconstructedPoint3D();
                    reconstructedPoint.setPoint(triangulatedPoints.get(i));
                    reconstructedPoint.setInlier(validTriangulatedPoints.get(i));
                    reconstructedPoints.add(reconstructedPoint);

                    matches.get(j).setReconstructedPoint(reconstructedPoint);
                }
            } else {
                for (var i = 0; i < triangulatedPointsSize; i++) {
                    final var reconstructedPoint = new ReconstructedPoint3D();
                    reconstructedPoint.setPoint(triangulatedPoints.get(i));
                    reconstructedPoint.setInlier(validTriangulatedPoints.get(i));
                    reconstructedPoints.add(reconstructedPoint);
                }
            }

            return StepOutcome.success(new Result(previousCamera, currentCamera, reconstructedPoints));
        } catch (final LockedException | NotReadyException | InitialCamerasEstimationFailedException
                | RuntimeException e) {
            return StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, e);
        }
    }

    /**
     * Estimates the pair of cameras using the Dual Absolute Quadric, which assumes a zero principal point, and
     * computes their intrinsic parameters using the actual principal point.
     *
     * @param fundamentalMatrix fundamental matrix relating both views.
     * @param settings          settings of the estimation.
     * @return estimated cameras and intrinsic parameters.
     * @throws LockedException                    if estimator is locked.
     * @throws NotReadyException                  if estimator is not ready.
     * @throws InitialCamerasEstimationFailedException  if estimation fails.
     * @throws CameraException                    if cameras cannot be decomposed.
     * @throws NotAvailableException              if intrinsic parameters are not available.
     */
    private static DaqCameras estimateCamerasWithZeroPrincipalPoint(
            final FundamentalMatrix fundamentalMatrix, final Settings settings)
            throws LockedException, NotReadyException, InitialCamerasEstimationFailedException, CameraException,
            NotAvailableException {
        final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator(fundamentalMatrix);
        estimator.setAspectRatio(settings.aspectRatio());
        estimator.estimate();

        final var camera1 = estimator.getEstimatedLeftCamera();
        final var camera2 = estimator.getEstimatedRightCamera();

        camera1.decompose();
        camera2.decompose();

        final var intrinsicZeroPrincipalPoint1 = camera1.getIntrinsicParameters();
        final var intrinsicZeroPrincipalPoint2 = camera2.getIntrinsicParameters();

        final var principalPointX = settings.principalPointX();
        final var principalPointY = settings.principalPointY();

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(intrinsicZeroPrincipalPoint1);
        intrinsic1.setHorizontalPrincipalPoint(intrinsic1.getHorizontalPrincipalPoint() + principalPointX);
        intrinsic1.setVerticalPrincipalPoint(intrinsic1.getVerticalPrincipalPoint() + principalPointY);

        final var intrinsic2 = new PinholeCameraIntrinsicParameters(intrinsicZeroPrincipalPoint2);
        intrinsic2.setHorizontalPrincipalPoint(intrinsic2.getHorizontalPrincipalPoint() + principalPointX);
        intrinsic2.setVerticalPrincipalPoint(intrinsic2.getVerticalPrincipalPoint() + principalPointY);

        return new DaqCameras(camera1, camera2, intrinsicZeroPrincipalPoint1, intrinsicZeroPrincipalPoint2,
                intrinsic1, intrinsic2);
    }

    /**
     * Estimates the cameras of the given estimator, triangulating the matched points.
     *
     * @param estimator estimator of the initial cameras.
     * @param settings  settings of the estimation.
     * @throws LockedException                         if estimator is locked.
     * @throws NotReadyException                       if estimator is not ready.
     * @throws InitialCamerasEstimationFailedException if estimation fails.
     */
    private static void estimateTriangulated(final PointsInitialCamerasEstimator estimator, final Settings settings)
            throws LockedException, NotReadyException, InitialCamerasEstimationFailedException {
        estimator.setCorrectorType(settings.correctorType());
        estimator.setPointsTriangulated(true);
        estimator.setValidTriangulatedPointsMarked(settings.markValidTriangulatedPoints());

        estimator.estimate();
    }

    /**
     * Creates an estimated camera.
     *
     * @param camera camera to be set.
     * @param viewId id of the view to be assigned, or null to not assign it.
     * @return estimated camera.
     */
    private static EstimatedCamera createEstimatedCamera(final PinholeCamera camera, final Integer viewId) {
        final var estimatedCamera = new EstimatedCamera();
        estimatedCamera.setCamera(camera);
        if (viewId != null) {
            estimatedCamera.setViewId(viewId);
        }
        return estimatedCamera;
    }

    /**
     * Gathers the points of the left and right samples used to estimate a fundamental matrix.
     *
     * @param estimatedFundamentalMatrix estimated fundamental matrix.
     * @param points1                    list where points on the left view are added.
     * @param points2                    list where points on the right view are added.
     */
    private static void gatherPoints(final EstimatedFundamentalMatrix estimatedFundamentalMatrix,
                                     final List<Point2D> points1, final List<Point2D> points2) {
        final var samples1 = estimatedFundamentalMatrix.getLeftSamples();
        final var samples2 = estimatedFundamentalMatrix.getRightSamples();

        final var length = samples1.size();
        for (var i = 0; i < length; i++) {
            final var sample1 = samples1.get(i);
            final var sample2 = samples2.get(i);

            final var point1 = sample1.getPoint();
            final var point2 = sample2.getPoint();

            points1.add(point1);
            points2.add(point2);
        }
    }

    /**
     * Fixes fundamental matrix to account for principal point different from zero when using DAQ estimation.
     *
     * @param estimatedFundamentalMatrix   estimated fundamental matrix to be fixed.
     * @param intrinsicZeroPrincipalPoint1 intrinsic parameters of camera 1 assuming zero principal point.
     * @param intrinsicZeroPrincipalPoint2 intrinsic parameters of camera 2 assuming zero principal point.
     * @param intrinsicPrincipalPoint1     intrinsic parameters of camera 1 using proper principal point.
     * @param intrinsicPrincipalPoint2     intrinsic parameters of camera 2 using proper principal point.
     * @throws EpipolarException if something fails.
     * @throws NotReadyException never happens.
     */
    private static void fixFundamentalMatrix(
            final EstimatedFundamentalMatrix estimatedFundamentalMatrix,
            final PinholeCameraIntrinsicParameters intrinsicZeroPrincipalPoint1,
            final PinholeCameraIntrinsicParameters intrinsicZeroPrincipalPoint2,
            final PinholeCameraIntrinsicParameters intrinsicPrincipalPoint1,
            final PinholeCameraIntrinsicParameters intrinsicPrincipalPoint2)
            throws EpipolarException, NotReadyException {

        // first compute essential matrix as E = K2a'F*K1a
        final var fundamentalMatrix = estimatedFundamentalMatrix.getFundamentalMatrix();
        final var essential = new EssentialMatrix(fundamentalMatrix, intrinsicZeroPrincipalPoint1,
                intrinsicZeroPrincipalPoint2);
        final var fixedFundamentalMatrix = essential.toFundamentalMatrix(intrinsicPrincipalPoint1,
                intrinsicPrincipalPoint2);
        fixedFundamentalMatrix.normalize();
        estimatedFundamentalMatrix.setFundamentalMatrix(fixedFundamentalMatrix);
        estimatedFundamentalMatrix.setCovariance(null);
    }

    /**
     * Settings of the estimation, which are taken from the configuration of each type of re-constructor.
     *
     * @param aspectRatio                      aspect ratio of the cameras.
     * @param principalPointX                  horizontal principal point.
     * @param principalPointY                  vertical principal point.
     * @param correctorType                    type of corrector used to correct points, or null to not correct them.
     * @param markValidTriangulatedPoints      true to mark valid triangulated points.
     * @param useHomogeneousPointTriangulator  true to use a homogeneous point triangulator when using the Dual
     *                                         Absolute Quadric, false to use an inhomogeneous one.
     */
    record Settings(double aspectRatio, double principalPointX, double principalPointY, CorrectorType correctorType,
                    boolean markValidTriangulatedPoints, boolean useHomogeneousPointTriangulator) {
    }

    /**
     * Indicates where the result of the estimation must be wired to.
     *
     * @param matches        matches whose reconstructed point is set with the estimated points, or null if matches
     *                       must not be updated. When provided, only valid points are returned if the essential
     *                       matrix is used.
     * @param previousViewId id of the previous view, which is assigned to its estimated camera, or null if view ids
     *                       must not be assigned.
     * @param currentViewId  id of the current view, which is assigned to its estimated camera, or null if view ids
     *                       must not be assigned.
     */
    record Wiring(List<MatchedSamples> matches, Integer previousViewId, Integer currentViewId) {
    }

    /**
     * Result of the estimation.
     *
     * @param previousCamera estimated camera of the previous view (i.e. the left camera).
     * @param currentCamera  estimated camera of the current view (i.e. the right camera).
     * @param points         reconstructed points.
     */
    record Result(EstimatedCamera previousCamera, EstimatedCamera currentCamera,
                  List<ReconstructedPoint3D> points) {
    }

    /**
     * Cameras estimated using the Dual Absolute Quadric.
     *
     * @param camera1                      estimated left camera.
     * @param camera2                      estimated right camera.
     * @param intrinsicZeroPrincipalPoint1 intrinsic parameters of camera 1 assuming zero principal point.
     * @param intrinsicZeroPrincipalPoint2 intrinsic parameters of camera 2 assuming zero principal point.
     * @param intrinsic1                   intrinsic parameters of camera 1 using proper principal point.
     * @param intrinsic2                   intrinsic parameters of camera 2 using proper principal point.
     */
    private record DaqCameras(PinholeCamera camera1, PinholeCamera camera2,
                              PinholeCameraIntrinsicParameters intrinsicZeroPrincipalPoint1,
                              PinholeCameraIntrinsicParameters intrinsicZeroPrincipalPoint2,
                              PinholeCameraIntrinsicParameters intrinsic1,
                              PinholeCameraIntrinsicParameters intrinsic2) {
    }
}
