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
import com.irurueta.ar.calibration.estimators.KruppaDualImageOfAbsoluteConicEstimator;
import com.irurueta.ar.calibration.estimators.KruppaDualImageOfAbsoluteConicEstimatorException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InvalidPinholeCameraIntrinsicParametersException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.List;
import java.util.Set;
import java.util.stream.IntStream;

/**
 * Estimates the camera of an additional view from its correspondences with already reconstructed points, using the
 * EPnP, UPnP or DLT method set in the configuration of the sparse re-constructors.
 * Cameras estimated with EPnP are then refined to fit all the samples that agree with them.
 * Methods do not write any field of the re-constructors nor notify any listener. Instead, they return their result,
 * or null when it cannot be estimated.
 */
final class AdditionalCameraEstimation {
    /**
     * Maximum number of times that samples are selected and the camera is adjusted to them.
     */
    private static final int MAX_REFINEMENT_ROUNDS = 5;

    /**
     * Minimum number of samples required to adjust a camera.
     */
    private static final int MIN_REFINEMENT_SAMPLES = 6;

    /**
     * Samples whose reprojection error is at most this number of times the median error are used to adjust a camera.
     */
    private static final double MEDIAN_ERROR_FACTOR = 2.5;

    /**
     * Number of parameters of the pose of a camera: 3 of its rotation and 3 of its centre.
     */
    private static final int POSE_PARAMETERS = 6;

    /**
     * Identifier of the view whose camera is adjusted.
     */
    private static final int REFINED_VIEW_ID = 0;

    /**
     * Identifier of the copy of the view that is held during the adjustment.
     */
    private static final int HELD_VIEW_ID = 1;

    /**
     * Constructor.
     */
    private AdditionalCameraEstimation() {
    }

    /**
     * Estimates a camera with a robust estimator of the method set in the configuration: EPnP when enabled, otherwise
     * UPnP when enabled, and otherwise DLT.
     * The camera estimated with EPnP is also refined, keeping its intrinsic parameters, when the refinement of
     * additional cameras is enabled in the configuration and no value is suggested. In that case, when most of the
     * points are behind the camera estimated with EPnP, which makes it wrong, the refinement starts instead at the
     * pose estimated with DLT, if that one has most of the points in front of it.
     * <p>
     * The covariance always describes the returned camera. When the camera of the robust estimator is returned as it
     * is, the covariance is the one of that estimator. When the camera has been refined or comes from the DLT pose, and
     * the configuration keeps the covariance of additional cameras, it is the 6 x 6 covariance of the pose that the
     * adjustment gives, with the order described in {@link BundleAdjusterResult}: 3 rotation increments followed by the
     * 3 coordinates of the camera centre. It is null when that covariance cannot be computed.
     *
     * @param configuration       configuration of the re-constructor.
     * @param points3D            reconstructed 3D points.
     * @param points2D            points of the view matching the 3D points, in the same order.
     * @param qualityScores       quality score of each correspondence, only required by PROSAC and PROMedS.
     * @param intrinsicParameters intrinsic parameters of the camera, only used and required by EPnP.
     * @return result or null if the camera cannot be estimated.
     */
    static Result estimate(final BaseSparseReconstructorConfiguration<?> configuration, final List<Point3D> points3D,
                           final List<Point2D> points2D, final double[] qualityScores,
                           final PinholeCameraIntrinsicParameters intrinsicParameters) {
        try {
            final PinholeCameraRobustEstimator cameraEstimator;
            if (configuration.getUseEPnPForAdditionalCamerasEstimation()) {
                if (intrinsicParameters == null) {
                    return null;
                }
                cameraEstimator = createEPnPEstimator(configuration, points3D, points2D, qualityScores,
                        intrinsicParameters);
            } else if (configuration.getUseUPnPForAdditionalCamerasEstimation()) {
                cameraEstimator = createUPnPEstimator(configuration, points3D, points2D, qualityScores);
            } else {
                cameraEstimator = createDLTEstimator(configuration, points3D, points2D, qualityScores);
            }

            configureCameraEstimatorSuggestions(configuration, cameraEstimator);

            final var camera = cameraEstimator.estimate();
            if (camera == null || !isFinite(camera)) {
                return null;
            }

            if (!isRefinementRequired(configuration)) {
                return new Result(camera, cameraEstimator.getCovariance());
            }

            // refinement cannot move a camera that has the points behind it to the right pose, so another start is
            // needed. This works around https://github.com/albertoirurueta/irurueta-geometry/issues/166, and can be
            // removed once the robust EPnP estimator no longer returns such cameras.
            final var alternative = isMostlyInFront(camera, points3D) ? null
                    : estimateWithDLT(configuration, points3D, points2D, qualityScores, intrinsicParameters);
            final var refined = refine(configuration, alternative != null ? alternative : camera, points3D,
                    points2D);

            // the covariance of the estimator only describes its own camera
            if (refined == camera) {
                return new Result(camera, cameraEstimator.getCovariance());
            }
            return new Result(refined, configuration.isAdditionalCamerasCovarianceKept()
                    ? poseCovariance(configuration, refined, points3D, points2D) : null);

        } catch (final LockedException | NotReadyException | RobustEstimatorException | RuntimeException e) {
            // camera estimation failed
            return null;
        }
    }

    /**
     * Estimates additional camera intrinsics using DIAC (Dual Image of Absolute Conic) method.
     *
     * @param configuration              configuration of the re-constructor.
     * @param estimatedFundamentalMatrix fundamental matrix relating the previous and the additional view.
     * @return additional camera intrinsics or null if something fails.
     */
    static PinholeCameraIntrinsicParameters estimateIntrinsicsDIAC(
            final BaseSparseReconstructorConfiguration<?> configuration,
            final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
        try {
            final var fundamentalMatrix = estimatedFundamentalMatrix.getFundamentalMatrix();

            final var diacEstimator = new KruppaDualImageOfAbsoluteConicEstimator(fundamentalMatrix);
            diacEstimator.setPrincipalPointX(configuration.getAdditionalCamerasHorizontalPrincipalPoint());
            diacEstimator.setPrincipalPointY(configuration.getAdditionalCamerasVerticalPrincipalPoint());
            diacEstimator.setFocalDistanceAspectRatioKnown(true);
            diacEstimator.setFocalDistanceAspectRatio(configuration.getAdditionalCamerasAspectRatio());

            final var diac = diacEstimator.estimate();
            return diac.getIntrinsicParameters();

        } catch (final LockedException | InvalidPinholeCameraIntrinsicParametersException | NotReadyException
                | KruppaDualImageOfAbsoluteConicEstimatorException | RuntimeException e) {
            return null;
        }
    }

    /**
     * Estimates additional cameras intrinsics using DAQ (Dual Absolute Quadric) method.
     * The fundamental matrix is normalized.
     *
     * @param configuration              configuration of the re-constructor.
     * @param estimatedFundamentalMatrix fundamental matrix relating the previous and the additional view.
     * @return additional camera intrinsics or null if something fails.
     */
    static PinholeCameraIntrinsicParameters estimateIntrinsicsDAQ(
            final BaseSparseReconstructorConfiguration<?> configuration,
            final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
        try {
            final var fundamentalMatrix = estimatedFundamentalMatrix.getFundamentalMatrix();
            fundamentalMatrix.normalize();

            final var estimator = new DualAbsoluteQuadricInitialCamerasEstimator(fundamentalMatrix);
            estimator.setAspectRatio(configuration.getInitialCamerasAspectRatio());
            estimator.estimate();

            final var camera = estimator.getEstimatedLeftCamera();
            camera.decompose();
            return camera.getIntrinsicParameters();

        } catch (final NotReadyException | LockedException | CameraException | NotAvailableException
                | InitialCamerasEstimationFailedException | RuntimeException e) {
            return null;
        }
    }

    /**
     * Indicates whether the camera of the robust estimator must be refined here. This is only the case for EPnP when
     * no value is suggested, because then the estimator returns its initial camera without refining it.
     *
     * @param configuration configuration of the re-constructor.
     * @return true if the camera must be refined, false otherwise.
     */
    private static boolean isRefinementRequired(final BaseSparseReconstructorConfiguration<?> configuration) {
        return configuration.getUseEPnPForAdditionalCamerasEstimation()
                && configuration.areAdditionalCamerasRefined()
                && !configuration.isAdditionalCamerasSuggestSkewnessValueEnabled()
                && !configuration.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled()
                && !configuration.isAdditionalCamerasSuggestVerticalFocalLengthEnabled()
                && !configuration.isAdditionalCamerasSuggestAspectRatioEnabled()
                && !configuration.isAdditionalCamerasSuggestPrincipalPointEnabled();
    }

    /**
     * Indicates whether more than half of the points are in front of a camera.
     *
     * @param camera   camera.
     * @param points3D points.
     * @return true if most points are in front of the camera, false otherwise or if it cannot be determined.
     */
    private static boolean isMostlyInFront(final PinholeCamera camera, final List<Point3D> points3D) {
        var inFront = 0;
        try {
            for (final var point : points3D) {
                if (camera.isPointInFrontOfCamera(point)) {
                    inFront++;
                }
            }
        } catch (final CameraException e) {
            return false;
        }
        return 2 * inFront > points3D.size();
    }

    /**
     * Estimates the pose of a camera with a robust DLT estimator and combines it with the known intrinsic parameters.
     *
     * @param configuration       configuration of the re-constructor.
     * @param points3D            reconstructed 3D points.
     * @param points2D            points of the view matching the 3D points, in the same order.
     * @param qualityScores       quality score of each correspondence, only required by PROSAC and PROMedS.
     * @param intrinsicParameters intrinsic parameters of the camera.
     * @return the camera, or null if it cannot be estimated or most points are not in front of it.
     */
    private static PinholeCamera estimateWithDLT(
            final BaseSparseReconstructorConfiguration<?> configuration, final List<Point3D> points3D,
            final List<Point2D> points2D, final double[] qualityScores,
            final PinholeCameraIntrinsicParameters intrinsicParameters) {
        try {
            final var estimator = createDLTEstimator(configuration, points3D, points2D, qualityScores);
            configureCameraEstimatorSuggestions(configuration, estimator);

            final var camera = estimator.estimate();
            camera.decompose();
            final var result = new PinholeCamera(intrinsicParameters, camera.getCameraRotation(),
                    camera.getCameraCenter());
            return isFinite(result) && isMostlyInFront(result, points3D) ? result : null;

        } catch (final LockedException | NotReadyException | RobustEstimatorException | CameraException
                       | NotAvailableException | RuntimeException e) {
            return null;
        }
    }

    /**
     * Refines the pose of a camera so that it fits the samples that agree with it. Samples are selected again with
     * each adjusted camera, until the selection does not change.
     *
     * @param configuration configuration of the re-constructor.
     * @param camera        camera of the robust estimator.
     * @param points3D      reconstructed 3D points.
     * @param points2D      points of the view matching the 3D points, in the same order.
     * @return the last camera that improved the previous one, which is the given camera if none did.
     */
    private static PinholeCamera refine(
            final BaseSparseReconstructorConfiguration<?> configuration, final PinholeCamera camera,
            final List<Point3D> points3D, final List<Point2D> points2D) {
        var result = camera;
        var previousSelection = new BitSet();
        for (var round = 0; round < MAX_REFINEMENT_ROUNDS; round++) {
            final var selection = selectSamples(configuration, result, points3D, points2D);
            if (selection.equals(previousSelection) || selection.cardinality() < MIN_REFINEMENT_SAMPLES) {
                break;
            }
            previousSelection = selection;

            final var adjustment = adjust(result, selection, points3D, points2D, false);
            final var adjusted = adjustment != null ? adjustment.getCameras().getFirst().getCamera() : null;
            // a NaN error is not an improvement
            if (adjusted == null || !(adjustment.getFinalError() < adjustment.getInitialError())
                    || !isFinite(adjusted)) {
                break;
            }
            result = adjusted;
        }
        return result;
    }

    /**
     * Selects the samples whose reprojection error is at most the threshold of additional cameras or a multiple of
     * the median error, whichever is larger.
     *
     * @param configuration configuration of the re-constructor.
     * @param camera        camera used to project the points.
     * @param points3D      reconstructed 3D points.
     * @param points2D      points of the view matching the 3D points, in the same order.
     * @return positions of the selected samples.
     */
    private static BitSet selectSamples(
            final BaseSparseReconstructorConfiguration<?> configuration, final PinholeCamera camera,
            final List<Point3D> points3D, final List<Point2D> points2D) {
        final var errors = IntStream.range(0, points3D.size())
                .mapToDouble(i -> camera.project(points3D.get(i)).distanceTo(points2D.get(i)))
                .toArray();
        final var sortedErrors = errors.clone();
        Arrays.sort(sortedErrors);
        final var limit = Math.max(configuration.getAdditionalCamerasThreshold(),
                MEDIAN_ERROR_FACTOR * sortedErrors[sortedErrors.length / 2]);

        final var result = new BitSet(errors.length);
        IntStream.range(0, errors.length).filter(i -> errors[i] <= limit).forEach(result::set);
        return result;
    }

    /**
     * Computes the covariance of the pose of a refined camera, by adjusting it once more to the samples that agree with
     * it.
     * <p>
     * The adjuster multiplies the inverse of the normal matrix by the residual variance, which it computes with the
     * residuals of both views. Those of the held copy equal those of the camera, but add no information about its
     * pose, so the variance is corrected to count each residual once.
     *
     * @param configuration configuration of the re-constructor.
     * @param camera        refined camera.
     * @param points3D      reconstructed 3D points.
     * @param points2D      points of the view matching the 3D points, in the same order.
     * @return 6 x 6 covariance of the rotation increments and the camera centre, or null if it cannot be computed.
     */
    private static Matrix poseCovariance(
            final BaseSparseReconstructorConfiguration<?> configuration, final PinholeCamera camera,
            final List<Point3D> points3D, final List<Point2D> points2D) {
        final var selection = selectSamples(configuration, camera, points3D, points2D);
        final var residuals = Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH * selection.cardinality();
        if (residuals <= POSE_PARAMETERS) {
            return null;
        }

        final var adjustment = adjust(camera, selection, points3D, points2D, true);
        final var covariance = adjustment != null ? adjustment.getCameras().getFirst().getCovariance() : null;
        if (covariance == null || !Arrays.stream(covariance.getBuffer()).allMatch(Double::isFinite)) {
            return null;
        }

        // degrees of freedom of both views, over those of the residuals counted once and twice
        final var result = new Matrix(covariance);
        result.multiplyByScalar((2.0 * residuals - POSE_PARAMETERS) / (2.0 * (residuals - POSE_PARAMETERS)));
        return result;
    }

    /**
     * Adjusts the pose of a camera to the selected samples, keeping its intrinsic parameters and the 3D points.
     *
     * @param camera    camera to be adjusted, which is not modified.
     * @param selection positions of the samples to be used.
     * @param points3D  reconstructed 3D points.
     * @param points2D  points of the view matching the 3D points, in the same order.
     * @param covarianceKept true to compute the covariance of the adjusted camera.
     * @return the result of the adjustment, whose first camera is the adjusted one, or null if the adjustment fails.
     */
    private static BundleAdjusterResult adjust(
            final PinholeCamera camera, final BitSet selection, final List<Point3D> points3D,
            final List<Point2D> points2D, final boolean covarianceKept) {
        // The adjuster needs at least 2 views, so a copy of the camera with the same samples is added. Both that
        // view and all the points are held, so the residuals of the copy are constant and do not affect the result.
        final var points = new ArrayList<ReconstructedPoint3D>();
        final var samples = new ArrayList<Sample2D>();
        selection.stream().forEach(i -> {
            final var point = new ReconstructedPoint3D();
            point.setPoint(points3D.get(i));
            points.add(point);
            samples.add(createSample(REFINED_VIEW_ID, points2D.get(i), point));
            samples.add(createSample(HELD_VIEW_ID, points2D.get(i), point));
        });

        final var cameras = List.of(createCamera(REFINED_VIEW_ID, camera),
                createCamera(HELD_VIEW_ID, camera.copy()));
        final var heldPoints = IntStream.range(0, points.size()).boxed().toList();
        final var adjusterConfiguration = BundleAdjusterConfiguration.make()
                .setHeldViewIds(Set.of(HELD_VIEW_ID))
                .setHeldPoints(Set.copyOf(heldPoints))
                .setCovariancesKept(covarianceKept);

        try {
            return new InMemoryBundleAdjuster(adjusterConfiguration)
                    .adjust(new InMemoryBundleAdjusterInput(cameras, points, samples));

        } catch (final LockedException | ReconstructionException
                | RuntimeException e) {
            return null;
        }
    }

    /**
     * Creates the camera of a view of the adjustment.
     *
     * @param viewId identifier of the view.
     * @param camera pinhole camera of the view.
     * @return the camera of the view.
     */
    private static EstimatedCamera createCamera(final int viewId, final PinholeCamera camera) {
        final var result = new EstimatedCamera();
        result.setViewId(viewId);
        result.setCamera(camera);
        return result;
    }

    /**
     * Creates a sample of a view of the adjustment.
     *
     * @param viewId  identifier of the view.
     * @param point   projection on the view.
     * @param point3D reconstructed point of the sample.
     * @return the sample.
     */
    private static Sample2D createSample(
            final int viewId, final Point2D point, final ReconstructedPoint3D point3D) {
        final var result = new Sample2D();
        result.setViewId(viewId);
        result.setPoint(point);
        result.setReconstructedPoint(point3D);
        return result;
    }

    /**
     * Creates and configures a robust EPnP camera estimator.
     *
     * @param configuration       configuration of the re-constructor.
     * @param points3D            reconstructed 3D points.
     * @param points2D            points of the view matching the 3D points.
     * @param qualityScores       quality score of each correspondence.
     * @param intrinsicParameters intrinsic parameters of the camera.
     * @return the estimator.
     * @throws LockedException if estimator is locked.
     */
    private static PinholeCameraRobustEstimator createEPnPEstimator(
            final BaseSparseReconstructorConfiguration<?> configuration, final List<Point3D> points3D,
            final List<Point2D> points2D, final double[] qualityScores,
            final PinholeCameraIntrinsicParameters intrinsicParameters) throws LockedException {
        final var cameraEstimator = EPnPPointCorrespondencePinholeCameraRobustEstimator.create(intrinsicParameters,
                points3D, points2D, qualityScores, configuration.getAdditionalCamerasRobustEstimationMethod());
        cameraEstimator.setPlanarConfigurationAllowed(configuration.getAdditionalCamerasAllowPlanarConfiguration());
        cameraEstimator.setNullspaceDimension2Allowed(configuration.getAdditionalCamerasAllowNullspaceDimension2());
        cameraEstimator.setNullspaceDimension3Allowed(configuration.getAdditionalCamerasAllowNullspaceDimension3());
        cameraEstimator.setPlanarThreshold(configuration.getAdditionalCamerasPlanarThreshold());
        configureCameraEstimator(configuration, cameraEstimator);

        switch (configuration.getAdditionalCamerasRobustEstimationMethod()) {
            case LMEDS -> ((LMedSEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
            case MSAC -> ((MSACEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setThreshold(configuration.getAdditionalCamerasThreshold());
            case PROMEDS -> ((PROMedSEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
            case PROSAC -> {
                final var prosacCameraEstimator =
                        (PROSACEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                prosacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                prosacCameraEstimator.setComputeAndKeepInliersEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                prosacCameraEstimator.setComputeAndKeepResidualsEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
            }
            case RANSAC -> {
                final var ransacCameraEstimator =
                        (RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                ransacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                ransacCameraEstimator.setComputeAndKeepInliersEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                ransacCameraEstimator.setComputeAndKeepResidualsEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
            }
            default -> {
                // no additional settings are required
            }
        }

        return cameraEstimator;
    }

    /**
     * Creates and configures a robust UPnP camera estimator.
     *
     * @param configuration configuration of the re-constructor.
     * @param points3D      reconstructed 3D points.
     * @param points2D      points of the view matching the 3D points.
     * @param qualityScores quality score of each correspondence.
     * @return the estimator.
     * @throws LockedException if estimator is locked.
     */
    private static PinholeCameraRobustEstimator createUPnPEstimator(
            final BaseSparseReconstructorConfiguration<?> configuration, final List<Point3D> points3D,
            final List<Point2D> points2D, final double[] qualityScores) throws LockedException {
        final var cameraEstimator = UPnPPointCorrespondencePinholeCameraRobustEstimator.create(points3D, points2D,
                qualityScores, configuration.getAdditionalCamerasRobustEstimationMethod());
        cameraEstimator.setPlanarConfigurationAllowed(configuration.getAdditionalCamerasAllowPlanarConfiguration());
        cameraEstimator.setNullspaceDimension2Allowed(configuration.getAdditionalCamerasAllowNullspaceDimension2());
        cameraEstimator.setPlanarThreshold(configuration.getAdditionalCamerasPlanarThreshold());
        configureCameraEstimator(configuration, cameraEstimator);

        switch (configuration.getAdditionalCamerasRobustEstimationMethod()) {
            case LMEDS -> ((LMedSUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
            case MSAC -> ((MSACUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setThreshold(configuration.getAdditionalCamerasThreshold());
            case PROMEDS -> ((PROMedSUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
            case PROSAC -> {
                final var prosacCameraEstimator =
                        (PROSACUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                prosacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                prosacCameraEstimator.setComputeAndKeepInliersEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                prosacCameraEstimator.setComputeAndKeepResidualsEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
            }
            case RANSAC -> {
                final var ransacCameraEstimator =
                        (RANSACUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                ransacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                ransacCameraEstimator.setComputeAndKeepInliersEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                ransacCameraEstimator.setComputeAndKeepResidualsEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
            }
            default -> {
                // no additional settings are required
            }
        }

        cameraEstimator.setSkewness(configuration.getAdditionalCamerasSkewness());
        cameraEstimator.setHorizontalPrincipalPoint(configuration.getAdditionalCamerasHorizontalPrincipalPoint());
        cameraEstimator.setVerticalPrincipalPoint(configuration.getAdditionalCamerasVerticalPrincipalPoint());

        return cameraEstimator;
    }

    /**
     * Creates and configures a robust DLT camera estimator.
     *
     * @param configuration configuration of the re-constructor.
     * @param points3D      reconstructed 3D points.
     * @param points2D      points of the view matching the 3D points.
     * @param qualityScores quality score of each correspondence.
     * @return the estimator.
     * @throws LockedException if estimator is locked.
     */
    private static PinholeCameraRobustEstimator createDLTEstimator(
            final BaseSparseReconstructorConfiguration<?> configuration, final List<Point3D> points3D,
            final List<Point2D> points2D, final double[] qualityScores) throws LockedException {
        final var cameraEstimator = DLTPointCorrespondencePinholeCameraRobustEstimator.create(points3D, points2D,
                qualityScores, configuration.getAdditionalCamerasRobustEstimationMethod());
        configureCameraEstimator(configuration, cameraEstimator);

        switch (configuration.getAdditionalCamerasRobustEstimationMethod()) {
            case LMEDS -> ((LMedSDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
            case MSAC -> ((MSACDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setThreshold(configuration.getAdditionalCamerasThreshold());
            case PROMEDS -> ((PROMedSDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
            case PROSAC -> {
                final var prosacCameraEstimator =
                        (PROSACDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                prosacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                prosacCameraEstimator.setComputeAndKeepInliersEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                prosacCameraEstimator.setComputeAndKeepResidualsEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
            }
            case RANSAC -> {
                final var ransacCameraEstimator =
                        (RANSACDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                ransacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                ransacCameraEstimator.setComputeAndKeepInliersEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                ransacCameraEstimator.setComputeAndKeepResidualsEnabled(
                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
            }
            default -> {
                // no additional settings are required
            }
        }

        return cameraEstimator;
    }

    /**
     * Configures the settings of a robust camera estimator that are common to all methods used to estimate
     * additional cameras.
     *
     * @param configuration   configuration of the re-constructor.
     * @param cameraEstimator estimator to be configured.
     * @throws LockedException if estimator is locked.
     */
    private static void configureCameraEstimator(
            final BaseSparseReconstructorConfiguration<?> configuration,
            final PinholeCameraRobustEstimator cameraEstimator) throws LockedException {
        cameraEstimator.setResultRefined(configuration.areAdditionalCamerasRefined());
        cameraEstimator.setCovarianceKept(configuration.isAdditionalCamerasCovarianceKept());
        cameraEstimator.setFastRefinementUsed(configuration.getAdditionalCamerasUseFastRefinement());
        cameraEstimator.setConfidence(configuration.getAdditionalCamerasConfidence());
        cameraEstimator.setMaxIterations(configuration.getAdditionalCamerasMaxIterations());
        cameraEstimator.setSeed(configuration.getSeed());
    }

    /**
     * Configures the suggested values of a robust camera estimator, which are common to all methods used to
     * estimate additional cameras.
     *
     * @param configuration   configuration of the re-constructor.
     * @param cameraEstimator estimator to be configured.
     * @throws LockedException if estimator is locked.
     */
    private static void configureCameraEstimatorSuggestions(
            final BaseSparseReconstructorConfiguration<?> configuration,
            final PinholeCameraRobustEstimator cameraEstimator) throws LockedException {
        cameraEstimator.setSuggestSkewnessValueEnabled(
                configuration.isAdditionalCamerasSuggestSkewnessValueEnabled());
        cameraEstimator.setSuggestedSkewnessValue(
                configuration.getAdditionalCamerasSuggestedSkewnessValue());

        cameraEstimator.setSuggestHorizontalFocalLengthEnabled(
                configuration.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
        cameraEstimator.setSuggestedHorizontalFocalLengthValue(
                configuration.getAdditionalCamerasSuggestedHorizontalFocalLengthValue());

        cameraEstimator.setSuggestVerticalFocalLengthEnabled(
                configuration.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
        cameraEstimator.setSuggestedVerticalFocalLengthValue(
                configuration.getAdditionalCamerasSuggestedVerticalFocalLengthValue());

        cameraEstimator.setSuggestAspectRatioEnabled(
                configuration.isAdditionalCamerasSuggestAspectRatioEnabled());
        cameraEstimator.setSuggestedAspectRatioValue(
                configuration.getAdditionalCamerasSuggestedAspectRatioValue());

        cameraEstimator.setSuggestPrincipalPointEnabled(
                configuration.isAdditionalCamerasSuggestPrincipalPointEnabled());
        cameraEstimator.setSuggestedPrincipalPointValue(
                configuration.getAdditionalCamerasSuggestedPrincipalPointValue());
    }

    /**
     * Indicates whether all the elements of a camera matrix are finite.
     *
     * @param camera camera to be checked.
     * @return true if all elements are finite, false otherwise.
     */
    private static boolean isFinite(final PinholeCamera camera) {
        final var internalMatrix = camera.getInternalMatrix();
        return Arrays.stream(internalMatrix.getBuffer()).allMatch(Double::isFinite);
    }

    /**
     * An estimated additional camera.
     *
     * @param camera     estimated camera.
     * @param covariance covariance of the camera, or null if not available.
     */
    record Result(PinholeCamera camera, Matrix covariance) {
    }
}
