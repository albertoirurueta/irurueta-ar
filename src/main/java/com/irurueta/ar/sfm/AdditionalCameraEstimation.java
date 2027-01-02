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
import com.irurueta.sorting.Sorter;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.List;
import java.util.Set;
import java.util.stream.IntStream;

/**
 * Estimates the camera of an additional view from its correspondences with already reconstructed points, using the
 * EPnP, UPnP or DLT method set in the configuration of the sparse re-constructors.
 * When enabled in the configuration, cameras are then refined to fit all the samples that agree with them.
 * Methods do not write any field of the re-constructors nor notify any listener. Instead, they return an outcome
 * holding their result, or the reason why it cannot be estimated.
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
     * <p>
     * When the refinement of additional cameras is enabled in the configuration, the camera is also fitted to all the
     * samples that agree with it, which are selected again with each fitted camera. EPnP with no suggested value only
     * fits the pose, keeping the given intrinsic parameters. UPnP, DLT and EPnP with suggested values fit the pose and
     * the 5 intrinsic parameters, with the suggested values acting as in the robust estimators.
     * <p>
     * The covariance, only computed when the configuration keeps the covariance of additional cameras, describes the
     * returned camera, whether it has been refined or not. The noise of the samples that agree with the camera is
     * propagated to it, taking the points as exact. It has the layout described in {@link BundleAdjusterResult}:
     * 3 rotation increments and the 3 coordinates of the camera centre (6 x 6) for EPnP with no suggested value, and
     * those followed by the 5 intrinsic parameters (11 x 11) otherwise. It is null when it cannot be computed. Without
     * refinement the camera is not the one that best fits the samples, and the covariance can understate its error.
     * <p>
     * The 6 x 6 covariance of EPnP with no suggested value takes the given intrinsic parameters as exact. When they
     * have been estimated for this view from the fundamental matrix (with the DAQ or DIAC method), their uncertainty is
     * not included.
     *
     * @param configuration       configuration of the re-constructor.
     * @param points3D            reconstructed 3D points.
     * @param points2D            points of the view matching the 3D points, in the same order.
     * @param sampleCovariances   covariance of each point of the view, in the same order. Elements can be null. They
     *                            are only used when all the samples that agree with the camera have one.
     * @param qualityScores       quality score of each correspondence, only required by PROSAC and PROMedS.
     * @param intrinsicParameters intrinsic parameters of the camera, only used and required by EPnP.
     * @return outcome holding the result, or failing if the camera cannot be estimated. The cause of the failure is null
     * when intrinsic parameters are missing or the estimated camera is not finite.
     */
    static StepOutcome<Result> estimate(final BaseSparseReconstructorConfiguration<?> configuration,
                                        final List<Point3D> points3D, final List<Point2D> points2D,
                                        final List<Matrix> sampleCovariances, final double[] qualityScores,
                                        final PinholeCameraIntrinsicParameters intrinsicParameters) {
        try {
            final PinholeCameraRobustEstimator cameraEstimator;
            if (configuration.getUseEPnPForAdditionalCamerasEstimation()) {
                if (intrinsicParameters == null) {
                    return failure(null);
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
                return failure(null);
            }

            final var suggested = SuggestedIntrinsics.of(configuration);
            final var poseOnly = configuration.getUseEPnPForAdditionalCamerasEstimation() && suggested.isEmpty();
            final var result = configuration.areAdditionalCamerasRefined()
                    ? refine(configuration, camera, points3D, points2D, poseOnly, suggested) : camera;

            return StepOutcome.success(measure(configuration, result,
                    configuration.isAdditionalCamerasCovarianceKept()
                            ? covariance(configuration, result, points3D, points2D, sampleCovariances, poseOnly,
                            suggested)
                            : null,
                    points3D, points2D));

        } catch (final LockedException | NotReadyException | RobustEstimatorException | RuntimeException e) {
            // camera estimation failed
            return failure(e);
        }
    }

    /**
     * Estimates additional camera intrinsics using DIAC (Dual Image of Absolute Conic) method.
     *
     * @param configuration              configuration of the re-constructor.
     * @param estimatedFundamentalMatrix fundamental matrix relating the previous and the additional view.
     * @return outcome holding the additional camera intrinsics, or failing with the exception raised by the estimation.
     */
    static StepOutcome<PinholeCameraIntrinsicParameters> estimateIntrinsicsDIAC(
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
            return StepOutcome.success(diac.getIntrinsicParameters());

        } catch (final LockedException | InvalidPinholeCameraIntrinsicParametersException | NotReadyException
                | KruppaDualImageOfAbsoluteConicEstimatorException | RuntimeException e) {
            return failure(e);
        }
    }

    /**
     * Estimates additional cameras intrinsics using DAQ (Dual Absolute Quadric) method.
     * The fundamental matrix is normalized.
     *
     * @param configuration              configuration of the re-constructor.
     * @param estimatedFundamentalMatrix fundamental matrix relating the previous and the additional view.
     * @return outcome holding the additional camera intrinsics, or failing with the exception raised by the estimation.
     */
    static StepOutcome<PinholeCameraIntrinsicParameters> estimateIntrinsicsDAQ(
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
            return StepOutcome.success(camera.getIntrinsicParameters());

        } catch (final NotReadyException | LockedException | CameraException | NotAvailableException
                | InitialCamerasEstimationFailedException | RuntimeException e) {
            return failure(e);
        }
    }

    /**
     * Creates the outcome of a failed estimation of an additional camera or of its intrinsic parameters.
     *
     * @param cause exception that made the estimation fail. Can be null.
     * @param <T>   type of the result of the estimation.
     * @return the outcome.
     */
    private static <T> StepOutcome<T> failure(final Exception cause) {
        return StepOutcome.failure(ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED, cause);
    }

    /**
     * Refines a camera so that it fits the samples that agree with it. Samples are selected again with each adjusted
     * camera, until the selection does not change.
     *
     * @param configuration configuration of the re-constructor.
     * @param camera        camera of the robust estimator.
     * @param points3D      reconstructed 3D points.
     * @param points2D      points of the view matching the 3D points, in the same order.
     * @param poseOnly      true to keep the intrinsic parameters, false to fit them along with the pose.
     * @param suggested     values suggested for the intrinsic parameters, only used when they are fitted.
     * @return the last camera that improved the previous one, which is the given camera if none did.
     */
    private static PinholeCamera refine(
            final BaseSparseReconstructorConfiguration<?> configuration, final PinholeCamera camera,
            final List<Point3D> points3D, final List<Point2D> points2D, final boolean poseOnly,
            final SuggestedIntrinsics suggested) {
        var result = camera;
        var previousSelection = new BitSet();
        for (var round = 0; round < MAX_REFINEMENT_ROUNDS; round++) {
            final var selection = selectSamples(configuration, result, points3D, points2D);
            if (selection.equals(previousSelection) || selection.cardinality() < MIN_REFINEMENT_SAMPLES) {
                break;
            }
            previousSelection = selection;

            final var adjusted = poseOnly
                    ? adjustPose(result, selection, points3D, points2D)
                    : adjustPoseAndIntrinsics(result, selection, points3D, points2D, suggested);
            if (adjusted == null) {
                break;
            }
            result = adjusted;
        }
        return result;
    }

    /**
     * Adjusts the pose and the intrinsic parameters of a camera to the selected samples.
     *
     * @param camera    camera to be adjusted, which is not modified.
     * @param selection positions of the samples to be used.
     * @param points3D  reconstructed 3D points.
     * @param points2D  points of the view matching the 3D points, in the same order.
     * @param suggested values suggested for the intrinsic parameters.
     * @return the adjusted camera, or null if it does not lower the cost of the given one.
     */
    private static PinholeCamera adjustPoseAndIntrinsics(
            final PinholeCamera camera, final BitSet selection, final List<Point3D> points3D,
            final List<Point2D> points2D, final SuggestedIntrinsics suggested) {
        final var points = select(points3D, selection);
        final var samples = select(points2D, selection);
        final var adjusted = CameraRefinement.fit(camera, points, samples, suggested);
        // a NaN cost is not an improvement
        return adjusted != null && CameraRefinement.cost(adjusted, points, samples, suggested)
                < CameraRefinement.cost(camera, points, samples, suggested) ? adjusted : null;
    }

    /**
     * Computes the covariance of a camera from the samples that agree with it.
     *
     * @param configuration     configuration of the re-constructor.
     * @param camera            camera whose covariance is computed.
     * @param points3D          reconstructed 3D points.
     * @param points2D          points of the view matching the 3D points, in the same order.
     * @param sampleCovariances covariances of the points of the view, in the same order.
     * @param poseOnly          true if intrinsic parameters are not estimated, false if all of them are.
     * @param suggested         values suggested for the intrinsic parameters.
     * @return covariance of the camera, or null if it cannot be computed.
     */
    private static Matrix covariance(
            final BaseSparseReconstructorConfiguration<?> configuration, final PinholeCamera camera,
            final List<Point3D> points3D, final List<Point2D> points2D, final List<Matrix> sampleCovariances,
            final boolean poseOnly, final SuggestedIntrinsics suggested) {
        final var selection = selectSamples(configuration, camera, points3D, points2D);
        final var intrinsics = poseOnly
                ? CameraCovarianceEstimation.Intrinsics.FIXED : CameraCovarianceEstimation.Intrinsics.ALL;
        final var model = new CameraCovarianceEstimation.Model(
                CameraCovarianceEstimation.Pose.FREE, null, intrinsics, suggested);

        return CameraCovarianceEstimation.estimate(createCamera(REFINED_VIEW_ID, camera), model,
                select(points3D, selection), select(points2D, selection), select(sampleCovariances, selection));
    }

    /**
     * Gets the selected elements of a list.
     *
     * @param values    list, whose elements can be null.
     * @param selection positions of the selected elements.
     * @param <T>       type of the elements.
     * @return selected elements, in the same order.
     */
    private static <T> List<T> select(final List<T> values, final BitSet selection) {
        final var result = new ArrayList<T>(selection.cardinality());
        selection.stream().forEach(i -> result.add(values.get(i)));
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
        final var errors = reprojectionErrors(camera, points3D, points2D);
        final var sortedErrors = errors.clone();
        Arrays.sort(sortedErrors);
        final var limit = Math.max(configuration.getAdditionalCamerasThreshold(),
                MEDIAN_ERROR_FACTOR * sortedErrors[sortedErrors.length / 2]);

        final var result = new BitSet(errors.length);
        IntStream.range(0, errors.length).filter(i -> errors[i] <= limit).forEach(result::set);
        return result;
    }

    /**
     * Computes the reprojection error of each sample.
     *
     * @param camera   camera used to project the points.
     * @param points3D reconstructed 3D points.
     * @param points2D points of the view matching the 3D points, in the same order.
     * @return distance, in pixels, between each projected point and its sample, in the same order.
     */
    private static double[] reprojectionErrors(
            final PinholeCamera camera, final List<Point3D> points3D, final List<Point2D> points2D) {
        return IntStream.range(0, points3D.size())
                .mapToDouble(i -> camera.project(points3D.get(i)).distanceTo(points2D.get(i)))
                .toArray();
    }

    /**
     * Measures how well the samples agree with an estimated camera. Inliers are the samples whose reprojection error is
     * finite and at most the threshold of additional cameras.
     *
     * @param configuration configuration of the re-constructor.
     * @param camera        final camera of the view.
     * @param covariance    covariance of the camera, or null if not available.
     * @param points3D      reconstructed 3D points.
     * @param points2D      points of the view matching the 3D points, in the same order.
     * @return the result of the estimation.
     */
    private static Result measure(
            final BaseSparseReconstructorConfiguration<?> configuration, final PinholeCamera camera,
            final Matrix covariance, final List<Point3D> points3D, final List<Point2D> points2D) {
        final var threshold = configuration.getAdditionalCamerasThreshold();
        final var inlierErrors = Arrays.stream(reprojectionErrors(camera, points3D, points2D))
                .filter(error -> Double.isFinite(error) && error <= threshold)
                .toArray();
        final var inliers = inlierErrors.length;
        final var median = inliers > 0 ? Sorter.<Double>create().median(inlierErrors) : Double.NaN;

        return new Result(camera, covariance, inliers, median);
    }

    /**
     * Adjusts the pose of a camera to the selected samples, keeping its intrinsic parameters and the 3D points.
     *
     * @param camera    camera to be adjusted, which is not modified.
     * @param selection positions of the samples to be used.
     * @param points3D  reconstructed 3D points.
     * @param points2D  points of the view matching the 3D points, in the same order.
     * @return the adjusted camera, or null if the adjustment fails or does not lower the error of the given one.
     */
    private static PinholeCamera adjustPose(
            final PinholeCamera camera, final BitSet selection, final List<Point3D> points3D,
            final List<Point2D> points2D) {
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
                .setCovariancesKept(false);

        try {
            final var adjustment = new InMemoryBundleAdjuster(adjusterConfiguration)
                    .adjust(new InMemoryBundleAdjusterInput(cameras, points, samples));
            final var adjusted = adjustment.getCameras().getFirst().getCamera();
            // a NaN error is not an improvement
            return adjustment.getFinalError() < adjustment.getInitialError() && isFinite(adjusted) ? adjusted : null;

        } catch (final LockedException | ReconstructionException | RuntimeException e) {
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
        // the covariance is computed here for the returned camera. Keeping it in the estimator would also make it
        // refine the camera when refinement is disabled
        cameraEstimator.setCovarianceKept(false);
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
     * @param camera                  estimated camera.
     * @param covariance              covariance of the camera, or null if not available.
     * @param inliers                 number of samples whose reprojection error with the camera is at most the
     *                                threshold of additional cameras.
     * @param medianReprojectionError median reprojection error of the inliers, in pixels, or {@code NaN} when there are
     *                                no inliers.
     */
    record Result(PinholeCamera camera, Matrix covariance, int inliers, double medianReprojectionError) {

        /**
         * Computes the quality score of the camera: the ratio of inliers divided by one plus their median reprojection
         * error.
         *
         * @param samples number of samples used to estimate the camera, which is at least the number of inliers.
         * @return a value from 0 to 1, the higher the better. It is 0 when there are no inliers.
         */
        double qualityScore(final int samples) {
            return inliers > 0 ? (double) inliers / samples / (1.0 + medianReprojectionError) : 0.0;
        }
    }
}
