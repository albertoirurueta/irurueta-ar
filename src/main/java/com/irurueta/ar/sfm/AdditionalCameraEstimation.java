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

import java.util.Arrays;
import java.util.List;

/**
 * Estimates the camera of an additional view from its correspondences with already reconstructed points, using the
 * EPnP, UPnP or DLT method set in the configuration of the sparse re-constructors.
 * Methods do not write any field of the re-constructors nor notify any listener. Instead, they return their result,
 * or null when it cannot be estimated.
 */
final class AdditionalCameraEstimation {
    /**
     * Constructor.
     */
    private AdditionalCameraEstimation() {
    }

    /**
     * Estimates a camera with a robust estimator of the method set in the configuration: EPnP when enabled, otherwise
     * UPnP when enabled, and otherwise DLT.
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

            return new Result(camera, cameraEstimator.getCovariance());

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
