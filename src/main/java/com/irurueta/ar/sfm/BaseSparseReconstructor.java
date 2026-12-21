/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

/**
 * Base class in charge of estimating cameras and 3D reconstructed points from sparse
 * image point correspondences for multiple views.
 *
 * @param <C> type of configuration.
 * @param <R> type of re-constructor.
 * @param <L> type of listener.
 */
public abstract class BaseSparseReconstructor<C extends BaseSparseReconstructorConfiguration<C>,
        R extends BaseSparseReconstructor<C, R, L>, L extends BaseSparseReconstructorListener<R>>
        extends CommonReconstructor<C, L> {
    /**
     * Minimum required number of views.
     */
    public static final int MIN_NUMBER_OF_VIEWS = 2;

    /**
     * Default scale.
     */
    protected static final double DEFAULT_SCALE = 1.0;

    /**
     * Current estimated camera in a metric stratum (i.e. up to scale).
     */
    protected EstimatedCamera currentMetricEstimatedCamera;

    /**
     * Previous estimated camera in a metric stratum (i.e. up to scale).
     */
    protected EstimatedCamera previousMetricEstimatedCamera;

    /**
     * Reconstructed 3D points which still remain active to match next view in a metric stratum (i.e. up
     * to scale).
     */
    protected List<ReconstructedPoint3D> activeMetricReconstructedPoints;

    /**
     * Current estimated scale. This will typically converge to a constant value as more views are
     * processed.
     * The smaller the variance of estimated scale, the more accurate the scale will be.
     */
    protected double currentScale = DEFAULT_SCALE;

    /**
     * Current estimated camera in euclidean stratum (i.e. with actual scale).
     */
    protected EstimatedCamera currentEuclideanEstimatedCamera;

    /**
     * Previous estimated camera in Euclidean stratum (i.e. with actual scale).
     */
    protected EstimatedCamera previousEuclideanEstimatedCamera;

    /**
     * Reconstructed 3D points which still remain active to match next view in Euclidean stratum (i.e.
     * with actual scale).
     */
    protected List<ReconstructedPoint3D> activeEuclideanReconstructedPoints;

    /**
     * Current estimated fundamental matrix.
     */
    private EstimatedFundamentalMatrix currentEstimatedFundamentalMatrix;

    /**
     * All samples (tracked and non-tracked) on previous view.
     */
    private List<Sample2D> allPreviousViewSamples;

    /**
     * Tracked samples on previous view.
     */
    private List<Sample2D> previousViewTrackedSamples;

    /**
     * Tracked samples on last processed view (i.e. current view).
     */
    private List<Sample2D> currentViewTrackedSamples;

    /**
     * New samples on las processed view (i.e. current view).
     */
    private List<Sample2D> currentViewNewlySpawnedSamples;

    /**
     * Active matches between current and previous views.
     */
    private final List<MatchedSamples> matches = new ArrayList<>();

    /**
     * ID of previous view.
     */
    private int previousViewId;

    /**
     * ID of current view.
     */
    private int currentViewId;

    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not provided.
     */
    protected BaseSparseReconstructor(final C configuration, final L listener) {
        super(configuration, listener);
    }

    /**
     * Gets estimated fundamental matrix for current view.
     * This fundamental matrix relates current view with the previously processed one.
     *
     * @return current estimated fundamental matrix.
     */
    public EstimatedFundamentalMatrix getCurrentEstimatedFundamentalMatrix() {
        return currentEstimatedFundamentalMatrix;
    }

    /**
     * Gets estimated metric camera for current view (i.e. up to scale).
     *
     * @return current estimated metric camera.
     */
    public EstimatedCamera getCurrentMetricEstimatedCamera() {
        return currentMetricEstimatedCamera;
    }

    /**
     * Gets estimated camera for previous view (i.e. up to scale).
     *
     * @return previous estimated metric camera.
     */
    public EstimatedCamera getPreviousMetricEstimatedCamera() {
        return previousMetricEstimatedCamera;
    }

    /**
     * Gets estimated euclidean camera for current view (i.e. with actual scale).
     *
     * @return current estimated euclidean camera.
     */
    public EstimatedCamera getCurrentEuclideanEstimatedCamera() {
        return currentEuclideanEstimatedCamera;
    }

    /**
     * Gets estimated Euclidean camera for previous view (i.e. with actual scale).
     *
     * @return previous estimated euclidean camera.
     */
    public EstimatedCamera getPreviousEuclideanEstimatedCamera() {
        return previousEuclideanEstimatedCamera;
    }

    /**
     * Gets metric reconstructed 3D points (i.e. up to scale) which still remain active to match next view.
     *
     * @return active metric reconstructed 3D points.
     */
    public List<ReconstructedPoint3D> getActiveMetricReconstructedPoints() {
        return activeMetricReconstructedPoints;
    }

    /**
     * Gets Euclidean reconstructed 3D points (i.e. with actual scale) which still remain active to match
     * next view.
     *
     * @return active euclidean reconstructed 3D points.
     */
    public List<ReconstructedPoint3D> getActiveEuclideanReconstructedPoints() {
        return activeEuclideanReconstructedPoints;
    }

    /**
     * Gets current estimated scale. This will typically converge to a constant value as more views are
     * processed.
     * The smaller the variance of estimated scale, the more accurate the scale will be.
     *
     * @return current estimated scale.
     */
    public double getCurrentScale() {
        return currentScale;
    }

    /**
     * Gets tracked samples on previous view.
     *
     * @return tracked samples on previous view.
     */
    public List<Sample2D> getPreviousViewTrackedSamples() {
        return previousViewTrackedSamples;
    }

    /**
     * Gets tracked samples (from previous view) on current view.
     *
     * @return tracked samples on current view
     */
    public List<Sample2D> getCurrentViewTrackedSamples() {
        return currentViewTrackedSamples;
    }

    /**
     * Gets new samples (not tracked) on current view.
     *
     * @return new samples on current view.
     */
    public List<Sample2D> getCurrentViewNewlySpawnedSamples() {
        return currentViewNewlySpawnedSamples;
    }

    /**
     * Process one view of all the available data during the reconstruction.
     * This method can be called multiple times instead of {@link #start()} to build the
     * reconstruction step by step, one view at a time.
     * This method is useful when data is gathered on real time from a camera and the
     * number of views is unknown.
     *
     * @return true if more views can be processed, false when reconstruction has finished.
     */
    public boolean processOneView() {
        if (getViewCount() == 0) {
            if (running) {
                // already started
                return true;
            }

            reset();
            running = true;

            //noinspection unchecked
            listener.onStart((R) this);
        }

        //noinspection unchecked
        if (!listener.hasMoreViewsAvailable((R) this)) {
            //noinspection unchecked
            listener.onFinish((R) this);
            running = false;
            setFinished(true);
            return false;
        }

        previousViewTrackedSamples = new ArrayList<>();
        currentViewTrackedSamples = new ArrayList<>();
        currentViewNewlySpawnedSamples = new ArrayList<>();
        //noinspection unchecked
        listener.onRequestSamples((R) this, previousViewId, getViewCount(), previousViewTrackedSamples,
                currentViewTrackedSamples, currentViewNewlySpawnedSamples);

        boolean processed;
        if (isFirstView()) {
            currentEstimatedFundamentalMatrix = null;
            // for first view we simply keep samples (if enough are provided)
            processed = processFirstView();
        } else {

            if (isSecondView()) {
                // for second view, check that we have enough samples
                processed = processSecondView();
            } else {
                processed = processAdditionalView();
            }
        }

        if (processed) {
            addProcessedViews(1);
        }

        if (isCancelled()) {
            //noinspection unchecked
            listener.onCancel((R) this);
        }

        return !isFinished();
    }

    /**
     * Indicates whether current view is the first view.
     *
     * @return true if current view is the first view, false otherwise.
     */
    public boolean isFirstView() {
        return getViewCount() == 0 && (previousViewTrackedSamples == null || previousViewTrackedSamples.isEmpty());
    }

    /**
     * Indicates whether current view is the second view.
     *
     * @return true if current view is the second view, false otherwise.
     */
    public boolean isSecondView() {
        return !isFirstView() && currentEstimatedFundamentalMatrix == null;
    }

    /**
     * Indicates whether current view is an additional view.
     *
     * @return true if current view is an additional view, false otherwise.
     */
    public boolean isAdditionalView() {
        return !isFirstView() && !isSecondView();
    }

    /**
     * Starts reconstruction of all available data to reconstruct the whole scene.
     * If reconstruction has already started and is running, calling this method has
     * no effect.
     * This method is useful when all data is available before starting the reconstruction.
     */
    public void start() {
        while (processOneView()) {
            if (isCancelled()) {
                break;
            }
        }
    }

    /**
     * Resets this instance so that a reconstruction can be started from the beginning without cancelling
     * current one.
     */
    public void reset() {
        if (previousViewTrackedSamples != null) {
            previousViewTrackedSamples.clear();
        }
        if (currentViewTrackedSamples != null) {
            currentViewTrackedSamples.clear();
        }
        if (currentViewNewlySpawnedSamples != null) {
            currentViewNewlySpawnedSamples.clear();
        }
        matches.clear();

        resetState();

        currentEstimatedFundamentalMatrix = null;
        currentMetricEstimatedCamera = previousMetricEstimatedCamera = null;
        activeMetricReconstructedPoints = null;
        currentScale = DEFAULT_SCALE;
        currentEuclideanEstimatedCamera = previousEuclideanEstimatedCamera = null;
        activeEuclideanReconstructedPoints = null;

        previousViewId = 0;
        currentViewId = 0;

    }

    /**
     * Called when processing one frame is successfully finished. This can be done to estimate scale on
     * those implementations where scale can be measured or is already known.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed, false otherwise.
     * @return true if post-processing succeeded, false otherwise.
     */
    protected abstract boolean postProcessOne(boolean isInitialPairOfViews);

    /**
     * Processes data for first view.
     *
     * @return true if view was successfully processed, false otherwise.
     */
    private boolean processFirstView() {
        if (FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewTrackedSamples)) {
            //noinspection unchecked
            listener.onSamplesAccepted((R) this, getViewCount(), previousViewTrackedSamples, currentViewTrackedSamples);
            if (allPreviousViewSamples == null) {
                allPreviousViewSamples = new ArrayList<>();
            } else {
                allPreviousViewSamples.clear();
            }

            allPreviousViewSamples.addAll(currentViewTrackedSamples);
            allPreviousViewSamples.addAll(currentViewNewlySpawnedSamples);

            previousViewTrackedSamples = currentViewTrackedSamples;
            previousViewId = getViewCount();
            return true;
        } else {
            //noinspection unchecked
            listener.onSamplesRejected((R) this, getViewCount(), previousViewTrackedSamples, currentViewTrackedSamples);
            return false;
        }
    }

    /**
     * Processes data for second view.
     *
     * @return true if view was successfully processed, false otherwise.
     */
    private boolean processSecondView() {
        if (FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewTrackedSamples)) {

            // find matches
            matches.clear();

            // matching is up to listener implementation
            //noinspection unchecked
            listener.onRequestMatches((R) this, allPreviousViewSamples, previousViewTrackedSamples,
                    currentViewTrackedSamples, previousViewId, getViewCount(), matches);

            if (FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {
                // if enough matches are retrieved, attempt to compute
                // fundamental matrix
                if ((configuration.isGeneralSceneAllowed()
                        && estimateFundamentalMatrix(matches, previousViewId, getViewCount(), true))
                        || (configuration.isPlanarSceneAllowed()
                        && estimatePlanarFundamentalMatrix(matches, previousViewId, getViewCount(), true))) {
                    // fundamental matrix could be estimated
                    //noinspection unchecked
                    listener.onSamplesAccepted((R) this, getViewCount(), previousViewTrackedSamples,
                            currentViewTrackedSamples);

                    allPreviousViewSamples.clear();
                    allPreviousViewSamples.addAll(currentViewTrackedSamples);
                    allPreviousViewSamples.addAll(currentViewNewlySpawnedSamples);

                    previousViewTrackedSamples = currentViewTrackedSamples;
                    previousViewId = currentViewId;
                    currentViewId = getViewCount();

                    //noinspection unchecked
                    listener.onFundamentalMatrixEstimated((R) this, currentEstimatedFundamentalMatrix);

                    if (estimateInitialCamerasAndPoints()) {
                        // cameras and points have been estimated
                        //noinspection unchecked
                        listener.onMetricCameraEstimated((R) this, previousViewId, currentViewId,
                                previousMetricEstimatedCamera, currentMetricEstimatedCamera);
                        //noinspection unchecked
                        listener.onMetricReconstructedPointsEstimated((R) this, matches,
                                activeMetricReconstructedPoints);

                        if (!postProcessOne(true)) {
                            // something failed
                            failed = true;
                            //noinspection unchecked
                            listener.onFail((R) this);
                            return false;
                        } else {
                            // post-processing succeeded
                            //noinspection unchecked
                            listener.onEuclideanCameraEstimated((R) this, previousViewId, currentViewId, currentScale,
                                    previousEuclideanEstimatedCamera, currentEuclideanEstimatedCamera);
                            //noinspection unchecked
                            listener.onEuclideanReconstructedPointsEstimated((R) this, currentScale,
                                    activeEuclideanReconstructedPoints);
                            return true;
                        }
                    } else {
                        // initial cameras failed
                        failed = true;
                        //noinspection unchecked
                        listener.onFail((R) this);
                        return false;
                    }
                } else {
                    // estimation of fundamental matrix failed
                    //noinspection unchecked
                    listener.onSamplesRejected((R) this, getViewCount(), previousViewTrackedSamples,
                            currentViewTrackedSamples);
                    return false;
                }
            }
        }

        //noinspection unchecked
        listener.onSamplesRejected((R) this, getViewCount(), previousViewTrackedSamples, currentViewTrackedSamples);
        return false;
    }

    /**
     * Processes data for one additional view.
     *
     * @return true if view was successfully processed, false otherwise.
     */
    private boolean processAdditionalView() {
        // find matches
        matches.clear();

        //noinspection unchecked
        listener.onRequestMatches((R) this, allPreviousViewSamples, previousViewTrackedSamples,
                currentViewTrackedSamples, currentViewId, getViewCount(), matches);

        final var points3D = new ArrayList<Point3D>();
        final var points2D = new ArrayList<Point2D>();
        final var qualityScores = setUpCameraEstimatorMatches(points3D, points2D);
        var samplesRejected = false;

        if (hasEnoughSamplesForCameraEstimation(points3D, points2D) && hasEnoughMatchesForCameraEstimation(matches)) {
            // enough matches available.
            PinholeCamera currentCamera = null;
            Matrix currentCameraCovariance = null;
            if (configuration.getUseEPnPForAdditionalCamerasEstimation()) {
                // use EPnP for additional cameras' estimation.
                // EPnP requires knowledge of camera intrinsics

                PinholeCameraIntrinsicParameters intrinsicParameters = null;
                if ((configuration.getUseDAQForAdditionalCamerasIntrinsics()
                        || configuration.getUseDIACForAdditionalCamerasIntrinsics())
                        && FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {

                    // compute fundamental matrix to estimate intrinsics
                    if ((configuration.isGeneralSceneAllowed()
                            && estimateFundamentalMatrix(matches, currentViewId, getViewCount(), false))
                            || (configuration.isPlanarSceneAllowed()
                            && estimatePlanarFundamentalMatrix(matches, currentViewId, getViewCount(),
                            false))) {
                        // fundamental matrix could be estimated
                        //noinspection unchecked
                        listener.onFundamentalMatrixEstimated((R) this, currentEstimatedFundamentalMatrix);

                        // use fundamental matrix to estimate intrinsics using DIAC or DAQ
                        if (configuration.getUseDIACForAdditionalCamerasIntrinsics()) {
                            intrinsicParameters = estimateIntrinsicsDIAC();
                        } else if (configuration.getUseDAQForAdditionalCamerasIntrinsics()) {
                            intrinsicParameters = estimateIntrinsicsDAQ();
                        }

                    } else {
                        // fundamental matrix estimation failed

                        //noinspection unchecked
                        listener.onSamplesRejected((R) this, getViewCount(), previousViewTrackedSamples,
                                currentViewTrackedSamples);
                        return false;
                    }

                } else if (configuration.getAdditionalCamerasIntrinsics() != null) {
                    // use configuration provided intrinsics
                    intrinsicParameters = configuration.getAdditionalCamerasIntrinsics();

                    if (intrinsicParameters == null) {
                        // something failed or bad configuration
                        failed = true;
                        //noinspection unchecked
                        listener.onFail((R) this);
                        return false;
                    }
                }

                try {
                    if (intrinsicParameters != null) {
                        // use EPnP for additional cameras estimation
                        final var cameraEstimator = EPnPPointCorrespondencePinholeCameraRobustEstimator.create(
                                intrinsicParameters, points3D, points2D, qualityScores,
                                configuration.getAdditionalCamerasRobustEstimationMethod());
                        cameraEstimator.setPlanarConfigurationAllowed(
                                configuration.getAdditionalCamerasAllowPlanarConfiguration());
                        cameraEstimator.setNullspaceDimension2Allowed(
                                configuration.getAdditionalCamerasAllowNullspaceDimension2());
                        cameraEstimator.setNullspaceDimension3Allowed(
                                configuration.getAdditionalCamerasAllowNullspaceDimension3());
                        cameraEstimator.setPlanarThreshold(configuration.getAdditionalCamerasPlanarThreshold());
                        configureCameraEstimator(cameraEstimator);

                        switch (configuration.getAdditionalCamerasRobustEstimationMethod()) {
                            case LMEDS:
                                ((LMedSEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                        .setStopThreshold(configuration.getAdditionalCamerasThreshold());
                                break;
                            case MSAC:
                                ((MSACEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                        .setThreshold(configuration.getAdditionalCamerasThreshold());
                                break;
                            case PROMEDS:
                                ((PROMedSEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                        .setStopThreshold(configuration.getAdditionalCamerasThreshold());
                                break;
                            case PROSAC:
                                var prosacCameraEstimator =
                                        (PROSACEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                                prosacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                                prosacCameraEstimator.setComputeAndKeepInliersEnabled(
                                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                                prosacCameraEstimator.setComputeAndKeepResidualsEnabled(
                                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
                                break;
                            case RANSAC:
                                var ransacCameraEstimator =
                                        (RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                                ransacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                                ransacCameraEstimator.setComputeAndKeepInliersEnabled(
                                        configuration.getAdditionalCamerasComputeAndKeepInliers());
                                ransacCameraEstimator.setComputeAndKeepResidualsEnabled(
                                        configuration.getAdditionalCamerasComputeAndKeepResiduals());
                                break;
                            default:
                                break;
                        }

                        configureCameraEstimatorSuggestions(cameraEstimator);

                        currentCamera = cameraEstimator.estimate();
                        currentCameraCovariance = cameraEstimator.getCovariance();

                        acceptCurrentViewSamples();
                    }

                } catch (final LockedException | NotReadyException | RobustEstimatorException | RuntimeException e) {
                    // camera estimation failed
                    samplesRejected = true;
                }

            } else if (configuration.getUseUPnPForAdditionalCamerasEstimation()) {

                try {
                    // use UPnP for additional cameras estimation
                    final var cameraEstimator = UPnPPointCorrespondencePinholeCameraRobustEstimator.create(points3D,
                            points2D, qualityScores, configuration.getAdditionalCamerasRobustEstimationMethod());
                    cameraEstimator.setPlanarConfigurationAllowed(
                            configuration.getAdditionalCamerasAllowPlanarConfiguration());
                    cameraEstimator.setNullspaceDimension2Allowed(
                            configuration.getAdditionalCamerasAllowNullspaceDimension2());
                    cameraEstimator.setPlanarThreshold(configuration.getAdditionalCamerasPlanarThreshold());
                    configureCameraEstimator(cameraEstimator);

                    switch (configuration.getAdditionalCamerasRobustEstimationMethod()) {
                        case LMEDS:
                            ((LMedSUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
                            break;
                        case MSAC:
                            ((MSACUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                    .setThreshold(configuration.getAdditionalCamerasThreshold());
                            break;
                        case PROMEDS:
                            ((PROMedSUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
                            break;
                        case PROSAC:
                            var prosacCameraEstimator =
                                    (PROSACUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                            prosacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                            prosacCameraEstimator.setComputeAndKeepInliersEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepInliers());
                            prosacCameraEstimator.setComputeAndKeepResidualsEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepResiduals());
                            break;
                        case RANSAC:
                            var ransacCameraEstimator =
                                    (RANSACUPnPPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                            ransacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                            ransacCameraEstimator.setComputeAndKeepInliersEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepInliers());
                            ransacCameraEstimator.setComputeAndKeepResidualsEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepResiduals());
                            break;
                        default:
                            break;
                    }

                    cameraEstimator.setSkewness(configuration.getAdditionalCamerasSkewness());
                    cameraEstimator.setHorizontalPrincipalPoint(
                            configuration.getAdditionalCamerasHorizontalPrincipalPoint());
                    cameraEstimator.setVerticalPrincipalPoint(
                            configuration.getAdditionalCamerasVerticalPrincipalPoint());

                    configureCameraEstimatorSuggestions(cameraEstimator);

                    currentCamera = cameraEstimator.estimate();
                    currentCameraCovariance = cameraEstimator.getCovariance();

                    acceptCurrentViewSamples();

                } catch (final LockedException | NotReadyException | RobustEstimatorException | RuntimeException e) {
                    // camera estimation failed
                    samplesRejected = true;
                }

            } else {

                try {
                    // use DLT for additional cameras estimation
                    final var cameraEstimator = DLTPointCorrespondencePinholeCameraRobustEstimator.create(points3D,
                            points2D, qualityScores, configuration.getAdditionalCamerasRobustEstimationMethod());
                    configureCameraEstimator(cameraEstimator);

                    switch (configuration.getAdditionalCamerasRobustEstimationMethod()) {
                        case LMEDS:
                            ((LMedSDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
                            break;
                        case MSAC:
                            ((MSACDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                    .setThreshold(configuration.getAdditionalCamerasThreshold());
                            break;
                        case PROMEDS:
                            ((PROMedSDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator)
                                    .setStopThreshold(configuration.getAdditionalCamerasThreshold());
                            break;
                        case PROSAC:
                            var prosacCameraEstimator =
                                    (PROSACDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                            prosacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                            prosacCameraEstimator.setComputeAndKeepInliersEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepInliers());
                            prosacCameraEstimator.setComputeAndKeepResidualsEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepResiduals());
                            break;
                        case RANSAC:
                            var ransacCameraEstimator =
                                    (RANSACDLTPointCorrespondencePinholeCameraRobustEstimator) cameraEstimator;
                            ransacCameraEstimator.setThreshold(configuration.getAdditionalCamerasThreshold());
                            ransacCameraEstimator.setComputeAndKeepInliersEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepInliers());
                            ransacCameraEstimator.setComputeAndKeepResidualsEnabled(
                                    configuration.getAdditionalCamerasComputeAndKeepResiduals());
                            break;
                        default:
                            break;
                    }

                    configureCameraEstimatorSuggestions(cameraEstimator);

                    currentCamera = cameraEstimator.estimate();
                    currentCameraCovariance = cameraEstimator.getCovariance();

                    acceptCurrentViewSamples();

                } catch (final LockedException | NotReadyException | RobustEstimatorException | RuntimeException e) {
                    // camera estimation failed
                    samplesRejected = true;
                }
            }

            if (!samplesRejected) {
                previousMetricEstimatedCamera = currentMetricEstimatedCamera;

                currentMetricEstimatedCamera = new EstimatedCamera();
                currentMetricEstimatedCamera.setCamera(currentCamera);
                currentMetricEstimatedCamera.setViewId(currentViewId);
                currentMetricEstimatedCamera.setCovariance(currentCameraCovariance);

                // notify camera estimation
                //noinspection unchecked
                listener.onMetricCameraEstimated((R) this, previousViewId, currentViewId, previousMetricEstimatedCamera,
                        currentMetricEstimatedCamera);

                // reconstruct all matches and refine existing reconstructed points
                reconstructAndRefineMatches();

                // notify reconstruction update
                //noinspection unchecked
                listener.onMetricReconstructedPointsEstimated((R) this, matches, activeMetricReconstructedPoints);

                if (!postProcessOne(false)) {
                    // something failed
                    failed = true;
                    //noinspection unchecked
                    listener.onFail((R) this);
                    return false;
                } else {
                    // post-processing succeeded
                    //noinspection unchecked
                    listener.onEuclideanCameraEstimated((R) this, previousViewId, currentViewId, currentScale,
                            previousEuclideanEstimatedCamera, currentEuclideanEstimatedCamera);
                    //noinspection unchecked
                    listener.onEuclideanReconstructedPointsEstimated((R) this, currentScale,
                            activeEuclideanReconstructedPoints);
                    return true;
                }
            }
        }

        //noinspection unchecked
        listener.onSamplesRejected((R) this, getViewCount(), previousViewTrackedSamples, currentViewTrackedSamples);
        return false;
    }

    /**
     * Configures the settings of a robust camera estimator that are common to all methods used to estimate
     * additional cameras.
     *
     * @param cameraEstimator estimator to be configured.
     * @throws LockedException if estimator is locked.
     */
    private void configureCameraEstimator(final PinholeCameraRobustEstimator cameraEstimator)
            throws LockedException {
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
     * @param cameraEstimator estimator to be configured.
     * @throws LockedException if estimator is locked.
     */
    private void configureCameraEstimatorSuggestions(final PinholeCameraRobustEstimator cameraEstimator)
            throws LockedException {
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
     * Notifies that samples of current view have been accepted and updates the samples and ids of the views to
     * be used by the next one.
     */
    private void acceptCurrentViewSamples() {
        //noinspection unchecked
        listener.onSamplesAccepted((R) this, getViewCount(), previousViewTrackedSamples,
                currentViewTrackedSamples);

        allPreviousViewSamples.clear();
        allPreviousViewSamples.addAll(currentViewTrackedSamples);
        allPreviousViewSamples.addAll(currentViewNewlySpawnedSamples);

        previousViewTrackedSamples = currentViewTrackedSamples;
        previousViewId = currentViewId;
        currentViewId = getViewCount();
    }

    /**
     * Reconstructs new 3D points or refines existing ones taking into account existing matches and estimated cameras.
     */
    private void reconstructAndRefineMatches() {
        if (matches.isEmpty()) {
            return;
        }

        try {
            RobustSinglePoint3DTriangulator robustTriangulator = null;
            SinglePoint3DTriangulator triangulator = null;
            var qualityScoresRequired = false;
            if (configuration.getAdditionalCamerasRobustEstimationMethod() != null) {
                robustTriangulator = RobustSinglePoint3DTriangulator.create(
                        configuration.getAdditionalCamerasRobustEstimationMethod());
                robustTriangulator.setConfidence(configuration.getPointTriangulatorConfidence());
                robustTriangulator.setMaxIterations(configuration.getPointTriangulatorMaxIterations());
                robustTriangulator.setSeed(configuration.getSeed());

                var threshold = configuration.getPointTriangulatorThreshold();
                switch (configuration.getAdditionalCamerasRobustEstimationMethod()) {
                    case LMEDS:
                        ((LMedSRobustSinglePoint3DTriangulator) robustTriangulator).setStopThreshold(threshold);
                        break;
                    case MSAC:
                        ((MSACRobustSinglePoint3DTriangulator) robustTriangulator).setThreshold(threshold);
                        break;
                    case PROMEDS:
                        ((PROMedSRobustSinglePoint3DTriangulator) robustTriangulator).setStopThreshold(threshold);
                        qualityScoresRequired = true;
                        break;
                    case PROSAC:
                        ((PROSACRobustSinglePoint3DTriangulator) robustTriangulator).setThreshold(threshold);
                        qualityScoresRequired = true;
                        break;
                    case RANSAC:
                        ((RANSACRobustSinglePoint3DTriangulator) robustTriangulator).setThreshold(threshold);
                        break;
                    default:
                        break;
                }

            } else {
                if (configuration.isHomogeneousPointTriangulatorUsed()) {
                    triangulator = SinglePoint3DTriangulator.create(
                            Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);
                } else {
                    triangulator = SinglePoint3DTriangulator.create(
                            Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);
                }
            }

            activeMetricReconstructedPoints = new ArrayList<>();
            ReconstructedPoint3D reconstructedPoint;
            var matchPos = 0;
            for (final var match : matches) {
                final var samples = match.getSamples();
                final var estimatedCameras = match.getCameras();

                // estimated cameras does not yet contain last estimated camera
                if (samples.length != estimatedCameras.length + 1) {
                    continue;
                }

                final var points = new ArrayList<Point2D>();
                final var cameras = new ArrayList<PinholeCamera>();
                final var validSamples = new BitSet(samples.length);
                PinholeCamera camera = null;
                Point2D point2D;
                var numValid = 0;
                final var samplesLength = samples.length;
                final var samplesLengthMinusOne = samplesLength - 1;
                boolean isLast;
                for (var i = 0; i < samples.length; i++) {
                    isLast = (i == samplesLengthMinusOne);
                    point2D = samples[i].getPoint();

                    if (!isLast) {
                        camera = estimatedCameras[i].getCamera();
                    }

                    if (point2D == null || (camera == null && !isLast)) {
                        validSamples.clear(i);
                    } else {
                        validSamples.set(i);

                        points.add(point2D);
                        if (!isLast) {
                            cameras.add(camera);
                        }

                        numValid++;
                    }
                }

                // also add current camera which is not yet available on estimated cameras array
                cameras.add(currentMetricEstimatedCamera.getCamera());

                if (points.size() < SinglePoint3DTriangulator.MIN_REQUIRED_VIEWS || points.size() != cameras.size()) {
                    // point cannot be triangulated
                    continue;
                }

                Point3D point3D;
                if (robustTriangulator != null) {
                    robustTriangulator.setPointsAndCameras(points, cameras);
                    if (qualityScoresRequired) {
                        // copy quality scores
                        final var qualityScores = new double[numValid];
                        var j = 0;
                        for (var i = 0; i < samples.length; i++) {
                            if (validSamples.get(i)) {
                                qualityScores[j] = samples[i].getQualityScore();
                                j++;
                            }
                        }
                        robustTriangulator.setQualityScores(qualityScores);
                    }

                    point3D = robustTriangulator.triangulate();

                } else if (triangulator != null) {
                    triangulator.setPointsAndCameras(points, cameras);
                    point3D = triangulator.triangulate();

                } else {
                    continue;
                }

                // save triangulated point
                reconstructedPoint = new ReconstructedPoint3D();
                reconstructedPoint.setPoint(point3D);
                reconstructedPoint.setInlier(true);
                reconstructedPoint.setId(String.valueOf(matchPos));
                match.setReconstructedPoint(reconstructedPoint);

                activeMetricReconstructedPoints.add(reconstructedPoint);

                matchPos++;
            }
        } catch (final LockedException | NotReadyException | RobustEstimatorException | Point3DTriangulationException
                | RuntimeException e) {
            // something failed
            failed = true;
            //noinspection all
            listener.onFail((R) this);
        }
    }

    /**
     * Setups current matched 3D/2D points to estimate a pinhole camera.
     *
     * @param points3D 3D matched points.
     * @param points2D 2D matched points.
     * @return quality scores for matched points.
     */
    private double[] setUpCameraEstimatorMatches(final List<Point3D> points3D, final List<Point2D> points2D) {
        if (matches.isEmpty()) {
            return null;
        }

        points3D.clear();
        points2D.clear();

        final var qualityScoresRequired =
                configuration.getAdditionalCamerasRobustEstimationMethod() == RobustEstimatorMethod.PROSAC
                        || configuration.getAdditionalCamerasRobustEstimationMethod() == RobustEstimatorMethod.PROMEDS;

        int[] positions = null;
        if (qualityScoresRequired) {
            positions = new int[matches.size()];
        }

        var numMatches = 0;
        var i = 0;
        for (final var match : matches) {
            final var samples = match.getSamples();
            final var viewIds = match.getViewIds();
            final var pos = FundamentalMatrixEstimation.getPositionForViewId(viewIds, getViewCount());
            if (pos < 0) {
                continue;
            }
            if (positions != null) {
                positions[i] = pos;
            }

            final var sample = samples[pos];
            final var reconstructedPoint3D = match.getReconstructedPoint();

            if (sample == null || sample.getPoint() == null || reconstructedPoint3D == null
                    || reconstructedPoint3D.getPoint() == null) {
                if (positions != null) {
                    positions[i] = -1;
                }
            } else {
                points2D.add(sample.getPoint());
                points3D.add(reconstructedPoint3D.getPoint());
                numMatches++;
            }

            i++;
        }

        // pick quality scores
        double[] qualityScores = null;
        if (qualityScoresRequired && numMatches > 0) {
            qualityScores = new double[numMatches];
            var j = 0;
            for (i = 0; i < positions.length; i++) {
                if (positions[i] < 0) {
                    continue;
                }

                qualityScores[j] = matches.get(i).getQualityScore();
                j++;
            }
        }

        return qualityScores;
    }

    /**
     * Estimates additional camera intrinsics using DIAC (Dual Image of Absolute Conic) method.
     *
     * @return additional camera intrinsics or null if something fails.
     */
    private PinholeCameraIntrinsicParameters estimateIntrinsicsDIAC() {
        final var fundamentalMatrix = currentEstimatedFundamentalMatrix.getFundamentalMatrix();

        try {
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
     *
     * @return additional camera intrinsics or null if something fails.
     */
    private PinholeCameraIntrinsicParameters estimateIntrinsicsDAQ() {
        try {
            final var fundamentalMatrix = currentEstimatedFundamentalMatrix.getFundamentalMatrix();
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
     * Indicates whether there are enough matched points to estimate an additional camera.
     *
     * @param points3D 3D matched points to check.
     * @param points2D 2D matched points to check.
     * @return true if there are enough matched points, false otherwise.
     */
    private boolean hasEnoughSamplesForCameraEstimation(final List<Point3D> points3D, final List<Point2D> points2D) {
        return points3D != null && points2D != null && points3D.size() == points2D.size()
                && hasEnoughSamplesOrMatchesForCameraEstimation(points3D.size());
    }

    /**
     * Indicates whether there are enough newMatches to estimate an additional camera.
     *
     * @param newMatches newMatches to check.
     * @return true if there are enough newMatches, false otherwise.
     */
    private boolean hasEnoughMatchesForCameraEstimation(final List<MatchedSamples> newMatches) {
        return hasEnoughSamplesOrMatchesForCameraEstimation(newMatches != null ? newMatches.size() : 0);
    }

    /**
     * Indicates whether there are enough matches or samples to estimate an additional
     * camera.
     *
     * @param count number of matches or samples.
     * @return true if there are enough matches or samples, false otherwise.
     */
    private boolean hasEnoughSamplesOrMatchesForCameraEstimation(final int count) {
        if (configuration.getUseDAQForAdditionalCamerasIntrinsics()
                || configuration.getUseDIACForAdditionalCamerasIntrinsics()) {
            // when DAQ or DIAC is required for additional cameras, fundamental matrix
            // also needs to be computed, which requires 7 or 8 matches.
            return FundamentalMatrixEstimation.hasEnoughSamplesOrMatches(configuration, count);
        } else {
            // EPnP, UPnP or DLT is used for additional cameras estimation without fundamental
            // matrix. Only 6 matches are required
            return count >= PointCorrespondencePinholeCameraRobustEstimator.MIN_NUMBER_OF_POINT_CORRESPONDENCES;
        }
    }

    /**
     * Estimates fundamental matrix for provided newMatches, when 3D points lay in a general
     * non-degenerate 3D configuration.
     *
     * @param newMatches              pairs of newMatches to find fundamental matrix.
     * @param viewId1              id of first view being related by estimated fundamental matrix.
     * @param viewId2              id of second view being related by estimated fundamental matrix.
     * @param isInitialPairOfViews true if fundamental matrix needs to be estimated for the initial
     *                             pair of views, false otherwise.
     * @return true if estimation succeeded, false otherwise.
     */
    private boolean estimateFundamentalMatrix(
            final List<MatchedSamples> newMatches, final int viewId1, final int viewId2,
            final boolean isInitialPairOfViews) {
        final var input = collectMatches(newMatches, viewId1, viewId2, isInitialPairOfViews);
        if (input == null) {
            return false;
        }

        final var estimated = FundamentalMatrixEstimation.estimateGeneral(configuration, input, viewId1, viewId2);
        if (estimated == null) {
            return false;
        }

        currentEstimatedFundamentalMatrix = estimated;
        return true;
    }

    /**
     * Estimates fundamental matrix for provided newMatches, when 3D points lay in a planar 3D scene.
     *
     * @param newMatches              pairs of newMatches to find fundamental matrix.
     * @param viewId1              id of first view being related by estimated fundamental matrix.
     * @param viewId2              id of second view being related by estimated fundamental matrix.
     * @param isInitialPairOfViews true if fundamental matrix needs to be estimated for the initial
     *                             pair of views, false otherwise.
     * @return true if estimation succeeded, false otherwise.
     */
    private boolean estimatePlanarFundamentalMatrix(
            final List<MatchedSamples> newMatches, final int viewId1, final int viewId2,
            final boolean isInitialPairOfViews) {
        final var input = collectMatches(newMatches, viewId1, viewId2, isInitialPairOfViews);
        if (input == null) {
            return false;
        }

        final var estimated = FundamentalMatrixEstimation.estimatePlanar(configuration, input, viewId1, viewId2,
                () -> new PinholeCameraIntrinsicParameters[]{
                        configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic1()});
        if (estimated == null) {
            return false;
        }

        currentEstimatedFundamentalMatrix = estimated;
        return true;
    }

    /**
     * Gathers the samples and points of provided newMatches, which are relative to the principal point that
     * applies to the intrinsic parameters that are going to be used.
     *
     * @param newMatches              pairs of newMatches to find fundamental matrix.
     * @param viewId1              id of first view being related by estimated fundamental matrix.
     * @param viewId2              id of second view being related by estimated fundamental matrix.
     * @param isInitialPairOfViews true if fundamental matrix needs to be estimated for the initial
     *                             pair of views, false otherwise.
     * @return gathered data or null if it cannot be gathered.
     */
    private FundamentalMatrixEstimation.Input collectMatches(
            final List<MatchedSamples> newMatches, final int viewId1, final int viewId2,
            final boolean isInitialPairOfViews) {
        final double principalPointX;
        final double principalPointY;
        if (isInitialPairOfViews) {
            if (FundamentalMatrixEstimation.isPrincipalPointUsed(configuration.getInitialCamerasEstimatorMethod())) {
                principalPointX = configuration.getPrincipalPointX();
                principalPointY = configuration.getPrincipalPointY();
            } else {
                principalPointX = principalPointY = 0.0;
            }
        } else {
            if (configuration.getUseDIACForAdditionalCamerasIntrinsics()
                    || configuration.getUseDAQForAdditionalCamerasIntrinsics()) {
                principalPointX = configuration.getAdditionalCamerasHorizontalPrincipalPoint();
                principalPointY = configuration.getAdditionalCamerasVerticalPrincipalPoint();
            } else {
                principalPointX = principalPointY = 0.0;
            }
        }

        return FundamentalMatrixEstimation.collect(newMatches, viewId1, viewId2, principalPointX, principalPointY);
    }

    /**
     * Estimates initial cameras and reconstructed points.
     *
     * @return true if cameras and points could be estimated, false if something
     * failed.
     */
    private boolean estimateInitialCamerasAndPoints() {
        final var settings = new InitialCamerasEstimation.Settings(configuration.getInitialCamerasAspectRatio(),
                configuration.getPrincipalPointX(), configuration.getPrincipalPointY(),
                configuration.getInitialCamerasCorrectorType(),
                configuration.getInitialCamerasMarkValidTriangulatedPoints(),
                configuration.getDaqUseHomogeneousPointTriangulator());
        final var wiring = new InitialCamerasEstimation.Wiring(matches, previousViewId, currentViewId);
        final var result = switch (configuration.getInitialCamerasEstimatorMethod()) {
            case ESSENTIAL_MATRIX -> InitialCamerasEstimation.estimateEssential(currentEstimatedFundamentalMatrix,
                    configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic2(), settings, wiring);
            case DUAL_IMAGE_OF_ABSOLUTE_CONIC ->
                    InitialCamerasEstimation.estimateDIAC(currentEstimatedFundamentalMatrix, settings, wiring);
            case DUAL_ABSOLUTE_QUADRIC ->
                    InitialCamerasEstimation.estimateDAQ(currentEstimatedFundamentalMatrix, settings, wiring);
            default -> InitialCamerasEstimation.estimateDAQAndEssential(currentEstimatedFundamentalMatrix, settings,
                    wiring);
        };
        if (result == null) {
            return false;
        }

        previousMetricEstimatedCamera = result.previousCamera();
        currentMetricEstimatedCamera = result.currentCamera();
        activeMetricReconstructedPoints = result.points();
        return true;
    }
}
