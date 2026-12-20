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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.geometry.*;

import java.util.ArrayList;
import java.util.List;

/**
 * Base class in charge of estimating cameras and 3D reconstructed points from sparse
 * image point correspondences in pairs of views.
 * Views are processed in pairs so that fundamental matrix is estimated and pairs of
 * cameras and reconstructed points are computed.
 * Because view pairs are processed separately, the scale of each view pair is
 * estimated individually, hence the scale will need to be
 *
 * @param <C> type of configuration.
 * @param <R> type of re-constructor.
 * @param <L> type of listener.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class BasePairedViewsSparseReconstructor<
        C extends BasePairedViewsSparseReconstructorConfiguration<C>,
        R extends BasePairedViewsSparseReconstructor<C, R, L>,
        L extends BasePairedViewsSparseReconstructorListener<R>>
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
     * Reconstructed 3D points for current pair of views in a metric stratum (i.e. up to scale).
     */
    protected List<ReconstructedPoint3D> metricReconstructedPoints;

    /**
     * Transformation to set reference frame on estimated pair of Euclidean cameras.
     * This is used when estimating a new pair of Euclidean cameras to transform such pair to
     * the location and rotation of the last estimated Euclidean camera so that the first camera
     * of the pair is not referred to the world origin.
     */
    protected MetricTransformation3D referenceEuclideanTransformation;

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
     * Reconstructed 3D points for current pair of views in Euclidean stratum (i.e. with actual
     * scale).
     */
    protected List<ReconstructedPoint3D> euclideanReconstructedPoints;

    /**
     * ID of previous view.
     */
    protected int previousViewId;

    /**
     * ID of current view.
     */
    protected int currentViewId;

    /**
     * Center of current Euclidean camera on last view pair.
     */
    protected Point3D lastEuclideanCameraCenter = new InhomogeneousPoint3D();

    /**
     * Rotation of current Euclidean camera on last view pair.
     */
    protected Rotation3D lastEuclideanCameraRotation;

    /**
     * Center of current metric camera on last view pair.
     */
    private Point3D lastMetricCameraCenter;

    /**
     * Rotation of current metric camera on last view pair.
     */
    private Rotation3D mLastMetricCameraRotation;

    /**
     * Inverse metric camera rotation. This is reused for memory efficiency.
     */
    private Rotation3D invMetricCameraRotation;

    /**
     * Current estimated fundamental matrix.
     */
    private EstimatedFundamentalMatrix currentEstimatedFundamentalMatrix;

    /**
     * Samples on previous view.
     */
    private List<Sample2D> previousViewSamples;

    /**
     * Samples on last processed view (i.e. current view).
     */
    private List<Sample2D> currentViewSamples;

    /**
     * Matches between first and current view.
     * Views are always processed in pairs.
     */
    private final List<MatchedSamples> matches = new ArrayList<>();

    /**
     * Transformation to set reference frame on estimated pair of metric cameras.
     * This is used when estimating a new pair of metric cameras to transform such pair to
     * the location and rotation of last estimated metric camera so that the first camera of
     * the pair is not referred to the world origin.
     */
    private EuclideanTransformation3D referenceMetricTransformation;

    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not provided.
     */
    protected BasePairedViewsSparseReconstructor(final C configuration, final L listener) {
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
     * Gets Euclidean reconstructed 3D points (i.e. with actual scale) for current
     * pair of views.
     *
     * @return active euclidean reconstructed 3D points.
     */
    public List<ReconstructedPoint3D> getEuclideanReconstructedPoints() {
        return euclideanReconstructedPoints;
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
     * Gets samples on previous view.
     *
     * @return samples on previous view.
     */
    public List<Sample2D> getPreviousViewSamples() {
        return previousViewSamples;
    }

    /**
     * Gets samples on current view.
     *
     * @return samples on current view.
     */
    public List<Sample2D> getCurrentViewSamples() {
        return currentViewSamples;
    }

    /**
     * Process one view-pair of all the available data during the reconstruction.
     * This method can be called multiple times instead of {@link #start()} to build the
     * reconstruction step by step, one view pair at a time.
     * This method is useful when data is gathered on real time from a camera and the
     * number of views is unknown.
     *
     * @return true if more views can be processed, false when reconstruction has finished.
     */
    public boolean processOneViewPair() {
        if (getViewCount() == 0 && !running) {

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

        previousViewSamples = new ArrayList<>();
        currentViewSamples = new ArrayList<>();
        //noinspection unchecked
        listener.onRequestSamplesForCurrentViewPair((R) this, getViewCount(), getViewCount() + 1,
                previousViewSamples, currentViewSamples);

        final boolean processed;
        currentEstimatedFundamentalMatrix = null;
        if (isFirstViewPair()) {
            // for first view we simply keep samples (if enough are provided)
            processed = processFirstViewPair();
        } else {
            processed = processAdditionalViewPair();
        }

        if (processed) {
            addProcessedViews(2);
        }

        if (isCancelled()) {
            //noinspection unchecked
            listener.onCancel((R) this);
        }

        return !isFinished();
    }

    /**
     * Indicates whether current view pair is the first one.
     *
     * @return true if current view pair is the first one, false otherwise.
     */
    public boolean isFirstViewPair() {
        return getViewCount() == 0;
    }

    /**
     * Indicates whether current view pair is an additional one.
     *
     * @return true if current view pair is an additional one, false otherwise.
     */
    public boolean isAdditionalViewPair() {
        return !isFirstViewPair();
    }

    /**
     * Starts reconstruction of all available data to reconstruct the whole scene.
     * If reconstruction has already started and is running, calling this method
     * has no effect.
     * This method is useful when all data is available before starting the reconstruction.
     */
    public void start() {
        if (running) {
            // already started
            return;
        }

        while (processOneViewPair()) {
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
        if (previousViewSamples != null) {
            previousViewSamples.clear();
        }
        if (currentViewSamples != null) {
            currentViewSamples.clear();
        }

        matches.clear();

        resetState();

        currentEstimatedFundamentalMatrix = null;
        currentMetricEstimatedCamera = previousMetricEstimatedCamera = null;
        metricReconstructedPoints = null;
        currentScale = DEFAULT_SCALE;
        currentEuclideanEstimatedCamera = previousEuclideanEstimatedCamera = null;
        euclideanReconstructedPoints = null;

        previousViewId = 0;
        currentViewId = 0;

    }

    /**
     * Gets estimated metric camera for current view (i.e. up to scale).
     *
     * @return current estimated metric camera.
     */
    protected EstimatedCamera getCurrentMetricEstimatedCamera() {
        return currentMetricEstimatedCamera;
    }

    /**
     * Gets estimated camera for previous view (i.e. up to scale).
     *
     * @return previous estimated metric camera.
     */
    protected EstimatedCamera getPreviousMetricEstimatedCamera() {
        return previousMetricEstimatedCamera;
    }

    /**
     * Gets metric reconstructed 3D points (i.e. up to scale) for current pair of views.
     *
     * @return active metric reconstructed 3D points.
     */
    protected List<ReconstructedPoint3D> getMetricReconstructedPoints() {
        return metricReconstructedPoints;
    }

    /**
     * Transforms cameras on current pair of views so that they are referred to
     * last kept location and rotation and upgrades cameras from metric stratum to
     * Euclidean stratum.
     *
     * @param isInitialPairOfViews   true if initial pair of views is being processed, false otherwise.
     * @param hasAbsoluteOrientation true if absolute orientation is required, false otherwise.
     * @return true if cameras were successfully transformed.
     */
    protected boolean transformPairOfCamerasAndPoints(
            final boolean isInitialPairOfViews, final boolean hasAbsoluteOrientation) {
        if (isInitialPairOfViews) {
            // initial pair does not need transformation
            return true;
        }

        if (previousMetricEstimatedCamera == null || currentMetricEstimatedCamera == null) {
            return false;
        }

        final var previousMetricCamera = previousMetricEstimatedCamera.getCamera();
        final var currentMetricCamera = currentMetricEstimatedCamera.getCamera();
        if (previousMetricCamera == null || currentMetricCamera == null) {
            return false;
        }

        if (invMetricCameraRotation == null) {
            invMetricCameraRotation = mLastMetricCameraRotation.inverseRotationAndReturnNew();
        } else {
            mLastMetricCameraRotation.inverseRotation(invMetricCameraRotation);
        }

        if (referenceMetricTransformation == null) {
            referenceMetricTransformation = new EuclideanTransformation3D(invMetricCameraRotation);
        } else {
            referenceMetricTransformation.setRotation(invMetricCameraRotation);
        }
        referenceMetricTransformation.setTranslation(lastMetricCameraCenter);

        try {
            referenceMetricTransformation.transform(previousMetricCamera);
            referenceMetricTransformation.transform(currentMetricCamera);

            Point3D p;
            for (final var metricReconstructedPoint : metricReconstructedPoints) {
                p = metricReconstructedPoint.getPoint();
                referenceMetricTransformation.transform(p, p);
            }
            return true;
        } catch (final AlgebraException e) {
            return false;
        }
    }

    /**
     * Upgrades the metric cameras and reconstructed points of current pair of views to the Euclidean stratum,
     * using the reference Euclidean transformation.
     *
     * @param sqrScale squared scale used to scale covariances.
     * @return true if cameras and points were successfully upgraded, false otherwise.
     */
    boolean upgradeToEuclidean(final double sqrScale) {
        try {
            // transform cameras
            final var previousEuclideanCamera = referenceEuclideanTransformation.transformAndReturnNew(
                    previousMetricEstimatedCamera.getCamera());
            final var currentEuclideanCamera = referenceEuclideanTransformation.transformAndReturnNew(
                    currentMetricEstimatedCamera.getCamera());

            previousEuclideanEstimatedCamera = EuclideanReconstruction.createCamera(previousMetricEstimatedCamera,
                    previousEuclideanCamera, sqrScale);
            currentEuclideanEstimatedCamera = EuclideanReconstruction.createCamera(currentMetricEstimatedCamera,
                    currentEuclideanCamera, sqrScale);

            // transform points
            euclideanReconstructedPoints = new ArrayList<>();
            for (final var metricReconstructedPoint : metricReconstructedPoints) {
                final var metricPoint = metricReconstructedPoint.getPoint();
                final var euclideanPoint = referenceEuclideanTransformation.transformAndReturnNew(metricPoint);
                euclideanReconstructedPoints.add(EuclideanReconstruction.createPoint(metricReconstructedPoint,
                        euclideanPoint, sqrScale));
            }

            return true;
        } catch (final AlgebraException ignored) {
            return false;
        }
    }

    /**
     * Processes data for the first view pair.
     *
     * @return true if view pair was successfully processed, false otherwise.
     */
    private boolean processFirstViewPair() {
        return processViewPair(true);
    }

    /**
     * Processes data for an additional view pair.
     *
     * @return true if view pair was successfully processed, false otherwise.
     */
    private boolean processAdditionalViewPair() {
        return processViewPair(false);
    }

    /**
     * Processed data for a view pair.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed,
     *                             false otherwise.
     * @return true if view pair was successfully processed, false otherwise.
     */
    private boolean processViewPair(final boolean isInitialPairOfViews) {
        // for second view, check that we have enough samples
        if (FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewSamples)) {

            // find matches
            matches.clear();
            var viewId1 = getViewCount();
            var viewId2 = getViewCount() + 1;
            //noinspection unchecked
            listener.onRequestMatches((R) this, viewId1, viewId2, previousViewSamples, currentViewSamples, matches);

            if (FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {
                // if enough matches are retrieved, attempt to compute
                // fundamental matrix
                if ((configuration.isGeneralSceneAllowed() && estimateFundamentalMatrix(matches, viewId1, viewId2))
                        || (configuration.isPlanarSceneAllowed()
                        && estimatePlanarFundamentalMatrix(matches, viewId1, viewId2))) {
                    // fundamental matrix could be estimated
                    // noinspection unchecked
                    listener.onSamplesAccepted((R) this, viewId1, viewId2, previousViewSamples, currentViewSamples);
                    previousViewId = viewId1;
                    currentViewId = viewId2;

                    //noinspection unchecked
                    listener.onFundamentalMatrixEstimated((R) this, viewId1, viewId2,
                            currentEstimatedFundamentalMatrix);

                    if (estimatePairOfCamerasAndPoints(isInitialPairOfViews)) {
                        //noinspection unchecked
                        listener.onEuclideanCameraPairEstimated((R) this, previousViewId, currentViewId, currentScale,
                                previousEuclideanEstimatedCamera, currentEuclideanEstimatedCamera);
                        //noinspection unchecked
                        listener.onEuclideanReconstructedPointsEstimated((R) this, previousViewId, currentViewId,
                                currentScale, euclideanReconstructedPoints);
                        return true;
                    } else {
                        // pair of cameras estimation failed
                        failed = true;
                        //noinspection unchecked
                        listener.onFail((R) this);
                        return false;
                    }
                } else {
                    // estimation of fundamental matrix failed
                    //noinspection unchecked
                    listener.onSamplesRejected((R) this, previousViewId, currentViewId, previousViewSamples,
                            currentViewSamples);
                    return false;
                }
            }
        }

        //noinspection unchecked
        listener.onSamplesRejected((R) this, previousViewId, currentViewId, previousViewSamples, currentViewSamples);
        return false;
    }

    /**
     * Indicates whether implementations of a re-constructor uses absolute orientation or
     * not.
     *
     * @return true if absolute orientation is used, false, otherwise.
     */
    protected abstract boolean hasAbsoluteOrientation();

    /**
     * Estimates fundamental matrix for provided newMatches, when 3D points lay in
     * a general non-degenerate 3D configuration.
     *
     * @param newMatches pairs of newMatches to find fundamental matrix.
     * @param viewId1 id of first view.
     * @param viewId2 id of second view.
     * @return true if estimation succeeded, false otherwise.
     */
    private boolean estimateFundamentalMatrix(final List<MatchedSamples> newMatches, final int viewId1,
                                              final int viewId2) {
        final var input = collectMatches(newMatches);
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
     * Estimates fundamental matrix for provided newMatches, when 3D points lay in
     * a planar 3D scene.
     *
     * @param newMatches pairs of newMatches to find fundamental matrix.
     * @param viewId1 id of first view.
     * @param viewId2 id of second view.
     * @return true if estimation succeeded, false otherwise.
     */
    private boolean estimatePlanarFundamentalMatrix(final List<MatchedSamples> newMatches, final int viewId1,
                                                    final int viewId2) {
        final var input = collectMatches(newMatches);
        if (input == null) {
            return false;
        }

        final var estimated = FundamentalMatrixEstimation.estimatePlanar(configuration, input, viewId1, viewId2,
                () -> {
                    final var intrinsics = new PinholeCameraIntrinsicParameters[2];
                    if (configuration.areIntrinsicParametersKnown()) {
                        //noinspection unchecked
                        intrinsics[0] = listener.onIntrinsicParametersRequested((R) this, viewId1);
                        //noinspection unchecked
                        intrinsics[1] = listener.onIntrinsicParametersRequested((R) this, viewId2);
                    }
                    return intrinsics;
                });
        if (estimated == null) {
            return false;
        }

        currentEstimatedFundamentalMatrix = estimated;
        return true;
    }

    /**
     * Gathers the samples and points of provided newMatches.
     *
     * @param newMatches pairs of newMatches to find fundamental matrix.
     * @return gathered data or null if it cannot be gathered.
     */
    private FundamentalMatrixEstimation.Input collectMatches(final List<MatchedSamples> newMatches) {
        final double principalPointX;
        final double principalPointY;
        if (FundamentalMatrixEstimation.isPrincipalPointUsed(configuration.getPairedCamerasEstimatorMethod())) {
            principalPointX = configuration.getPrincipalPointX();
            principalPointY = configuration.getPrincipalPointY();
        } else {
            principalPointX = principalPointY = 0.0;
        }

        return FundamentalMatrixEstimation.collectPairs(newMatches, principalPointX, principalPointY);
    }

    /**
     * Estimates a pair of cameras and reconstructed points.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed,
     *                             false otherwise.
     * @return true if cameras and points could be estimated, false if something
     * failed.
     */
    private boolean estimatePairOfCamerasAndPoints(final boolean isInitialPairOfViews) {
        // for non-initial view, keep last center and rotation
        if (!isInitialPairOfViews && keepLastCenterAndRotation()) {
            return false;
        }

        final var settings = new InitialCamerasEstimation.Settings(configuration.getPairedCamerasAspectRatio(),
                configuration.getPrincipalPointX(), configuration.getPrincipalPointY(),
                configuration.getPairedCamerasCorrectorType(),
                configuration.getPairedCamerasMarkValidTriangulatedPoints(),
                configuration.getDaqUseHomogeneousPointTriangulator());
        final var wiring = new InitialCamerasEstimation.Wiring(null, null, null);

        if (configuration.getPairedCamerasEstimatorMethod() == InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX) {
            return estimateWithEssentialMatrix(isInitialPairOfViews, settings, wiring);
        }

        try {
            final var result = switch (configuration.getPairedCamerasEstimatorMethod()) {
                case DUAL_IMAGE_OF_ABSOLUTE_CONIC ->
                        InitialCamerasEstimation.estimateDIAC(currentEstimatedFundamentalMatrix, settings, wiring);
                case DUAL_ABSOLUTE_QUADRIC ->
                        InitialCamerasEstimation.estimateDAQ(currentEstimatedFundamentalMatrix, settings, wiring);
                default -> InitialCamerasEstimation.estimateDAQAndEssential(currentEstimatedFundamentalMatrix,
                        settings, wiring);
            };
            return storeEstimation(result)
                    && transformPairOfCamerasAndPoints(isInitialPairOfViews, hasAbsoluteOrientation());
        } catch (final RuntimeException ignored) {
            return false;
        }
    }

    /**
     * Estimates initial cameras and reconstructed points using the essential
     * matrix and intrinsic parameters that must have been set during
     * offline calibration.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed,
     *                             false otherwise.
     * @param settings             settings of the estimation.
     * @param wiring               indicates where the result is wired to.
     * @return true if cameras and points could be estimated, false if something
     * failed.
     */
    private boolean estimateWithEssentialMatrix(
            final boolean isInitialPairOfViews, final InitialCamerasEstimation.Settings settings,
            final InitialCamerasEstimation.Wiring wiring) {
        PinholeCameraIntrinsicParameters intrinsic1 = null;
        PinholeCameraIntrinsicParameters intrinsic2 = null;
        if (configuration.areIntrinsicParametersKnown()) {
            //noinspection unchecked
            intrinsic1 = listener.onIntrinsicParametersRequested((R) this, previousViewId);
            //noinspection unchecked
            intrinsic2 = listener.onIntrinsicParametersRequested((R) this, currentViewId);
        }

        if (intrinsic1 != null && intrinsic2 != null) {
            return storeEstimation(InitialCamerasEstimation.estimateEssential(currentEstimatedFundamentalMatrix,
                    intrinsic1, intrinsic2, settings, wiring))
                    && transformPairOfCamerasAndPoints(isInitialPairOfViews, hasAbsoluteOrientation());
        } else {
            // missing intrinsic parameters

            failed = true;
            //noinspection unchecked
            listener.onFail((R) this);
            return false;
        }
    }

    /**
     * Stores the result of estimating initial cameras and reconstructed points.
     *
     * @param result result to be stored. Can be null if estimation failed.
     * @return true if result was stored, false if estimation failed.
     */
    private boolean storeEstimation(final InitialCamerasEstimation.Result result) {
        if (result == null) {
            return false;
        }

        previousMetricEstimatedCamera = result.previousCamera();
        currentMetricEstimatedCamera = result.currentCamera();
        metricReconstructedPoints = result.points();
        return true;
    }

    /**
     * Keeps center and rotation of last camera (current camera on previous view pair).
     *
     * @return false if camera and rotation were successfully kept, true otherwise.
     */
    private boolean keepLastCenterAndRotation() {
        // keep last metric center and rotation
        if (currentMetricEstimatedCamera == null || currentEuclideanEstimatedCamera == null) {
            return true;
        }

        final var metricCamera = currentMetricEstimatedCamera.getCamera();
        if (metricCamera == null) {
            return true;
        }

        try {
            // decompose camera if needed
            if (!metricCamera.isCameraCenterAvailable() || !metricCamera.isCameraRotationAvailable()) {
                metricCamera.decompose();
            }

            lastMetricCameraCenter = metricCamera.getCameraCenter();
            mLastMetricCameraRotation = metricCamera.getCameraRotation();

        } catch (final GeometryException e) {
            return true;
        }

        // keep last Euclidean center and rotation
        final var euclideanCamera = currentEuclideanEstimatedCamera.getCamera();
        if (euclideanCamera == null) {
            return true;
        }

        try {
            // decompose camera if needed
            if (!euclideanCamera.isCameraCenterAvailable() || !euclideanCamera.isCameraRotationAvailable()) {
                euclideanCamera.decompose();
            }

            lastEuclideanCameraCenter = euclideanCamera.getCameraCenter();
            lastEuclideanCameraRotation = euclideanCamera.getCameraRotation();

            return false;
        } catch (final GeometryException e) {
            return true;
        }
    }
}
