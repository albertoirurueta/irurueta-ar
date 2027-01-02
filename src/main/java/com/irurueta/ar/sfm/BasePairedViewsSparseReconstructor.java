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
 * estimated individually, hence the scale will need to be adjusted.
 * <p>
 * A failure is terminal: {@code onFail} of the listener is called once, and no more view pairs are processed until
 * {@link #reset()} is called. Rejected view pairs and failures have a {@link ReconstructionFailureReason} and, when an
 * exception was involved, its cause.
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
     * Indicates that a view pair is being processed, to ignore reentrant calls made by the listener.
     */
    private boolean processing;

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
     * <p>
     * Once the process has failed, this method does nothing until {@link #reset()} is called. A call made by the
     * listener while a view pair is being processed does nothing either.
     *
     * @return true if more views can be processed, false when reconstruction has finished or failed. A call made by the
     * listener while a view pair is being processed returns true.
     */
    public boolean processOneViewPair() {
        if (processing) {
            // reentrant call made by the listener
            return true;
        }
        if (hasFailed()) {
            return false;
        }

        processing = true;
        Step step;
        try {
            step = processStep();
        } catch (final RuntimeException e) {
            // the cause is kept, so that the failure can be diagnosed
            setFailure(e, ReconstructionFailureReason.OTHER);
            step = Step.FAIL;
        } finally {
            processing = false;
        }

        return switch (step) {
            case FAIL -> {
                fail();
                yield false;
            }
            case FINISH -> {
                //noinspection unchecked
                listener.onFinish((R) this);
                running = false;
                setFinished(true);
                yield false;
            }
            case CONTINUE -> {
                if (isCancelled()) {
                    //noinspection unchecked
                    listener.onCancel((R) this);
                }
                yield !isFinished();
            }
        };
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
     * If reconstruction has already started and is running, or it has failed, calling this method
     * has no effect.
     * This method is useful when all data is available before starting the reconstruction.
     */
    public void start() {
        if (running || processing || hasFailed()) {
            // already started, or failed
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
     * <p>
     * Implementations must not notify failures to the listener: when this method returns false or throws an exception,
     * the re-constructor fails and notifies the listener itself. A class out of this package cannot choose the reason:
     * returning false gives {@link ReconstructionFailureReason#POST_PROCESSING_FAILED} without a cause, and throwing a
     * {@link RuntimeException} gives the same reason with that exception as the cause.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed, false otherwise.
     * @return true if cameras were successfully transformed.
     */
    protected boolean transformPairOfCamerasAndPoints(final boolean isInitialPairOfViews) {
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
            setFailure(ReconstructionFailureReason.POST_PROCESSING_FAILED, e);
            return false;
        }
    }

    /**
     * Upgrades the metric cameras and reconstructed points of current pair of views to the Euclidean stratum,
     * using the reference Euclidean transformation.
     *
     * @param scale scale used to scale covariances.
     * @return true if cameras and points were successfully upgraded, false otherwise.
     */
    boolean upgradeToEuclidean(final double scale) {
        try {
            // transform cameras
            final var previousEuclideanCamera = referenceEuclideanTransformation.transformAndReturnNew(
                    previousMetricEstimatedCamera.getCamera());
            final var currentEuclideanCamera = referenceEuclideanTransformation.transformAndReturnNew(
                    currentMetricEstimatedCamera.getCamera());

            previousEuclideanEstimatedCamera = EuclideanReconstruction.createCamera(previousMetricEstimatedCamera,
                    previousEuclideanCamera, scale);
            currentEuclideanEstimatedCamera = EuclideanReconstruction.createCamera(currentMetricEstimatedCamera,
                    currentEuclideanCamera, scale);

            // transform points
            euclideanReconstructedPoints = new ArrayList<>();
            for (final var metricReconstructedPoint : metricReconstructedPoints) {
                final var metricPoint = metricReconstructedPoint.getPoint();
                final var euclideanPoint = referenceEuclideanTransformation.transformAndReturnNew(metricPoint);
                euclideanReconstructedPoints.add(EuclideanReconstruction.createPoint(metricReconstructedPoint,
                        euclideanPoint, scale));
            }

            return true;
        } catch (final AlgebraException e) {
            setFailure(getScaleFailureReason(scale), e);
            return false;
        }
    }

    /**
     * Starts the process if needed, and either processes one view pair or detects that there are no more views.
     *
     * @return what must be done next.
     */
    private Step processStep() {
        if (getViewCount() == 0 && !running) {

            reset();
            running = true;

            //noinspection unchecked
            notifyListener(() -> listener.onStart((R) this));
        }

        //noinspection unchecked
        if (!requestListener(() -> listener.hasMoreViewsAvailable((R) this))) {
            return Step.FINISH;
        }

        previousViewSamples = new ArrayList<>();
        currentViewSamples = new ArrayList<>();
        //noinspection unchecked
        notifyListener(() -> listener.onRequestSamplesForCurrentViewPair((R) this, getViewCount(), getViewCount() + 1,
                previousViewSamples, currentViewSamples));

        currentEstimatedFundamentalMatrix = null;
        // for first view we simply keep samples (if enough are provided)
        final var outcome = isFirstViewPair() ? processFirstViewPair() : processAdditionalViewPair();
        if (outcome == PairOutcome.FAILED) {
            return Step.FAIL;
        }

        if (outcome == PairOutcome.ACCEPTED) {
            addProcessedViews(2);
        }

        return Step.CONTINUE;
    }

    /**
     * Ends the process because of a failure and notifies the listener.
     */
    private void fail() {
        running = false;

        // read before notifying, since the listener can reset this instance
        final var reason = getFailureReason();
        final var cause = getFailureCause();
        failed = true;
        //noinspection unchecked
        listener.onFail((R) this);
        //noinspection unchecked
        listener.onFail((R) this, reason, cause);
    }

    /**
     * Processes data for the first view pair.
     *
     * @return outcome of the view pair.
     */
    private PairOutcome processFirstViewPair() {
        return processViewPair(true);
    }

    /**
     * Processes data for an additional view pair.
     *
     * @return outcome of the view pair.
     */
    private PairOutcome processAdditionalViewPair() {
        return processViewPair(false);
    }

    /**
     * Processed data for a view pair.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed,
     *                             false otherwise.
     * @return outcome of the view pair.
     */
    private PairOutcome processViewPair(final boolean isInitialPairOfViews) {
        // for second view, check that we have enough samples
        if (!FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewSamples)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), null);
        }

        // find matches
        matches.clear();
        final var viewId1 = getViewCount();
        final var viewId2 = getViewCount() + 1;
        //noinspection unchecked
        notifyListener(() -> listener.onRequestMatches((R) this, viewId1, viewId2, previousViewSamples,
                currentViewSamples, matches));

        if (!FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_MATCHES), null);
        }

        // if enough matches are retrieved, attempt to compute fundamental matrix
        final var fundamentalMatrix = estimateFundamentalMatrix(matches, viewId1, viewId2);
        if (fundamentalMatrix.isFailure()) {
            // estimation of fundamental matrix failed
            return reject(fundamentalMatrix.reason(), fundamentalMatrix.cause());
        }

        // fundamental matrix could be estimated
        currentEstimatedFundamentalMatrix = fundamentalMatrix.value();
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesAccepted((R) this, viewId1, viewId2, previousViewSamples,
                currentViewSamples));
        previousViewId = viewId1;
        currentViewId = viewId2;

        //noinspection unchecked
        notifyListener(() -> listener.onFundamentalMatrixEstimated((R) this, viewId1, viewId2,
                currentEstimatedFundamentalMatrix));

        if (!estimatePairOfCamerasAndPoints(isInitialPairOfViews)) {
            // pair of cameras estimation failed
            return PairOutcome.FAILED;
        }

        //noinspection unchecked
        notifyListener(() -> listener.onEuclideanCameraPairEstimated((R) this, previousViewId, currentViewId,
                currentScale, previousEuclideanEstimatedCamera, currentEuclideanEstimatedCamera));
        //noinspection unchecked
        notifyListener(() -> listener.onEuclideanReconstructedPointsEstimated((R) this, previousViewId, currentViewId,
                currentScale, euclideanReconstructedPoints));
        return PairOutcome.ACCEPTED;
    }

    /**
     * Notifies that samples of current view pair have been rejected.
     *
     * @param reason why the view pair is rejected.
     * @param cause  exception that made the view pair be rejected, or null if no exception was involved.
     * @return outcome of a rejected view pair.
     */
    private PairOutcome reject(final ReconstructionFailureReason reason, final RuntimeException cause) {
        // read before notifying, since the listener can reset this instance
        final var lastViewId1 = previousViewId;
        final var lastViewId2 = currentViewId;
        final var viewId1 = getViewCount();
        final var viewId2 = getViewCount() + 1;
        final var samples1 = previousViewSamples;
        final var samples2 = currentViewSamples;
        // this method receives the ids of the last accepted pair
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, lastViewId1, lastViewId2, samples1, samples2));
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, viewId1, viewId2, samples1, samples2, reason,
                cause));
        return PairOutcome.REJECTED;
    }

    /**
     * Estimates a fundamental matrix for provided newMatches, trying a general scene and a planar one, as allowed by
     * the configuration.
     *
     * @param newMatches pairs of newMatches to find fundamental matrix.
     * @param viewId1 id of first view.
     * @param viewId2 id of second view.
     * @return outcome of the estimation.
     */
    private StepOutcome<EstimatedFundamentalMatrix> estimateFundamentalMatrix(
            final List<MatchedSamples> newMatches, final int viewId1, final int viewId2) {
        return FundamentalMatrixEstimation.estimate(configuration, collectMatches(newMatches), viewId1, viewId2,
                () -> {
                    final var intrinsics = new PinholeCameraIntrinsicParameters[2];
                    if (configuration.areIntrinsicParametersKnown()) {
                        //noinspection unchecked
                        intrinsics[0] = requestListener(
                                () -> listener.onIntrinsicParametersRequested((R) this, viewId1));
                        //noinspection unchecked
                        intrinsics[1] = requestListener(
                                () -> listener.onIntrinsicParametersRequested((R) this, viewId2));
                    }
                    return intrinsics;
                });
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

        final var outcome = switch (configuration.getPairedCamerasEstimatorMethod()) {
            case DUAL_IMAGE_OF_ABSOLUTE_CONIC ->
                    InitialCamerasEstimation.estimateDIAC(currentEstimatedFundamentalMatrix, settings, wiring);
            case DUAL_ABSOLUTE_QUADRIC ->
                    InitialCamerasEstimation.estimateDAQ(currentEstimatedFundamentalMatrix, settings, wiring);
            default -> InitialCamerasEstimation.estimateDAQAndEssential(currentEstimatedFundamentalMatrix,
                    settings, wiring);
        };
        return completePairOfCameras(isInitialPairOfViews, outcome);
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
            intrinsic1 = requestListener(() -> listener.onIntrinsicParametersRequested((R) this, previousViewId));
            //noinspection unchecked
            intrinsic2 = requestListener(() -> listener.onIntrinsicParametersRequested((R) this, currentViewId));
        }

        if (intrinsic1 == null || intrinsic2 == null) {
            setFailure(ReconstructionFailureReason.MISSING_INTRINSIC_PARAMETERS, null);
            return false;
        }

        return completePairOfCameras(isInitialPairOfViews, InitialCamerasEstimation.estimateEssential(
                currentEstimatedFundamentalMatrix, intrinsic1, intrinsic2, settings, wiring));
    }

    /**
     * Stores the estimated initial cameras and reconstructed points, and transforms them.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed,
     *                             false otherwise.
     * @param outcome              outcome of the estimation of the initial cameras.
     * @return true if cameras and points could be estimated and transformed, false if something failed, in which case
     * the reason of the failure is kept.
     */
    private boolean completePairOfCameras(
            final boolean isInitialPairOfViews, final StepOutcome<InitialCamerasEstimation.Result> outcome) {
        if (!storeEstimation(outcome.value())) {
            setFailure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, outcome.cause());
            return false;
        }

        return runPostProcessing(() -> transformPairOfCamerasAndPoints(isInitialPairOfViews));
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
     * @return false if camera and rotation were successfully kept, true otherwise, in which case the reason of the
     * failure is kept.
     */
    private boolean keepLastCenterAndRotation() {
        // keep last metric center and rotation
        if (currentMetricEstimatedCamera == null || currentEuclideanEstimatedCamera == null) {
            return failToKeepLastCenterAndRotation(null);
        }

        final var metricCamera = currentMetricEstimatedCamera.getCamera();
        if (metricCamera == null) {
            return failToKeepLastCenterAndRotation(null);
        }

        try {
            // decompose camera if needed
            if (!metricCamera.isCameraCenterAvailable() || !metricCamera.isCameraRotationAvailable()) {
                metricCamera.decompose();
            }

            lastMetricCameraCenter = metricCamera.getCameraCenter();
            mLastMetricCameraRotation = metricCamera.getCameraRotation();

        } catch (final GeometryException e) {
            return failToKeepLastCenterAndRotation(e);
        }

        // keep last Euclidean center and rotation
        final var euclideanCamera = currentEuclideanEstimatedCamera.getCamera();
        if (euclideanCamera == null) {
            return failToKeepLastCenterAndRotation(null);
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
            return failToKeepLastCenterAndRotation(e);
        }
    }

    /**
     * Keeps that the center and rotation of the last camera could not be kept.
     *
     * @param cause exception that prevented it, or null if no exception was involved.
     * @return true, which is the value indicating the failure.
     */
    private boolean failToKeepLastCenterAndRotation(final Exception cause) {
        setFailure(ReconstructionFailureReason.POST_PROCESSING_FAILED, cause);
        return true;
    }

    /**
     * What must be done after a step of the process.
     */
    private enum Step {
        /**
         * More view pairs can be processed.
         */
        CONTINUE,

        /**
         * There are no more views.
         */
        FINISH,

        /**
         * The process has failed.
         */
        FAIL
    }

    /**
     * Outcome of processing a view pair.
     */
    private enum PairOutcome {
        /**
         * The view pair has been accepted.
         */
        ACCEPTED,

        /**
         * The view pair has been rejected.
         */
        REJECTED,

        /**
         * The process has failed while processing the view pair.
         */
        FAILED
    }
}
