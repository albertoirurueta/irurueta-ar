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

import com.irurueta.geometry.PinholeCameraIntrinsicParameters;

import java.util.ArrayList;
import java.util.List;

/**
 * Base class in charge of estimating cameras and 3D reconstructed points from
 * sparse image point correspondences in two views.
 * <p>
 * A failure is terminal: {@code onFail} of the listener is called once, and no more views are processed until
 * {@link #reset()} is called. Rejected views and failures have a {@link ReconstructionFailureReason} and, when an
 * exception was involved, its cause.
 *
 * @param <C> type of configuration.
 * @param <R> type of re-constructor.
 * @param <L> type of listener.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class BaseTwoViewsSparseReconstructor<
        C extends BaseTwoViewsSparseReconstructorConfiguration<C>,
        R extends BaseTwoViewsSparseReconstructor<C, R, L>,
        L extends BaseTwoViewsSparseReconstructorListener<R>>
        extends CommonReconstructor<C, L> {
    /**
     * Number of views.
     */
    public static final int NUMBER_OF_VIEWS = 2;

    /**
     * Estimated fundamental matrix.
     */
    protected EstimatedFundamentalMatrix estimatedFundamentalMatrix;

    /**
     * Estimated first camera.
     */
    protected EstimatedCamera estimatedCamera1;

    /**
     * Estimated second camera.
     */
    protected EstimatedCamera estimatedCamera2;

    /**
     * Reconstructed 3D points.
     */
    protected List<ReconstructedPoint3D> reconstructedPoints;

    /**
     * Samples on first view.
     */
    private List<Sample2D> firstViewSamples;

    /**
     * Samples on last processed view (i.e. current view).
     */
    private List<Sample2D> currentViewSamples;

    /**
     * Matches between first and current view.
     */
    private final List<MatchedSamples> matches = new ArrayList<>();

    /**
     * ID of first view.
     */
    private int firstViewId;

    /**
     * Indicates that a view is being processed, to ignore reentrant calls made by the listener.
     */
    private boolean processing;

    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not provided.
     */
    protected BaseTwoViewsSparseReconstructor(final C configuration, final L listener) {
        super(configuration, listener);
    }

    /**
     * Gets estimated fundamental matrix.
     *
     * @return estimated fundamental matrix.
     */
    public EstimatedFundamentalMatrix getEstimatedFundamentalMatrix() {
        return estimatedFundamentalMatrix;
    }

    /**
     * Gets estimated first camera.
     *
     * @return estimated first camera.
     */
    public EstimatedCamera getEstimatedCamera1() {
        return estimatedCamera1;
    }

    /**
     * Gets estimated second camera.
     *
     * @return estimated second camera.
     */
    public EstimatedCamera getEstimatedCamera2() {
        return estimatedCamera2;
    }

    /**
     * Gets reconstructed 3D points.
     *
     * @return reconstructed 3D points.
     */
    public List<ReconstructedPoint3D> getReconstructedPoints() {
        return reconstructedPoints;
    }

    /**
     * Process one view of all the available data during the reconstruction.
     * This method can be called multiple times instead of {@link #start()} to build the reconstruction
     * step by step, one view at a time.
     * <p>
     * Once the process has failed, this method does nothing until {@link #reset()} is called. A call made by the
     * listener while a view is being processed does nothing either.
     *
     * @return true if more views can be processed, false when reconstruction has finished or failed. A call made by the
     * listener while a view is being processed returns true.
     */
    public boolean processOneView() {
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
            case NO_MORE_VIEWS -> false;
            case FAIL -> {
                fail();
                yield false;
            }
            case FINISH -> {
                //noinspection unchecked
                listener.onFinish((R) this);
                running = false;
                setFinished(true);
                yield completeView();
            }
            case CONTINUE -> completeView();
        };
    }

    /**
     * Starts reconstruction of all available data to reconstruct the whole scene.
     * If reconstruction has failed, or this method is called by the listener while a view is being processed, calling
     * this method has no effect.
     */
    public void start() {
        if (processing || hasFailed()) {
            return;
        }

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
        firstViewSamples = currentViewSamples = null;

        resetState();

        estimatedFundamentalMatrix = null;
        estimatedCamera1 = estimatedCamera2 = null;
        reconstructedPoints = null;

    }

    /**
     * Called when processing one frame is successfully finished. This can be done to estimate scale on
     * those implementations where scale can be measured or is already known.
     * <p>
     * Implementations must not notify failures to the listener: when this method returns false or throws an exception,
     * the re-constructor fails and notifies the listener itself. A class out of this package cannot choose the reason:
     * returning false gives {@link ReconstructionFailureReason#POST_PROCESSING_FAILED} without a cause, and throwing a
     * {@link RuntimeException} gives the same reason with that exception as the cause.
     *
     * @return true if post-processing succeeded, false otherwise.
     */
    protected abstract boolean postProcessOne();

    /**
     * Starts the process if needed, and either processes one view or detects that there are no more views.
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
            return Step.NO_MORE_VIEWS;
        }

        estimatedFundamentalMatrix = null;
        currentViewSamples = new ArrayList<>();
        final var viewId = getViewCount();
        //noinspection unchecked
        notifyListener(() -> listener.onRequestSamplesForCurrentView((R) this, viewId, currentViewSamples));

        if (!FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewSamples)) {
            reject(viewId, FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), null);
            return Step.CONTINUE;
        }

        if (firstViewSamples == null) {
            // for first view we simply keep samples
            //noinspection unchecked
            notifyListener(() -> listener.onSamplesAccepted((R) this, viewId, currentViewSamples));
            firstViewSamples = currentViewSamples;
            firstViewId = viewId;
            return Step.CONTINUE;
        }

        return processSecondView(viewId);
    }

    /**
     * Processes a view once the first one has been accepted and enough samples have been provided for it.
     *
     * @param viewId id of the view.
     * @return what must be done next.
     */
    private Step processSecondView(final int viewId) {
        // find matches
        matches.clear();
        //noinspection unchecked
        notifyListener(() -> listener.onRequestMatches((R) this, firstViewSamples, currentViewSamples, firstViewId,
                viewId, matches));

        if (!FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {
            reject(viewId, FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_MATCHES), null);
            return Step.CONTINUE;
        }

        // if enough matches are retrieved, attempt to compute fundamental matrix
        final var fundamentalMatrix = estimateFundamentalMatrix(matches, firstViewId, viewId);
        if (fundamentalMatrix.isFailure()) {
            // estimation of fundamental matrix failed
            reject(viewId, fundamentalMatrix.reason(), fundamentalMatrix.cause());
            return Step.CONTINUE;
        }

        // fundamental matrix could be estimated
        estimatedFundamentalMatrix = fundamentalMatrix.value();
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesAccepted((R) this, viewId, currentViewSamples));
        //noinspection unchecked
        notifyListener(() -> listener.onFundamentalMatrixEstimated((R) this, estimatedFundamentalMatrix));

        if (!estimateInitialCamerasAndPoints()) {
            // initial cameras failed
            return Step.FAIL;
        }

        // cameras and points have been estimated
        //noinspection unchecked
        notifyListener(() -> listener.onCamerasEstimated((R) this, firstViewId, viewId, estimatedCamera1,
                estimatedCamera2));
        //noinspection unchecked
        notifyListener(() -> listener.onReconstructedPointsEstimated((R) this, matches, reconstructedPoints));

        return runPostProcessing(this::postProcessOne) ? Step.FINISH : Step.FAIL;
    }

    /**
     * Notifies that samples of current view have been rejected.
     *
     * @param viewId id of the rejected view.
     * @param reason why the view is rejected.
     * @param cause  exception that made the view be rejected, or null if no exception was involved.
     */
    private void reject(final int viewId, final ReconstructionFailureReason reason, final RuntimeException cause) {
        // read before notifying, since the listener can reset this instance
        final var samples = currentViewSamples;
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, viewId, samples));
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, viewId, samples, reason, cause));
    }

    /**
     * Counts current view as processed and notifies the listener if the reconstruction has been cancelled.
     *
     * @return true if more views can be processed, false when reconstruction has finished.
     */
    private boolean completeView() {
        addProcessedViews(1);

        if (isCancelled()) {
            //noinspection unchecked
            listener.onCancel((R) this);
        }

        return !isFinished();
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

        // the view that failed is also used up, unless the listener has reset this instance
        if (hasFailed()) {
            addProcessedViews(1);
        }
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
                () -> new PinholeCameraIntrinsicParameters[]{
                        configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic1()});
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
        if (FundamentalMatrixEstimation.isPrincipalPointUsed(configuration.getInitialCamerasEstimatorMethod())) {
            principalPointX = configuration.getPrincipalPointX();
            principalPointY = configuration.getPrincipalPointY();
        } else {
            principalPointX = principalPointY = 0.0;
        }

        return FundamentalMatrixEstimation.collectPairs(newMatches, principalPointX, principalPointY);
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
        final var wiring = new InitialCamerasEstimation.Wiring(null, null, null);
        final var outcome = switch (configuration.getInitialCamerasEstimatorMethod()) {
            case ESSENTIAL_MATRIX -> InitialCamerasEstimation.estimateEssential(estimatedFundamentalMatrix,
                    configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic2(), settings, wiring);
            case DUAL_IMAGE_OF_ABSOLUTE_CONIC ->
                    InitialCamerasEstimation.estimateDIAC(estimatedFundamentalMatrix, settings, wiring);
            case DUAL_ABSOLUTE_QUADRIC ->
                    InitialCamerasEstimation.estimateDAQ(estimatedFundamentalMatrix, settings, wiring);
            default -> InitialCamerasEstimation.estimateDAQAndEssential(estimatedFundamentalMatrix, settings,
                    wiring);
        };
        final var result = outcome.value();
        if (result == null) {
            setFailure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, outcome.cause());
            return false;
        }

        estimatedCamera1 = result.previousCamera();
        estimatedCamera2 = result.currentCamera();
        reconstructedPoints = result.points();
        return true;
    }

    /**
     * What must be done after a step of the process.
     */
    private enum Step {
        /**
         * There are no more views to be processed.
         */
        NO_MORE_VIEWS,

        /**
         * The view has been processed and more views can be processed.
         */
        CONTINUE,

        /**
         * The reconstruction has been completed.
         */
        FINISH,

        /**
         * The process has failed.
         */
        FAIL
    }
}
