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
            return false;
        }

        estimatedFundamentalMatrix = null;
        currentViewSamples = new ArrayList<>();
        //noinspection unchecked
        listener.onRequestSamplesForCurrentView((R) this, getViewCount(), currentViewSamples);

        if (firstViewSamples == null) {
            // for first view we simply keep samples (if enough are provided)
            if (FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewSamples)) {
                //noinspection unchecked
                listener.onSamplesAccepted((R) this, getViewCount(), currentViewSamples);
                firstViewSamples = currentViewSamples;
                firstViewId = getViewCount();
            }

        } else {

            // for second view, check that we have enough samples
            if (FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewSamples)) {

                // find matches
                matches.clear();
                //noinspection unchecked
                listener.onRequestMatches((R) this, firstViewSamples, currentViewSamples, firstViewId, getViewCount(),
                        matches);

                if (FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {
                    // if enough matches are retrieved, attempt to compute
                    // fundamental matrix
                    if ((configuration.isGeneralSceneAllowed()
                            && estimateFundamentalMatrix(matches, firstViewId, getViewCount()))
                            || (configuration.isPlanarSceneAllowed()
                            && estimatePlanarFundamentalMatrix(matches, firstViewId, getViewCount()))) {
                        // fundamental matrix could be estimated
                        //noinspection unchecked
                        listener.onSamplesAccepted((R) this, getViewCount(), currentViewSamples);
                        final var secondViewId = getViewCount();

                        //noinspection unchecked
                        listener.onFundamentalMatrixEstimated((R) this, estimatedFundamentalMatrix);

                        if (estimateInitialCamerasAndPoints()) {
                            // cameras and points have been estimated
                            //noinspection unchecked
                            listener.onCamerasEstimated((R) this, firstViewId, secondViewId, estimatedCamera1,
                                    estimatedCamera2);
                            //noinspection unchecked
                            listener.onReconstructedPointsEstimated((R) this, matches, reconstructedPoints);
                            if (postProcessOne()) {
                                //noinspection unchecked
                                listener.onFinish((R) this);
                                running = false;
                                setFinished(true);
                            }
                        } else {
                            // initial cameras failed
                            failed = true;
                            //noinspection unchecked
                            listener.onFail((R) this);
                        }
                    } else {
                        // estimation of fundamental matrix failed
                        //noinspection unchecked
                        listener.onSamplesRejected((R) this, getViewCount(), currentViewSamples);
                    }
                }
            }
        }

        addProcessedViews(1);

        if (isCancelled()) {
            //noinspection unchecked
            listener.onCancel((R) this);
        }

        return !isFinished();
    }

    /**
     * Starts reconstruction of all available data to reconstruct the whole scene.
     * If reconstruction has already started and is running, calling this method
     * has no effect.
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
        firstViewSamples = currentViewSamples = null;

        resetState();

        estimatedFundamentalMatrix = null;
        estimatedCamera1 = estimatedCamera2 = null;
        reconstructedPoints = null;

    }

    /**
     * Called when processing one frame is successfully finished. This can be done to estimate scale on
     * those implementations where scale can be measured or is already known.
     *
     * @return true if post-processing succeeded, false otherwise.
     */
    protected abstract boolean postProcessOne();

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

        estimatedFundamentalMatrix = estimated;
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
                () -> new PinholeCameraIntrinsicParameters[]{
                        configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic1()});
        if (estimated == null) {
            return false;
        }

        estimatedFundamentalMatrix = estimated;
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
        final var result = switch (configuration.getInitialCamerasEstimatorMethod()) {
            case ESSENTIAL_MATRIX -> InitialCamerasEstimation.estimateEssential(estimatedFundamentalMatrix,
                    configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic2(), settings, wiring);
            case DUAL_IMAGE_OF_ABSOLUTE_CONIC ->
                    InitialCamerasEstimation.estimateDIAC(estimatedFundamentalMatrix, settings, wiring);
            case DUAL_ABSOLUTE_QUADRIC ->
                    InitialCamerasEstimation.estimateDAQ(estimatedFundamentalMatrix, settings, wiring);
            default -> InitialCamerasEstimation.estimateDAQAndEssential(estimatedFundamentalMatrix, settings,
                    wiring);
        };
        if (result == null) {
            return false;
        }

        estimatedCamera1 = result.previousCamera();
        estimatedCamera2 = result.currentCamera();
        reconstructedPoints = result.points();
        return true;
    }
}
