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

import java.util.List;

/**
 * Listener to retrieve and store required data to compute a 3D reconstruction from
 * sparse image point correspondences in multiple views.
 *
 * @param <R> type of re-constructor.
 */
public interface BaseSparseReconstructorListener<R extends BaseSparseReconstructor<?, ?, ?>> {

    /**
     * Called to determine whether there are more views available to attempt to use for
     * the reconstruction.
     *
     * @param reconstructor re-constructor raising this event.
     * @return true if there are more views available, false otherwise.
     */
    boolean hasMoreViewsAvailable(R reconstructor);

    /**
     * Called when samples containing points of interest for current view must be retrieved.
     * <p>
     * Each sample of the current view, either tracked or new, must have an id that no other sample of the view has,
     * otherwise the view is rejected. The view id of those samples is set by the re-constructor.
     *
     * @param reconstructor                  re-constructor raising this event.
     * @param previousViewId                 id of the last accepted view.
     * @param currentViewId                  id of current view.
     * @param previousViewTrackedSamples     tracked samples from previous view.
     * @param currentViewTrackedSamples      tracked samples from previous view containing points of
     *                                       interest on current view.
     * @param currentViewNewlySpawnedSamples new created samples containing points of interest on current
     *                                       view.
     */
    void onRequestSamples(R reconstructor, int previousViewId, int currentViewId,
                          List<Sample2D> previousViewTrackedSamples,
                          List<Sample2D> currentViewTrackedSamples,
                          List<Sample2D> currentViewNewlySpawnedSamples);

    /**
     * Called when requested samples have been accepted.
     * This method can be used to determine whether samples can be stored or
     * not.
     * <p>
     * It is only called once the view is known to be good: for the second view, once the initial cameras have been
     * estimated and are valid, and for an additional view, once its camera and points reach the minimums set in the
     * configuration. An accepted view can only be rejected afterwards if it is withdrawn because bundle adjustments
     * keep failing.
     *
     * @param reconstructor              re-constructor raising this event.
     * @param viewId                     id of view whose samples have been accepted.
     * @param previousViewTrackedSamples accepted tracked samples on previous view.
     *                                   Might be null on first view.
     * @param currentViewTrackedSamples  accepted tracked samples on current view.
     */
    void onSamplesAccepted(R reconstructor, int viewId,
                           List<Sample2D> previousViewTrackedSamples,
                           List<Sample2D> currentViewTrackedSamples);

    /**
     * Called when requested samples have been rejected.
     * This method can be used to remove provided samples.
     * <p>
     * The reason of the rejection is given by the overload
     * {@link #onSamplesRejected(BaseSparseReconstructor, int, List, List, ReconstructionFailureReason,
     * RuntimeException)}, which is called right after this method.
     * <p>
     * A rejection does not end the process. It is also called for an accepted view that is withdrawn, with reason
     * {@link ReconstructionFailureReason#ADJUSTMENT_FAILED}.
     *
     * @param reconstructor              re-constructor raising this event.
     * @param viewId                     id of view whose samples have been rejected.
     * @param previousViewTrackedSamples rejected samples on previous view.
     *                                   Might be null on first view.
     * @param currentViewTrackedSamples  rejected samples on current view.
     */
    void onSamplesRejected(R reconstructor, int viewId,
                           List<Sample2D> previousViewTrackedSamples,
                           List<Sample2D> currentViewTrackedSamples);

    /**
     * Called when requested samples have been rejected, giving the reason of the rejection. It is called right after
     * {@link #onSamplesRejected(BaseSparseReconstructor, int, List, List)}.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor              re-constructor raising this event.
     * @param viewId                     id of view whose samples have been rejected.
     * @param previousViewTrackedSamples rejected samples on previous view.
     *                                   Might be null on first view.
     * @param currentViewTrackedSamples  rejected samples on current view.
     * @param reason                     reason why the samples have been rejected.
     * @param cause                      exception causing the rejection, or null when no exception was involved.
     */
    default void onSamplesRejected(final R reconstructor, final int viewId,
                                   final List<Sample2D> previousViewTrackedSamples,
                                   final List<Sample2D> currentViewTrackedSamples,
                                   final ReconstructionFailureReason reason, final RuntimeException cause) {
        // listeners that do not use the reason need not implement this method
    }

    /**
     * Called once for each accepted or rejected view, giving its statistics. It is called after the other methods of
     * this listener concerning the view, and before its local bundle adjustment. It is called again for an accepted
     * view that is withdrawn afterwards, this time as rejected.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor re-constructor raising this event.
     * @param statistics    statistics of the view.
     */
    default void onViewProcessed(final R reconstructor, final ViewStatistics statistics) {
        // listeners that do not use statistics need not implement this method
    }

    /**
     * Called when the number of consecutive rejected views, including withdrawn ones, reaches the maximum set in the
     * configuration, which is unlimited by default. It is called after the other methods of this listener concerning
     * the last rejected view, and processing goes on afterwards. It is not called again until an accepted view, a new
     * reconstruction or a reset set the count back to zero.
     * <p>
     * Implementations can call {@code startNewReconstruction()} on the re-constructor to start a new reconstruction.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor re-constructor raising this event.
     * @param rejectedViews number of consecutive rejected views.
     */
    default void onTrackingLost(final R reconstructor, final int rejectedViews) {
        // listeners that do not handle a loss of tracking need not implement this method
    }

    /**
     * Finds matches for provided samples.
     * Typically, implementations will need to search for closest points of tracked
     * points in previous view within the whole list of samples in previous view.
     * The implementation might choose to search for other matches or even include
     * samples from previous views to increase the accuracy of reconstructed
     * points.
     *
     * <p>
     * A match gives, at the same positions, samples and the ids of their views. Samples are identified by their view id
     * and {@link Sample2D#getId()}.
     * <p>
     * For the first two views, a match must name one sample of each view. For later views, a match has the sample of the
     * current view and names at least one of: a reconstructed point, by setting a
     * {@link MatchedSamples#setReconstructedPoint(ReconstructedPoint3D)} having its id, or samples of earlier views.
     * Earlier samples only require their id, so they do not need to be kept by the caller. A match naming samples of
     * two points joins them, and the oldest one remains.
     * <p>
     * A match is ignored when it names an unknown sample or point, when it has no sample or several samples of the
     * current view, or when what it would join has two different samples of the same view.
     *
     * @param reconstructor              re-constructor raising this event.
     * @param allPreviousViewSamples     all samples of the last accepted view. From the third view on, each one has the
     *                                   id of its point and its metric reconstructed point, when it has one.
     * @param previousViewTrackedSamples tracked samples on previous view.
     * @param currentViewTrackedSamples  tracked samples on current view.
     * @param previousViewId             id of previous view.
     * @param currentViewId              id of current view.
     * @param matches                    instance where matches must be stored.
     */
    void onRequestMatches(R reconstructor,
                          List<Sample2D> allPreviousViewSamples,
                          List<Sample2D> previousViewTrackedSamples,
                          List<Sample2D> currentViewTrackedSamples,
                          int previousViewId, int currentViewId,
                          List<MatchedSamples> matches);

    /**
     * Called when a fundamental matrix relating two views has been estimated.
     * This event can be used to store estimated fundamental matrix relating
     * two views.
     *
     * @param reconstructor              re-constructor raising this event.
     * @param estimatedFundamentalMatrix estimated fundamental matrix.
     */
    void onFundamentalMatrixEstimated(R reconstructor,
                                      EstimatedFundamentalMatrix estimatedFundamentalMatrix);

    /**
     * Notifies when cameras for provided matched pair of views have been
     * estimated. Cameras returned on this event are defined in a metric stratum (i.e. up to scale).
     * This event can be used to store cameras associated to such view.
     *
     * @param reconstructor  re-constructor raising this event.
     * @param previousViewId id of previous view (i.e. first view).
     * @param currentViewId  id of current view (i.e. second view).
     * @param previousCamera estimated camera for previous view.
     * @param currentCamera  estimated camera for current view.
     */
    void onMetricCameraEstimated(R reconstructor, int previousViewId, int currentViewId,
                                 EstimatedCamera previousCamera, EstimatedCamera currentCamera);

    /**
     * Called when reconstructed points have been estimated from a series of 2D
     * matches. Reconstructed points returned on this event are defined in a metric stratum (i.e. up to
     * scale).
     * This event can be used to store reconstructed points and their associated data.
     *
     * @param reconstructor re-constructor raising this event.
     * @param matches       2D matches associated to estimated reconstructed points.
     * @param points        reconstructed 3D points.
     */
    void onMetricReconstructedPointsEstimated(R reconstructor, List<MatchedSamples> matches,
                                              List<ReconstructedPoint3D> points);

    /**
     * Called when cameras for provided matched pair of views have been estimated in an Euclidean stratum
     * (when possible and up to a certain accuracy).
     * Scale is only known when the baseline between cameras is known. Otherwise, scale is arbitrary.
     *
     * @param reconstructor  re-constructor raising this event.
     * @param previousViewId id of previous view (i.e. first view).
     * @param currentViewId  id of current view (i.e. second view).
     * @param scale          estimated scale. This will typically converge to a constant value as more
     *                       views are processed. The smaller the variance of estimated scale, the more
     *                       accurate the scale will be.
     * @param previousCamera estimated camera for previous view.
     * @param currentCamera  estimated camera for current view.
     */
    void onEuclideanCameraEstimated(R reconstructor, int previousViewId,
                                    int currentViewId, double scale,
                                    EstimatedCamera previousCamera,
                                    EstimatedCamera currentCamera);

    /**
     * Called when reconstructed points have been estimated from a series of 2D matches.
     * Scale is only known when the baseline between cameras is known. Otherwise, scale is arbitrary.
     *
     * @param reconstructor re-constructor raising this event.
     * @param scale         estimated scale. This will typically converge to a constant value as more views
     *                      are processed. The smaller the variance of estimated scale, the more accurate
     *                      the scale will be.
     * @param points        reconstructed 3D points.
     */
    void onEuclideanReconstructedPointsEstimated(R reconstructor, double scale,
                                                 List<ReconstructedPoint3D> points);

    /**
     * Called when a local or final bundle adjustment gives a result. It is called for every adjustment that gives one,
     * also if nothing changes or the result cannot be used, before the other methods notifying about the adjustment and
     * before the current cameras and active points of the re-constructor are refreshed.
     * <p>
     * The result must not be modified. Keeping a reference to it keeps its cameras and points in memory.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor   re-constructor raising this event.
     * @param finalAdjustment true for the adjustment of the whole reconstruction, false for the one of the last views.
     * @param result          result of the adjustment.
     */
    default void onReconstructionAdjustmentResult(final R reconstructor, final boolean finalAdjustment,
                                                  final BundleAdjusterResult result) {
        // listeners that do not use adjustments need not implement this method
    }

    /**
     * Called when a local or final bundle adjustment has changed cameras or points. Changed values can be retrieved
     * from the re-constructor.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor   re-constructor raising this event.
     * @param finalAdjustment true for the adjustment of the whole reconstruction, false for the one of the last views.
     * @param viewIds         ids of the views whose camera has changed.
     * @param pointIds        ids of the points whose coordinates or outlier marks have changed.
     */
    default void onReconstructionAdjusted(final R reconstructor, final boolean finalAdjustment,
                                          final List<Integer> viewIds, final List<String> pointIds) {
        // listeners that do not use adjustments need not implement this method
    }

    /**
     * Called when a local or final bundle adjustment could not be run or gave a result that cannot be used, for
     * example because the adjuster rejects its configuration for the views available, because it exceeds its time
     * budget, or because it did not converge and the configuration discards such results. Cameras and points are kept
     * as they were, and the reconstruction goes on. It is not called when the reconstruction is cancelled, nor when the
     * adjustment runs but does not reduce the error.
     * <p>
     * The reason of the failure is given by the overload
     * {@link #onReconstructionAdjustmentFailed(BaseSparseReconstructor, boolean, RuntimeException)}, which is called
     * right after this method.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor   re-constructor raising this event.
     * @param finalAdjustment true for the adjustment of the whole reconstruction, false for the one of the last views.
     */
    default void onReconstructionAdjustmentFailed(final R reconstructor, final boolean finalAdjustment) {
        // listeners that do not use adjustments need not implement this method
    }

    /**
     * Called when a local or final bundle adjustment could not be run or gave a result that cannot be used, giving the
     * exception that caused it. It is called right after
     * {@link #onReconstructionAdjustmentFailed(BaseSparseReconstructor, boolean)}.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor   re-constructor raising this event.
     * @param finalAdjustment true for the adjustment of the whole reconstruction, false for the one of the last views.
     * @param cause           exception causing the failure, or null when no exception was involved.
     */
    default void onReconstructionAdjustmentFailed(final R reconstructor, final boolean finalAdjustment,
                                                  final RuntimeException cause) {
        // listeners that do not use adjustments need not implement this method
    }

    /**
     * Called when reconstruction starts.
     *
     * @param reconstructor re-constructor raising this event.
     */
    void onStart(R reconstructor);

    /**
     * Called when reconstruction stops.
     *
     * @param reconstructor re-constructor raising this event.
     */
    void onFinish(R reconstructor);

    /**
     * Called when reconstruction is cancelled before it has finished.
     *
     * @param reconstructor re-constructor raising this event.
     */
    void onCancel(R reconstructor);

    /**
     * Called when reconstruction fails. A failure ends the process. Rejected views, which include an initial pair whose
     * cameras cannot be estimated in a sequence of views, are not failures and are notified by
     * {@link #onSamplesRejected(BaseSparseReconstructor, int, List, List)}.
     * <p>
     * The reason of the failure is given by the overload
     * {@link #onFail(BaseSparseReconstructor, ReconstructionFailureReason, RuntimeException)}, which is called
     * right after this method.
     *
     * @param reconstructor re-constructor raising this event.
     */
    void onFail(R reconstructor);

    /**
     * Called when reconstruction fails, giving the reason of the failure. It is called right after
     * {@link #onFail(BaseSparseReconstructor)}.
     * <p>
     * This implementation does nothing.
     *
     * @param reconstructor re-constructor raising this event.
     * @param reason        reason why reconstruction has failed.
     * @param cause         exception causing the failure, or null when no exception was involved.
     */
    default void onFail(final R reconstructor, final ReconstructionFailureReason reason,
                        final RuntimeException cause) {
        // listeners that do not use the reason need not implement this method
    }

}
