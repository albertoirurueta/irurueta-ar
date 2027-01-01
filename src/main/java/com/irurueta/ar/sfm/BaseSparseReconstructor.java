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
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.MetricTransformation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.PointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.Function;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/**
 * Base class in charge of estimating cameras and 3D reconstructed points from sparse
 * image point correspondences for multiple views.
 * <p>
 * All accepted cameras, all reconstructed points and all samples are kept in a {@link ReconstructionStorage}, and can be
 * retrieved while views are added and after the process finishes, is cancelled or fails, until it is reset. The storage
 * keeps the metric reconstruction, and the Euclidean one is computed from it with the current scale.
 * <p>
 * Each view must give its samples an id that is unique in the view. A view with a missing or repeated sample id, or
 * whose camera cannot be estimated, is rejected, and the next one can be processed. Points are given ids that do not
 * change, except when a match joins points, in which case the oldest one remains.
 * <p>
 * A local bundle adjustment after each accepted view, and a final one before finishing, can be enabled in the
 * configuration.
 * <p>
 * The process ends with exactly one call to {@code onFinish}, {@code onCancel} or {@code onFail} of the listener. A
 * runtime exception raised by the storage, by a listener or by any step of the process makes it fail. After the process
 * ends, no more views are processed until {@link #reset()} is called.
 * <p>
 * Rejected views and failures have a {@link ReconstructionFailureReason} and, when an exception was involved, its cause,
 * which the listener receives. Those of a failure can also be obtained with {@link #getFailureReason()} and
 * {@link #getFailureCause()} until the process is reset.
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
     * Storage given to this instance.
     */
    private final ReconstructionStorage storage;

    /**
     * Adjuster of cameras and points.
     */
    private final BundleAdjuster bundleAdjuster;

    /**
     * Points and samples of the reconstruction, on the storage.
     */
    private final SparseReconstruction reconstruction;

    /**
     * Local and final adjustment of the reconstruction.
     */
    private final ReconstructionAdjustment adjustment;

    /**
     * Current estimated fundamental matrix.
     */
    private EstimatedFundamentalMatrix currentEstimatedFundamentalMatrix;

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
     * Indicates that a view is being processed, to ignore reentrant calls made by the listener.
     */
    private boolean processing;

    /**
     * Indicates that the process has finished, has been cancelled or has failed, and that it has been notified.
     */
    private boolean ended;

    /**
     * Constructor using a storage in memory and an adjuster in memory.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not provided.
     */
    protected BaseSparseReconstructor(final C configuration, final L listener) {
        this(configuration, listener, new InMemoryReconstructionStorage(), new InMemoryBundleAdjuster());
    }

    /**
     * Constructor using a given storage and the adjuster that suits it.
     * <p>
     * A {@link TemporaryFileBundleAdjuster}, which reads points and samples by blocks, is used when
     * {@link PointStorage#getMaxPointsInMemory()} or {@link SampleStorage#getMaxSamplesInMemory()} of the storage is not
     * {@link Integer#MAX_VALUE}, and an {@link InMemoryBundleAdjuster} otherwise.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @param storage       storage of cameras, points and samples, which is emptied when the process is started or
     *                      reset. Closing it is up to the caller.
     * @throws NullPointerException           if any argument is not provided.
     * @throws ReconstructionStorageException if the storage fails.
     */
    protected BaseSparseReconstructor(final C configuration, final L listener, final ReconstructionStorage storage) {
        this(configuration, listener, storage, createAdjuster(storage));
    }

    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @param storage       storage of cameras, points and samples, which is emptied when the process is started or
     *                      reset. Closing it is up to the caller.
     * @param adjuster      adjuster of cameras and points, used by the local and final adjustments.
     * @throws NullPointerException if any argument is not provided.
     */
    protected BaseSparseReconstructor(final C configuration, final L listener, final ReconstructionStorage storage,
                                      final BundleAdjuster adjuster) {
        super(configuration, listener);
        this.storage = Objects.requireNonNull(storage);
        bundleAdjuster = Objects.requireNonNull(adjuster);
        reconstruction = new SparseReconstruction(storage, new PointEstimation(configuration), configuration);
        adjustment = new ReconstructionAdjustment(adjuster, reconstruction, this::isCancelled);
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
     * Gets the storage of cameras, points and samples.
     *
     * @return the storage given to this instance.
     */
    public ReconstructionStorage getStorage() {
        return storage;
    }

    /**
     * Gets the adjuster of cameras and points.
     *
     * @return the adjuster.
     */
    public BundleAdjuster getBundleAdjuster() {
        return bundleAdjuster;
    }

    /**
     * Gets the cameras of all accepted views in a metric stratum (i.e. up to scale). Returned objects must not be
     * modified.
     *
     * @return metric cameras in ascending order of view id. A camera is only estimated once two views have been
     * accepted.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<EstimatedCamera> getMetricCameras() {
        final var guarded = reconstruction.getStorage();
        return guarded.getViewIds().stream().map(guarded::getCamera).toList();
    }

    /**
     * Gets the cameras of all accepted views in a Euclidean stratum (i.e. with actual scale). Returned objects must not
     * be modified.
     *
     * @return Euclidean cameras in ascending order of view id.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<EstimatedCamera> getEuclideanCameras() {
        return getMetricCameras().stream().map(this::createEuclideanCamera).toList();
    }

    /**
     * Gets the camera of a view in a metric stratum (i.e. up to scale). The returned object must not be modified.
     *
     * @param viewId id of a view.
     * @return the metric camera, or null if the view has no camera.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public EstimatedCamera getMetricCamera(final int viewId) {
        return reconstruction.getStorage().getCamera(viewId);
    }

    /**
     * Gets the camera of a view in a Euclidean stratum (i.e. with actual scale). The returned object must not be
     * modified.
     *
     * @param viewId id of a view.
     * @return the Euclidean camera, or null if the view has no camera.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public EstimatedCamera getEuclideanCamera(final int viewId) {
        final var camera = getMetricCamera(viewId);
        return camera != null ? createEuclideanCamera(camera) : null;
    }

    /**
     * Gets the ids of all reconstructed points.
     *
     * @return ids of the points, in the order they were created.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<String> getPointIds() {
        return reconstruction.getStorage().getPointIds();
    }

    /**
     * Gets all reconstructed points in a metric stratum (i.e. up to scale), outliers included. Returned objects must
     * not be modified.
     *
     * @return metric points, in the order they were created.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getMetricPoints() {
        return getMetricPoints(getPointIds());
    }

    /**
     * Gets reconstructed points in a metric stratum (i.e. up to scale). Returned objects must not be modified.
     *
     * @param ids ids of the points. The id of a point that was joined into another one gives that other point.
     * @return the metric point of each id, or null for unknown ids.
     * @throws NullPointerException           if ids are not provided.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getMetricPoints(final List<String> ids) {
        Objects.requireNonNull(ids);
        return reconstruction.getStorage().getPoints(ids.stream().map(reconstruction::resolvePointId).toList());
    }

    /**
     * Gets all reconstructed points in a Euclidean stratum (i.e. with actual scale), outliers included. Returned
     * objects must not be modified.
     *
     * @return Euclidean points, in the order they were created.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getEuclideanPoints() {
        return getEuclideanPoints(getPointIds());
    }

    /**
     * Gets reconstructed points in a Euclidean stratum (i.e. with actual scale). Returned objects must not be modified.
     *
     * @param ids ids of the points. The id of a point that was joined into another one gives that other point.
     * @return the Euclidean point of each id, or null for unknown ids.
     * @throws NullPointerException           if ids are not provided.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getEuclideanPoints(final List<String> ids) {
        return createEuclideanPoints(getMetricPoints(ids));
    }

    /**
     * Gets the joint covariance of some reconstructed points, which includes the correlation between them, as used by
     * {@link ReconstructionDistanceEstimator} to obtain the standard deviation of distances.
     * <p>
     * The matrix has size 3N x 3N, N being the number of ids, with the coordinates of the points in the order requested:
     * {@code x1, y1, z1, x2, ...}. Its units are those of {@link #getEuclideanPoints()}, squared. Divide it by the
     * squared {@link #getCurrentScale()} to obtain the one of {@link #getMetricPoints()}.
     * <p>
     * It is computed on each request from all views, inlier points and inlier samples of the storage, which is only
     * read, and nothing of this instance or of its adjuster changes. The stored cameras and points are taken as the
     * optimum of an adjustment with the intrinsic parameters mode of the adjuster, so it is only accurate when they are
     * close to it, which a final adjustment ensures. The residual variance is obtained from the stored state. The
     * error of the baseline, or any other error of the scale, is not included.
     *
     * @param ids ids of the points. The id of a point that was joined into another one gives that other point. Ids can
     *            be repeated, which repeats their covariances.
     * @return a new matrix with the joint covariance.
     * @throws NullPointerException           if ids or any of them are not provided.
     * @throws LockedException                if the reconstruction is running.
     * @throws IllegalArgumentException       if no id is provided or any of them is unknown.
     * @throws NotAvailableException          if a point is an outlier or cannot be determined, or if the data is not
     *                                        enough for the intrinsic parameters mode or the covariance cannot be
     *                                        computed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public Matrix getPointsJointCovariance(final List<String> ids) throws LockedException, NotAvailableException {
        Objects.requireNonNull(ids);
        ids.forEach(Objects::requireNonNull);
        if (running || processing) {
            throw new LockedException();
        }
        if (ids.isEmpty()) {
            throw new IllegalArgumentException("at least one point is required");
        }

        final var guarded = reconstruction.getStorage();
        final var pointIds = ids.stream().map(reconstruction::resolvePointId).toList();
        if (guarded.getPoints(pointIds).stream().anyMatch(Objects::isNull)) {
            throw new IllegalArgumentException("unknown point");
        }

        final var result = new StoredPointsCovariance(guarded, bundleAdjuster.getConfiguration(), isLimited(guarded))
                .compute(pointIds);
        result.multiplyByScalar(currentScale * currentScale);
        return result;
    }

    /**
     * Gets the samples of a point, outliers included. Returned objects must not be modified.
     *
     * @param pointId id of a point. The id of a point that was joined into another one gives the samples of that other
     *                point.
     * @return samples of the point in ascending order of view id, which is empty if the point is unknown.
     * @throws NullPointerException           if the id is not provided.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<Sample2D> getPointSamples(final String pointId) {
        Objects.requireNonNull(pointId);
        return reconstruction.getStorage().getPointSamples(List.of(reconstruction.resolvePointId(pointId)))
                .getFirst();
    }

    /**
     * Process one view of all the available data during the reconstruction.
     * This method can be called multiple times instead of {@link #start()} to build the
     * reconstruction step by step, one view at a time.
     * This method is useful when data is gathered on real time from a camera and the
     * number of views is unknown.
     * <p>
     * Once the process has finished, has been cancelled or has failed, or if it is cancelled before being started, this
     * method does nothing until {@link #reset()} is called. A call made by the listener while a view is being processed
     * does nothing either.
     *
     * @return true if more views can be processed, false when the process has ended. A call made by the listener while a
     * view is being processed returns true.
     */
    public boolean processOneView() {
        if (processing) {
            // reentrant call made by the listener
            return true;
        }
        if (ended || !running && isCancelled()) {
            return false;
        }

        processing = true;
        Step step;
        try {
            // a cancellation requested between two views ends the process
            step = isCancelled() ? Step.END : processStep();
        } catch (final RuntimeException e) {
            // the cause is kept, so that the failure can be diagnosed
            setFailure(e, ReconstructionFailureReason.OTHER);
            step = Step.FAIL;
        } finally {
            processing = false;
        }

        if (step == Step.CONTINUE && !isCancelled()) {
            return true;
        }

        end(step == Step.FAIL);
        return false;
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
     * no effect. It returns at once if the process has finished, has been cancelled or has failed, or if this method
     * is called by the listener while a view is being processed.
     * This method is useful when all data is available before starting the reconstruction.
     */
    public void start() {
        if (processing) {
            return;
        }

        boolean more;
        do {
            more = processOneView();
        } while (more);
    }

    /**
     * Resets this instance so that a reconstruction can be started from the beginning without cancelling
     * current one. The storage is emptied.
     *
     * @throws ReconstructionStorageException if the storage cannot be emptied, in which case the state of this instance
     *                                        is reset anyway.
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
        resetState();
        ended = false;

        currentEstimatedFundamentalMatrix = null;
        currentMetricEstimatedCamera = previousMetricEstimatedCamera = null;
        activeMetricReconstructedPoints = null;
        currentScale = DEFAULT_SCALE;
        currentEuclideanEstimatedCamera = previousEuclideanEstimatedCamera = null;
        activeEuclideanReconstructedPoints = null;

        reconstruction.clear();
    }

    /**
     * Cancels the reconstruction, including any adjustment being run.
     */
    @Override
    public void cancel() {
        super.cancel();
        bundleAdjuster.cancel();
    }

    /**
     * Called when processing one frame is successfully finished, and after an adjustment changes the reconstruction.
     * This can be done to estimate scale on those implementations where scale can be measured or is already known.
     * <p>
     * Implementations must not notify failures to the listener: when this method returns false or throws an exception,
     * the re-constructor fails and notifies the listener itself. A class out of this package cannot choose the reason:
     * returning false gives {@link ReconstructionFailureReason#POST_PROCESSING_FAILED} without a cause, and throwing a
     * {@link RuntimeException} gives the same reason with that exception as the cause.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed, false otherwise.
     * @return true if post-processing succeeded, false otherwise.
     */
    protected abstract boolean postProcessOne(boolean isInitialPairOfViews);

    /**
     * Gets the failure of the storage of this re-constructor.
     *
     * @return the first failure of the storage, or null if it has not failed.
     */
    @Override
    RuntimeException getStorageFailure() {
        return reconstruction.getStorage().getFailure();
    }

    /**
     * Starts the process if needed, and either processes one view or completes the reconstruction when there are no
     * more views.
     *
     * @return what must be done next.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Step processStep() {
        if (!running) {
            reset();
            running = true;

            //noinspection unchecked
            notifyListener(() -> listener.onStart((R) this));
        }

        //noinspection unchecked
        if (!requestListener(() -> listener.hasMoreViewsAvailable((R) this))) {
            final var adjust = configuration.isFinalAdjustmentEnabled() && getViewCount() >= MIN_NUMBER_OF_VIEWS
                    && !isCancelled();
            return !adjust || adjust(true) ? Step.END : Step.FAIL;
        }

        final var outcome = processView();
        if (outcome == ViewOutcome.FAILED) {
            return Step.FAIL;
        }

        if (outcome == ViewOutcome.ACCEPTED) {
            addProcessedViews(1);

            final var adjust = configuration.isLocalAdjustmentEnabled() && getViewCount() >= MIN_NUMBER_OF_VIEWS
                    && !isCancelled();
            if (adjust && !adjust(false)) {
                return Step.FAIL;
            }
        }

        return Step.CONTINUE;
    }

    /**
     * Ends the process and notifies the listener.
     *
     * @param failure true if the process has failed.
     */
    private void end(final boolean failure) {
        running = false;
        ended = true;

        if (failure) {
            // read before notifying, since the listener can reset this instance
            final var reason = getFailureReason();
            final var cause = getFailureCause();
            failed = true;
            //noinspection unchecked
            listener.onFail((R) this);
            //noinspection unchecked
            listener.onFail((R) this, reason, cause);
        } else if (isCancelled()) {
            //noinspection unchecked
            listener.onCancel((R) this);
        } else {
            setFinished(true);
            //noinspection unchecked
            listener.onFinish((R) this);
        }
    }

    /**
     * Requests the samples of a new view and processes them.
     *
     * @return outcome of the view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ViewOutcome processView() {
        final var viewId = getViewCount();

        previousViewTrackedSamples = new ArrayList<>();
        currentViewTrackedSamples = new ArrayList<>();
        currentViewNewlySpawnedSamples = new ArrayList<>();
        //noinspection unchecked
        notifyListener(() -> listener.onRequestSamples((R) this, lastViewId(viewId), viewId,
                previousViewTrackedSamples, currentViewTrackedSamples, currentViewNewlySpawnedSamples));

        final var viewSamples = Stream.concat(currentViewTrackedSamples.stream(),
                currentViewNewlySpawnedSamples.stream()).toList();
        viewSamples.stream().filter(Objects::nonNull).forEach(sample -> sample.setViewId(viewId));
        final var validIds = SparseReconstruction.hasValidIds(viewSamples);

        if (viewId == 0) {
            currentEstimatedFundamentalMatrix = null;
            // for first view we simply keep samples (if enough are provided)
            return validIds ? processFirstView(viewSamples)
                    : reject(ReconstructionFailureReason.INVALID_SAMPLES_OR_MATCHES, null);
        }
        if (!validIds) {
            return reject(ReconstructionFailureReason.INVALID_SAMPLES_OR_MATCHES, null);
        }

        final var samplesById = viewSamples.stream().collect(Collectors.toMap(
                Sample2D::getId, Function.identity(), (first, second) -> second, LinkedHashMap::new));
        return viewId == 1 ? processSecondView(samplesById) : processAdditionalView(samplesById);
    }

    /**
     * Processes data for first view.
     *
     * @param viewSamples samples of the view, with valid ids.
     * @return outcome of the view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ViewOutcome processFirstView(final List<Sample2D> viewSamples) {
        if (!FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewTrackedSamples)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), null);
        }

        notifySamplesAccepted();
        // the camera of the first view is stored once the second view is accepted
        reconstruction.acceptSamples(getViewCount(), viewSamples);
        return ViewOutcome.ACCEPTED;
    }

    /**
     * Processes data for second view.
     *
     * @param viewSamples samples of the view by id.
     * @return outcome of the view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ViewOutcome processSecondView(final Map<String, Sample2D> viewSamples) {
        if (!FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewTrackedSamples)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), null);
        }

        final var viewId = getViewCount();
        final var previousViewId = lastViewId(viewId);

        // matching is up to listener implementation
        final var requestedMatches = new ArrayList<MatchedSamples>();
        final var firstViewSamples = reconstruction.getStorage().getViewSamples(previousViewId);
        final var previousSamples = firstViewSamples.stream().map(Sample2D::shallowCopyWithoutPoint)
                .collect(Collectors.toCollection(ArrayList::new));
        //noinspection unchecked
        notifyListener(() -> listener.onRequestMatches((R) this, previousSamples, previousViewTrackedSamples,
                currentViewTrackedSamples, previousViewId, viewId, requestedMatches));
        final var matches = createInitialMatches(requestedMatches, firstViewSamples, viewSamples);

        // if enough matches are retrieved, attempt to compute fundamental matrix
        if (!FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_MATCHES), null);
        }
        final var fundamentalMatrix = estimateFundamentalMatrix(matches, previousViewId, viewId, true);
        if (fundamentalMatrix.isFailure()) {
            return reject(fundamentalMatrix.reason(), fundamentalMatrix.cause());
        }
        currentEstimatedFundamentalMatrix = fundamentalMatrix.value();

        notifySamplesAccepted();
        //noinspection unchecked
        notifyListener(() -> listener.onFundamentalMatrixEstimated((R) this, currentEstimatedFundamentalMatrix));

        final var initialCameras = estimateInitialCamerasAndPoints(matches, previousViewId, viewId);
        if (initialCameras.isFailure()) {
            setFailure(initialCameras.reason(), initialCameras.cause());
            return ViewOutcome.FAILED;
        }
        final var estimation = initialCameras.value();

        final var points = reconstruction.addInitialPoints(
                estimation, firstViewSamples, List.copyOf(viewSamples.values()), matches);
        // the stored cameras are read, since they have their covariances
        previousMetricEstimatedCamera = reconstruction.getStorage().getCamera(previousViewId);
        currentMetricEstimatedCamera = reconstruction.getStorage().getCamera(viewId);

        final var activePoints = readPoints(points.stream().map(ReconstructedPoint3D::getId).toList());
        final var pointsById = byId(activePoints);
        final var storedSamples = reconstruction.getStorage().getViewSamples(viewId).stream()
                .collect(Collectors.toMap(Sample2D::getId, Function.identity()));
        for (final var match : matches) {
            final var sampleId = match.getSamples()[1].getId();
            match.setReconstructedPoint(pointsById.get(storedSamples.get(sampleId).getPointId()));
        }
        activeMetricReconstructedPoints = activePoints;

        //noinspection unchecked
        notifyListener(() -> listener.onMetricCameraEstimated((R) this, previousViewId, viewId,
                previousMetricEstimatedCamera, currentMetricEstimatedCamera));
        //noinspection unchecked
        notifyListener(() -> listener.onMetricReconstructedPointsEstimated((R) this, matches,
                activeMetricReconstructedPoints));

        return completeView(true);
    }

    /**
     * Processes data for one additional view.
     *
     * @param viewSamples samples of the view by id.
     * @return outcome of the view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ViewOutcome processAdditionalView(final Map<String, Sample2D> viewSamples) {
        final var viewId = getViewCount();
        final var previousViewId = lastViewId(viewId);

        final var matches = new ArrayList<MatchedSamples>();
        final var previousSamples = createStoredViewSamples(previousViewId);
        //noinspection unchecked
        notifyListener(() -> listener.onRequestMatches((R) this, previousSamples, previousViewTrackedSamples,
                currentViewTrackedSamples, previousViewId, viewId, matches));

        final var validMatches = new ArrayList<ValidMatch>();
        for (final var match : matches) {
            final var resolution = reconstruction.resolve(match, viewId, viewSamples);
            if (resolution != null) {
                validMatches.add(new ValidMatch(match, resolution));
            }
        }

        final var additionalCamera = estimateAdditionalCamera(validMatches, viewId);
        if (additionalCamera.isFailure()) {
            return reject(additionalCamera.reason(), additionalCamera.cause());
        }
        final var estimation = additionalCamera.value();

        notifySamplesAccepted();

        final var camera = new EstimatedCamera();
        camera.setCamera(estimation.camera());
        camera.setViewId(viewId);
        camera.setCovariance(estimation.covariance());
        reconstruction.acceptView(camera, List.copyOf(viewSamples.values()));

        previousMetricEstimatedCamera = currentMetricEstimatedCamera;
        currentMetricEstimatedCamera = camera;

        // notify camera estimation
        //noinspection unchecked
        notifyListener(() -> listener.onMetricCameraEstimated((R) this, previousViewId, viewId,
                previousMetricEstimatedCamera, currentMetricEstimatedCamera));

        // reconstruct all matches and refine existing reconstructed points
        final var usedMatches = applyMatches(validMatches, viewId, viewSamples);

        // notify reconstruction update
        //noinspection unchecked
        notifyListener(() -> listener.onMetricReconstructedPointsEstimated((R) this, usedMatches,
                activeMetricReconstructedPoints));

        return completeView(false);
    }

    /**
     * Estimates the camera of an additional view from the inlier points named by its matches.
     *
     * @param validMatches matches that can be applied.
     * @param viewId       id of the view.
     * @return outcome holding the estimation, or why the camera cannot be estimated.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private StepOutcome<AdditionalCameraEstimation.Result> estimateAdditionalCamera(
            final List<ValidMatch> validMatches, final int viewId) {
        final var points3D = new ArrayList<Point3D>();
        final var points2D = new ArrayList<Point2D>();
        final var sampleCovariances = new ArrayList<Matrix>();
        final var scores = new ArrayList<Double>();
        for (final var validMatch : validMatches) {
            // one point for each match
            final var pointIds = validMatch.resolution().pointIds();
            final var point = reconstruction.getStorage().getPoints(pointIds).stream()
                    .filter(candidate -> candidate.isInlier() && candidate.getPoint() != null)
                    .findFirst();
            if (point.isPresent()) {
                points3D.add(point.get().getPoint());
                points2D.add(validMatch.resolution().newSample().getPoint());
                sampleCovariances.add(validMatch.resolution().newSample().getCovariance());
                scores.add(validMatch.match().getQualityScore());
            }
        }

        if (!hasEnoughSamplesOrMatchesForCameraEstimation(points3D.size())) {
            return StepOutcome.failure(ReconstructionFailureReason.NOT_ENOUGH_MATCHES, null);
        }

        // the fundamental matrix of a view only becomes the current one when the view is accepted
        final var previousFundamentalMatrix = currentEstimatedFundamentalMatrix;
        var fundamentalMatrixEstimated = false;
        PinholeCameraIntrinsicParameters intrinsicParameters = null;
        RuntimeException intrinsicsCause = null;
        if (configuration.getUseEPnPForAdditionalCamerasEstimation()) {
            // EPnP requires knowledge of camera intrinsics
            final var pairs = configuration.getUseDAQForAdditionalCamerasIntrinsics()
                    || configuration.getUseDIACForAdditionalCamerasIntrinsics()
                    ? createPairMatches(validMatches, viewId) : List.<MatchedSamples>of();
            if (FundamentalMatrixEstimation.hasEnoughMatches(configuration, pairs)) {
                // compute fundamental matrix to estimate intrinsics
                final var fundamentalMatrix = estimateFundamentalMatrix(pairs, lastViewId(viewId), viewId, false);
                if (fundamentalMatrix.isFailure()) {
                    return StepOutcome.failure(ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED,
                            fundamentalMatrix.cause());
                }
                currentEstimatedFundamentalMatrix = fundamentalMatrix.value();
                fundamentalMatrixEstimated = true;

                // use fundamental matrix to estimate intrinsics using DIAC or DAQ
                final var intrinsics = configuration.getUseDIACForAdditionalCamerasIntrinsics()
                        ? AdditionalCameraEstimation.estimateIntrinsicsDIAC(configuration,
                        currentEstimatedFundamentalMatrix)
                        : AdditionalCameraEstimation.estimateIntrinsicsDAQ(configuration,
                        currentEstimatedFundamentalMatrix);
                intrinsicParameters = intrinsics.value();
                intrinsicsCause = intrinsics.cause();
            } else {
                // use configuration provided intrinsics
                intrinsicParameters = configuration.getAdditionalCamerasIntrinsics();
            }
        }

        final var method = configuration.getAdditionalCamerasRobustEstimationMethod();
        final var qualityScores = method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS
                ? scores.stream().mapToDouble(Double::doubleValue).toArray() : null;
        final var result = AdditionalCameraEstimation.estimate(configuration, points3D, points2D, sampleCovariances,
                qualityScores, intrinsicParameters);
        if (result.isFailure()) {
            currentEstimatedFundamentalMatrix = previousFundamentalMatrix;
            // a camera that cannot be estimated for lack of intrinsic parameters has their cause
            return intrinsicsCause != null ? StepOutcome.failure(result.reason(), intrinsicsCause) : result;
        }
        if (fundamentalMatrixEstimated) {
            //noinspection unchecked
            notifyListener(() -> listener.onFundamentalMatrixEstimated((R) this, currentEstimatedFundamentalMatrix));
        }
        return result;
    }

    /**
     * Creates the matches between the last accepted view and a new one, which are used to estimate a fundamental matrix.
     *
     * @param validMatches matches that can be applied.
     * @param viewId       id of the new view.
     * @return a match for each given one that names a sample on the last accepted view, or a point having one.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<MatchedSamples> createPairMatches(final List<ValidMatch> validMatches, final int viewId) {
        final var previousViewId = lastViewId(viewId);
        final var result = new ArrayList<MatchedSamples>();
        for (final var validMatch : validMatches) {
            final var resolution = validMatch.resolution();
            // a match can name a point only, whose samples are then used
            Stream.concat(resolution.earlierSamples().stream(),
                            reconstruction.getStorage().getPointSamples(resolution.pointIds()).stream()
                                    .flatMap(List::stream))
                    .filter(sample -> sample.getViewId() == previousViewId)
                    .findFirst()
                    .ifPresent(sample -> result.add(createPairMatch(validMatch.match(),
                            Sample2D.shallowCopyWithoutPoint(sample), resolution.newSample())));
        }
        return result;
    }

    /**
     * Creates the matches of the initial pair of views, using only the matches that name a known sample of each view.
     *
     * @param requestedMatches matches given by the listener.
     * @param firstViewSamples stored samples of the first view.
     * @param viewSamples      samples of the second view by id.
     * @return matches having the known samples of both views.
     */
    private List<MatchedSamples> createInitialMatches(
            final List<MatchedSamples> requestedMatches, final List<Sample2D> firstViewSamples,
            final Map<String, Sample2D> viewSamples) {
        final var previousSamples = firstViewSamples.stream()
                .collect(Collectors.toMap(Sample2D::getId, Function.identity()));

        final var result = new ArrayList<MatchedSamples>();
        for (final var match : requestedMatches) {
            final var previous = findSample(match, 0, previousSamples);
            final var current = findSample(match, 1, viewSamples);
            if (previous != null && current != null) {
                result.add(createPairMatch(match, Sample2D.shallowCopyWithoutPoint(previous), current));
            }
        }
        return result;
    }

    /**
     * Applies the matches of an accepted additional view, and updates the active points and the reconstructed point of
     * each match.
     *
     * @param validMatches matches that can be applied.
     * @param viewId       id of the view.
     * @param viewSamples  samples of the view by id.
     * @return the applied matches.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<MatchedSamples> applyMatches(
            final List<ValidMatch> validMatches, final int viewId, final Map<String, Sample2D> viewSamples) {
        final var pointIds = new ArrayList<String>(validMatches.size());
        for (final var validMatch : validMatches) {
            final var point = reconstruction.applyMatch(validMatch.match(), viewId, viewSamples);
            pointIds.add(point != null ? point.getId() : null);
        }

        // a later match can have joined a point into another one
        pointIds.replaceAll(id -> id != null ? reconstruction.resolvePointId(id) : null);
        final var viewPointIds = pointIds.stream().filter(Objects::nonNull).distinct().toList();
        // covariances are computed as one step, before points are read for listeners
        reconstruction.updatePointCovariances(viewPointIds);
        activeMetricReconstructedPoints = readPoints(viewPointIds);
        final var pointsById = byId(activeMetricReconstructedPoints);

        final var result = new ArrayList<MatchedSamples>(validMatches.size());
        for (var i = 0; i < validMatches.size(); i++) {
            final var match = validMatches.get(i).match();
            match.setReconstructedPoint(pointsById.get(pointIds.get(i)));
            result.add(match);
        }
        return result;
    }

    /**
     * Post-processes an accepted view and notifies the Euclidean reconstruction.
     *
     * @param isInitialPairOfViews true if the initial pair of views is being processed.
     * @return outcome of the view.
     */
    private ViewOutcome completeView(final boolean isInitialPairOfViews) {
        if (!runPostProcessing(() -> postProcessOne(isInitialPairOfViews))) {
            return ViewOutcome.FAILED;
        }

        final var viewId = getViewCount();
        //noinspection unchecked
        notifyListener(() -> listener.onEuclideanCameraEstimated((R) this, lastViewId(viewId), viewId, currentScale,
                previousEuclideanEstimatedCamera, currentEuclideanEstimatedCamera));
        //noinspection unchecked
        notifyListener(() -> listener.onEuclideanReconstructedPointsEstimated((R) this, currentScale,
                activeEuclideanReconstructedPoints));
        return ViewOutcome.ACCEPTED;
    }

    /**
     * Runs an adjustment and notifies its result and its failure. Then, if anything changes, refreshes the current
     * cameras and active points and notifies it.
     *
     * @param finalAdjustment true to adjust the whole reconstruction, false to adjust the last views.
     * @return false if post-processing the adjusted reconstruction fails, true otherwise.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private boolean adjust(final boolean finalAdjustment) {
        final var changes = finalAdjustment
                ? adjustment.adjustAll() : adjustment.adjustLocal(configuration.getLocalAdjustmentViews());
        final var result = changes.result();
        if (result != null) {
            //noinspection unchecked
            notifyListener(() -> listener.onReconstructionAdjustmentResult((R) this, finalAdjustment, result));
        }
        if (changes.failed()) {
            //noinspection unchecked
            notifyListener(() -> listener.onReconstructionAdjustmentFailed((R) this, finalAdjustment));
            //noinspection unchecked
            notifyListener(() -> listener.onReconstructionAdjustmentFailed((R) this, finalAdjustment,
                    changes.cause()));
        }
        if (changes.isEmpty()) {
            return true;
        }

        final var viewCount = getViewCount();
        previousMetricEstimatedCamera = reconstruction.getStorage().getCamera(viewCount - 2);
        currentMetricEstimatedCamera = reconstruction.getStorage().getCamera(viewCount - 1);
        activeMetricReconstructedPoints = readPoints(
                activeMetricReconstructedPoints.stream().map(ReconstructedPoint3D::getId).toList());
        if (!runPostProcessing(() -> postProcessOne(false))) {
            return false;
        }

        //noinspection unchecked
        notifyListener(() -> listener.onReconstructionAdjusted((R) this, finalAdjustment, changes.viewIds(),
                changes.pointIds()));
        return true;
    }

    /**
     * Notifies that samples of current view have been accepted and keeps its tracked samples.
     */
    private void notifySamplesAccepted() {
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesAccepted((R) this, getViewCount(), previousViewTrackedSamples,
                currentViewTrackedSamples));

        previousViewTrackedSamples = currentViewTrackedSamples;
    }

    /**
     * Notifies that samples of current view have been rejected.
     *
     * @param reason why the view is rejected.
     * @param cause  exception that made the view be rejected, or null if no exception was involved.
     * @return outcome of a rejected view.
     */
    private ViewOutcome reject(final ReconstructionFailureReason reason, final RuntimeException cause) {
        // read before notifying, since the listener can reset this instance
        final var viewId = getViewCount();
        final var previousSamples = previousViewTrackedSamples;
        final var currentSamples = currentViewTrackedSamples;
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, viewId, previousSamples, currentSamples));
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, viewId, previousSamples, currentSamples, reason,
                cause));
        return ViewOutcome.REJECTED;
    }

    /**
     * Reads the stored samples of a view, along with the reconstructed point of each one of them.
     *
     * @param viewId id of an accepted view.
     * @return copies of the samples, which can be modified.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<Sample2D> createStoredViewSamples(final int viewId) {
        final var samples = reconstruction.getStorage().getViewSamples(viewId).stream()
                .map(Sample2D::shallowCopyWithoutPoint)
                .collect(Collectors.toCollection(ArrayList::new));
        final var pointsById = byId(readPoints(
                samples.stream().map(Sample2D::getPointId).filter(Objects::nonNull).distinct().toList()));
        samples.forEach(sample -> sample.setReconstructedPoint(pointsById.get(sample.getPointId())));
        return samples;
    }

    /**
     * Reads stored points.
     *
     * @param ids ids of existing points.
     * @return copies of the points, so that stored instances cannot be modified.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<ReconstructedPoint3D> readPoints(final List<String> ids) {
        return reconstruction.getStorage().getPoints(ids).stream()
                .map(SparseReconstruction::copy)
                .collect(Collectors.toCollection(ArrayList::new));
    }

    /**
     * Creates the Euclidean camera of a metric one.
     *
     * @param camera metric camera.
     * @return the Euclidean camera, which is the given one if the current scale is 1.
     * @throws IllegalStateException if the camera cannot be transformed.
     */
    private EstimatedCamera createEuclideanCamera(final EstimatedCamera camera) {
        if (Double.compare(currentScale, DEFAULT_SCALE) == 0) {
            return camera;
        }

        try {
            return EuclideanReconstruction.createCamera(camera,
                    new MetricTransformation3D(currentScale).transformAndReturnNew(camera.getCamera()),
                    currentScale);
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates the Euclidean points of metric ones.
     *
     * @param points metric points, which can contain null elements.
     * @return the Euclidean points, which are the given ones if the current scale is 1.
     * @throws IllegalStateException if any point cannot be transformed.
     */
    private List<ReconstructedPoint3D> createEuclideanPoints(final List<ReconstructedPoint3D> points) {
        if (Double.compare(currentScale, DEFAULT_SCALE) == 0) {
            return points;
        }

        try {
            final var transformation = new MetricTransformation3D(currentScale);
            final var result = new ArrayList<ReconstructedPoint3D>(points.size());
            for (final var point : points) {
                result.add(point != null
                        ? EuclideanReconstruction.createPoints(List.of(point), transformation, currentScale).getFirst()
                        : null);
            }
            return result;
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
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
     * Estimates a fundamental matrix for provided newMatches, trying a general scene and a planar one, as allowed by
     * the configuration.
     *
     * @param newMatches           pairs of newMatches to find fundamental matrix.
     * @param viewId1              id of first view being related by estimated fundamental matrix.
     * @param viewId2              id of second view being related by estimated fundamental matrix.
     * @param isInitialPairOfViews true if fundamental matrix needs to be estimated for the initial
     *                             pair of views, false otherwise.
     * @return outcome of the estimation.
     */
    private StepOutcome<EstimatedFundamentalMatrix> estimateFundamentalMatrix(
            final List<MatchedSamples> newMatches, final int viewId1, final int viewId2,
            final boolean isInitialPairOfViews) {
        return FundamentalMatrixEstimation.estimate(configuration,
                collectMatches(newMatches, viewId1, viewId2, isInitialPairOfViews), viewId1, viewId2,
                () -> new PinholeCameraIntrinsicParameters[]{
                        configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic1()});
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
     * @param matches        matches of the initial pair of views, whose reconstructed points are set.
     * @param previousViewId id of the first view.
     * @param currentViewId  id of the second view.
     * @return outcome holding the cameras and points, or the cause why they cannot be estimated.
     */
    private StepOutcome<InitialCamerasEstimation.Result> estimateInitialCamerasAndPoints(
            final List<MatchedSamples> matches, final int previousViewId, final int currentViewId) {
        final var settings = new InitialCamerasEstimation.Settings(configuration.getInitialCamerasAspectRatio(),
                configuration.getPrincipalPointX(), configuration.getPrincipalPointY(),
                configuration.getInitialCamerasCorrectorType(),
                configuration.getInitialCamerasMarkValidTriangulatedPoints(),
                configuration.getDaqUseHomogeneousPointTriangulator());
        final var wiring = new InitialCamerasEstimation.Wiring(matches, previousViewId, currentViewId);
        return switch (configuration.getInitialCamerasEstimatorMethod()) {
            case ESSENTIAL_MATRIX -> InitialCamerasEstimation.estimateEssential(currentEstimatedFundamentalMatrix,
                    configuration.getInitialIntrinsic1(), configuration.getInitialIntrinsic2(), settings, wiring);
            case DUAL_IMAGE_OF_ABSOLUTE_CONIC ->
                    InitialCamerasEstimation.estimateDIAC(currentEstimatedFundamentalMatrix, settings, wiring);
            case DUAL_ABSOLUTE_QUADRIC ->
                    InitialCamerasEstimation.estimateDAQ(currentEstimatedFundamentalMatrix, settings, wiring);
            default -> InitialCamerasEstimation.estimateDAQAndEssential(currentEstimatedFundamentalMatrix, settings,
                    wiring);
        };
    }

    /**
     * Gets the id of the last accepted view before a new one.
     *
     * @param viewId id of the new view.
     * @return id of the last accepted view, or zero for the first view.
     */
    private static int lastViewId(final int viewId) {
        return Math.max(viewId - 1, 0);
    }

    /**
     * Indexes points by id.
     *
     * @param points points with different ids.
     * @return a map of the points by id.
     */
    private static Map<String, ReconstructedPoint3D> byId(final List<ReconstructedPoint3D> points) {
        return points.stream().collect(Collectors.toMap(ReconstructedPoint3D::getId, Function.identity()));
    }

    /**
     * Finds the sample that a match of the initial pair names on a view.
     *
     * @param match       a match.
     * @param viewId      id of the view.
     * @param viewSamples samples of the view by id.
     * @return the sample of the view, or null if the match does not relate two views or names no sample of the view
     * having coordinates.
     */
    private static Sample2D findSample(
            final MatchedSamples match, final int viewId, final Map<String, Sample2D> viewSamples) {
        if (match == null || match.getSamples() == null || match.getViewIds() == null
                || match.getSamples().length != MIN_NUMBER_OF_VIEWS
                || match.getViewIds().length != MIN_NUMBER_OF_VIEWS) {
            return null;
        }

        final var position = FundamentalMatrixEstimation.getPositionForViewId(match.getViewIds(), viewId);
        final var named = position < 0 ? null : match.getSamples()[position];
        final var sample = named != null && named.getId() != null ? viewSamples.get(named.getId()) : null;
        return sample != null && sample.getPoint() != null ? sample : null;
    }

    /**
     * Creates a match between two views.
     *
     * @param match    match whose quality score and inliers are kept.
     * @param previous sample of the earlier view.
     * @param current  sample of the later view.
     * @return the match, having no reconstructed point.
     */
    private static MatchedSamples createPairMatch(
            final MatchedSamples match, final Sample2D previous, final Sample2D current) {
        final var result = new MatchedSamples();
        result.setSamples(new Sample2D[]{previous, current});
        result.setViewIds(new int[]{previous.getViewId(), current.getViewId()});
        result.setQualityScore(match.getQualityScore());
        result.setInliers(match.getInliers());
        return result;
    }

    /**
     * Creates the adjuster that suits a storage.
     *
     * @param storage storage of the reconstruction.
     * @return an adjuster by blocks if the storage limits the points or samples that it keeps in memory, otherwise an
     * adjuster in memory.
     * @throws NullPointerException           if storage is null.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private static BundleAdjuster createAdjuster(final ReconstructionStorage storage) {
        return isLimited(storage) ? new TemporaryFileBundleAdjuster() : new InMemoryBundleAdjuster();
    }

    /**
     * Indicates whether a storage limits the data that it keeps in memory, in which case adjustments work by blocks.
     *
     * @param storage storage of the reconstruction.
     * @return true if it limits the points or the samples that it keeps in memory.
     * @throws NullPointerException           if storage is null.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private static boolean isLimited(final ReconstructionStorage storage) {
        return storage.getMaxPointsInMemory() != Integer.MAX_VALUE
                || storage.getMaxSamplesInMemory() != Integer.MAX_VALUE;
    }

    /**
     * What must be done after a step of the process.
     */
    private enum Step {
        /**
         * More views can be processed.
         */
        CONTINUE,
        /**
         * The process has no more views or has been cancelled.
         */
        END,
        /**
         * The process has failed.
         */
        FAIL
    }

    /**
     * Outcome of processing a view.
     */
    private enum ViewOutcome {
        /**
         * The view has been accepted.
         */
        ACCEPTED,
        /**
         * The view has been rejected, and the next one can be processed.
         */
        REJECTED,
        /**
         * The process cannot go on.
         */
        FAILED
    }

    /**
     * A match of an additional view that can be applied.
     *
     * @param match      match given by the listener.
     * @param resolution what the match refers to.
     */
    private record ValidMatch(MatchedSamples match, SparseReconstruction.Resolution resolution) {
    }
}
