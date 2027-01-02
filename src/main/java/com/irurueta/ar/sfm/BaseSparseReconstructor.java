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
import com.irurueta.sorting.Sorter;

import java.util.ArrayList;
import java.util.Collection;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;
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
 * whose camera cannot be estimated, is rejected, and the next one can be processed. A second view is also rejected when
 * no usable initial cameras can be estimated with the first one, or when there is not enough parallax between both, as
 * happens when the camera only rotates. The following view is then tried as the second one. Points are given ids that
 * do not change, except when a match joins points, in which case the oldest one remains.
 * <p>
 * The configuration can require a minimum quality of additional views: of their camera, and of the number of points
 * that they create or update. A view that does not reach it is rejected and changes nothing, except that the ids of the
 * points that it had created are not reused. Statistics of every accepted or rejected view are given to the listener.
 * <p>
 * A local bundle adjustment after each accepted view, and a final one before finishing, can be enabled in the
 * configuration. The configuration can also limit the number of consecutive local adjustments that fail. When it is
 * reached, the last view is withdrawn: its changes are undone and it is notified as rejected with
 * {@link ReconstructionFailureReason#ADJUSTMENT_FAILED}, so that the following view gets its id. The ids of the points
 * that it had created are not reused either.
 * <p>
 * Rejected views, including withdrawn ones, do not end the process. When the number of consecutive ones reaches the
 * maximum set in the configuration, the listener is told that tracking is lost, and processing goes on.
 * <p>
 * The process ends with exactly one call to {@code onFinish}, {@code onCancel} or {@code onFail} of the listener. A
 * runtime exception raised by the storage, by a listener or by any step of the process makes it fail. After the process
 * ends, no more views are processed until {@link #reset()} is called.
 * <p>
 * A new reconstruction can be started with {@link #startNewReconstruction()}, for instance when tracking is lost. The
 * previous ones are kept in the same storage and can be read with {@link #getPreviousReconstructions()} until the process
 * is reset. Ids of views and points are not repeated among reconstructions, and matches that name a sample or a point of
 * a previous reconstruction are ignored. A match naming a view of a previous reconstruction is ignored as a whole, even
 * if it also names views of the current one, so listeners that keep tracks across a restart must trim them to the views
 * of the current reconstruction. Each reconstruction has its own scale. Methods that receive no view or point id give
 * data of the current reconstruction, and those that receive them work for any reconstruction.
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
     * Tracked samples of the previous view that were given with the samples of the last requested view, which are kept
     * in case the view is withdrawn.
     */
    private List<Sample2D> requestedPreviousViewSamples;

    /**
     * Statistics of the last accepted or rejected view.
     */
    private ViewStatistics lastViewStatistics;

    /**
     * Number of local adjustments that have failed in a row.
     */
    private int consecutiveFailedLocalAdjustments;

    /**
     * Number of views that have been rejected or withdrawn in a row.
     */
    private int consecutiveRejectedViews;

    /**
     * Indicates that a new reconstruction has been requested and not yet started.
     */
    private boolean newReconstructionRequested;

    /**
     * Number of times that this instance has been reset, which tells apart the reconstructions that no longer exist.
     */
    private int resetCount;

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
     * Gets the cameras of all accepted views of the current reconstruction in a metric stratum (i.e. up to scale).
     * Returned objects must not be modified.
     *
     * @return metric cameras in ascending order of view id. A camera is only estimated once two views have been
     * accepted.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<EstimatedCamera> getMetricCameras() {
        final var guarded = reconstruction.getStorage();
        return reconstruction.getViewIds().stream().map(guarded::getCamera).toList();
    }

    /**
     * Gets the cameras of all accepted views of the current reconstruction in a Euclidean stratum (i.e. with actual
     * scale). Returned objects must not be modified.
     *
     * @return Euclidean cameras in ascending order of view id, which is empty if the process has failed with
     * {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE}, since the reconstruction has no scale.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<EstimatedCamera> getEuclideanCameras() {
        return getEuclideanScale(Optional.empty()).isPresent()
                ? getMetricCameras().stream().map(camera -> createEuclideanCamera(camera, currentScale)).toList()
                : List.of();
    }

    /**
     * Gets the camera of a view in a metric stratum (i.e. up to scale). The returned object must not be modified.
     *
     * @param viewId id of a view of any reconstruction.
     * @return the metric camera, or null if the view has no camera.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public EstimatedCamera getMetricCamera(final int viewId) {
        return reconstruction.getStorage().getCamera(viewId);
    }

    /**
     * Gets the camera of a view in a Euclidean stratum (i.e. with the actual scale of its reconstruction). The returned
     * object must not be modified.
     *
     * @param viewId id of a view of any reconstruction.
     * @return the Euclidean camera, or null if the view has no camera or its reconstruction has no scale because the
     * process has failed with {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE}.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public EstimatedCamera getEuclideanCamera(final int viewId) {
        final var camera = getMetricCamera(viewId);
        if (camera == null) {
            return null;
        }

        final var scale = getEuclideanScale(findViewRange(reconstruction.getClosedReconstructions(), viewId));
        return scale.isPresent() ? createEuclideanCamera(camera, scale.getAsDouble()) : null;
    }

    /**
     * Gets the ids of all reconstructed points of the current reconstruction.
     *
     * @return ids of the points, in the order they were created.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<String> getPointIds() {
        return reconstruction.getPointIds();
    }

    /**
     * Gets all reconstructed points of the current reconstruction in a metric stratum (i.e. up to scale), outliers
     * included. Returned objects must not be modified.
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
     * @param ids ids of points of any reconstruction. The id of a point that was joined into another one gives that
     *            other point.
     * @return the metric point of each id, or null for unknown ids.
     * @throws NullPointerException           if ids are not provided.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getMetricPoints(final List<String> ids) {
        Objects.requireNonNull(ids);
        return reconstruction.getStorage().getPoints(ids.stream().map(reconstruction::resolvePointId).toList());
    }

    /**
     * Gets all reconstructed points of the current reconstruction in a Euclidean stratum (i.e. with actual scale),
     * outliers included. Returned objects must not be modified.
     *
     * @return Euclidean points, in the order they were created, which is empty if the process has failed with
     * {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE}, since the reconstruction has no scale.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getEuclideanPoints() {
        return getEuclideanScale(Optional.empty()).isPresent()
                ? createEuclideanPoints(getMetricPoints(), currentScale) : List.of();
    }

    /**
     * Gets reconstructed points in a Euclidean stratum (i.e. with the actual scale of the reconstruction of each one).
     * Returned objects must not be modified.
     *
     * @param ids ids of points of any reconstruction. The id of a point that was joined into another one gives that
     *            other point.
     * @return the Euclidean point of each id, or null for unknown ids and for points of a reconstruction that has no
     * scale because the process has failed with {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE}.
     * @throws NullPointerException           if ids are not provided.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public List<ReconstructedPoint3D> getEuclideanPoints(final List<String> ids) {
        final var points = getMetricPoints(ids);
        final var ranges = reconstruction.getClosedReconstructions();
        return points.stream()
                .map(point -> {
                    if (point == null) {
                        return null;
                    }
                    final var scale = getEuclideanScale(findPointRange(ranges, point.getId()));
                    return scale.isPresent()
                            ? createEuclideanPoints(List.of(point), scale.getAsDouble()).getFirst() : null;
                })
                .collect(Collectors.toCollection(ArrayList::new));
    }

    /**
     * Gets the joint covariance of some reconstructed points, which includes the correlation between them, as used by
     * {@link ReconstructionDistanceEstimator} to obtain the standard deviation of distances.
     * <p>
     * The matrix has size 3N x 3N, N being the number of ids, with the coordinates of the points in the order requested:
     * {@code x1, y1, z1, x2, ...}. Its units are those of {@link #getEuclideanPoints()}, squared. Divide it by the
     * squared scale of their reconstruction, which is {@link #getCurrentScale()} for the current one and
     * {@link PreviousReconstruction#getScale()} for a previous one, to obtain the one of the metric points.
     * <p>
     * It is computed on each request from all views, inlier points and inlier samples of the reconstruction of the
     * points, which are only read from the storage, and nothing of this instance or of its adjuster changes. The stored cameras and points are taken as the
     * optimum of an adjustment with the intrinsic parameters mode of the adjuster, so it is only accurate when they are
     * close to it, which a final adjustment ensures. The residual variance is obtained from the stored state. The
     * error of the baseline, or any other error of the scale, is not included.
     *
     * @param ids ids of points of one reconstruction, the current one or a previous one. The id of a point that was
     *            joined into another one gives that other point. Ids can be repeated, which repeats their covariances.
     * @return a new matrix with the joint covariance.
     * @throws NullPointerException           if ids or any of them are not provided.
     * @throws LockedException                if the reconstruction is running.
     * @throws IllegalArgumentException       if no id is provided, any of them is unknown or they belong to different
     *                                        reconstructions.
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

        final var ranges = reconstruction.getClosedReconstructions();
        final var owners = pointIds.stream().map(id -> findPointRange(ranges, id)).distinct().toList();
        if (owners.size() > 1) {
            throw new IllegalArgumentException("points of different reconstructions");
        }

        final var owner = owners.getFirst();
        final var result = new StoredPointsCovariance(guarded, bundleAdjuster.getConfiguration(), isLimited(guarded))
                .compute(owner.map(reconstruction::getViewIds).orElseGet(reconstruction::getViewIds),
                        owner.map(reconstruction::getPointIds).orElseGet(reconstruction::getPointIds), pointIds);
        final var scale = owner.map(ReconstructionRange::scale).orElse(currentScale);
        result.multiplyByScalar(scale * scale);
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
     * Gets the reconstructions that were closed because a new one was started. Reconstructions having fewer than two
     * accepted views are not kept.
     *
     * @return previous reconstructions, oldest first. They can be read until this instance is reset.
     */
    public List<PreviousReconstruction> getPreviousReconstructions() {
        final var count = resetCount;
        return reconstruction.getClosedReconstructions().stream()
                .map(range -> new PreviousReconstruction(reconstruction, range, () -> resetCount != count))
                .toList();
    }

    /**
     * Requests a new reconstruction, which can be done from any method of the listener, for instance when tracking is
     * lost.
     * <p>
     * The request is applied in the next step of the process, once the listener says that there are more views and
     * before their samples are requested. The current reconstruction then gets its final adjustment, if enabled, and is
     * kept among the previous ones with its scale. A reconstruction having only one accepted view has no cameras, so it
     * is discarded, along with the samples of that view. The following view is the first one of the new reconstruction,
     * and view and point ids continue from those already used. The counts of consecutive rejected views and failed
     * adjustments start again.
     * <p>
     * A match naming a view of a previous reconstruction is ignored as a whole, even if it also names views of the
     * current one, so listeners that keep tracks across a restart must trim them to the views of the current
     * reconstruction.
     * <p>
     * If there are no more views, or the process ends before the next step, the request is dropped.
     * <p>
     * Unlike {@link #cancel()}, this method must be called from the thread that processes views.
     *
     * @return true if the request is recorded, false if the process is not running, which happens before the first view
     * and after the end.
     */
    public boolean startNewReconstruction() {
        if (!running) {
            return false;
        }

        newReconstructionRequested = true;
        return true;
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
        return getCurrentViewCount() == 0
                && (previousViewTrackedSamples == null || previousViewTrackedSamples.isEmpty());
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
        resetCount++;
        newReconstructionRequested = false;
        clearReconstructionState();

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
     * Creates the Euclidean camera of a metric one.
     *
     * @param camera metric camera.
     * @param scale  scale of its reconstruction.
     * @return the Euclidean camera, which is the given one if the scale is 1.
     * @throws IllegalStateException if the camera cannot be transformed.
     */
    static EstimatedCamera createEuclideanCamera(final EstimatedCamera camera, final double scale) {
        if (Double.compare(scale, DEFAULT_SCALE) == 0) {
            return camera;
        }

        try {
            return EuclideanReconstruction.createCamera(camera,
                    new MetricTransformation3D(scale).transformAndReturnNew(camera.getCamera()), scale);
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates the Euclidean points of metric ones.
     *
     * @param points metric points, which can contain null elements.
     * @param scale  scale of their reconstruction.
     * @return the Euclidean points, which are the given ones if the scale is 1.
     * @throws IllegalStateException if any point cannot be transformed.
     */
    static List<ReconstructedPoint3D> createEuclideanPoints(
            final List<ReconstructedPoint3D> points, final double scale) {
        if (Double.compare(scale, DEFAULT_SCALE) == 0) {
            return points;
        }

        try {
            final var transformation = new MetricTransformation3D(scale);
            final var result = new ArrayList<ReconstructedPoint3D>(points.size());
            for (final var point : points) {
                result.add(point != null
                        ? EuclideanReconstruction.createPoints(List.of(point), transformation, scale).getFirst()
                        : null);
            }
            return result;
        } catch (final AlgebraException e) {
            throw new IllegalStateException(e);
        }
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
            return runFinalAdjustment() ? Step.END : Step.FAIL;
        }

        if (newReconstructionRequested && !applyNewReconstruction()) {
            return Step.FAIL;
        }

        final var previousState = captureState();
        try {
            final var outcome = processView();
            if (outcome == ViewOutcome.FAILED) {
                return Step.FAIL;
            }

            if (outcome == ViewOutcome.ACCEPTED) {
                addProcessedViews(1);

                final var adjust = configuration.isLocalAdjustmentEnabled()
                        && getCurrentViewCount() >= MIN_NUMBER_OF_VIEWS && !isCancelled();
                if (adjust && !adjustLastViews(previousState)) {
                    return Step.FAIL;
                }

                // a withdrawn view counts as rejected, so the count is only set to zero once the view is kept
                if (lastViewStatistics.accepted()) {
                    consecutiveRejectedViews = 0;
                }
            }
        } finally {
            // the view can no longer be withdrawn
            reconstruction.stopRecording();
        }

        return Step.CONTINUE;
    }

    /**
     * Runs the final adjustment of the current reconstruction, if it is enabled, the reconstruction has cameras and the
     * process is not cancelled.
     *
     * @return false if post-processing the adjusted reconstruction fails, true otherwise.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private boolean runFinalAdjustment() {
        final var adjust = configuration.isFinalAdjustmentEnabled() && getCurrentViewCount() >= MIN_NUMBER_OF_VIEWS
                && !isCancelled();
        return !adjust || adjust(true) != null;
    }

    /**
     * Closes or discards the current reconstruction and starts a new one.
     *
     * @return false if post-processing the final adjustment of the current reconstruction fails, true otherwise.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private boolean applyNewReconstruction() {
        final var count = resetCount;
        if (!runFinalAdjustment()) {
            return false;
        }
        if (count != resetCount) {
            // the listener has reset this instance during the adjustment, so there is nothing left to close
            return true;
        }

        final var currentViews = getCurrentViewCount();
        if (currentViews >= MIN_NUMBER_OF_VIEWS) {
            reconstruction.closeCurrent(getViewCount(), currentScale);
        } else if (currentViews > 0) {
            reconstruction.discardCurrent(getViewCount());
        }

        clearReconstructionState();
        previousViewTrackedSamples = currentViewTrackedSamples = currentViewNewlySpawnedSamples = null;
        requestedPreviousViewSamples = null;
        // a request made while closing the reconstruction is already satisfied
        newReconstructionRequested = false;
        return true;
    }

    /**
     * Sets the state that belongs to the current reconstruction, apart from the stored data and the tracked samples, as
     * it is before its first view.
     */
    private void clearReconstructionState() {
        currentEstimatedFundamentalMatrix = null;
        currentMetricEstimatedCamera = previousMetricEstimatedCamera = null;
        activeMetricReconstructedPoints = null;
        currentScale = DEFAULT_SCALE;
        currentEuclideanEstimatedCamera = previousEuclideanEstimatedCamera = null;
        activeEuclideanReconstructedPoints = null;
        consecutiveFailedLocalAdjustments = 0;
        consecutiveRejectedViews = 0;
    }

    /**
     * Gets the number of accepted views of the current reconstruction.
     *
     * @return number of views.
     */
    private int getCurrentViewCount() {
        return getViewCount() - reconstruction.getFirstViewId();
    }

    /**
     * Gets the scale that turns a reconstruction into a Euclidean one.
     *
     * @param range range of a previous reconstruction, or empty for the current one.
     * @return the scale, or empty for the current reconstruction when the process has failed because it has no valid
     * scale.
     */
    private OptionalDouble getEuclideanScale(final Optional<ReconstructionRange> range) {
        if (range.isPresent()) {
            return OptionalDouble.of(range.get().scale());
        }
        return getFailureReason() == ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE
                ? OptionalDouble.empty() : OptionalDouble.of(currentScale);
    }

    /**
     * Ends the process and notifies the listener.
     *
     * @param failure true if the process has failed.
     */
    private void end(final boolean failure) {
        running = false;
        ended = true;
        newReconstructionRequested = false;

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

        final var currentViews = getCurrentViewCount();

        previousViewTrackedSamples = new ArrayList<>();
        currentViewTrackedSamples = new ArrayList<>();
        currentViewNewlySpawnedSamples = new ArrayList<>();
        //noinspection unchecked
        notifyListener(() -> listener.onRequestSamples((R) this, lastViewId(viewId), viewId,
                previousViewTrackedSamples, currentViewTrackedSamples, currentViewNewlySpawnedSamples));
        requestedPreviousViewSamples = previousViewTrackedSamples;

        final var viewSamples = Stream.concat(currentViewTrackedSamples.stream(),
                currentViewNewlySpawnedSamples.stream()).toList();
        viewSamples.stream().filter(Objects::nonNull).forEach(sample -> sample.setViewId(viewId));
        final var validIds = SparseReconstruction.hasValidIds(viewSamples);
        final var measures = new ViewMeasures(viewSamples.size());

        if (currentViews == 0) {
            currentEstimatedFundamentalMatrix = null;
            // for first view we simply keep samples (if enough are provided)
            return validIds ? processFirstView(viewSamples, measures)
                    : reject(ReconstructionFailureReason.INVALID_SAMPLES_OR_MATCHES, null, measures);
        }
        if (!validIds) {
            return reject(ReconstructionFailureReason.INVALID_SAMPLES_OR_MATCHES, null, measures);
        }

        final var samplesById = viewSamples.stream().collect(Collectors.toMap(
                Sample2D::getId, Function.identity(), (first, second) -> second, LinkedHashMap::new));
        return currentViews == 1
                ? processSecondView(samplesById, measures) : processAdditionalView(samplesById, measures);
    }

    /**
     * Processes data for first view.
     *
     * @param viewSamples samples of the view, with valid ids.
     * @param measures    statistics of the view.
     * @return outcome of the view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ViewOutcome processFirstView(final List<Sample2D> viewSamples, final ViewMeasures measures) {
        if (!FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewTrackedSamples)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), null, measures);
        }

        final var viewId = getViewCount();
        notifySamplesAccepted();
        // the camera of the first view is stored once the second view is accepted
        reconstruction.acceptSamples(viewId, viewSamples);
        notifyViewProcessed(measures.statistics(viewId, true));
        return ViewOutcome.ACCEPTED;
    }

    /**
     * Processes data for second view.
     *
     * @param viewSamples samples of the view by id.
     * @param measures    statistics of the view.
     * @return outcome of the view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ViewOutcome processSecondView(final Map<String, Sample2D> viewSamples, final ViewMeasures measures) {
        if (!FundamentalMatrixEstimation.hasEnoughSamples(configuration, currentViewTrackedSamples)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), null, measures);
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
        measures.matches = requestedMatches.size();
        final var matches = createInitialMatches(
                requestedMatches, previousViewId, viewId, firstViewSamples, viewSamples);

        // if enough matches are retrieved, attempt to compute fundamental matrix
        if (!FundamentalMatrixEstimation.hasEnoughMatches(configuration, matches)) {
            return reject(FundamentalMatrixEstimation.getShortageReason(configuration,
                    ReconstructionFailureReason.NOT_ENOUGH_MATCHES), null, measures);
        }
        final var fundamentalMatrix = estimateFundamentalMatrix(matches, previousViewId, viewId, true);
        if (fundamentalMatrix.isFailure()) {
            return reject(fundamentalMatrix.reason(), fundamentalMatrix.cause(), measures);
        }
        currentEstimatedFundamentalMatrix = fundamentalMatrix.value();

        // the pair is checked before accepting anything, so that a bad second view can be rejected
        final var initialPair = estimateInitialPair(matches, previousViewId, viewId);
        if (initialPair.isFailure()) {
            // the next view is tried as second view again
            currentEstimatedFundamentalMatrix = null;
            return reject(initialPair.reason(), initialPair.cause(), measures);
        }
        final var estimation = initialPair.value();

        notifySamplesAccepted();
        //noinspection unchecked
        notifyListener(() -> listener.onFundamentalMatrixEstimated((R) this, currentEstimatedFundamentalMatrix));

        if (isWithdrawalEnabled()) {
            reconstruction.startRecording();
        }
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
        measureSecondView(measures, storedSamples.values(), matches.size(), pointsById);

        //noinspection unchecked
        notifyListener(() -> listener.onMetricCameraEstimated((R) this, previousViewId, viewId,
                previousMetricEstimatedCamera, currentMetricEstimatedCamera));
        //noinspection unchecked
        notifyListener(() -> listener.onMetricReconstructedPointsEstimated((R) this, matches,
                activeMetricReconstructedPoints));

        return completeView(true, viewId, measures);
    }

    /**
     * Processes data for one additional view.
     *
     * @param viewSamples samples of the view by id.
     * @param measures    statistics of the view.
     * @return outcome of the view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ViewOutcome processAdditionalView(
            final Map<String, Sample2D> viewSamples, final ViewMeasures measures) {
        final var viewId = getViewCount();
        final var previousViewId = lastViewId(viewId);

        final var matches = new ArrayList<MatchedSamples>();
        final var previousSamples = createStoredViewSamples(previousViewId);
        //noinspection unchecked
        notifyListener(() -> listener.onRequestMatches((R) this, previousSamples, previousViewTrackedSamples,
                currentViewTrackedSamples, previousViewId, viewId, matches));
        measures.matches = matches.size();

        final var validMatches = new ArrayList<ValidMatch>();
        for (final var match : matches) {
            final var resolution = reconstruction.resolve(match, viewId, viewSamples);
            if (resolution != null) {
                validMatches.add(new ValidMatch(match, resolution));
            }
        }

        // restored if the view is rejected after its camera has been estimated
        final var previousFundamentalMatrix = currentEstimatedFundamentalMatrix;
        final var additionalCamera = estimateAdditionalCamera(validMatches, viewId, measures);
        if (additionalCamera.isFailure()) {
            return reject(additionalCamera.reason(), additionalCamera.cause(), measures);
        }
        final var estimation = additionalCamera.value();
        measures.inliers = estimation.inliers();
        measures.inlierRatio = (double) estimation.inliers() / measures.correspondences;
        measures.medianReprojectionError = estimation.medianReprojectionError();
        if (!hasMinimumCameraQuality(measures)) {
            currentEstimatedFundamentalMatrix = previousFundamentalMatrix;
            return reject(ReconstructionFailureReason.QUALITY_BELOW_MINIMUM, null, measures);
        }

        final var camera = new EstimatedCamera();
        camera.setCamera(estimation.camera());
        camera.setViewId(viewId);
        camera.setCovariance(estimation.covariance());
        camera.setQualityScore(estimation.qualityScore(measures.correspondences));

        // changes are only recorded when they might have to be undone
        final var minimumPoints = configuration.getMinAdditionalViewPoints();
        final var withdrawalEnabled = isWithdrawalEnabled();
        if (minimumPoints > 0 || withdrawalEnabled) {
            reconstruction.startRecording();
        }
        reconstruction.acceptView(camera, List.copyOf(viewSamples.values()));

        // reconstruct all matches and refine existing reconstructed points
        final var pointIds = applyMatches(validMatches, viewId, viewSamples);
        final var viewPoints = readPoints(pointIds.stream().filter(Objects::nonNull).distinct().toList());
        measures.activeInlierPoints = (int) viewPoints.stream().filter(ReconstructedPoint3D::isInlier).count();
        if (measures.activeInlierPoints < minimumPoints) {
            reconstruction.rollback();
            currentEstimatedFundamentalMatrix = previousFundamentalMatrix;
            return reject(ReconstructionFailureReason.QUALITY_BELOW_MINIMUM, null, measures);
        }
        if (!withdrawalEnabled) {
            reconstruction.stopRecording();
        }

        // the view is known to be good, so it is notified
        if (!Objects.equals(currentEstimatedFundamentalMatrix, previousFundamentalMatrix)) {
            //noinspection unchecked
            notifyListener(() -> listener.onFundamentalMatrixEstimated((R) this, currentEstimatedFundamentalMatrix));
        }
        notifySamplesAccepted();

        previousMetricEstimatedCamera = currentMetricEstimatedCamera;
        currentMetricEstimatedCamera = camera;

        // notify camera estimation
        //noinspection unchecked
        notifyListener(() -> listener.onMetricCameraEstimated((R) this, previousViewId, viewId,
                previousMetricEstimatedCamera, currentMetricEstimatedCamera));

        activeMetricReconstructedPoints = viewPoints;
        final var usedMatches = setReconstructedPoints(validMatches, pointIds, viewPoints);

        // notify reconstruction update
        //noinspection unchecked
        notifyListener(() -> listener.onMetricReconstructedPointsEstimated((R) this, usedMatches,
                activeMetricReconstructedPoints));

        return completeView(false, viewId, measures);
    }

    /**
     * Estimates the camera of an additional view from the inlier points named by its matches. When a fundamental matrix
     * is estimated to obtain the intrinsic parameters and the camera can be estimated, it becomes the current one, which
     * is not notified.
     *
     * @param validMatches matches that can be applied.
     * @param viewId       id of the view.
     * @param measures     statistics of the view, where the number of correspondences is set.
     * @return outcome holding the estimation, or why the camera cannot be estimated.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private StepOutcome<AdditionalCameraEstimation.Result> estimateAdditionalCamera(
            final List<ValidMatch> validMatches, final int viewId, final ViewMeasures measures) {
        final var points3D = new ArrayList<Point3D>();
        final var points2D = new ArrayList<Point2D>();
        final var sampleCovariances = new ArrayList<Matrix>();
        final var scores = new ArrayList<Double>();
        for (final var validMatch : validMatches) {
            // one point for each match
            final var point = reconstruction.getStorage().getPoints(validMatch.resolution().pointIds()).stream()
                    .filter(candidate -> candidate.isInlier() && candidate.getPoint() != null)
                    .findFirst();
            if (point.isPresent()) {
                points3D.add(point.get().getPoint());
                points2D.add(validMatch.resolution().newSample().getPoint());
                sampleCovariances.add(validMatch.resolution().newSample().getCovariance());
                scores.add(validMatch.match().getQualityScore());
            }
        }

        measures.correspondences = points3D.size();
        if (!hasEnoughSamplesOrMatchesForCameraEstimation(points3D.size())) {
            return StepOutcome.failure(ReconstructionFailureReason.NOT_ENOUGH_MATCHES, null);
        }

        // the fundamental matrix of a view only becomes the current one when the view is accepted
        final var previousFundamentalMatrix = currentEstimatedFundamentalMatrix;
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
     * @param previousViewId   id of the first view.
     * @param viewId           id of the second view.
     * @param firstViewSamples stored samples of the first view.
     * @param viewSamples      samples of the second view by id.
     * @return matches having the known samples of both views.
     */
    private List<MatchedSamples> createInitialMatches(
            final List<MatchedSamples> requestedMatches, final int previousViewId, final int viewId,
            final List<Sample2D> firstViewSamples, final Map<String, Sample2D> viewSamples) {
        final var previousSamples = firstViewSamples.stream()
                .collect(Collectors.toMap(Sample2D::getId, Function.identity()));

        final var result = new ArrayList<MatchedSamples>();
        for (final var match : requestedMatches) {
            final var previous = findSample(match, previousViewId, previousSamples);
            final var current = findSample(match, viewId, viewSamples);
            if (previous != null && current != null) {
                result.add(createPairMatch(match, Sample2D.shallowCopyWithoutPoint(previous), current));
            }
        }
        return result;
    }

    /**
     * Applies the matches of an accepted additional view, creating, extending or joining points, and computes the
     * covariances of those points. The matches are not modified.
     *
     * @param validMatches matches that can be applied.
     * @param viewId       id of the view.
     * @param viewSamples  samples of the view by id.
     * @return the id of the point of each match, in the same order, which is null for a match that is not applied.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<String> applyMatches(
            final List<ValidMatch> validMatches, final int viewId, final Map<String, Sample2D> viewSamples) {
        final var pointIds = new ArrayList<String>(validMatches.size());
        for (final var validMatch : validMatches) {
            final var point = reconstruction.applyMatch(validMatch.match(), viewId, viewSamples);
            pointIds.add(point != null ? point.getId() : null);
        }

        // a later match can have joined a point into another one
        pointIds.replaceAll(id -> id != null ? reconstruction.resolvePointId(id) : null);
        // covariances are computed as one step, before points are read for listeners
        reconstruction.updatePointCovariances(pointIds.stream().filter(Objects::nonNull).distinct().toList());
        return pointIds;
    }

    /**
     * Post-processes an accepted view and notifies the Euclidean reconstruction and the statistics of the view.
     *
     * @param isInitialPairOfViews true if the initial pair of views is being processed.
     * @param viewId               id of the view.
     * @param measures             statistics of the view.
     * @return outcome of the view.
     */
    private ViewOutcome completeView(
            final boolean isInitialPairOfViews, final int viewId, final ViewMeasures measures) {
        if (!runPostProcessing(() -> postProcessOne(isInitialPairOfViews))) {
            return ViewOutcome.FAILED;
        }

        //noinspection unchecked
        notifyListener(() -> listener.onEuclideanCameraEstimated((R) this, lastViewId(viewId), viewId, currentScale,
                previousEuclideanEstimatedCamera, currentEuclideanEstimatedCamera));
        //noinspection unchecked
        notifyListener(() -> listener.onEuclideanReconstructedPointsEstimated((R) this, currentScale,
                activeEuclideanReconstructedPoints));
        notifyViewProcessed(measures.statistics(viewId, true));
        return ViewOutcome.ACCEPTED;
    }

    /**
     * Runs an adjustment and notifies its result and its failure. Then, if anything changes, refreshes the current
     * cameras and active points and notifies it.
     *
     * @param finalAdjustment true to adjust the whole reconstruction, false to adjust the last views.
     * @return what the adjustment has changed, or null if post-processing the adjusted reconstruction fails.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private ReconstructionAdjustment.Changes adjust(final boolean finalAdjustment) {
        final var nonConvergedDiscarded = configuration.isNonConvergedAdjustmentDiscarded();
        final var changes = finalAdjustment
                ? adjustment.adjustAll(configuration.getMaxFinalAdjustmentMilliseconds(), nonConvergedDiscarded)
                : adjustment.adjustLocal(configuration.getLocalAdjustmentViews(),
                        configuration.getMaxLocalAdjustmentMilliseconds(), nonConvergedDiscarded);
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
            return changes;
        }

        final var viewCount = getViewCount();
        previousMetricEstimatedCamera = reconstruction.getStorage().getCamera(viewCount - 2);
        currentMetricEstimatedCamera = reconstruction.getStorage().getCamera(viewCount - 1);
        activeMetricReconstructedPoints = readPoints(
                activeMetricReconstructedPoints.stream().map(ReconstructedPoint3D::getId).toList());
        if (!runPostProcessing(() -> postProcessOne(false))) {
            return null;
        }

        //noinspection unchecked
        notifyListener(() -> listener.onReconstructionAdjusted((R) this, finalAdjustment, changes.viewIds(),
                changes.pointIds()));
        return changes;
    }

    /**
     * Runs the local adjustment that follows an accepted view, and withdraws the view when the maximum number of
     * consecutive failed adjustments is reached.
     *
     * @param previousState state of this re-constructor before the view.
     * @return false if post-processing the adjusted reconstruction fails, true otherwise.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private boolean adjustLastViews(final State previousState) {
        final var changes = adjust(false);
        if (changes == null) {
            return false;
        }

        if (!changes.failed()) {
            consecutiveFailedLocalAdjustments = 0;
            return true;
        }

        consecutiveFailedLocalAdjustments++;
        // without a record the view cannot be undone, for instance when a listener has reset this instance
        if (consecutiveFailedLocalAdjustments >= configuration.getMaxConsecutiveFailedLocalAdjustments()
                && reconstruction.isRecording()) {
            withdrawLastView(previousState, changes.cause());
        }
        return true;
    }

    /**
     * Undoes the last accepted view, whose changes have been recorded, and notifies that it is rejected.
     *
     * @param previousState state of this re-constructor before the view.
     * @param cause         exception that made the last adjustment fail, or null if no exception was involved.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private void withdrawLastView(final State previousState, final RuntimeException cause) {
        // read before restoring the previous state
        final var previousSamples = requestedPreviousViewSamples;
        final var currentSamples = currentViewTrackedSamples;
        final var statistics = new ViewStatistics(lastViewStatistics.viewId(), false,
                lastViewStatistics.samples(), lastViewStatistics.matches(), lastViewStatistics.inliers(),
                lastViewStatistics.inlierRatio(), lastViewStatistics.medianReprojectionError(),
                lastViewStatistics.activeInlierPoints());

        reconstruction.rollback();
        restoreState(previousState);
        addProcessedViews(-1);
        consecutiveFailedLocalAdjustments = 0;

        notifyRejected(ReconstructionFailureReason.ADJUSTMENT_FAILED, cause, previousSamples, currentSamples,
                statistics);
    }

    /**
     * Indicates whether an accepted view might have to be withdrawn, in which case its changes must be recorded.
     *
     * @return true if local adjustments are enabled and the number of consecutive failed ones is limited.
     */
    private boolean isWithdrawalEnabled() {
        return configuration.isLocalAdjustmentEnabled()
                && configuration.getMaxConsecutiveFailedLocalAdjustments() != Integer.MAX_VALUE;
    }

    /**
     * Gets the state of this re-constructor that a view changes, apart from the stored reconstruction.
     *
     * @return the current state.
     */
    private State captureState() {
        return new State(previousMetricEstimatedCamera, currentMetricEstimatedCamera,
                previousEuclideanEstimatedCamera, currentEuclideanEstimatedCamera, activeMetricReconstructedPoints,
                activeEuclideanReconstructedPoints, currentEstimatedFundamentalMatrix, previousViewTrackedSamples,
                currentViewTrackedSamples, currentViewNewlySpawnedSamples, currentScale);
    }

    /**
     * Sets back a previous state of this re-constructor.
     *
     * @param state state to be restored.
     */
    private void restoreState(final State state) {
        previousMetricEstimatedCamera = state.previousMetricCamera();
        currentMetricEstimatedCamera = state.currentMetricCamera();
        previousEuclideanEstimatedCamera = state.previousEuclideanCamera();
        currentEuclideanEstimatedCamera = state.currentEuclideanCamera();
        activeMetricReconstructedPoints = state.activeMetricPoints();
        activeEuclideanReconstructedPoints = state.activeEuclideanPoints();
        currentEstimatedFundamentalMatrix = state.fundamentalMatrix();
        previousViewTrackedSamples = state.previousViewTrackedSamples();
        currentViewTrackedSamples = state.currentViewTrackedSamples();
        currentViewNewlySpawnedSamples = state.currentViewNewlySpawnedSamples();
        currentScale = state.scale();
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
     * Notifies that samples of current view have been rejected, and the statistics of the view.
     *
     * @param reason   why the view is rejected.
     * @param cause    exception that made the view be rejected, or null if no exception was involved.
     * @param measures statistics of the view.
     * @return outcome of a rejected view.
     */
    private ViewOutcome reject(
            final ReconstructionFailureReason reason, final RuntimeException cause, final ViewMeasures measures) {
        notifyRejected(reason, cause, previousViewTrackedSamples, currentViewTrackedSamples,
                measures.statistics(getViewCount(), false));
        return ViewOutcome.REJECTED;
    }

    /**
     * Notifies that a view is rejected, its statistics, and that tracking is lost when the view makes the number of
     * consecutive rejected ones reach the maximum set in the configuration.
     *
     * @param reason          why the view is rejected.
     * @param cause           exception that made the view be rejected, or null if no exception was involved.
     * @param previousSamples tracked samples of the previous view.
     * @param currentSamples  tracked samples of the rejected view.
     * @param statistics      statistics of the rejected view.
     */
    private void notifyRejected(
            final ReconstructionFailureReason reason, final RuntimeException cause,
            final List<Sample2D> previousSamples, final List<Sample2D> currentSamples,
            final ViewStatistics statistics) {
        // the id is read from the statistics, since the listener can reset this instance
        final var viewId = statistics.viewId();
        // counted before notifying, so that a reset made by the listener sets the count to zero
        consecutiveRejectedViews++;
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, viewId, previousSamples, currentSamples));
        //noinspection unchecked
        notifyListener(() -> listener.onSamplesRejected((R) this, viewId, previousSamples, currentSamples, reason,
                cause));
        notifyViewProcessed(statistics);

        if (consecutiveRejectedViews == configuration.getMaxConsecutiveRejectedViews()) {
            final var rejectedViews = consecutiveRejectedViews;
            //noinspection unchecked
            notifyListener(() -> listener.onTrackingLost((R) this, rejectedViews));
        }
    }

    /**
     * Notifies the statistics of a view.
     *
     * @param statistics statistics of the view.
     */
    private void notifyViewProcessed(final ViewStatistics statistics) {
        lastViewStatistics = statistics;
        //noinspection unchecked
        notifyListener(() -> listener.onViewProcessed((R) this, statistics));
    }

    /**
     * Measures the second view with its inlier samples having a point.
     *
     * @param measures   statistics of the view, which are set.
     * @param samples    stored samples of the view.
     * @param matches    number of matches used to estimate the initial cameras.
     * @param pointsById points created with the initial pair, by id.
     */
    private void measureSecondView(
            final ViewMeasures measures, final Collection<Sample2D> samples, final int matches,
            final Map<String, ReconstructedPoint3D> pointsById) {
        final var camera = currentMetricEstimatedCamera.getCamera();
        final var errors = samples.stream()
                .filter(sample -> sample.isInlier() && pointsById.containsKey(sample.getPointId()))
                .mapToDouble(sample -> camera.project(pointsById.get(sample.getPointId()).getPoint())
                        .distanceTo(sample.getPoint()))
                .filter(Double::isFinite)
                .toArray();

        measures.inliers = errors.length;
        measures.inlierRatio = matches > 0 ? (double) errors.length / matches : 0.0;
        measures.medianReprojectionError = errors.length > 0 ? Sorter.<Double>create().median(errors) : Double.NaN;
        measures.activeInlierPoints =
                (int) pointsById.values().stream().filter(ReconstructedPoint3D::isInlier).count();
    }

    /**
     * Indicates whether the camera of an additional view reaches the minimums of the configuration.
     *
     * @param measures statistics of the camera of the view.
     * @return true if it has enough inliers, a high enough inlier ratio and a low enough median reprojection error. A
     * camera without inliers has no median error, so it does not reach a limited maximum.
     */
    private boolean hasMinimumCameraQuality(final ViewMeasures measures) {
        final var maximumError = configuration.getMaxAdditionalCameraMedianReprojectionError();
        final var lowError = Double.isNaN(measures.medianReprojectionError)
                ? maximumError == Double.POSITIVE_INFINITY : measures.medianReprojectionError <= maximumError;
        return lowError && measures.inliers >= configuration.getMinAdditionalCameraInliers()
                && measures.inlierRatio >= configuration.getMinAdditionalCameraInlierRatio();
    }

    /**
     * Sets on each match of an accepted additional view its reconstructed point.
     *
     * @param validMatches matches of the view.
     * @param pointIds     id of the point of each match, which can be null.
     * @param points       points of the view.
     * @return the matches, in the same order.
     */
    private static List<MatchedSamples> setReconstructedPoints(
            final List<ValidMatch> validMatches, final List<String> pointIds,
            final List<ReconstructedPoint3D> points) {
        final var pointsById = byId(points);
        final var result = new ArrayList<MatchedSamples>(validMatches.size());
        for (var i = 0; i < validMatches.size(); i++) {
            final var match = validMatches.get(i).match();
            match.setReconstructedPoint(pointsById.get(pointIds.get(i)));
            result.add(match);
        }
        return result;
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
     * Estimates the initial cameras and points, and checks that a reconstruction can be started with them.
     * <p>
     * All estimated points are used in the check, whether they are inliers or not: the Dual Absolute Quadric can place
     * every point of a usable pair behind its cameras, which does not change the angles between their rays.
     *
     * @param matches        matches of the initial pair of views, whose reconstructed points are set.
     * @param previousViewId id of the first view.
     * @param currentViewId  id of the second view.
     * @return outcome holding the cameras and points, or why the second view must be rejected.
     */
    private StepOutcome<InitialCamerasEstimation.Result> estimateInitialPair(
            final List<MatchedSamples> matches, final int previousViewId, final int currentViewId) {
        final var initialCameras = estimateInitialCamerasAndPoints(matches, previousViewId, currentViewId);
        if (initialCameras.isFailure()) {
            return initialCameras;
        }

        final var points = initialCameras.value().points().stream()
                .map(ReconstructedPoint3D::getPoint)
                .toList();
        final var validation = InitialPairValidation.validate(initialCameras.value(), points,
                configuration.getMinInitialTriangulationAngle());
        return validation.isFailure()
                ? StepOutcome.failure(validation.reason(), validation.cause()) : initialCameras;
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
     * Finds the previous reconstruction that a view belongs to.
     *
     * @param ranges ranges of the previous reconstructions.
     * @param viewId id of a view.
     * @return its range, or empty if the view belongs to none of them.
     */
    private static Optional<ReconstructionRange> findViewRange(
            final List<ReconstructionRange> ranges, final int viewId) {
        return ranges.stream()
                .filter(range -> viewId >= range.firstViewId() && viewId < range.endViewId())
                .findFirst();
    }

    /**
     * Finds the previous reconstruction that a point belongs to.
     *
     * @param ranges  ranges of the previous reconstructions.
     * @param pointId id of an existing point.
     * @return its range, or empty if the point belongs to none of them.
     */
    private static Optional<ReconstructionRange> findPointRange(
            final List<ReconstructionRange> ranges, final String pointId) {
        final var number = Long.parseLong(pointId);
        return ranges.stream()
                .filter(range -> number >= range.firstPointId() && number < range.endPointId())
                .findFirst();
    }

    /**
     * Gets the id of the last accepted view of the current reconstruction before a new one.
     *
     * @param viewId id of the new view.
     * @return id of the last accepted view, or the given one for the first view of the reconstruction.
     */
    private int lastViewId(final int viewId) {
        return Math.max(viewId - 1, reconstruction.getFirstViewId());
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

    /**
     * State of the re-constructor that a view changes, apart from the stored reconstruction.
     *
     * @param previousMetricCamera           previous camera in the metric stratum.
     * @param currentMetricCamera            current camera in the metric stratum.
     * @param previousEuclideanCamera        previous camera in the Euclidean stratum.
     * @param currentEuclideanCamera         current camera in the Euclidean stratum.
     * @param activeMetricPoints             active points in the metric stratum.
     * @param activeEuclideanPoints          active points in the Euclidean stratum.
     * @param fundamentalMatrix              current fundamental matrix.
     * @param previousViewTrackedSamples     tracked samples of the previous view.
     * @param currentViewTrackedSamples      tracked samples of the current view.
     * @param currentViewNewlySpawnedSamples new samples of the current view.
     * @param scale                          current scale.
     */
    private record State(
            EstimatedCamera previousMetricCamera, EstimatedCamera currentMetricCamera,
            EstimatedCamera previousEuclideanCamera, EstimatedCamera currentEuclideanCamera,
            List<ReconstructedPoint3D> activeMetricPoints, List<ReconstructedPoint3D> activeEuclideanPoints,
            EstimatedFundamentalMatrix fundamentalMatrix, List<Sample2D> previousViewTrackedSamples,
            List<Sample2D> currentViewTrackedSamples, List<Sample2D> currentViewNewlySpawnedSamples, double scale) {
    }

    /**
     * Values of the statistics of the view being processed, which are filled in as they become known. The initial ones
     * are those of a view whose camera is not estimated.
     */
    private static final class ViewMeasures {

        /**
         * Number of samples of the view.
         */
        private final int samples;

        /**
         * Number of matches given for the view.
         */
        private int matches;

        /**
         * Number of correspondences used to estimate the camera of an additional view. It is not part of the
         * statistics.
         */
        private int correspondences;

        /**
         * Number of inliers of the camera of the view.
         */
        private int inliers;

        /**
         * Proportion of inliers among the correspondences used to estimate the camera.
         */
        private double inlierRatio;

        /**
         * Median reprojection error of the inliers.
         */
        private double medianReprojectionError = Double.NaN;

        /**
         * Number of inlier points that the view creates or updates.
         */
        private int activeInlierPoints;

        /**
         * Constructor.
         *
         * @param samples number of samples of the view.
         */
        private ViewMeasures(final int samples) {
            this.samples = samples;
        }

        /**
         * Creates the statistics of the view.
         *
         * @param viewId   id of the view.
         * @param accepted true if the view is accepted.
         * @return the statistics.
         */
        private ViewStatistics statistics(final int viewId, final boolean accepted) {
            return new ViewStatistics(viewId, accepted, samples, matches, inliers, inlierRatio,
                    medianReprojectionError, activeInlierPoints);
        }
    }
}
