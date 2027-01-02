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
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.Collection;
import java.util.Comparator;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.NavigableMap;
import java.util.Objects;
import java.util.TreeMap;
import java.util.function.BiConsumer;
import java.util.function.Function;
import java.util.stream.Collectors;

/**
 * Points and samples of the reconstruction of a sparse re-constructor, kept in a {@link ReconstructionStorage}.
 * <p>
 * It applies matches to create, extend and join points, and marks outliers. The storage is always accessed through a
 * {@link GuardedReconstructionStorage}. Stored instances are never modified: changed data is copied and put again, so
 * that any storage can be used.
 * <p>
 * Points are identified by consecutive numbers as text, which are not reused until the reconstruction is cleared. A
 * sample belongs to at most one point, and a point has at most one sample on each view.
 * <p>
 * The storage can hold several reconstructions: the current one and those closed earlier, which never mix. Each one has
 * its own range of consecutive view ids and point ids. The current one starts at the view with the lowest id of its
 * range, and the view that follows it is the second view.
 * <p>
 * Changes can be recorded and undone, as when a view has to be withdrawn.
 * <p>
 * It also computes the covariances of points and cameras, according to the settings of the configuration. Outlier
 * points have no covariance, and a match removes that of its point until it is computed again. Marking points again
 * does not compute covariances.
 * <p>
 * The covariance of a point depends on how its coordinates were obtained, so the points moved by an adjustment are
 * remembered until they are triangulated again.
 */
final class SparseReconstruction {

    /**
     * Storage of the reconstruction.
     */
    private final GuardedReconstructionStorage storage;

    /**
     * Triangulates points and decides which samples and points are inliers.
     */
    private final PointEstimation pointEstimation;

    /**
     * Configuration of the re-constructor.
     */
    private final BaseSparseReconstructorConfiguration<?> configuration;

    /**
     * For the id of each point that has been joined into another one, the id of that other point.
     */
    private final Map<String, String> aliases = new HashMap<>();

    /**
     * Bits set at the numbers of the ids of the points whose coordinates were last given by an adjustment. The
     * coordinates of the remaining points were given by a triangulation.
     */
    private final BitSet adjustedPoints = new BitSet();

    /**
     * Number used as id of the next point.
     */
    private long nextPointId;

    /**
     * Id of the first view of the current reconstruction, whose camera is its reference. The camera of the following
     * view is at a fixed distance of it.
     */
    private int firstViewId;

    /**
     * Number of the id of the first point of the current reconstruction.
     */
    private long firstPointId;

    /**
     * Closed reconstructions, oldest first.
     */
    private final List<ReconstructionRange> closedReconstructions = new ArrayList<>();

    /**
     * Joined points when recording started, or null if it is not recording.
     */
    private Map<String, String> recordedAliases;

    /**
     * Points moved by an adjustment when recording started, or null if it is not recording.
     */
    private BitSet recordedAdjustedPoints;

    /**
     * Constructor. The storage is not cleared.
     *
     * @param storage         storage of the reconstruction.
     * @param pointEstimation triangulates points and decides which samples and points are inliers.
     * @param configuration   configuration of the re-constructor, whose settings are read when covariances are
     *                        computed.
     */
    SparseReconstruction(final ReconstructionStorage storage, final PointEstimation pointEstimation,
                         final BaseSparseReconstructorConfiguration<?> configuration) {
        this.storage = new GuardedReconstructionStorage(storage);
        this.pointEstimation = pointEstimation;
        this.configuration = configuration;
    }

    /**
     * Indicates whether every sample of a view has an id that no other sample of the view has.
     *
     * @param samples lists of samples, which all together are the samples of one view.
     * @return true if every sample is present, has an id and the id is not repeated in any of the lists.
     */
    @SafeVarargs
    static boolean hasValidIds(final List<Sample2D>... samples) {
        final var ids = new LinkedHashSet<String>();
        for (final var list : samples) {
            for (final var sample : list) {
                if (sample == null || sample.getId() == null || !ids.add(sample.getId())) {
                    return false;
                }
            }
        }
        return true;
    }

    /**
     * Copies a point, so that stored instances are not modified.
     *
     * @param point point to be copied.
     * @return a shallow copy of the point.
     */
    static ReconstructedPoint3D copy(final ReconstructedPoint3D point) {
        final var result = new ReconstructedPoint3D();
        result.setId(point.getId());
        result.setPoint(point.getPoint());
        result.setInlier(point.isInlier());
        result.setQualityScore(point.getQualityScore());
        result.setCovariance(point.getCovariance());
        result.setColorData(point.getColorData());
        return result;
    }

    /**
     * Copies a camera, so that stored instances are not modified.
     *
     * @param camera camera to be copied.
     * @return a shallow copy of the camera.
     */
    private static EstimatedCamera copy(final EstimatedCamera camera) {
        final var result = new EstimatedCamera();
        result.setId(camera.getId());
        result.setViewId(camera.getViewId());
        result.setCamera(camera.getCamera());
        result.setQualityScore(camera.getQualityScore());
        result.setCovariance(camera.getCovariance());
        return result;
    }

    /**
     * Gets the storage of the reconstruction.
     *
     * @return the storage, which remembers its first failure.
     */
    GuardedReconstructionStorage getStorage() {
        return storage;
    }

    /**
     * Removes all data of the storage, forgets its failure, the joined points, the closed reconstructions and any undo
     * record, and starts view and point ids again.
     *
     * @throws ReconstructionStorageException if the storage cannot be cleared.
     */
    void clear() {
        aliases.clear();
        adjustedPoints.clear();
        nextPointId = 0;
        firstViewId = 0;
        firstPointId = 0;
        closedReconstructions.clear();
        recordedAliases = null;
        recordedAdjustedPoints = null;
        storage.clear();
    }

    /**
     * Starts recording changes, so that they can be undone, forgetting any previous record.
     */
    void startRecording() {
        recordedAliases = new HashMap<>(aliases);
        recordedAdjustedPoints = (BitSet) adjustedPoints.clone();
        storage.startRecording();
    }

    /**
     * Stops recording and forgets the record, so that the changes can no longer be undone.
     */
    void stopRecording() {
        recordedAliases = null;
        recordedAdjustedPoints = null;
        storage.stopRecording();
    }

    /**
     * Indicates whether changes are being recorded, so that they can be undone.
     *
     * @return true if recording, false otherwise.
     */
    boolean isRecording() {
        return recordedAliases != null;
    }

    /**
     * Undoes the changes made since recording started to the storage, the joined points and the points moved by
     * adjustments, and stops recording. Ids of points are not reused. Nothing is done if it is not recording.
     *
     * @throws ReconstructionStorageException if the storage fails.
     */
    void rollback() {
        if (recordedAliases == null) {
            return;
        }

        aliases.clear();
        aliases.putAll(recordedAliases);
        adjustedPoints.clear();
        adjustedPoints.or(recordedAdjustedPoints);
        recordedAliases = null;
        recordedAdjustedPoints = null;
        storage.rollback();
    }

    /**
     * Closes the current reconstruction, whose data is kept, and starts a new one with the following view and point
     * ids. Recording stops.
     *
     * @param endViewId id following that of the last view of the current reconstruction, which is the first one of the
     *                  new one.
     * @param scale     scale of the closed reconstruction.
     * @return the range of the closed reconstruction.
     * @throws IllegalArgumentException if the end is lower than the first view of the current reconstruction.
     */
    ReconstructionRange closeCurrent(final int endViewId, final double scale) {
        final var range = new ReconstructionRange(firstViewId, endViewId, firstPointId, nextPointId, scale);
        stopRecording();
        closedReconstructions.add(range);
        firstViewId = endViewId;
        firstPointId = nextPointId;
        return range;
    }

    /**
     * Discards the current reconstruction, which is not kept among the closed ones, and starts a new one with the
     * following view and point ids. The samples of its views are removed, so it must only be used before it has cameras
     * and points. Recording stops.
     *
     * @param endViewId id following that of the last view of the current reconstruction, which is the first one of the
     *                  new one.
     * @throws ReconstructionStorageException if the storage fails.
     */
    void discardCurrent(final int endViewId) {
        stopRecording();
        for (var viewId = firstViewId; viewId < endViewId; viewId++) {
            storage.removeViewSamples(viewId);
        }
        firstViewId = endViewId;
        firstPointId = nextPointId;
    }

    /**
     * Gets the id of the first view of the current reconstruction.
     *
     * @return id of the view, which is the following one to those of the previous reconstructions.
     */
    int getFirstViewId() {
        return firstViewId;
    }

    /**
     * Gets the closed reconstructions.
     *
     * @return ranges of the closed reconstructions, oldest first.
     */
    List<ReconstructionRange> getClosedReconstructions() {
        return List.copyOf(closedReconstructions);
    }

    /**
     * Gets the ids of the views of the current reconstruction that have a camera.
     *
     * @return ids of the views, in ascending order.
     * @throws ReconstructionStorageException if the storage fails.
     */
    List<Integer> getViewIds() {
        return storage.getViewIds().stream().filter(viewId -> viewId >= firstViewId).toList();
    }

    /**
     * Gets the ids of the views of a reconstruction that have a camera.
     *
     * @param range range of the reconstruction.
     * @return ids of the views, in ascending order.
     * @throws ReconstructionStorageException if the storage fails.
     */
    List<Integer> getViewIds(final ReconstructionRange range) {
        return storage.getViewIds().stream()
                .filter(viewId -> viewId >= range.firstViewId() && viewId < range.endViewId())
                .toList();
    }

    /**
     * Gets the ids of the points of the current reconstruction.
     *
     * @return ids of the points, in the order they were created.
     * @throws ReconstructionStorageException if the storage fails.
     */
    List<String> getPointIds() {
        // no point can follow those of the current reconstruction
        return getPointIds(firstPointId, Long.MAX_VALUE);
    }

    /**
     * Gets the ids of the points of a reconstruction.
     *
     * @param range range of the reconstruction.
     * @return ids of the points, in the order they were created.
     * @throws ReconstructionStorageException if the storage fails.
     */
    List<String> getPointIds(final ReconstructionRange range) {
        return getPointIds(range.firstPointId(), range.endPointId());
    }

    /**
     * Gets the ids of the stored points within a range.
     *
     * @param first number of the first id of the range.
     * @param end   number following that of the last id of the range.
     * @return ids of the points, in the numeric order of their ids.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<String> getPointIds(final long first, final long end) {
        return storage.getPointIds().stream()
                .filter(pointId -> {
                    final var number = Long.parseLong(pointId);
                    return number >= first && number < end;
                })
                .sorted(Comparator.comparingLong(Long::parseLong))
                .toList();
    }

    /**
     * Indicates whether the settings of the configuration keep the covariances of points.
     *
     * @return true if they are kept.
     */
    boolean isPointsCovarianceKept() {
        return configuration.isPointsCovarianceKept();
    }

    /**
     * Indicates whether the settings of the configuration keep the covariance of the camera of a view.
     *
     * @param viewId id of a view of the current reconstruction.
     * @return true if it is kept, according to whether the view is one of the first two or an additional one.
     */
    boolean isCameraCovarianceKept(final int viewId) {
        return isInitialView(viewId) ? configuration.isInitialCamerasCovarianceKept()
                : configuration.isAdditionalCamerasCovarianceKept();
    }

    /**
     * Gets the id of the point that a point id currently refers to.
     *
     * @param pointId id of a point.
     * @return the id of the point into which the point having the given id has been joined, or the given id if it has
     * not been joined into another one.
     */
    String resolvePointId(final String pointId) {
        var result = pointId;
        while (aliases.containsKey(result)) {
            result = aliases.get(result);
        }
        return result;
    }

    /**
     * Finds what a match refers to.
     * <p>
     * The sample of the current view is the one having the view id of the current view, and earlier samples are the
     * remaining ones. All of them are identified by their view id and id, so that only those are required in the
     * samples of the match. A point is named by the id of the reconstructed point of the match, or is the point of one
     * of the samples.
     *
     * @param match       a match.
     * @param viewId      id of the current view.
     * @param viewSamples samples of the current view by id.
     * @return what the match refers to, or null if it must be ignored. It is ignored when it is null; its samples or
     * view ids are null or have different lengths; it has no sample or several samples of the current view; it has an
     * unknown sample or point; it names a sample or a point of a closed reconstruction; any of its samples has no
     * coordinates; it names nothing besides the sample of the current view; or what would be joined has two different
     * samples of the same view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    Resolution resolve(
            final MatchedSamples match, final int viewId, final Map<String, Sample2D> viewSamples) {
        final var candidate = evaluate(match, viewId, viewSamples);
        return candidate != null ? candidate.resolution() : null;
    }

    /**
     * Stores the camera and the samples of an accepted view. Samples are copied, and the copies belong to the view of
     * the camera, to no point, and are inliers. The given samples are not modified.
     *
     * @param camera  camera of the view.
     * @param samples samples of the view, whose ids are valid according to {@link #hasValidIds(List[])}.
     * @throws ReconstructionStorageException if the storage fails.
     */
    void acceptView(final EstimatedCamera camera, final List<Sample2D> samples) {
        storage.putCamera(camera);
        acceptSamples(camera.getViewId(), samples);
    }

    /**
     * Stores the samples of an accepted view whose camera is not known yet, as happens with the first view until the
     * second one is accepted. Samples are copied, and the copies belong to the view, to no point, and are inliers. The
     * given samples are not modified.
     *
     * @param viewId  id of the view.
     * @param samples samples of the view, whose ids are valid according to {@link #hasValidIds(List[])}.
     * @throws ReconstructionStorageException if the storage fails.
     */
    void acceptSamples(final int viewId, final List<Sample2D> samples) {
        storage.putSamples(samples.stream().map(sample -> createViewSample(sample, viewId)).toList());
    }

    /**
     * Applies a match of an accepted view, creating, extending or joining points. When several points are joined, the
     * one with the lowest id remains, the samples of the others move to it and the others are removed. The point is
     * then triangulated from all its samples, its samples are marked and everything is stored.
     * <p>
     * A new point is only created when it can be triangulated. An existing point that cannot be triangulated keeps its
     * coordinates. Color data and quality score of an existing point are kept. The stored point has no covariance, since
     * its samples have changed: it must be computed with {@link #updatePointCovariances(Collection)} once all the
     * matches of the view have been applied.
     *
     * @param match       a match, which is not modified.
     * @param viewId      id of the view, which must have been accepted.
     * @param viewSamples samples of the view by id.
     * @return the stored point, or null if the match is ignored as described in
     * {@link #resolve(MatchedSamples, int, Map)} or a new point cannot be triangulated, in which case nothing changes.
     * @throws ReconstructionStorageException if the storage fails.
     */
    ReconstructedPoint3D applyMatch(
            final MatchedSamples match, final int viewId, final Map<String, Sample2D> viewSamples) {
        final var candidate = evaluate(match, viewId, viewSamples);
        if (candidate == null) {
            return null;
        }

        final var pointIds = candidate.resolution().pointIds();
        final var samples = candidate.joinedSamples().values().stream().map(Sample2D::shallowCopyWithoutPoint).toList();
        final var cameras = cameras(samples, new HashMap<>());
        final var coordinates = pointEstimation.triangulate(samples, cameras);
        if (pointIds.isEmpty() && coordinates == null) {
            return null;
        }

        final ReconstructedPoint3D point;
        if (pointIds.isEmpty()) {
            point = new ReconstructedPoint3D();
            point.setId(nextPointId());
        } else {
            point = copy(storage.getPoints(List.of(pointIds.getFirst())).getFirst());
        }
        if (coordinates != null) {
            point.setPoint(coordinates);
            adjustedPoints.clear(number(point.getId()));
        }
        point.setCovariance(null);
        point.setInlier(pointEstimation.classify(point.getPoint(), samples, cameras));
        store(point, samples);

        for (var i = 1; i < pointIds.size(); i++) {
            storage.removePoint(pointIds.get(i));
            aliases.put(pointIds.get(i), point.getId());
        }

        return point;
    }

    /**
     * Stores the cameras and samples of the first pair of views, and creates their points, keeping the estimated
     * coordinates.
     * <p>
     * When there is one estimated point for each match, as with the Dual Image of Absolute Conic and the Dual Absolute
     * Quadric, the point of a match is the one at its position, and points estimated as not valid are kept as outliers.
     * Otherwise, as with the essential matrix, the point of a match is its reconstructed point, and matches without it
     * get no point. A match gets no point either when its estimated point is not finite, when it does not name a sample
     * with coordinates of each view, or when any of those samples already belongs to the point of an earlier match.
     * <p>
     * Whatever method estimated the cameras, the samples are marked as inliers or outliers with their reprojection
     * errors, as those of any other point, and so is the point. A point estimated as not valid stays an outlier.
     * <p>
     * The covariances of the created points, pooling the residuals of all of them, and those of both cameras are then
     * computed and stored, as done by {@link #updatePointCovariances(Collection)} and
     * {@link #updateCameraCovariances(Collection, BundleAdjusterConfiguration)}. Since stored instances are never
     * modified, the given cameras and the returned points do not have them: they must be read from the storage.
     * <p>
     * The id of the estimated points that are stored is set on the given instances.
     *
     * @param estimation      estimated cameras, having their view ids, and points.
     * @param previousSamples samples of the previous view, with valid ids.
     * @param currentSamples  samples of the current view, with valid ids.
     * @param matches         matches used to estimate the cameras.
     * @return the created points, outliers included, in the order of their matches.
     * @throws ReconstructionStorageException if the storage fails.
     */
    List<ReconstructedPoint3D> addInitialPoints(
            final InitialCamerasEstimation.Result estimation, final List<Sample2D> previousSamples,
            final List<Sample2D> currentSamples, final List<MatchedSamples> matches) {
        final var previousCamera = estimation.previousCamera();
        final var currentCamera = estimation.currentCamera();
        acceptView(previousCamera, previousSamples);
        acceptView(currentCamera, currentSamples);

        final var previousById = byId(storage.getViewSamples(previousCamera.getViewId()));
        final var currentById = byId(storage.getViewSamples(currentCamera.getViewId()));
        final var estimatedPoints = estimation.points();
        final var aligned = estimatedPoints.size() == matches.size();

        final var result = new ArrayList<ReconstructedPoint3D>();
        for (var i = 0; i < matches.size(); i++) {
            final var match = matches.get(i);
            final var point = aligned ? estimatedPoints.get(i) : match.getReconstructedPoint();
            final var previous = findSample(match, previousCamera.getViewId(), previousById);
            final var current = findSample(match, currentCamera.getViewId(), currentById);
            if (point == null || !isFinite(point.getPoint()) || !isFree(previous) || !isFree(current)) {
                continue;
            }

            final var samples = List.of(Sample2D.shallowCopyWithoutPoint(previous),
                    Sample2D.shallowCopyWithoutPoint(current));
            point.setId(nextPointId());
            final var inlier = pointEstimation.classify(point.getPoint(), samples,
                    List.of(previousCamera.getCamera(), currentCamera.getCamera()));
            point.setInlier(point.isInlier() && inlier);
            store(point, samples);

            samples.forEach(sample -> {
                final var byId = sample.getViewId() == previousCamera.getViewId() ? previousById : currentById;
                byId.put(sample.getId(), sample);
            });
            result.add(point);
        }

        updatePointCovariances(result.stream().map(ReconstructedPoint3D::getId).toList());
        updateCameraCovariances(List.of(previousCamera.getViewId(), currentCamera.getViewId()), null);
        return result;
    }

    /**
     * Records that the coordinates of some points have been given by an adjustment, which determines how their
     * covariance is computed, until they are triangulated again. It must only be given the points that the adjustment
     * has moved.
     *
     * @param pointIds ids of the points.
     */
    void markAdjusted(final Collection<String> pointIds) {
        pointIds.forEach(pointId -> adjustedPoints.set(number(resolvePointId(pointId))));
    }

    /**
     * Computes and stores the covariances of some points, as one step: when some sample has no covariance, the variance
     * of the samples is estimated from the residuals of all the inlier points among them. Cameras are taken as exact.
     * <p>
     * Outlier points, points whose covariance cannot be computed and all of them when the covariance of points is not
     * kept, get a null one. Points are read by blocks, once to pool the residuals and once to store the covariances, and
     * only those whose covariance changes are stored.
     *
     * @param pointIds ids of the points. The id of a point that was joined into another one refers to that other point,
     *                 and unknown ids are ignored.
     * @throws ReconstructionStorageException if the storage fails.
     */
    void updatePointCovariances(final Collection<String> pointIds) {
        final var ids = pointIds.stream().map(this::resolvePointId).distinct().toList();
        final var kept = isPointsCovarianceKept();
        final var cameraCache = new HashMap<Integer, PinholeCamera>();
        final var pooled = new PointEstimation.PooledVariance();

        if (kept) {
            forEachBlock(ids, (points, pointSamples) -> {
                for (var i = 0; i < points.size(); i++) {
                    final var point = points.get(i);
                    if (point != null && point.isInlier()) {
                        final var samples = pointSamples.get(i);
                        pointEstimation.addResiduals(point.getPoint(), samples, cameras(samples, cameraCache),
                                origin(point), pooled);
                    }
                }
            });
        }

        forEachBlock(ids, (points, pointSamples) -> {
            final var changed = new ArrayList<ReconstructedPoint3D>();
            for (var i = 0; i < points.size(); i++) {
                final var point = points.get(i);
                if (point == null) {
                    continue;
                }

                Matrix covariance = null;
                if (kept && point.isInlier()) {
                    final var samples = pointSamples.get(i);
                    covariance = pointEstimation.covariance(point.getPoint(), samples, cameras(samples, cameraCache),
                            origin(point), pooled);
                }
                if (!Objects.equals(covariance, point.getCovariance())) {
                    final var result = copy(point);
                    result.setCovariance(covariance);
                    changed.add(result);
                }
            }
            if (!changed.isEmpty()) {
                storage.putPoints(changed);
            }
        });
    }

    /**
     * Computes and stores the covariances of the cameras of some views from their inlier samples of inlier points, which
     * are taken as exact.
     * <p>
     * The camera of the first view is held, the one of the second view moves on a sphere around the first one, and the
     * remaining ones are free. Without an adjustment that refines them, the focal lengths of the first two views are
     * tied unless they are obtained with the essential matrix, in which case their intrinsic parameters are fixed; and
     * all intrinsic parameters of additional views are estimated, unless EPnP without suggested values is used. After an
     * adjustment that refines intrinsic parameters, all of them or all but the skewness are estimated for every view, as
     * done by the adjustment.
     * <p>
     * Cameras whose covariance cannot be computed or is not kept, according to whether they belong to the first two
     * views or to additional ones, get a null one. Only cameras whose covariance changes are stored.
     *
     * @param viewIds    ids of the views. Views without camera are ignored.
     * @param adjustment configuration of the adjustment that gave the cameras, or null if they were not adjusted.
     * @throws ReconstructionStorageException if the storage fails.
     */
    void updateCameraCovariances(
            final Collection<Integer> viewIds, final BundleAdjusterConfiguration adjustment) {
        for (final var viewId : viewIds) {
            final var camera = storage.getCamera(viewId);
            if (camera == null) {
                continue;
            }

            final var covariance = isCameraCovarianceKept(viewId) ? cameraCovariance(camera, adjustment) : null;
            if (!Objects.equals(covariance, camera.getCovariance())) {
                final var result = copy(camera);
                result.setCovariance(covariance);
                storage.putCamera(result);
            }
        }
    }

    /**
     * Marks again the points seen by some views, and their samples, using the stored cameras and coordinates. Points
     * are read by blocks, and only those whose marks change are stored. A point marked as outlier loses its covariance.
     * The covariance of a point that becomes an inlier is not computed: its id is returned, so that the caller can
     * compute it.
     *
     * @param viewIds ids of the views.
     * @return ids of the points whose mark, or the mark of any of their samples, has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    List<String> reclassify(final Collection<Integer> viewIds) {
        final var pointIds = viewIds.stream()
                .flatMap(viewId -> storage.getViewSamples(viewId).stream())
                .map(Sample2D::getPointId)
                .filter(Objects::nonNull)
                .distinct()
                .toList();

        final var cameraCache = new HashMap<Integer, PinholeCamera>();
        final var changed = new ArrayList<String>();
        final var blockSize = storage.getPointsPerBlock(storage.getViewIds().size());
        for (var start = 0; start < pointIds.size(); start += blockSize) {
            final var block = pointIds.subList(start, Math.min(start + blockSize, pointIds.size()));
            final var points = storage.getPoints(block);
            final var pointSamples = storage.getPointSamples(block);
            for (var i = 0; i < block.size(); i++) {
                final var point = points.get(i);
                if (point != null && reclassify(point, pointSamples.get(i), cameraCache)) {
                    changed.add(point.getId());
                }
            }
        }
        return changed;
    }

    /**
     * Marks again a point and its samples, storing them if any mark changes.
     *
     * @param point         stored point.
     * @param storedSamples stored samples of the point.
     * @param cameraCache   cameras already read, by view id.
     * @return true if any mark has changed, false otherwise.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private boolean reclassify(final ReconstructedPoint3D point, final List<Sample2D> storedSamples,
                               final Map<Integer, PinholeCamera> cameraCache) {
        final var samples = storedSamples.stream().map(Sample2D::shallowCopyWithoutPoint).toList();
        final var previousMarks = samples.stream().map(Sample2D::isInlier).toList();
        final var inlier = pointEstimation.classify(point.getPoint(), samples, cameras(samples, cameraCache));
        final var marks = samples.stream().map(Sample2D::isInlier).toList();
        if (inlier == point.isInlier() && marks.equals(previousMarks)) {
            return false;
        }

        final var result = copy(point);
        result.setInlier(inlier);
        if (!inlier) {
            result.setCovariance(null);
        }
        store(result, samples);
        return true;
    }

    /**
     * Reads points and their samples by blocks.
     *
     * @param pointIds ids of the points.
     * @param action   receives the points of each block, where unknown ones are null, and the samples of each one of
     *                 them, which must not be modified.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private void forEachBlock(
            final List<String> pointIds,
            final BiConsumer<List<ReconstructedPoint3D>, List<List<Sample2D>>> action) {
        final var blockSize = storage.getPointsPerBlock(storage.getViewIds().size());
        for (var start = 0; start < pointIds.size(); start += blockSize) {
            final var block = pointIds.subList(start, Math.min(start + blockSize, pointIds.size()));
            action.accept(storage.getPoints(block), storage.getPointSamples(block));
        }
    }

    /**
     * Gets how the coordinates of a point were obtained.
     *
     * @param point stored point.
     * @return the origin of its coordinates.
     */
    private PointEstimation.Origin origin(final ReconstructedPoint3D point) {
        return adjustedPoints.get(number(point.getId()))
                ? PointEstimation.Origin.ADJUSTED : PointEstimation.Origin.TRIANGULATED;
    }

    /**
     * Computes the covariance of the camera of a view.
     *
     * @param camera     stored camera.
     * @param adjustment configuration of the adjustment that gave the camera, or null if it was not adjusted.
     * @return the covariance, or null if it cannot be computed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Matrix cameraCovariance(final EstimatedCamera camera, final BundleAdjusterConfiguration adjustment) {
        final var model = cameraModel(camera.getViewId(), adjustment);
        if (model == null) {
            return null;
        }

        final var samples = storage.getViewSamples(camera.getViewId()).stream()
                .filter(sample -> sample.isInlier() && sample.getPointId() != null)
                .toList();
        final var ids = samples.stream().map(Sample2D::getPointId).distinct().toList();
        final var coordinates = new HashMap<String, Point3D>();
        final var blockSize = storage.getPointsPerBlock(storage.getViewIds().size());
        for (var start = 0; start < ids.size(); start += blockSize) {
            storage.getPoints(ids.subList(start, Math.min(start + blockSize, ids.size()))).stream()
                    .filter(point -> point != null && point.isInlier())
                    .forEach(point -> coordinates.put(point.getId(), point.getPoint()));
        }

        final var points = new ArrayList<Point3D>();
        final var points2D = new ArrayList<Point2D>();
        final var sampleCovariances = new ArrayList<Matrix>();
        for (final var sample : samples) {
            final var point = coordinates.get(sample.getPointId());
            if (point != null) {
                points.add(point);
                points2D.add(sample.getPoint());
                sampleCovariances.add(sample.getCovariance());
            }
        }

        return CameraCovarianceEstimation.estimate(camera, model, points, points2D, sampleCovariances);
    }

    /**
     * Gets how the camera of a view was estimated.
     *
     * @param viewId     id of the view.
     * @param adjustment configuration of the adjustment that gave the camera, or null if it was not adjusted.
     * @return the model of the camera, or null if the camera of the second view has no reference centre.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private CameraCovarianceEstimation.Model cameraModel(
            final int viewId, final BundleAdjusterConfiguration adjustment) {
        final CameraCovarianceEstimation.Pose pose;
        Point3D referenceCentre = null;
        if (viewId == firstViewId) {
            pose = CameraCovarianceEstimation.Pose.HELD;
        } else if (viewId == firstViewId + 1) {
            pose = CameraCovarianceEstimation.Pose.ON_SPHERE;
            referenceCentre = firstCameraCentre();
            if (referenceCentre == null) {
                return null;
            }
        } else {
            pose = CameraCovarianceEstimation.Pose.FREE;
        }

        var suggested = new SuggestedIntrinsics(null, null, null, null, null, null);
        final CameraCovarianceEstimation.Intrinsics intrinsics;
        if (adjustment != null && adjustment.getIntrinsicsMode() != BundleAdjusterIntrinsicsMode.FIXED) {
            intrinsics = adjustment.isSkewnessRefined()
                    ? CameraCovarianceEstimation.Intrinsics.ALL
                    : CameraCovarianceEstimation.Intrinsics.WITHOUT_SKEWNESS;
        } else if (isInitialView(viewId)) {
            intrinsics = configuration.getInitialCamerasEstimatorMethod()
                    == InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX
                    ? CameraCovarianceEstimation.Intrinsics.FIXED
                    : CameraCovarianceEstimation.Intrinsics.TIED_FOCAL_LENGTHS;
        } else {
            suggested = SuggestedIntrinsics.of(configuration);
            intrinsics = configuration.getUseEPnPForAdditionalCamerasEstimation() && suggested.isEmpty()
                    ? CameraCovarianceEstimation.Intrinsics.FIXED : CameraCovarianceEstimation.Intrinsics.ALL;
        }

        return new CameraCovarianceEstimation.Model(pose, referenceCentre, intrinsics, suggested);
    }

    /**
     * Gets the centre of the camera of the first view.
     *
     * @return the centre, or null if there is no camera or it cannot be decomposed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Point3D firstCameraCentre() {
        final var first = storage.getCamera(firstViewId);
        if (first == null) {
            return null;
        }

        try {
            final var camera = first.getCamera().copy();
            camera.decompose(false, true);
            return camera.getCameraCenter();
        } catch (final CameraException | NotAvailableException e) {
            return null;
        }
    }

    /**
     * Finds what a match refers to, along with all the samples of what would be joined.
     *
     * @param match       a match.
     * @param viewId      id of the current view.
     * @param viewSamples samples of the current view by id.
     * @return what the match refers to, or null if it must be ignored.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Candidate evaluate(
            final MatchedSamples match, final int viewId, final Map<String, Sample2D> viewSamples) {
        if (!hasConsistentArrays(match)) {
            return null;
        }

        Sample2D newSample = null;
        final var earlierSamples = new ArrayList<Sample2D>();
        final var samples = match.getSamples();
        final var viewIds = match.getViewIds();
        for (var i = 0; i < samples.length; i++) {
            if (samples[i] == null || samples[i].getId() == null) {
                return null;
            }

            final var sampleId = samples[i].getId();
            final Sample2D sample;
            if (viewIds[i] != viewId) {
                if (viewIds[i] < firstViewId) {
                    return null;
                }
                sample = storage.getSample(viewIds[i], sampleId);
                earlierSamples.add(sample);
            } else if (newSample == null) {
                sample = currentSample(viewId, sampleId, viewSamples);
                newSample = sample;
            } else {
                return null;
            }

            if (sample == null || sample.getPoint() == null) {
                return null;
            }
        }

        final var namedPoint = match.getReconstructedPoint();
        if (newSample == null || (earlierSamples.isEmpty() && namedPoint == null)
                || (namedPoint != null && namedPoint.getId() == null)) {
            return null;
        }

        final var named = new ArrayList<>(earlierSamples);
        named.add(newSample);
        final var pointIds = new LinkedHashSet<String>();
        if (namedPoint != null) {
            pointIds.add(resolvePointId(namedPoint.getId()));
        }
        named.stream().map(Sample2D::getPointId).filter(Objects::nonNull).forEach(pointIds::add);

        return join(newSample, earlierSamples, new ArrayList<>(pointIds));
    }

    /**
     * Gathers all the samples of what a match would join.
     *
     * @param newSample      sample of the current view.
     * @param earlierSamples earlier samples of the match.
     * @param pointIds       ids of the points named by the match, without repetitions.
     * @return the candidate, or null if any point is unknown or belongs to a closed reconstruction, or there are two
     * different samples of the same view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Candidate join(
            final Sample2D newSample, final List<Sample2D> earlierSamples, final List<String> pointIds) {
        final var all = new ArrayList<Sample2D>();
        if (!pointIds.isEmpty()) {
            // ids are only known to be numbers once the points are known to exist
            if (storage.getPoints(pointIds).stream().anyMatch(Objects::isNull)
                    || pointIds.stream().anyMatch(pointId -> Long.parseLong(pointId) < firstPointId)) {
                return null;
            }
            storage.getPointSamples(pointIds).forEach(all::addAll);
        }
        all.addAll(earlierSamples);
        all.add(newSample);

        final var joined = new TreeMap<Integer, Sample2D>();
        for (final var sample : all) {
            final var other = joined.putIfAbsent(sample.getViewId(), sample);
            if (other != null && !other.getId().equals(sample.getId())) {
                return null;
            }
        }

        pointIds.sort(Comparator.comparingLong(Long::parseLong));
        return new Candidate(new Resolution(newSample, earlierSamples, pointIds), joined);
    }

    /**
     * Gets the current state of a sample of the current view.
     *
     * @param viewId      id of the current view.
     * @param sampleId    id of the sample.
     * @param viewSamples samples of the current view by id.
     * @return the stored sample if the view has been accepted, otherwise a copy of the given one as it would be stored,
     * or null if the view has no sample with that id.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Sample2D currentSample(
            final int viewId, final String sampleId, final Map<String, Sample2D> viewSamples) {
        final var given = viewSamples.get(sampleId);
        if (given == null) {
            return null;
        }

        final var stored = storage.getSample(viewId, sampleId);
        return stored != null ? stored : createViewSample(given, viewId);
    }

    /**
     * Gets the camera of each sample.
     *
     * @param samples     samples of accepted views.
     * @param cameraCache cameras already read, by view id, to which the read ones are added.
     * @return camera of each sample.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<PinholeCamera> cameras(
            final List<Sample2D> samples, final Map<Integer, PinholeCamera> cameraCache) {
        return samples.stream()
                .map(sample -> cameraCache.computeIfAbsent(sample.getViewId(),
                        viewId -> storage.getCamera(viewId).getCamera()))
                .toList();
    }

    /**
     * Stores a point and its samples, which are set to belong to it.
     *
     * @param point   point having an id.
     * @param samples samples of the point, which are not stored instances.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private void store(final ReconstructedPoint3D point, final List<Sample2D> samples) {
        samples.forEach(sample -> sample.setPointId(point.getId()));
        storage.putSamples(samples);
        storage.putPoints(List.of(point));
    }

    /**
     * Indicates whether a view is one of the first two of the current reconstruction.
     *
     * @param viewId id of a view of the current reconstruction.
     * @return true if it is the first or the second view, false if it is an additional one.
     */
    private boolean isInitialView(final int viewId) {
        return viewId <= firstViewId + 1;
    }

    /**
     * Gets the id of a new point.
     *
     * @return an id that has not been used since the reconstruction was cleared.
     */
    private String nextPointId() {
        return String.valueOf(nextPointId++);
    }

    /**
     * Gets the number of the id of a point.
     *
     * @param pointId id of a point, which is a number as text.
     * @return the number.
     */
    private static int number(final String pointId) {
        return Integer.parseInt(pointId);
    }

    /**
     * Indicates whether a match has samples and view ids of the same length.
     *
     * @param match a match.
     * @return true if the match, its samples and view ids are not null and the lengths are equal, false otherwise.
     */
    private static boolean hasConsistentArrays(final MatchedSamples match) {
        return match != null && match.getSamples() != null && match.getViewIds() != null
                && match.getSamples().length == match.getViewIds().length;
    }

    /**
     * Finds the sample that a match names on a view.
     *
     * @param match       a match.
     * @param viewId      id of the view.
     * @param viewSamples samples of the view by id.
     * @return the sample of the view, or null if the match names none.
     */
    private static Sample2D findSample(
            final MatchedSamples match, final int viewId, final Map<String, Sample2D> viewSamples) {
        if (!hasConsistentArrays(match)) {
            return null;
        }

        final var samples = match.getSamples();
        final var viewIds = match.getViewIds();
        for (var i = 0; i < samples.length; i++) {
            if (viewIds[i] == viewId && samples[i] != null) {
                return viewSamples.get(samples[i].getId());
            }
        }
        return null;
    }

    /**
     * Indicates whether the coordinates of a point are finite, which is not the case of a point at infinity.
     *
     * @param point coordinates of a point.
     * @return true if all inhomogeneous coordinates are finite, false otherwise.
     */
    private static boolean isFinite(final Point3D point) {
        return Double.isFinite(point.getInhomX()) && Double.isFinite(point.getInhomY())
                && Double.isFinite(point.getInhomZ());
    }

    /**
     * Indicates whether a sample can be used to create a point.
     *
     * @param sample a sample, or null.
     * @return true if the sample exists, has coordinates and belongs to no point.
     */
    private static boolean isFree(final Sample2D sample) {
        return sample != null && sample.getPoint() != null && sample.getPointId() == null;
    }

    /**
     * Indexes samples by id.
     *
     * @param samples samples with different ids.
     * @return a modifiable map of the samples by id.
     */
    private static Map<String, Sample2D> byId(final List<Sample2D> samples) {
        return samples.stream().collect(Collectors.toMap(
                Sample2D::getId, Function.identity(), (first, second) -> second, LinkedHashMap::new));
    }

    /**
     * Creates the sample to be stored for a sample of a new view.
     *
     * @param sample a sample of the view.
     * @param viewId id of the view.
     * @return a copy of the sample on the view, belonging to no point and being an inlier.
     */
    private static Sample2D createViewSample(final Sample2D sample, final int viewId) {
        final var result = Sample2D.shallowCopyWithoutPoint(sample);
        result.setViewId(viewId);
        result.setPointId(null);
        result.setInlier(true);
        return result;
    }

    /**
     * What a match refers to. Its samples are stored instances or copies, and must not be modified.
     *
     * @param newSample      sample of the current view.
     * @param earlierSamples samples of earlier views named by the match.
     * @param pointIds       ids of the points that the match names, or that have any of its samples, in ascending order
     *                       and without repetitions. Empty if the match would create a point.
     */
    record Resolution(Sample2D newSample, List<Sample2D> earlierSamples, List<String> pointIds) {

        /**
         * Copies the lists.
         */
        Resolution {
            earlierSamples = List.copyOf(earlierSamples);
            pointIds = List.copyOf(pointIds);
        }
    }

    /**
     * A match that can be applied.
     *
     * @param resolution    what the match refers to.
     * @param joinedSamples all samples of the resulting point, by view id.
     */
    private record Candidate(Resolution resolution, NavigableMap<Integer, Sample2D> joinedSamples) {
    }
}
