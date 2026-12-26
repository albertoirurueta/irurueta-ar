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

import com.irurueta.geometry.PinholeCamera;

import java.util.ArrayList;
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
 */
final class SparseReconstruction {

    /**
     * Number of points read at once when points are marked again.
     */
    private static final int BLOCK_SIZE = 1000;

    /**
     * Storage of the reconstruction.
     */
    private final GuardedReconstructionStorage storage;

    /**
     * Triangulates points and decides which samples and points are inliers.
     */
    private final PointEstimation pointEstimation;

    /**
     * For the id of each point that has been joined into another one, the id of that other point.
     */
    private final Map<String, String> aliases = new HashMap<>();

    /**
     * Number used as id of the next point.
     */
    private long nextPointId;

    /**
     * Constructor. The storage is not cleared.
     *
     * @param storage         storage of the reconstruction.
     * @param pointEstimation triangulates points and decides which samples and points are inliers.
     */
    SparseReconstruction(final ReconstructionStorage storage, final PointEstimation pointEstimation) {
        this.storage = new GuardedReconstructionStorage(storage);
        this.pointEstimation = pointEstimation;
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
     * Gets the storage of the reconstruction.
     *
     * @return the storage, which remembers its first failure.
     */
    GuardedReconstructionStorage getStorage() {
        return storage;
    }

    /**
     * Removes all data of the storage, forgets its failure and the joined points, and starts point ids again.
     *
     * @throws ReconstructionStorageException if the storage cannot be cleared.
     */
    void clear() {
        aliases.clear();
        nextPointId = 0;
        storage.clear();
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
     * unknown sample or point; any of its samples has no coordinates; it names nothing besides the sample of the
     * current view; or what would be joined has two different samples of the same view.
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
     * coordinates. Color data and quality score of an existing point are kept.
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
        final var samples = candidate.joinedSamples().values().stream().map(Sample2D::new).toList();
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
        }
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
     * get no point. A match gets no point either when it does not name a sample with coordinates of each view, or when
     * any of those samples already belongs to the point of an earlier match.
     * <p>
     * The validity marks of the estimator are kept, and samples remain inliers until the point is extended or marked
     * again, whatever method estimated the cameras: the initial pair comes from a linear estimation, so its cameras need
     * not reproject the points within the threshold, and marking them with their reprojection errors could leave no
     * point to estimate the camera of the next view.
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
            if (point == null || !isFree(previous) || !isFree(current)) {
                continue;
            }

            final var samples = List.of(new Sample2D(previous), new Sample2D(current));
            point.setId(nextPointId());
            store(point, samples);

            samples.forEach(sample -> {
                final var byId = sample.getViewId() == previousCamera.getViewId() ? previousById : currentById;
                byId.put(sample.getId(), sample);
            });
            result.add(point);
        }
        return result;
    }

    /**
     * Marks again the points seen by some views, and their samples, using the stored cameras and coordinates. Points
     * are read by blocks, and only those whose marks change are stored.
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
        for (var start = 0; start < pointIds.size(); start += BLOCK_SIZE) {
            final var block = pointIds.subList(start, Math.min(start + BLOCK_SIZE, pointIds.size()));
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
        final var samples = storedSamples.stream().map(Sample2D::new).toList();
        final var previousMarks = samples.stream().map(Sample2D::isInlier).toList();
        final var inlier = pointEstimation.classify(point.getPoint(), samples, cameras(samples, cameraCache));
        final var marks = samples.stream().map(Sample2D::isInlier).toList();
        if (inlier == point.isInlier() && marks.equals(previousMarks)) {
            return false;
        }

        final var result = copy(point);
        result.setInlier(inlier);
        store(result, samples);
        return true;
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
     * @return the candidate, or null if any point is unknown or there are two different samples of the same view.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Candidate join(
            final Sample2D newSample, final List<Sample2D> earlierSamples, final List<String> pointIds) {
        final var all = new ArrayList<Sample2D>();
        if (!pointIds.isEmpty()) {
            if (storage.getPoints(pointIds).stream().anyMatch(Objects::isNull)) {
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
     * Gets the id of a new point.
     *
     * @return an id that has not been used since the reconstruction was cleared.
     */
    private String nextPointId() {
        return String.valueOf(nextPointId++);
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
        final var result = new Sample2D(sample);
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
