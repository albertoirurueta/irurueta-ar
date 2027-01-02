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

import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;
import java.util.stream.IntStream;
import java.util.stream.Stream;

/**
 * Runs bundle adjustments on the cameras and points of a reconstruction, and stores what they improve.
 * <p>
 * Adjustments only use the inlier samples of inlier points. After an adjustment, points and samples are marked again, so
 * that a sample can be recovered.
 * <p>
 * The covariances given by the adjuster replace those of the cameras and points taking part, also of those whose values
 * do not change. A camera or point that changes and gets none from the adjuster, and a point whose marks change without
 * getting one, has its covariance computed again by the reconstruction, so that no older one is kept for it. The settings
 * of the re-constructor say which covariances are stored.
 * <p>
 * The configuration of the adjuster is used to build the one of each adjustment, and it is restored afterwards. The held
 * views and points of the adjuster configuration are replaced, since other references could change the scale of the
 * reconstruction. The joint covariance requested by that configuration is cleared, since adjustments do not use it and
 * the requested points might not take part in them.
 * <p>
 * An adjustment changes nothing when it fails, when the reconstruction is cancelled, when its result does not match
 * what was adjusted, or when it does not reduce the error. A failure of the storage is always thrown.
 * <p>
 * Each adjustment has a time budget. An adjuster that checks for cancellation stops once it is exceeded, and a result
 * arriving after it is discarded anyway. A result that did not converge can also be discarded. Both are failures, while
 * a cancellation of the reconstruction is not.
 */
final class ReconstructionAdjustment {

    /**
     * Minimum number of older cameras that are held. With fewer, older cameras do not take part.
     */
    private static final int MIN_HELD_VIEWS = 2;

    /**
     * Adjuster of cameras and points.
     */
    private final BundleAdjuster adjuster;

    /**
     * Reconstruction being adjusted.
     */
    private final SparseReconstruction reconstruction;

    /**
     * Indicates whether the reconstruction has been cancelled.
     */
    private final BooleanSupplier cancellation;

    /**
     * Constructor.
     *
     * @param adjuster       adjuster of cameras and points.
     * @param reconstruction reconstruction to be adjusted.
     * @param cancellation   returns true once the reconstruction has been cancelled.
     */
    ReconstructionAdjustment(final BundleAdjuster adjuster, final SparseReconstruction reconstruction,
                             final BooleanSupplier cancellation) {
        this.adjuster = adjuster;
        this.reconstruction = reconstruction;
        this.cancellation = cancellation;
    }

    /**
     * Adjusts the cameras of the last views and the points that they see. The intrinsic parameters are fixed.
     * <p>
     * The window is made of the last views, and its points are the inlier points having an inlier sample in the window.
     * Older cameras that see those points take part and are held when there are 2 or more of them, otherwise they are
     * left out, so that the oldest 2 cameras of the window are the reference of the adjustment.
     *
     * @param views                 number of views of the window, at least 2. All views are used if there are fewer.
     * @param maxMilliseconds       time budget expressed in milliseconds, or {@link Integer#MAX_VALUE} for no limit.
     * @param nonConvergedDiscarded true to discard a result that did not converge.
     * @return what has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    Changes adjustLocal(final int views, final int maxMilliseconds, final boolean nonConvergedDiscarded) {
        final var storage = reconstruction.getStorage();
        final var viewIds = reconstruction.getViewIds();
        final var window = viewIds.subList(Math.max(0, viewIds.size() - views), viewIds.size());

        final var pointIds = inlierPointIds(storage, window.stream()
                .flatMap(viewId -> storage.getViewSamples(viewId).stream())
                .filter(Sample2D::isInlier)
                .map(Sample2D::getPointId)
                .filter(Objects::nonNull)
                .distinct()
                .toList());
        final var older = olderViewIds(pointIds, Set.copyOf(window));
        final Set<Integer> held = older.size() >= MIN_HELD_VIEWS ? older : Set.of();

        final var adjustedViewIds = new ArrayList<>(held);
        adjustedViewIds.addAll(window);

        final var configuration = adjuster.getConfiguration().copy()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.FIXED)
                // skewness is only refined along with shared intrinsic parameters
                .setSkewnessRefined(false)
                .setHeldViewIds(held);
        return adjust(configuration, adjustedViewIds, pointIds, maxMilliseconds, nonConvergedDiscarded);
    }

    /**
     * Adjusts all cameras and inlier points, holding none of them and refining the intrinsic parameters as set in the
     * configuration of the adjuster.
     *
     * @param maxMilliseconds       time budget expressed in milliseconds, or {@link Integer#MAX_VALUE} for no limit.
     * @param nonConvergedDiscarded true to discard a result that did not converge.
     * @return what has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    Changes adjustAll(final int maxMilliseconds, final boolean nonConvergedDiscarded) {
        final var storage = reconstruction.getStorage();
        final var configuration = adjuster.getConfiguration().copy().setHeldViewIds(Set.of());
        return adjust(configuration, reconstruction.getViewIds(),
                inlierPointIds(storage, reconstruction.getPointIds()), maxMilliseconds, nonConvergedDiscarded);
    }

    /**
     * Keeps the ids of the points that are inliers, reading them by blocks.
     *
     * @param storage  storage of the reconstruction.
     * @param pointIds ids of points.
     * @return ids of the stored inlier points, in the same order.
     * @throws ReconstructionStorageException if the storage fails.
     */
    static List<String> inlierPointIds(final GuardedReconstructionStorage storage, final List<String> pointIds) {
        return blocks(storage, pointIds)
                .flatMap(block -> storage.getPoints(block).stream())
                .filter(point -> point != null && point.isInlier())
                .map(ReconstructedPoint3D::getId)
                .toList();
    }

    /**
     * Gets the views out of the window that have inlier samples of some points.
     *
     * @param pointIds ids of the points.
     * @param window   ids of the views of the window.
     * @return ids of the older views, in ascending order.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Set<Integer> olderViewIds(final List<String> pointIds, final Set<Integer> window) {
        return blocks(reconstruction.getStorage(), pointIds)
                .flatMap(block -> reconstruction.getStorage().getPointSamples(block).stream())
                .flatMap(List::stream)
                .filter(Sample2D::isInlier)
                .map(Sample2D::getViewId)
                .filter(viewId -> !window.contains(viewId))
                .collect(Collectors.toCollection(TreeSet::new));
    }

    /**
     * Runs an adjustment and, if it is accepted, stores what has changed.
     *
     * @param configuration         configuration of the adjustment, whose held points and points of joint covariance
     *                              are replaced.
     * @param viewIds               ids of the views taking part.
     * @param pointIds              ids of the points taking part.
     * @param maxMilliseconds       time budget expressed in milliseconds, or {@link Integer#MAX_VALUE} for no limit.
     * @param nonConvergedDiscarded true to discard a result that did not converge.
     * @return what has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Changes adjust(final BundleAdjusterConfiguration configuration, final List<Integer> viewIds,
                           final List<String> pointIds, final int maxMilliseconds,
                           final boolean nonConvergedDiscarded) {
        // the adjuster rejects an adjustment without points
        if (pointIds.isEmpty()) {
            return Changes.NONE;
        }

        configuration.setHeldPoints(Set.of()).setJointCovariancePointIds(List.of());
        final var storage = reconstruction.getStorage();
        final var input = new StorageBundleAdjusterInput(storage, viewIds, pointIds, cancellation);
        BundleAdjusterResult result = null;
        RuntimeException cause = null;
        final var start = System.nanoTime();
        try {
            result = run(configuration, input, maxMilliseconds);
        } catch (final ReconstructionStorageException e) {
            throw e;
        } catch (final LockedException | ReconstructionException | RuntimeException e) {
            // cameras and points are kept as they were
            cause = ReconstructionStepException.unchecked(e);
        }
        final var elapsed = System.nanoTime() - start;

        // the adjuster could have hidden a failure of the storage
        final var failure = storage.getFailure();
        if (failure != null) {
            throw failure;
        }
        if (cancellation.getAsBoolean()) {
            return Changes.unchanged(result);
        }
        if (!isUsable(result, viewIds.size(), pointIds.size())) {
            return Changes.failed(result, cause);
        }
        // not every adjuster checks for cancellation, so a late result can be received
        if (maxMilliseconds != Integer.MAX_VALUE && elapsed > TimeUnit.MILLISECONDS.toNanos(maxMilliseconds)) {
            return Changes.failed(result,
                    ReconstructionStepException.unchecked(new CancelledReconstructionException()));
        }
        if (nonConvergedDiscarded && !result.isConverged()) {
            return Changes.failed(result, null);
        }
        // a NaN error is not an improvement
        if (!(result.getFinalError() < result.getInitialError())) {
            return Changes.unchanged(result);
        }

        final var viewIdsToCompute = new ArrayList<Integer>();
        final var changedViewIds = storeCameras(
                result.getCameras(), viewIds, configuration.getHeldViewIds(), viewIdsToCompute);
        final var givenPointIds = new HashSet<String>();
        final var pointIdsToCompute = new LinkedHashSet<String>();
        final var changedPointIds = new LinkedHashSet<>(
                storePoints(result.getPoints(), pointIds, givenPointIds, pointIdsToCompute));
        // the covariance of a point depends on how its coordinates were obtained
        reconstruction.markAdjusted(changedPointIds);

        final var reclassified = reconstruction.reclassify(viewIds.stream()
                .filter(viewId -> !configuration.getHeldViewIds().contains(viewId))
                .toList());
        changedPointIds.addAll(reclassified);

        // covariances are computed once cameras, points and marks are stored
        reclassified.stream().filter(pointId -> !givenPointIds.contains(pointId)).forEach(pointIdsToCompute::add);
        reconstruction.updatePointCovariances(pointIdsToCompute);
        reconstruction.updateCameraCovariances(viewIdsToCompute, configuration);
        return new Changes(changedViewIds, List.copyOf(changedPointIds), false, result, null);
    }

    /**
     * Runs the adjuster with a configuration and a time limit, restoring its previous configuration and removing the
     * limit afterwards.
     *
     * @param configuration   configuration of the adjustment.
     * @param input           input of the adjustment.
     * @param maxMilliseconds time budget expressed in milliseconds, or {@link Integer#MAX_VALUE} for no limit.
     * @return result of the adjustment.
     * @throws LockedException                if the adjuster is locked.
     * @throws ReconstructionException        if the adjustment fails.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private BundleAdjusterResult run(final BundleAdjusterConfiguration configuration,
                                     final BundleAdjusterInput input, final int maxMilliseconds)
            throws LockedException, ReconstructionException {
        final var previous = adjuster.getConfiguration();
        adjuster.setConfiguration(configuration);
        try {
            adjuster.setMaxMilliseconds(maxMilliseconds);
            return adjuster.adjust(input);
        } finally {
            adjuster.setMaxMilliseconds(Integer.MAX_VALUE);
            adjuster.setConfiguration(previous);
        }
    }

    /**
     * Stores the cameras that have changed, and the covariances of all the ones that are not held. A changed camera
     * without a covariance in the result gets a null one, and an unchanged one keeps its previous one. It is always null
     * when the settings of the re-constructor do not keep it.
     *
     * @param cameras   adjusted cameras, in the order of the view ids.
     * @param viewIds   ids of the views taking part.
     * @param held      ids of the held views, whose cameras are never stored.
     * @param toCompute receives the ids of the views whose covariance has to be computed again.
     * @return ids of the views whose camera has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<Integer> storeCameras(
            final List<EstimatedCamera> cameras, final List<Integer> viewIds, final Set<Integer> held,
            final List<Integer> toCompute) {
        final var storage = reconstruction.getStorage();
        final var changed = new ArrayList<Integer>();
        for (var i = 0; i < viewIds.size(); i++) {
            final var viewId = viewIds.get(i);
            if (held.contains(viewId)) {
                continue;
            }

            final var previous = storage.getCamera(viewId);
            final var adjusted = cameras.get(i);
            final var moved =
                    !adjusted.getCamera().getInternalMatrix().equals(previous.getCamera().getInternalMatrix());
            final var kept = reconstruction.isCameraCovarianceKept(viewId);
            var covariance = kept ? adjusted.getCovariance() : null;
            if (kept && covariance == null) {
                if (moved) {
                    toCompute.add(viewId);
                } else {
                    covariance = previous.getCovariance();
                }
            }

            if (moved || !Objects.equals(covariance, previous.getCovariance())) {
                final var camera = new EstimatedCamera();
                camera.setId(previous.getId());
                camera.setViewId(viewId);
                camera.setCamera(moved ? adjusted.getCamera() : previous.getCamera());
                camera.setQualityScore(previous.getQualityScore());
                camera.setCovariance(covariance);
                storage.putCamera(camera);
            }
            if (moved) {
                changed.add(viewId);
            }
        }
        return changed;
    }

    /**
     * Stores the points that have changed, and the covariances of all the ones taking part. A changed point without a
     * covariance in the result gets a null one, and an unchanged one keeps its previous one. It is always null when the
     * settings of the re-constructor do not keep it.
     *
     * @param points    adjusted points, in the order of the point ids.
     * @param pointIds  ids of the points taking part.
     * @param given     receives the ids of the points that get the covariance of the result.
     * @param toCompute receives the ids of the points whose covariance has to be computed again.
     * @return ids of the points whose coordinates have changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<String> storePoints(
            final List<ReconstructedPoint3D> points, final List<String> pointIds, final Set<String> given,
            final Set<String> toCompute) {
        final var storage = reconstruction.getStorage();
        final var kept = reconstruction.isPointsCovarianceKept();
        final var changed = new ArrayList<String>();
        var start = 0;
        for (final var block : blocks(storage, pointIds).toList()) {
            final var previousPoints = storage.getPoints(block);
            final var updated = new ArrayList<ReconstructedPoint3D>();
            for (var i = 0; i < previousPoints.size(); i++) {
                final var previous = previousPoints.get(i);
                final var adjusted = points.get(start + i);
                final var moved =
                        !Arrays.equals(coordinates(previous.getPoint()), coordinates(adjusted.getPoint()));
                var covariance = kept ? adjusted.getCovariance() : null;
                if (covariance != null) {
                    given.add(previous.getId());
                } else if (kept) {
                    if (moved) {
                        toCompute.add(previous.getId());
                    } else {
                        covariance = previous.getCovariance();
                    }
                }

                if (moved || !Objects.equals(covariance, previous.getCovariance())) {
                    final var point = SparseReconstruction.copy(previous);
                    if (moved) {
                        point.setPoint(adjusted.getPoint());
                        changed.add(point.getId());
                    }
                    point.setCovariance(covariance);
                    updated.add(point);
                }
            }
            if (!updated.isEmpty()) {
                storage.putPoints(updated);
            }
            start += block.size();
        }
        return changed;
    }

    /**
     * Splits the ids of points into the blocks that are read or written at once.
     *
     * @param storage  storage of the reconstruction.
     * @param pointIds ids of points.
     * @return the blocks, in order.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private static Stream<List<String>> blocks(
            final GuardedReconstructionStorage storage, final List<String> pointIds) {
        final var size = storage.getPointsPerBlock(storage.getViewIds().size());
        return IntStream.iterate(0, start -> start < pointIds.size(), start -> start + size)
                .mapToObj(start -> pointIds.subList(start, Math.min(start + size, pointIds.size())));
    }

    /**
     * Indicates whether an adjustment has given a result that could be stored.
     *
     * @param result         result of an adjustment, or null if it failed.
     * @param numberOfViews  number of views taking part.
     * @param numberOfPoints number of points taking part.
     * @return true if the result has all cameras and points with finite values.
     */
    private static boolean isUsable(
            final BundleAdjusterResult result, final int numberOfViews, final int numberOfPoints) {
        return result != null
                && result.getCameras().size() == numberOfViews
                && result.getPoints().size() == numberOfPoints
                && result.getCameras().stream().allMatch(ReconstructionAdjustment::isValid)
                && result.getPoints().stream().allMatch(ReconstructionAdjustment::isValid);
    }

    /**
     * Indicates whether an adjusted camera can be stored.
     *
     * @param camera an adjusted camera.
     * @return true if it has a camera whose matrix is finite.
     */
    private static boolean isValid(final EstimatedCamera camera) {
        if (camera.getCamera() == null) {
            return false;
        }

        final var matrix = camera.getCamera().getInternalMatrix();
        return IntStream.range(0, matrix.getRows() * matrix.getColumns())
                .allMatch(i -> Double.isFinite(matrix.getElementAtIndex(i)));
    }

    /**
     * Indicates whether an adjusted point can be stored.
     *
     * @param point an adjusted point.
     * @return true if it has finite coordinates.
     */
    private static boolean isValid(final ReconstructedPoint3D point) {
        return point.getPoint() != null && Arrays.stream(coordinates(point.getPoint())).allMatch(Double::isFinite);
    }

    /**
     * Gets the inhomogeneous coordinates of a point.
     *
     * @param point a point.
     * @return its coordinates.
     */
    private static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * What an adjustment has changed.
     *
     * @param viewIds  ids of the views whose camera has changed.
     * @param pointIds ids of the points whose coordinates or mark, or the mark of any of their samples, have changed.
     * @param failed   true if the adjustment could not be run or its result cannot be used, in which case nothing has
     *                 changed.
     * @param result   result given by the adjuster, or null if it did not run or gave none.
     * @param cause    exception that made the adjustment fail, or null if it did not fail or no exception was involved.
     */
    record Changes(List<Integer> viewIds, List<String> pointIds, boolean failed, BundleAdjusterResult result,
                   RuntimeException cause) {

        /**
         * Nothing has changed because no adjustment has been run.
         */
        static final Changes NONE = new Changes(List.of(), List.of(), false, null, null);

        /**
         * Copies the lists.
         */
        Changes {
            viewIds = List.copyOf(viewIds);
            pointIds = List.copyOf(pointIds);
        }

        /**
         * Creates the changes of an adjustment that has not failed and changes nothing.
         *
         * @param result result given by the adjuster, or null if it gave none.
         * @return the changes.
         */
        static Changes unchanged(final BundleAdjusterResult result) {
            return new Changes(List.of(), List.of(), false, result, null);
        }

        /**
         * Creates the changes of an adjustment that could not be run or whose result cannot be used.
         *
         * @param result result given by the adjuster, or null if it gave none.
         * @param cause  exception that made the adjustment fail, or null if no exception was involved.
         * @return the changes.
         */
        static Changes failed(final BundleAdjusterResult result, final RuntimeException cause) {
            return new Changes(List.of(), List.of(), true, result, cause);
        }

        /**
         * Indicates whether nothing has changed.
         *
         * @return true if no view and no point has changed.
         */
        boolean isEmpty() {
            return viewIds.isEmpty() && pointIds.isEmpty();
        }
    }
}
