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
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.BooleanSupplier;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

/**
 * Runs bundle adjustments on the cameras and points of a reconstruction, and stores what they improve.
 * <p>
 * Adjustments only use the inlier samples of inlier points. After an adjustment, points and samples are marked again, so
 * that a sample can be recovered.
 * <p>
 * The configuration of the adjuster is used to build the one of each adjustment, and it is restored afterwards. The held
 * views and points of the adjuster configuration are replaced, since other references could change the scale of the
 * reconstruction.
 * <p>
 * An adjustment changes nothing when it fails, when the reconstruction is cancelled, when its result does not match
 * what was adjusted, or when it does not reduce the error. A failure of the storage is always thrown.
 */
final class ReconstructionAdjustment {

    /**
     * Number of points read or written at once.
     */
    private static final int BLOCK_SIZE = StorageBundleAdjusterInput.POINTS_PER_GROUP;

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
     * @param views number of views of the window, at least 2. All views are used if there are fewer.
     * @return what has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    Changes adjustLocal(final int views) {
        final var storage = reconstruction.getStorage();
        final var viewIds = storage.getViewIds();
        final var window = viewIds.subList(Math.max(0, viewIds.size() - views), viewIds.size());

        final var pointIds = inlierPointIds(window.stream()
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
        return adjust(configuration, adjustedViewIds, pointIds);
    }

    /**
     * Adjusts all cameras and inlier points, holding none of them and refining the intrinsic parameters as set in the
     * configuration of the adjuster.
     *
     * @return what has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    Changes adjustAll() {
        final var storage = reconstruction.getStorage();
        final var configuration = adjuster.getConfiguration().copy().setHeldViewIds(Set.of());
        return adjust(configuration, storage.getViewIds(), inlierPointIds(storage.getPointIds()));
    }

    /**
     * Keeps the ids of the points that are inliers.
     *
     * @param pointIds ids of points.
     * @return ids of the stored inlier points, in the same order.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<String> inlierPointIds(final List<String> pointIds) {
        return blocks(pointIds.size())
                .mapToObj(start -> block(pointIds, start))
                .flatMap(block -> reconstruction.getStorage().getPoints(block).stream())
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
        return blocks(pointIds.size())
                .mapToObj(start -> block(pointIds, start))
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
     * @param configuration configuration of the adjustment, whose held points are replaced.
     * @param viewIds       ids of the views taking part.
     * @param pointIds      ids of the points taking part.
     * @return what has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private Changes adjust(final BundleAdjusterConfiguration configuration, final List<Integer> viewIds,
                           final List<String> pointIds) {
        // the adjuster rejects an adjustment without points
        if (pointIds.isEmpty()) {
            return Changes.NONE;
        }

        configuration.setHeldPoints(Set.of());
        final var storage = reconstruction.getStorage();
        final var input = new StorageBundleAdjusterInput(storage, viewIds, pointIds, cancellation);
        final var result = run(configuration, input);

        // the adjuster could have hidden a failure of the storage
        final var failure = storage.getFailure();
        if (failure != null) {
            throw failure;
        }
        if (cancellation.getAsBoolean()) {
            return Changes.NONE;
        }
        if (!isUsable(result, viewIds.size(), pointIds.size())) {
            return Changes.FAILED;
        }
        // a NaN error is not an improvement
        if (!(result.getFinalError() < result.getInitialError())) {
            return Changes.NONE;
        }

        final var changedViewIds = storeCameras(result.getCameras(), viewIds, configuration.getHeldViewIds());
        final var changedPointIds = new LinkedHashSet<>(storePoints(result.getPoints(), pointIds));
        changedPointIds.addAll(reconstruction.reclassify(viewIds.stream()
                .filter(viewId -> !configuration.getHeldViewIds().contains(viewId))
                .toList()));
        return new Changes(changedViewIds, List.copyOf(changedPointIds), false);
    }

    /**
     * Runs the adjuster with a configuration, restoring its previous one afterwards.
     *
     * @param configuration configuration of the adjustment.
     * @param input         input of the adjustment.
     * @return result of the adjustment, or null if it fails.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private BundleAdjusterResult run(final BundleAdjusterConfiguration configuration,
                                     final BundleAdjusterInput input) {
        try {
            final var previous = adjuster.getConfiguration();
            adjuster.setConfiguration(configuration);
            try {
                return adjuster.adjust(input);
            } finally {
                adjuster.setConfiguration(previous);
            }
        } catch (final ReconstructionStorageException e) {
            throw e;
        } catch (final LockedException | ReconstructionException | RuntimeException e) {
            // cameras and points are kept as they were
            return null;
        }
    }

    /**
     * Stores the cameras that have changed.
     *
     * @param cameras adjusted cameras, in the order of the view ids.
     * @param viewIds ids of the views taking part.
     * @param held    ids of the held views, whose cameras are never stored.
     * @return ids of the views whose camera has changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<Integer> storeCameras(
            final List<EstimatedCamera> cameras, final List<Integer> viewIds, final Set<Integer> held) {
        final var storage = reconstruction.getStorage();
        final var changed = new ArrayList<Integer>();
        for (var i = 0; i < viewIds.size(); i++) {
            final var viewId = viewIds.get(i);
            if (held.contains(viewId)) {
                continue;
            }

            final var previous = storage.getCamera(viewId);
            final var adjusted = cameras.get(i);
            if (!adjusted.getCamera().getInternalMatrix().equals(previous.getCamera().getInternalMatrix())) {
                final var camera = new EstimatedCamera();
                camera.setId(previous.getId());
                camera.setViewId(viewId);
                camera.setCamera(adjusted.getCamera());
                camera.setQualityScore(previous.getQualityScore());
                camera.setCovariance(adjusted.getCovariance() != null
                        ? adjusted.getCovariance() : previous.getCovariance());
                storage.putCamera(camera);
                changed.add(viewId);
            }
        }
        return changed;
    }

    /**
     * Stores the points that have changed.
     *
     * @param points   adjusted points, in the order of the point ids.
     * @param pointIds ids of the points taking part.
     * @return ids of the points that have changed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<String> storePoints(final List<ReconstructedPoint3D> points, final List<String> pointIds) {
        final var storage = reconstruction.getStorage();
        final var changed = new ArrayList<String>();
        blocks(pointIds.size()).forEach(start -> {
            final var previousPoints = storage.getPoints(block(pointIds, start));
            final var updated = new ArrayList<ReconstructedPoint3D>();
            for (var i = 0; i < previousPoints.size(); i++) {
                final var previous = previousPoints.get(i);
                final var adjusted = points.get(start + i);
                if (!Arrays.equals(coordinates(previous.getPoint()), coordinates(adjusted.getPoint()))) {
                    final var point = SparseReconstruction.copy(previous);
                    point.setPoint(adjusted.getPoint());
                    if (adjusted.getCovariance() != null) {
                        point.setCovariance(adjusted.getCovariance());
                    }
                    updated.add(point);
                    changed.add(point.getId());
                }
            }
            if (!updated.isEmpty()) {
                storage.putPoints(updated);
            }
        });
        return changed;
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
     * Gets the positions where the blocks of a list start.
     *
     * @param size size of the list.
     * @return the start of each block.
     */
    private static IntStream blocks(final int size) {
        return IntStream.iterate(0, start -> start < size, start -> start + BLOCK_SIZE);
    }

    /**
     * Gets a block of a list.
     *
     * @param pointIds a list.
     * @param start    position where the block starts.
     * @return the block.
     */
    private static List<String> block(final List<String> pointIds, final int start) {
        return pointIds.subList(start, Math.min(start + BLOCK_SIZE, pointIds.size()));
    }

    /**
     * What an adjustment has changed.
     *
     * @param viewIds  ids of the views whose camera has changed.
     * @param pointIds ids of the points whose coordinates or mark, or the mark of any of their samples, have changed.
     * @param failed   true if the adjustment could not be run or its result cannot be used, in which case nothing has
     *                 changed.
     */
    record Changes(List<Integer> viewIds, List<String> pointIds, boolean failed) {

        /**
         * Nothing has changed.
         */
        static final Changes NONE = new Changes(List.of(), List.of(), false);

        /**
         * Nothing has changed because the adjustment could not be run or its result cannot be used.
         */
        static final Changes FAILED = new Changes(List.of(), List.of(), true);

        /**
         * Copies the lists.
         */
        Changes {
            viewIds = List.copyOf(viewIds);
            pointIds = List.copyOf(pointIds);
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
