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
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.numerical.NotReadyException;
import com.irurueta.numerical.fitting.FittingException;

import java.util.Arrays;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;

/**
 * Joint covariance of stored points in the metric stratum, obtained from the reprojection function of the views,
 * inlier points and inlier samples of a reconstruction kept in a storage, linearized at the stored state. Nothing is
 * held except what an adjustment holds to fix the reference, and nothing is moved: the storage is only read.
 * <p>
 * Instances are not thread safe.
 */
final class StoredPointsCovariance {

    /**
     * Minimum number of iterations the fitter needs to end and compute covariances after one iteration without
     * improvement.
     */
    private static final int MIN_ITERATIONS = 2;

    /**
     * Storage of the reconstruction.
     */
    private final GuardedReconstructionStorage storage;

    /**
     * Configuration of the adjuster of the reconstruction, which is not modified.
     */
    private final BundleAdjusterConfiguration configuration;

    /**
     * Indicates whether only the data of one group of points is kept in memory.
     */
    private final boolean byBlocks;

    /**
     * Constructor.
     *
     * @param storage       storage of the reconstruction.
     * @param configuration configuration of the adjuster of the reconstruction.
     * @param byBlocks      true to keep only the data of one group of points in memory.
     */
    StoredPointsCovariance(final GuardedReconstructionStorage storage,
                           final BundleAdjusterConfiguration configuration, final boolean byBlocks) {
        this.storage = storage;
        this.configuration = configuration;
        this.byBlocks = byBlocks;
    }

    /**
     * Computes the joint covariance of some points.
     *
     * @param viewIds                ids of the views of the reconstruction that have a camera.
     * @param reconstructionPointIds ids of all the points of the reconstruction.
     * @param pointIds               ids of the requested points, which can be repeated.
     * @return a new matrix of size 3N x 3N, N being the number of ids, in the order given.
     * @throws NotAvailableException          if a point is an outlier, is not one of the reconstruction or does not
     *                                        take part, or if the data is not valid or enough, or the covariance cannot
     *                                        be computed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    Matrix compute(final List<Integer> viewIds, final List<String> reconstructionPointIds,
                   final List<String> pointIds) throws NotAvailableException {
        final var inliers = ReconstructionAdjustment.inlierPointIds(storage, reconstructionPointIds);
        if (!new HashSet<>(inliers).containsAll(pointIds)) {
            throw new NotAvailableException("outlier points have no covariance");
        }

        final var problem = createProblem(viewIds, inliers, pointIds);
        final var requested = problem.getJointCovariancePoints();
        final var selection = new ParticipationSelector(problem).select(new boolean[problem.getNumberOfSamples()]);
        if (!selection.isEnoughData()) {
            throw new NotAvailableException("there is not enough data");
        }
        if (!Arrays.stream(requested).allMatch(selection::isPointUsed)) {
            throw new NotAvailableException("a point cannot be determined");
        }

        final var evaluator = ReprojectionEvaluator.atCurrentState(problem, selection, pass -> {
            // the fit neither notifies progress nor can be cancelled
        });
        return fit(problem, selection, evaluator, requested);
    }

    /**
     * Creates the problem of the views and inlier points, without anything held by the caller.
     *
     * @param viewIds   ids of the views.
     * @param inliers   ids of the inlier points.
     * @param requested ids of the points whose joint covariance is requested.
     * @return the problem.
     * @throws NotAvailableException          if the data is not valid for an adjustment.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private BundleAdjustmentProblem createProblem(final List<Integer> viewIds, final List<String> inliers,
                                                  final List<String> requested) throws NotAvailableException {
        final var input = new StorageBundleAdjusterInput(storage, viewIds, inliers, () -> false);
        final var copy = configuration.copy()
                .setHeldViewIds(Set.of())
                .setHeldPoints(Set.of())
                .setOutliersIgnored(false)
                .setJointCovariancePointIds(requested);
        try {
            return new BundleAdjustmentProblem(input, copy, byBlocks);
        } catch (final IllegalArgumentException | ReconstructionException e) {
            throw new NotAvailableException(e);
        }
    }

    /**
     * Fits a linearized function and computes the joint covariance of the requested points from the result.
     *
     * @param problem   problem of the function.
     * @param selection elements taking part.
     * @param evaluator linearized function.
     * @param requested positions of the requested points, all of which take part.
     * @return the joint covariance.
     * @throws NotAvailableException          if it cannot be computed.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private static Matrix fit(
            final BundleAdjustmentProblem problem, final ParticipationSelector.Selection selection,
            final ReprojectionEvaluator evaluator, final int[] requested) throws NotAvailableException {
        final var fitter = BundleAdjustment.createFitter(problem, evaluator, selection);
        final var points = Arrays.stream(requested).boxed().collect(Collectors.toSet());
        final var covariances = new HashMap<Integer, Matrix>();
        final var commonCovariances = new HashMap<Integer, Matrix>();
        fitter.setCovarianceEnabled(true);
        fitter.setItmax(Math.max(MIN_ITERATIONS, problem.getConfiguration().getMaxIterations()));
        fitter.setNdone(1);
        fitter.setBlockCovarianceListener((block, blockCovar, blockCommonCovar) -> {
            final var point = evaluator.getBlockPoint(block);
            if (points.contains(point)) {
                covariances.put(point, blockCovar);
                commonCovariances.put(point, blockCommonCovar);
            }
        });
        try {
            fitter.fit();
        } catch (final FittingException | NotReadyException e) {
            throw new NotAvailableException(e);
        }

        final var variance = problem.currentSumOfSquares(selection.getUsedSamples())
                / fitter.getChisqDegreesOfFreedom();
        final var result = PointsJointCovariance.compute(
                Arrays.stream(requested).mapToObj(covariances::get).toList(),
                Arrays.stream(requested).mapToObj(commonCovariances::get).toList(),
                fitter.getCommonCovar(), variance);
        if (result == null) {
            throw new NotAvailableException("the covariance cannot be computed");
        }
        return result;
    }
}
