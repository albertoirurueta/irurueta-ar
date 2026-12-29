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
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.NotReadyException;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupFitter;
import com.irurueta.numerical.fitting.FittingException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.stream.Collectors;

/**
 * One bundle adjustment of a problem: the fits of the solver, the outliers, the covariances and the result. It is
 * shared by the adjusters, whatever the way their problem keeps the data.
 * <p>
 * Instances are used once and are not thread safe.
 */
final class BundleAdjustment {

    /**
     * Fraction of the pending progress covered by each fit of the solver.
     */
    private static final float PROGRESS_FRACTION_OF_FIT = 0.5f;

    /**
     * Problem being adjusted.
     */
    private final BundleAdjustmentProblem problem;

    /**
     * Configuration of the adjustment.
     */
    private final BundleAdjusterConfiguration configuration;

    /**
     * Notification of the progress of the adjustment.
     */
    private final Consumer<Float> progressListener;

    /**
     * Returns true once the adjustment has been cancelled.
     */
    private final BooleanSupplier cancellation;

    /**
     * Current values of the shared intrinsic parameters, or null if they are not shared or no fit has started.
     */
    private PinholeCameraIntrinsicParameters sharedIntrinsics;

    /**
     * Samples excluded as outliers from the last fit.
     */
    private boolean[] excludedSamples;

    /**
     * Elements of the last fit, or null if there has been none.
     */
    private ParticipationSelector.Selection lastSelection;

    /**
     * Indicates whether the last fit converged and the data allowed to do all the required repetitions.
     */
    private boolean converged;

    /**
     * Number of passes of the solver over the samples.
     */
    private int numberOfPasses;

    /**
     * Progress already completed.
     */
    private float progress;

    /**
     * Covariances of the points, or null if they are not available.
     */
    private Matrix[] pointCovariances;

    /**
     * Covariances of the cameras, or null if they are not available.
     */
    private Matrix[] viewCovariances;

    /**
     * Joint covariance of the requested points, or null if it is not requested or not available.
     */
    private Matrix jointCovariance;

    /**
     * Constructor.
     *
     * @param problem          problem being adjusted.
     * @param progressListener notified of the progress of the adjustment, between 0.0 and 1.0. Values can repeat or
     *                         decrease.
     * @param cancellation     returns true once the adjustment has been cancelled.
     */
    BundleAdjustment(final BundleAdjustmentProblem problem, final Consumer<Float> progressListener,
                     final BooleanSupplier cancellation) {
        this.problem = problem;
        this.progressListener = progressListener;
        this.cancellation = cancellation;
        configuration = problem.getConfiguration();
        excludedSamples = new boolean[problem.getNumberOfSamples()];
    }

    /**
     * Runs the adjustment.
     *
     * @return result of the adjustment.
     * @throws IllegalArgumentException if a group of the input has changed since it was first read.
     * @throws ReconstructionException  if the input cannot be read or the adjustment is cancelled.
     */
    BundleAdjusterResult run() throws ReconstructionException {
        try {
            fitRepeatedly();
            if (converged) {
                computeCovariances();
            }
            return createResult();
        } catch (final BundleAdjustmentProblem.UncheckedReconstructionException e) {
            throw e.getCause();
        }
    }

    /**
     * Creates the fitter of an evaluator, holding the held points and the dummy common parameter.
     *
     * @param problem   problem being adjusted.
     * @param evaluator function to be fitted.
     * @param selection elements taking part.
     * @return the fitter, without covariances.
     */
    static BlockLevenbergMarquardtGroupFitter createFitter(
            final BundleAdjustmentProblem problem, final ReprojectionEvaluator evaluator,
            final ParticipationSelector.Selection selection) {
        final var fitter = new BlockLevenbergMarquardtGroupFitter(evaluator, evaluator,
                evaluator.getNumberOfCommonParameters(), evaluator.getBlockSizes());
        fitter.setItmax(problem.getConfiguration().getMaxIterations());
        fitter.setTol(problem.getConfiguration().getConvergenceTolerance());
        fitter.setCovarianceEnabled(false);
        fitter.setCovarianceAdjusted(false);

        if (selection.getNumberOfCommonParameters() == 0) {
            fitter.hold(0, 0.0);
        }
        for (var block = 0; block < evaluator.getNumberOfBlocks(); block++) {
            if (problem.isPointHeld(evaluator.getBlockPoint(block))) {
                final var offset = fitter.getBlockOffset(block);
                for (var i = offset; i < offset + fitter.getBlockSize(block); i++) {
                    fitter.hold(i, fitter.getA()[i]);
                }
            }
        }
        return fitter;
    }

    /**
     * Fits the data, repeating the fit without outliers while they change, if they have to be left out.
     *
     * @throws CancelledReconstructionException if the adjustment is cancelled.
     */
    private void fitRepeatedly() throws CancelledReconstructionException {
        final var selector = new ParticipationSelector(problem);
        final var outlierSelector = new OutlierSelector(problem);
        var excluded = excludedSamples;
        var repetitions = 0;
        var repeat = true;
        while (repeat) {
            final var selection = selector.select(excluded);
            if (!selection.isEnoughData()) {
                converged = false;
                return;
            }

            excludedSamples = excluded;
            lastSelection = selection;
            converged = fit(selection);

            repeat = false;
            if (configuration.isOutliersIgnored() && repetitions < configuration.getMaxOutlierRepetitions()) {
                excluded = outlierSelector.select(selection);
                repeat = !Arrays.equals(excluded, excludedSamples);
                repetitions++;
            }
        }
    }

    /**
     * Fits the data of a selection, and makes the parameters reached the current state of the problem.
     *
     * @param selection elements taking part, which must be the last selection made on the problem.
     * @return true if the fit converged.
     * @throws CancelledReconstructionException if the adjustment is cancelled.
     */
    private boolean fit(final ParticipationSelector.Selection selection) throws CancelledReconstructionException {
        if (problem.getNumberOfSharedIntrinsics() > 0 && sharedIntrinsics == null) {
            sharedIntrinsics = problem.initialSharedIntrinsics(selection.getUsedViews());
        }

        final var evaluator = createEvaluator(selection);
        final var fitter = createFitter(problem, evaluator, selection);
        final var result = tryFit(fitter);
        numberOfPasses += evaluator.getNumberOfPasses();
        accept(evaluator, fitter, selection);
        return result;
    }

    /**
     * Fits again from the solution to obtain the covariances of cameras and points, if they are kept, and the joint
     * covariance of the requested points, if all of them take part. If that fails, the solution is kept without them.
     * <p>
     * The solution only moves to the one of this fit if covariances of cameras and points are kept, so that requesting a
     * joint covariance never changes the solution.
     *
     * @throws CancelledReconstructionException if the adjustment is cancelled.
     */
    private void computeCovariances() throws CancelledReconstructionException {
        final var kept = configuration.isCovariancesKept();
        final var requested = problem.getJointCovariancePoints();
        final var joint = requested.length > 0 && Arrays.stream(requested).allMatch(lastSelection::isPointUsed);
        if (!kept && !joint) {
            return;
        }

        final var evaluator = createEvaluator(lastSelection);
        final var fitter = createFitter(problem, evaluator, lastSelection);
        final var blockCovariances = new Matrix[kept ? evaluator.getNumberOfBlocks() : 0];
        // the covariances needed by the joint one are kept only for the requested points
        final var requestedPoints = Arrays.stream(requested).boxed().collect(Collectors.toSet());
        final var requestedCovariances = new HashMap<Integer, Matrix>();
        final var requestedCommonCovariances = new HashMap<Integer, Matrix>();
        fitter.setCovarianceEnabled(true);
        fitter.setNdone(1);
        fitter.setBlockCovarianceListener((block, blockCovar, blockCommonCovar) -> {
            if (kept) {
                blockCovariances[block] = blockCovar;
            }
            final var point = evaluator.getBlockPoint(block);
            if (requestedPoints.contains(point)) {
                requestedCovariances.put(point, blockCovar);
                requestedCommonCovariances.put(point, blockCommonCovar);
            }
        });
        if (!tryFit(fitter)) {
            return;
        }

        final var variance = fitter.getReducedChisq();
        // it has to be computed before the covariances of the blocks are scaled in place
        if (joint) {
            jointCovariance = PointsJointCovariance.compute(
                    Arrays.stream(requested).mapToObj(requestedCovariances::get).toList(),
                    Arrays.stream(requested).mapToObj(requestedCommonCovariances::get).toList(),
                    fitter.getCommonCovar(), variance);
        }
        if (kept) {
            accept(evaluator, fitter, lastSelection);
            storeCovariances(evaluator, fitter, blockCovariances, variance);
        }
    }

    /**
     * Stores the covariances of the points that are not held and of the views taking part.
     *
     * @param evaluator        fitted function.
     * @param fitter           fitter which has computed the covariances.
     * @param blockCovariances covariance of each block, which are scaled in place.
     * @param variance         variance of the residuals.
     */
    private void storeCovariances(
            final ReprojectionEvaluator evaluator, final BlockLevenbergMarquardtGroupFitter fitter,
            final Matrix[] blockCovariances, final double variance) {
        pointCovariances = new Matrix[problem.getNumberOfPoints()];
        for (var block = 0; block < blockCovariances.length; block++) {
            final var point = evaluator.getBlockPoint(block);
            if (!problem.isPointHeld(point)) {
                blockCovariances[block].multiplyByScalar(variance);
                pointCovariances[point] = blockCovariances[block];
            }
        }
        viewCovariances = new Matrix[problem.getNumberOfViews()];
        for (var view = 0; view < viewCovariances.length; view++) {
            if (lastSelection.isViewUsed(view)) {
                viewCovariances[view] = problem.getView(view).covariance(fitter.getCommonCovar(), variance);
            }
        }
    }

    /**
     * Creates the evaluator of a fit, whose passes update the progress and allow to cancel it.
     *
     * @param selection elements taking part.
     * @return the evaluator.
     */
    private ReprojectionEvaluator createEvaluator(final ParticipationSelector.Selection selection) {
        final var start = progress;
        final var range = (1.0f - start) * PROGRESS_FRACTION_OF_FIT;
        progress = start + range;
        final var listener = new ReprojectionEvaluator.PassListener() {
            @Override
            public void onPass(final int pass) throws EvaluationException {
                // the number of passes is not known beforehand, so the range of the fit is never completed
                progressListener.accept(start + range * pass / (pass + 1));
                stopIfCancelled();
            }

            @Override
            public void onGroupRead(final int group) throws EvaluationException {
                stopIfCancelled();
            }
        };
        return new ReprojectionEvaluator(problem, selection, sharedIntrinsics, listener);
    }

    /**
     * Runs a fitter, which can fail to converge.
     *
     * @param fitter fitter to be run.
     * @return true if it converged.
     * @throws CancelledReconstructionException if the adjustment is cancelled.
     */
    private boolean tryFit(final BlockLevenbergMarquardtGroupFitter fitter)
            throws CancelledReconstructionException {
        var result = true;
        try {
            fitter.fit();
        } catch (final FittingException e) {
            result = false;
        } catch (final NotReadyException e) {
            // never happens, because the fitter is created with everything it needs
            throw new IllegalStateException(e);
        }
        // a cancellation makes the fit fail
        checkCancelled();
        return result;
    }

    /**
     * Makes the parameters of a fitter the current state of the problem.
     *
     * @param evaluator fitted function.
     * @param fitter    fitter which has been run.
     * @param selection elements taking part.
     */
    private void accept(
            final ReprojectionEvaluator evaluator, final BlockLevenbergMarquardtGroupFitter fitter,
            final ParticipationSelector.Selection selection) {
        evaluator.accept(fitter.getA());
        if (sharedIntrinsics != null) {
            var view = 0;
            while (!selection.isViewUsed(view)) {
                view++;
            }
            sharedIntrinsics = problem.getView(view).getIntrinsics();
        }
    }

    /**
     * Stops the running fit if the adjustment has been cancelled.
     *
     * @throws EvaluationException if it has been cancelled.
     */
    private void stopIfCancelled() throws EvaluationException {
        if (cancellation.getAsBoolean()) {
            throw new EvaluationException();
        }
    }

    /**
     * Checks whether the adjustment has been cancelled.
     *
     * @throws CancelledReconstructionException if it has been cancelled.
     */
    private void checkCancelled() throws CancelledReconstructionException {
        if (cancellation.getAsBoolean()) {
            throw new CancelledReconstructionException();
        }
    }

    /**
     * Creates the result, after giving back their initial values to the elements that have not been adjusted.
     *
     * @return result of the adjustment.
     */
    private BundleAdjusterResult createResult() {
        final var usedSamples = lastSelection == null
                ? new boolean[problem.getNumberOfSamples()] : lastSelection.getUsedSamples();
        // an adjustment that did not converge must not be worse than the initial values
        if (!converged && !(problem.currentSumOfSquares(usedSamples) <= problem.initialSumOfSquares(usedSamples))) {
            problem.reset();
        }

        final var undeterminedViewIds = new LinkedHashSet<Integer>();
        final var cameras = createCameras(undeterminedViewIds);
        final var undeterminedPoints = new LinkedHashSet<Integer>();
        final var outliers = new ArrayList<Sample2D>();
        final var points = createPoints(undeterminedPoints, outliers);

        final var adjusted = lastSelection != null;
        final var summary = new BundleAdjusterResult.Summary(converged,
                adjusted ? problem.initialError(usedSamples) : Double.NaN,
                adjusted ? problem.currentError(usedSamples) : Double.NaN,
                numberOfPasses, pointCovariances != null);
        return new BundleAdjusterResult(cameras, points, outliers, undeterminedViewIds, undeterminedPoints,
                summary, jointCovariance);
    }

    /**
     * Creates the cameras of the result.
     *
     * @param undeterminedViewIds set where the view ids of the undetermined cameras are added.
     * @return the cameras, in the order of the input.
     */
    private List<EstimatedCamera> createCameras(final LinkedHashSet<Integer> undeterminedViewIds) {
        final var result = new ArrayList<EstimatedCamera>(problem.getNumberOfViews());
        for (var i = 0; i < problem.getNumberOfViews(); i++) {
            final var view = problem.getView(i);
            if (lastSelection == null || !lastSelection.isViewUsed(i)) {
                view.reset();
                // a held camera with fixed intrinsic parameters has nothing to be determined
                if (!problem.isViewHeld(i)
                        || configuration.getIntrinsicsMode() != BundleAdjusterIntrinsicsMode.FIXED) {
                    undeterminedViewIds.add(view.getViewId());
                }
            }

            final var camera = view.toCamera();
            if (viewCovariances != null) {
                camera.setCovariance(viewCovariances[i]);
            }
            result.add(camera);
        }
        return result;
    }

    /**
     * Creates the points of the result, and gets the outliers. Both are read in the order of the problem, point by
     * point, so that each group of the input is read only once.
     *
     * @param undeterminedPoints set where the positions of the undetermined points are added.
     * @param outliers           list where the input samples left out as outliers are added.
     * @return the points, in the order of the input.
     */
    private List<ReconstructedPoint3D> createPoints(
            final LinkedHashSet<Integer> undeterminedPoints, final List<Sample2D> outliers) {
        final var result = new ArrayList<ReconstructedPoint3D>(problem.getNumberOfPoints());
        for (var i = 0; i < problem.getNumberOfPoints(); i++) {
            final var source = problem.getSourcePoint(i);
            final var used = lastSelection != null && lastSelection.isPointUsed(i);
            if (!used && !problem.isPointHeld(i)) {
                undeterminedPoints.add(i);
            }

            final var point = new ReconstructedPoint3D();
            point.setId(source.getId());
            if (used && !problem.isPointHeld(i)) {
                point.setPoint(problem.getPoint(i));
            } else {
                point.setPoint(copy(source.getPoint()));
            }
            point.setInlier(source.isInlier());
            point.setQualityScore(source.getQualityScore());
            point.setColorData(source.getColorData());
            if (pointCovariances != null) {
                point.setCovariance(pointCovariances[i]);
            }
            result.add(point);

            for (var sample = problem.getFirstSample(i); sample < problem.getEndSample(i); sample++) {
                if (excludedSamples[sample]) {
                    outliers.add(problem.getSample(sample));
                }
            }
        }
        return result;
    }

    /**
     * Copies a point, keeping its type, so that points at infinity are not lost.
     *
     * @param point point to be copied.
     * @return a new point.
     */
    private Point3D copy(final Point3D point) {
        return point instanceof HomogeneousPoint3D homogeneous
                ? new HomogeneousPoint3D(homogeneous.getHomX(), homogeneous.getHomY(), homogeneous.getHomZ(),
                homogeneous.getHomW())
                : new InhomogeneousPoint3D(point.getInhomX(), point.getInhomY(), point.getInhomZ());
    }
}
