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
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.NotReadyException;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupFitter;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupReader;
import com.irurueta.numerical.fitting.FittingException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashSet;
import java.util.List;

/**
 * Bundle adjustment of cameras and 3D points that keeps all the data of the input in memory.
 * <p>
 * The reprojection error of all samples is minimized with a block Levenberg-Marquardt solver, where each point is a
 * block and the parameters of the cameras are common to all blocks. Position and orientation are kept by holding the
 * pose of a reference camera, and scale by keeping the distance from it to the centre of a second camera, unless the
 * elements held by the caller already fix them.
 * <p>
 * Cameras and points that do not have enough data are left out, keep their initial values and are reported as
 * undetermined. When outliers are left out, the adjustment is repeated while the set of outliers changes, up to the
 * maximum number of repetitions of the configuration. Each repetition starts from the result of the previous one.
 * <p>
 * Refining intrinsic parameters needs cameras seeing the scene from different enough directions. In particular, when
 * the principal axes of all cameras meet at one point, {@link BundleAdjusterIntrinsicsMode#PER_VIEW} cannot determine
 * them: the adjustment can converge with a null error to wrong focal lengths.
 * <p>
 * If the adjustment does not converge, the result has the adjusted values only if their error is not higher than the
 * error of the initial ones.
 */
public class InMemoryBundleAdjuster extends BundleAdjuster {

    /**
     * Fraction of the pending progress covered by each fit of the solver.
     */
    private static final float PROGRESS_FRACTION_OF_FIT = 0.5f;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Constructor with default configuration and no listener.
     */
    public InMemoryBundleAdjuster() {
        super();
    }

    /**
     * Constructor with configuration and no listener.
     *
     * @param configuration configuration of the adjustment.
     * @throws IllegalArgumentException if configuration is null.
     */
    public InMemoryBundleAdjuster(final BundleAdjusterConfiguration configuration) {
        super(configuration);
    }

    /**
     * Constructor with listener and default configuration.
     *
     * @param listener listener to be notified of events, or null.
     */
    public InMemoryBundleAdjuster(final BundleAdjusterListener listener) {
        super(listener);
    }

    /**
     * Constructor with configuration and listener.
     *
     * @param configuration configuration of the adjustment.
     * @param listener      listener to be notified of events, or null.
     * @throws IllegalArgumentException if configuration is null.
     */
    public InMemoryBundleAdjuster(
            final BundleAdjusterConfiguration configuration, final BundleAdjusterListener listener) {
        super(configuration, listener);
    }

    /**
     * Does the adjustment.
     *
     * @param input cameras, points and samples to adjust.
     * @return result of the adjustment.
     * @throws IllegalArgumentException if the input is not valid for the configuration.
     * @throws ReconstructionException  if the input cannot be read or the adjustment is cancelled.
     */
    @Override
    protected BundleAdjusterResult doAdjust(final BundleAdjusterInput input) throws ReconstructionException {
        final var problem = new BundleAdjustmentProblem(input, getConfiguration());
        checkCancelled();
        return new Adjustment(problem).run();
    }

    /**
     * State of one adjustment.
     */
    private final class Adjustment {

        /**
         * Problem being adjusted.
         */
        private final BundleAdjustmentProblem problem;

        /**
         * Configuration of the adjustment.
         */
        private final BundleAdjusterConfiguration configuration;

        /**
         * Current values of the shared intrinsic parameters, or null if they are not shared or no fit has started.
         */
        private double[] sharedIntrinsics;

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
         * Constructor.
         *
         * @param problem problem being adjusted.
         */
        private Adjustment(final BundleAdjustmentProblem problem) {
            this.problem = problem;
            configuration = problem.getConfiguration();
            excludedSamples = new boolean[problem.getNumberOfSamples()];
        }

        /**
         * Runs the adjustment.
         *
         * @return result of the adjustment.
         * @throws CancelledReconstructionException if the adjustment is cancelled.
         */
        private BundleAdjusterResult run() throws CancelledReconstructionException {
            fitRepeatedly();
            if (converged && configuration.isCovariancesKept()) {
                computeCovariances();
            }
            return createResult();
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
                sharedIntrinsics = new double[AdjustedView.NUM_INTRINSICS];
                problem.initialSharedIntrinsics(selection.getUsedViews(), sharedIntrinsics);
            }

            final var evaluator = createEvaluator(selection);
            final var fitter = createFitter(evaluator, selection);
            final var result = tryFit(fitter);
            numberOfPasses += evaluator.getNumberOfPasses();
            accept(evaluator, fitter, selection);
            return result;
        }

        /**
         * Fits again from the solution to obtain the covariances. If that fails, the solution is kept without them.
         *
         * @throws CancelledReconstructionException if the adjustment is cancelled.
         */
        private void computeCovariances() throws CancelledReconstructionException {
            final var evaluator = createEvaluator(lastSelection);
            final var fitter = createFitter(evaluator, lastSelection);
            final var blockCovariances = new Matrix[evaluator.getNumberOfBlocks()];
            fitter.setCovarianceEnabled(true);
            fitter.setNdone(1);
            fitter.setBlockCovarianceListener((block, blockCovar, blockCommonCovar) ->
                    blockCovariances[block] = blockCovar);
            if (!tryFit(fitter)) {
                return;
            }

            accept(evaluator, fitter, lastSelection);
            final var variance = fitter.getReducedChisq();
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
            return new ReprojectionEvaluator(problem, selection, sharedIntrinsics, pass -> {
                // the number of passes is not known beforehand, so the range of the fit is never completed
                notifyProgress(start + range * pass / (pass + 1));
                if (isCancelled()) {
                    throw new EvaluationException();
                }
            });
        }

        /**
         * Creates the fitter of an evaluator, holding the held points and the dummy common parameter.
         *
         * @param evaluator function to be fitted.
         * @param selection elements taking part.
         * @return the fitter, without covariances.
         */
        private BlockLevenbergMarquardtGroupFitter createFitter(
                final ReprojectionEvaluator evaluator, final ParticipationSelector.Selection selection) {
            final var fitter = new BlockLevenbergMarquardtGroupFitter(evaluator,
                    BlockLevenbergMarquardtGroupReader.of(evaluator.getSampleGroup(), evaluator.getNumberOfBlocks()),
                    evaluator.getNumberOfCommonParameters(), evaluator.getBlockSizes());
            fitter.setItmax(configuration.getMaxIterations());
            fitter.setTol(configuration.getConvergenceTolerance());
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
                problem.getView(view).getIntrinsics(sharedIntrinsics);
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
            final var points = createPoints(undeterminedPoints);

            final var outliers = new ArrayList<Sample2D>();
            for (var sample = 0; sample < excludedSamples.length; sample++) {
                if (excludedSamples[sample]) {
                    outliers.add(problem.getSample(sample));
                }
            }

            final var adjusted = lastSelection != null;
            final var summary = new BundleAdjusterResult.Summary(converged,
                    adjusted ? problem.initialError(usedSamples) : Double.NaN,
                    adjusted ? problem.currentError(usedSamples) : Double.NaN,
                    numberOfPasses, pointCovariances != null);
            return new BundleAdjusterResult(cameras, points, outliers, undeterminedViewIds, undeterminedPoints,
                    summary);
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
         * Creates the points of the result.
         *
         * @param undeterminedPoints set where the positions of the undetermined points are added.
         * @return the points, in the order of the input.
         */
        private List<ReconstructedPoint3D> createPoints(final LinkedHashSet<Integer> undeterminedPoints) {
            final var result = new ArrayList<ReconstructedPoint3D>(problem.getNumberOfPoints());
            final var coordinates = new double[POINT_SIZE];
            for (var i = 0; i < problem.getNumberOfPoints(); i++) {
                final var source = problem.getSourcePoint(i);
                final var used = lastSelection != null && lastSelection.isPointUsed(i);
                if (!used && !problem.isPointHeld(i)) {
                    undeterminedPoints.add(i);
                }

                final var point = new ReconstructedPoint3D();
                point.setId(source.getId());
                if (used && !problem.isPointHeld(i)) {
                    problem.getPoint(i, coordinates);
                    point.setPoint(new InhomogeneousPoint3D(coordinates[0], coordinates[1], coordinates[2]));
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
}
