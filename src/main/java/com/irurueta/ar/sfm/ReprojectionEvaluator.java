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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupFunctionEvaluator;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtSampleGroup;

import java.util.Arrays;
import java.util.function.IntPredicate;
import java.util.stream.IntStream;

/**
 * Reprojection function of one bundle adjustment, as fitted by a
 * {@link com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupFitter} with a single group of samples.
 * <p>
 * The <i>used samples</i> are those of the selection, in the order of the problem, and sample {@code 2 i + c} of the
 * fitter is coordinate {@code c} (0 horizontal, 1 vertical) of used sample {@code i}. Its measured value is the
 * coordinate of the input sample, and its standard deviation is {@code 1 / sqrt(weight)}.
 * <p>
 * The <i>blocks</i> of the fitter are the points that take part, in the order of the problem, with their 3 coordinates,
 * including the points held by the caller, whose coordinates must be held in the fitter. The parameters are the common
 * ones, placed as the views were configured by the selection, followed by those of the blocks. If the selection has no
 * common parameters, there is a single dummy one, at position 0, that no sample uses and that must be held too, because
 * the fitter requires at least one.
 * <p>
 * The evaluator relies on the configuration that the views of the problem have when it is built, so it must not be used
 * after another selection is made. After {@link #accept(double[])} it can be used for another fit, which starts from
 * the accepted state.
 * <p>
 * Instances are not thread safe.
 */
final class ReprojectionEvaluator implements BlockLevenbergMarquardtGroupFunctionEvaluator {

    /**
     * Residual, on each coordinate, of a sample whose projection is not finite for the parameters being tried. It is
     * large enough to make the fitter reject such parameters.
     */
    static final double UNEVALUABLE_RESIDUAL = 1e6;

    /**
     * Number of coordinates of a 3D point, which is the size of every block.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Number of coordinates of a 2D sample.
     */
    private static final int SAMPLE_SIZE = 2;

    /**
     * Maximum number of common parameters used by a sample: the intrinsic parameters and a free pose.
     */
    private static final int MAX_LOCAL_PARAMETERS =
            AdjustedView.NUM_INTRINSICS + AdjustedView.NUM_FREE_POSE_PARAMETERS;

    /**
     * Value used when no projection is kept.
     */
    private static final int NONE = -1;

    /**
     * Problem being adjusted.
     */
    private final BundleAdjustmentProblem problem;

    /**
     * Callback called at the start of every pass.
     */
    private final PassListener listener;

    /**
     * Positions in the problem of the used views.
     */
    private final int[] usedViews;

    /**
     * Position in the problem of the point of each block.
     */
    private final int[] blockPoints;

    /**
     * Position in the problem of each used sample.
     */
    private final int[] usedSamples;

    /**
     * Number of common parameters of the fitter, including the dummy one if needed.
     */
    private final int numberOfCommonParameters;

    /**
     * Samples given to the fitter.
     */
    private final BlockLevenbergMarquardtSampleGroup sampleGroup;

    /**
     * Image coordinates of the last projection.
     */
    private final double[] projection = new double[SAMPLE_SIZE];

    /**
     * Derivatives of the last projection respect to the common parameters, by rows.
     */
    private final double[] commonJacobian = new double[SAMPLE_SIZE * MAX_LOCAL_PARAMETERS];

    /**
     * Derivatives of the last projection respect to the point, by rows.
     */
    private final double[] pointJacobian = new double[SAMPLE_SIZE * POINT_SIZE];

    /**
     * Used sample whose last projection is kept for its vertical coordinate, or {@link #NONE}.
     */
    private int projectedSample = NONE;

    /**
     * Indicates whether the last projection is finite.
     */
    private boolean finite;

    /**
     * Number of passes over the samples.
     */
    private int numberOfPasses;

    /**
     * Constructor. When intrinsic parameters are shared, the given ones are set into all used views, so that all of
     * them start from the same values (see {@link BundleAdjustmentProblem#setSharedIntrinsics(int, PinholeCameraIntrinsicParameters)}). No other state
     * of the problem is modified.
     *
     * @param problem          problem being adjusted.
     * @param selection        elements that take part, obtained from the current state of the problem. It must be the
     *                         last selection made on the problem.
     * @param sharedIntrinsics current shared intrinsic parameters, which are required when intrinsic parameters are
     *                         shared and ignored otherwise.
     * @param listener         callback called at the start of every pass.
     * @throws IllegalArgumentException if the problem, the selection or the listener are null, if the selection does
     *                                  not have enough data, or if shared intrinsic parameters are required and
     *                                  missing.
     */
    ReprojectionEvaluator(
            final BundleAdjustmentProblem problem, final ParticipationSelector.Selection selection,
            final PinholeCameraIntrinsicParameters sharedIntrinsics, final PassListener listener) {
        if (problem == null || selection == null || listener == null) {
            throw new IllegalArgumentException("a problem, a selection and a listener are required");
        }
        if (!selection.isEnoughData()) {
            throw new IllegalArgumentException("there is not enough data");
        }
        final var shared = problem.getNumberOfSharedIntrinsics() > 0;
        if (shared && sharedIntrinsics == null) {
            throw new IllegalArgumentException("shared intrinsic parameters are required");
        }

        this.problem = problem;
        this.listener = listener;
        usedViews = positions(problem.getNumberOfViews(), selection::isViewUsed);
        blockPoints = positions(problem.getNumberOfPoints(), selection::isPointUsed);
        usedSamples = positions(problem.getNumberOfSamples(), selection::isSampleUsed);
        // the fitter requires at least one common parameter
        numberOfCommonParameters = Math.max(1, selection.getNumberOfCommonParameters());

        if (shared) {
            for (final var view : usedViews) {
                problem.setSharedIntrinsics(view, sharedIntrinsics);
            }
        }

        sampleGroup = createSampleGroup();
    }

    /**
     * Gets the number of dimensions of the input points. Samples are identified by their position, so input points have
     * a single coordinate which is not used.
     *
     * @return 1.
     */
    @Override
    public int getNumberOfDimensions() {
        return 1;
    }

    /**
     * Creates the parameters of the current state of the problem: the common ones, with null rotation increments and
     * sphere coordinates and a null dummy parameter, followed by the coordinates of the point of each block.
     *
     * @return a new array of parameters.
     */
    @Override
    public double[] createInitialParametersArray() {
        final var result = new double[numberOfCommonParameters + POINT_SIZE * blockPoints.length];
        for (final var view : usedViews) {
            problem.getView(view).initialParameters(result);
        }

        for (var block = 0; block < blockPoints.length; block++) {
            final var point = problem.getPoint(blockPoints[block]);
            final var offset = numberOfCommonParameters + POINT_SIZE * block;
            for (var i = 0; i < POINT_SIZE; i++) {
                result[offset + i] = point.getInhomogeneousCoordinate(i);
            }
        }
        return result;
    }

    /**
     * Evaluates one coordinate of the projection of a sample. Both coordinates come from one projection, so the
     * vertical one must be evaluated right after the horizontal one with the same parameters to reuse it. The first
     * sample starts a new pass.
     * <p>
     * If the projection is not finite, the value is the measured one plus {@link #UNEVALUABLE_RESIDUAL}, and all
     * derivatives are zero.
     *
     * @param group             position of the group, which is 0.
     * @param i                 position of the sample within the group.
     * @param block             position of the block of the sample.
     * @param point             input point of the sample, which is not used.
     * @param commonParams      values of the common parameters used by the sample.
     * @param blockParams       coordinates of the point.
     * @param commonDerivatives array where the derivatives respect to the common parameters are stored.
     * @param blockDerivatives  array where the derivatives respect to the point are stored.
     * @return image coordinate of the sample.
     * @throws EvaluationException if the listener throws it at the start of a pass.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    @Override
    public double evaluate(
            final int group, final int i, final int block, final double[] point, final double[] commonParams,
            final double[] blockParams, final double[] commonDerivatives, final double[] blockDerivatives)
            throws EvaluationException {
        if (group == 0 && i == 0) {
            numberOfPasses++;
            projectedSample = NONE;
            listener.onPass(numberOfPasses);
        }

        final var used = i / SAMPLE_SIZE;
        final var coordinate = i % SAMPLE_SIZE;
        final var sample = usedSamples[used];
        if (coordinate == 0 || projectedSample != used) {
            finite = problem.getView(problem.getSampleView(sample))
                    .project(commonParams, blockParams, projection, commonJacobian, pointJacobian);
        }
        projectedSample = coordinate == 0 ? used : NONE;

        if (!finite) {
            Arrays.fill(commonDerivatives, 0.0);
            Arrays.fill(blockDerivatives, 0.0);
            final var observation = problem.getObservation(sample);
            return (coordinate == 0 ? observation.getInhomX() : observation.getInhomY()) + UNEVALUABLE_RESIDUAL;
        }

        System.arraycopy(commonJacobian, coordinate * commonParams.length, commonDerivatives, 0, commonParams.length);
        System.arraycopy(pointJacobian, coordinate * POINT_SIZE, blockDerivatives, 0, POINT_SIZE);
        return projection[coordinate];
    }

    /**
     * Gets the samples of all blocks, to be read by the fitter as a single group.
     *
     * @return group of samples.
     */
    BlockLevenbergMarquardtSampleGroup getSampleGroup() {
        return sampleGroup;
    }

    /**
     * Gets the number of common parameters of the fitter.
     *
     * @return number of common parameters of the selection, or 1 if it has none.
     */
    int getNumberOfCommonParameters() {
        return numberOfCommonParameters;
    }

    /**
     * Gets the number of blocks.
     *
     * @return number of points that take part.
     */
    int getNumberOfBlocks() {
        return blockPoints.length;
    }

    /**
     * Gets the sizes of the blocks.
     *
     * @return a new array with 3 for each block.
     */
    int[] getBlockSizes() {
        final var result = new int[blockPoints.length];
        Arrays.fill(result, POINT_SIZE);
        return result;
    }

    /**
     * Gets the point of a block.
     *
     * @param block position of the block.
     * @return position of its point in the problem.
     */
    int getBlockPoint(final int block) {
        return blockPoints[block];
    }

    /**
     * Gets the number of passes over the samples made by all fits.
     *
     * @return number of passes.
     */
    int getNumberOfPasses() {
        return numberOfPasses;
    }

    /**
     * Makes some fitted parameters the current state of the used views and of the points of the blocks that are not
     * held. Since rotation increments and sphere coordinates are relative to the previous state, the same parameters
     * must not be accepted twice.
     *
     * @param parameters all parameters of the fitter.
     */
    void accept(final double[] parameters) {
        for (final var view : usedViews) {
            problem.getView(view).accept(parameters);
        }

        for (var block = 0; block < blockPoints.length; block++) {
            final var point = blockPoints[block];
            if (!problem.isPointHeld(point)) {
                final var offset = numberOfCommonParameters + POINT_SIZE * block;
                problem.setPoint(point, new InhomogeneousPoint3D(
                        parameters[offset], parameters[offset + 1], parameters[offset + 2]));
            }
        }
        projectedSample = NONE;
    }

    /**
     * Creates the samples given to the fitter. Samples of a view share the array of its common parameters.
     *
     * @return group of samples.
     */
    private BlockLevenbergMarquardtSampleGroup createSampleGroup() {
        final var numberOfSamples = SAMPLE_SIZE * usedSamples.length;
        final var sampleBlocks = new int[numberOfSamples];
        final var commonParameters = new int[numberOfSamples][];
        final var y = new double[numberOfSamples];
        final var sig = new double[numberOfSamples];

        var block = 0;
        for (var used = 0; used < usedSamples.length; used++) {
            final var sample = usedSamples[used];
            // samples and blocks are both sorted by point, and every used sample belongs to a used point
            while (blockPoints[block] != problem.getSamplePoint(sample)) {
                block++;
            }
            final var positions = problem.getView(problem.getSampleView(sample)).getCommonParameterPositions();
            final var deviation = 1.0 / Math.sqrt(problem.getWeight(sample));
            final var observation = problem.getObservation(sample);
            for (var coordinate = 0; coordinate < SAMPLE_SIZE; coordinate++) {
                final var i = SAMPLE_SIZE * used + coordinate;
                sampleBlocks[i] = block;
                commonParameters[i] = positions;
                y[i] = coordinate == 0 ? observation.getInhomX() : observation.getInhomY();
                sig[i] = deviation;
            }
        }

        try {
            return new BlockLevenbergMarquardtSampleGroup(
                    sampleBlocks, commonParameters, new Matrix(numberOfSamples, 1), y, sig);
        } catch (final AlgebraException e) {
            // never happens, because a selection with enough data has samples
            throw new IllegalStateException(e);
        }
    }

    /**
     * Gets the positions of the selected elements.
     *
     * @param length   number of elements.
     * @param selected indicates whether an element is selected.
     * @return positions of the selected elements, in increasing order.
     */
    private static int[] positions(final int length, final IntPredicate selected) {
        return IntStream.range(0, length).filter(selected).toArray();
    }

    /**
     * Callback of the passes of a fit over its samples, used to notify progress and to cancel it.
     */
    interface PassListener {

        /**
         * Called before the first sample of a pass is evaluated.
         *
         * @param pass number of passes made by the evaluator, including this one.
         * @throws EvaluationException to stop the fit, which then fails with this exception as its cause.
         */
        void onPass(int pass) throws EvaluationException;
    }
}
