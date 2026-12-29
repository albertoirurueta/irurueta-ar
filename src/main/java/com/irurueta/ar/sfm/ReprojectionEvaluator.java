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
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupReader;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtSampleGroup;

import java.util.Arrays;
import java.util.function.IntPredicate;
import java.util.stream.IntStream;

/**
 * Reprojection function of one bundle adjustment, as fitted by a
 * {@link com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupFitter}, and reader of its samples.
 * <p>
 * When the problem works by blocks, the fitter has one group of samples for each group of the problem that has at least
 * one point taking part. The samples of a group are built each time the fitter reads it, and only those of the last
 * group read are needed. Otherwise, the fitter has a single group with all the samples, which is built once, because
 * the fitter evaluates every sample twice in each iteration when there are several groups.
 * <p>
 * The <i>used samples</i> are those of the selection, in the order of the problem, and sample {@code 2 i + c} of a
 * group of the fitter is coordinate {@code c} (0 horizontal, 1 vertical) of used sample {@code i} of that group. Its
 * measured value is the coordinate of the input sample, and its standard deviation is {@code 1 / sqrt(weight)}.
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
 * An evaluator created with {@link #atCurrentState} gives the function linearized at the state that the problem has
 * when it is created: all measured and evaluated values are 0, so that a fit does not move the parameters, and the
 * derivatives of each sample are those of its view and point at that state. It is used to obtain covariances without
 * changing the problem.
 * <p>
 * Instances are not thread safe.
 */
final class ReprojectionEvaluator
        implements BlockLevenbergMarquardtGroupFunctionEvaluator, BlockLevenbergMarquardtGroupReader {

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
     * Position among the used samples of the first one of each group of the fitter, followed by their number.
     */
    private final int[] groupSampleStarts;

    /**
     * Position of the first block of each group of the fitter, followed by the number of blocks.
     */
    private final int[] groupBlockStarts;

    /**
     * Samples of each group of the fitter once built, or null if the problem works by blocks.
     */
    private final BlockLevenbergMarquardtSampleGroup[] sampleGroups;

    /**
     * Local parameters of each used view at the state where the function is linearized, indexed by the position of the
     * view in the problem, or null if the function is not linearized.
     */
    private final double[][] linearizedViews;

    /**
     * Coordinates of the point of each block where the function is linearized, or null if it is not linearized.
     */
    private final double[][] linearizedBlocks;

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
        this(problem, selection, listener, false);
        if (problem.getNumberOfSharedIntrinsics() > 0) {
            if (sharedIntrinsics == null) {
                throw new IllegalArgumentException("shared intrinsic parameters are required");
            }
            for (final var view : usedViews) {
                problem.setSharedIntrinsics(view, sharedIntrinsics);
            }
        }
    }

    /**
     * Constructor which does not modify the problem.
     *
     * @param problem    problem being adjusted.
     * @param selection  elements that take part. It must be the last selection made on the problem.
     * @param listener   callback called at the start of every pass.
     * @param linearized true to linearize the function at the current state of the problem.
     * @throws IllegalArgumentException if the problem, the selection or the listener are null, or if the selection does
     *                                  not have enough data.
     */
    private ReprojectionEvaluator(
            final BundleAdjustmentProblem problem, final ParticipationSelector.Selection selection,
            final PassListener listener, final boolean linearized) {
        if (problem == null || selection == null || listener == null) {
            throw new IllegalArgumentException("a problem, a selection and a listener are required");
        }
        if (!selection.isEnoughData()) {
            throw new IllegalArgumentException("there is not enough data");
        }

        this.problem = problem;
        this.listener = listener;
        usedViews = positions(problem.getNumberOfViews(), selection::isViewUsed);
        blockPoints = positions(problem.getNumberOfPoints(), selection::isPointUsed);
        usedSamples = positions(problem.getNumberOfSamples(), selection::isSampleUsed);
        // the fitter requires at least one common parameter
        numberOfCommonParameters = Math.max(1, selection.getNumberOfCommonParameters());
        linearizedViews = linearized ? currentViewParameters() : null;
        linearizedBlocks = linearized ? currentBlockCoordinates() : null;

        final var blockStarts = new int[problem.getNumberOfGroups() + 1];
        final var sampleStarts = new int[problem.getNumberOfGroups() + 1];
        var groups = 0;
        var block = 0;
        var used = 0;
        for (var group = 0; group < problem.getNumberOfGroups(); group++) {
            final var endPoint = problem.getGroupFirstPoint(group + 1);
            final var firstBlock = block;
            while (block < blockPoints.length && blockPoints[block] < endPoint) {
                block++;
            }
            if (block > firstBlock) {
                // used samples are sorted by point, and every used sample belongs to a used point
                final var endSample = problem.getEndSample(blockPoints[block - 1]);
                while (used < usedSamples.length && usedSamples[used] < endSample) {
                    used++;
                }
                groups++;
                blockStarts[groups] = block;
                sampleStarts[groups] = used;
            }
        }
        if (problem.isByBlocks()) {
            groupBlockStarts = Arrays.copyOf(blockStarts, groups + 1);
            groupSampleStarts = Arrays.copyOf(sampleStarts, groups + 1);
            sampleGroups = null;
        } else {
            // all the data is in memory, and a single group lets the fitter evaluate each sample once per iteration
            groupBlockStarts = new int[]{0, blockPoints.length};
            groupSampleStarts = new int[]{0, usedSamples.length};
            sampleGroups = new BlockLevenbergMarquardtSampleGroup[1];
        }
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
     * sample of the first group starts a new pass.
     * <p>
     * If the projection is not finite, the value is the measured one plus {@link #UNEVALUABLE_RESIDUAL}, and all
     * derivatives are zero.
     *
     * @param group             position of the group of the fitter.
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

        final var used = groupSampleStarts[group] + i / SAMPLE_SIZE;
        final var coordinate = i % SAMPLE_SIZE;
        final var sample = usedSamples[used];
        if (coordinate == 0 || projectedSample != used) {
            final var view = problem.getSampleView(sample);
            finite = problem.getView(view).project(
                    linearizedViews == null ? commonParams : linearizedViews[view],
                    linearizedBlocks == null ? blockParams : linearizedBlocks[block],
                    projection, commonJacobian, pointJacobian);
        }
        projectedSample = coordinate == 0 ? used : NONE;

        if (!finite) {
            Arrays.fill(commonDerivatives, 0.0);
            Arrays.fill(blockDerivatives, 0.0);
            return measuredValue(sample, coordinate) + UNEVALUABLE_RESIDUAL;
        }

        System.arraycopy(commonJacobian, coordinate * commonParams.length, commonDerivatives, 0, commonParams.length);
        System.arraycopy(pointJacobian, coordinate * POINT_SIZE, blockDerivatives, 0, POINT_SIZE);
        return linearizedViews == null ? projection[coordinate] : 0.0;
    }

    /**
     * Gets the number of groups of the fitter.
     *
     * @return number of groups of the problem with at least one point taking part if it works by blocks, otherwise 1.
     */
    @Override
    public int getNumberOfGroups() {
        return groupBlockStarts.length - 1;
    }

    /**
     * Gets the number of blocks of a group of the fitter.
     *
     * @param group position of the group of the fitter.
     * @return number of points of the group that take part.
     */
    @Override
    public int getNumberOfBlocks(final int group) {
        return groupBlockStarts[group + 1] - groupBlockStarts[group];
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
     * Gets the number of samples of a group of the fitter, which is known without reading it.
     *
     * @param group position of the group of the fitter.
     * @return number of samples, two for each used sample of the group.
     */
    @Override
    public int getNumberOfSamples(final int group) {
        return SAMPLE_SIZE * (groupSampleStarts[group + 1] - groupSampleStarts[group]);
    }

    /**
     * Reads the samples of a group of the fitter.
     *
     * @param group position of the group of the fitter.
     * @return group of samples.
     * @throws EvaluationException                                    if the listener throws it.
     * @throws IllegalArgumentException                               if a group of the problem has changed.
     * @throws BundleAdjustmentProblem.UncheckedReconstructionException if a group of the problem cannot be read.
     */
    @Override
    public BlockLevenbergMarquardtSampleGroup read(final int group) throws EvaluationException {
        listener.onGroupRead(group);
        // samples projected for another group must not be reused
        projectedSample = NONE;
        if (sampleGroups == null) {
            return createSampleGroup(group);
        }
        if (sampleGroups[group] == null) {
            sampleGroups[group] = createSampleGroup(group);
        }
        return sampleGroups[group];
    }

    /**
     * Creates an evaluator of the function linearized at the current state of a problem, which is not modified: shared
     * intrinsic parameters are not set into the views, each one keeping its own values.
     *
     * @param problem   problem whose state gives the point where the function is linearized.
     * @param selection elements that take part, obtained from the current state of the problem. It must be the last
     *                  selection made on the problem.
     * @param listener  callback called at the start of every pass.
     * @return the evaluator, which must not be used to accept parameters.
     * @throws IllegalArgumentException if the problem, the selection or the listener are null, or if the selection does
     *                                  not have enough data.
     */
    static ReprojectionEvaluator atCurrentState(
            final BundleAdjustmentProblem problem, final ParticipationSelector.Selection selection,
            final PassListener listener) {
        return new ReprojectionEvaluator(problem, selection, listener, true);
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
     * Creates the samples of a group of the fitter. Samples of a view share the array of its common parameters.
     *
     * @param group position of the group of the fitter.
     * @return group of samples.
     */
    private BlockLevenbergMarquardtSampleGroup createSampleGroup(final int group) {
        final var numberOfSamples = getNumberOfSamples(group);
        final var first = groupSampleStarts[group];
        final var sampleBlocks = new int[numberOfSamples];
        final var commonParameters = new int[numberOfSamples][];
        final var y = new double[numberOfSamples];
        final var sig = new double[numberOfSamples];

        var block = groupBlockStarts[group];
        for (var used = first; used < groupSampleStarts[group + 1]; used++) {
            final var sample = usedSamples[used];
            // samples and blocks are both sorted by point, and every used sample belongs to a used point
            while (blockPoints[block] != problem.getSamplePoint(sample)) {
                block++;
            }
            final var positions = problem.getView(problem.getSampleView(sample)).getCommonParameterPositions();
            final var deviation = 1.0 / Math.sqrt(problem.getWeight(sample));
            for (var coordinate = 0; coordinate < SAMPLE_SIZE; coordinate++) {
                final var i = SAMPLE_SIZE * (used - first) + coordinate;
                sampleBlocks[i] = block;
                commonParameters[i] = positions;
                y[i] = measuredValue(sample, coordinate);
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
     * Gets the value measured for a coordinate of a sample, which is 0 if the function is linearized.
     *
     * @param sample     position of the sample in the problem.
     * @param coordinate 0 for the horizontal coordinate, 1 for the vertical one.
     * @return the measured value.
     */
    private double measuredValue(final int sample, final int coordinate) {
        if (linearizedViews != null) {
            return 0.0;
        }
        final var observation = problem.getObservation(sample);
        return coordinate == 0 ? observation.getInhomX() : observation.getInhomY();
    }

    /**
     * Gets the local parameters of the current state of each used view. Each view is asked on its own, because views
     * sharing parameters can have different values.
     *
     * @return the local parameters of each view of the problem, null for those that are not used.
     */
    private double[][] currentViewParameters() {
        final var result = new double[problem.getNumberOfViews()][];
        final var common = new double[numberOfCommonParameters];
        for (final var view : usedViews) {
            problem.getView(view).initialParameters(common);
            result[view] = Arrays.stream(problem.getView(view).getCommonParameterPositions())
                    .mapToDouble(position -> common[position])
                    .toArray();
        }
        return result;
    }

    /**
     * Gets the current coordinates of the point of each block.
     *
     * @return the coordinates of each block.
     */
    private double[][] currentBlockCoordinates() {
        final var result = new double[blockPoints.length][POINT_SIZE];
        for (var block = 0; block < blockPoints.length; block++) {
            final var point = problem.getPoint(blockPoints[block]);
            for (var i = 0; i < POINT_SIZE; i++) {
                result[block][i] = point.getInhomogeneousCoordinate(i);
            }
        }
        return result;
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

        /**
         * Called before the samples of a group of the fitter are read. It does nothing by default.
         *
         * @param group position of the group of the fitter.
         * @throws EvaluationException to stop the fit, which then fails with this exception as its cause.
         */
        default void onGroupRead(final int group) throws EvaluationException {
        }
    }
}
