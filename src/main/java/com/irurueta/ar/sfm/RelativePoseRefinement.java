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
import com.irurueta.algebra.Utils;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.NotReadyException;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.sorting.Sorter;
import com.irurueta.sorting.SortingException;

import java.util.Arrays;
import java.util.BitSet;
import java.util.List;
import java.util.TreeSet;

/**
 * Refines the relative pose between two calibrated views, which is the rotation and the direction of the translation of
 * the right camera with respect to the left one, so that the matched samples fit its epipolar geometry.
 * <p>
 * An essential matrix obtained from a fundamental matrix estimated from noisy samples does not have two equal singular
 * values. Replacing them by equal ones, as its decomposition does, gives a pose that no longer fits the samples. This
 * class fits the 5 degrees of freedom of the pose to the samples by minimizing their signed Sampson distances, in
 * pixels.
 * <p>
 * Samples far from the epipolar geometry are not used, and several directions of the translation are tried to avoid
 * local minima. The refined pose is only returned when it fits the samples better than the given one, according to the
 * sum of squared distances truncated to {@value #MAXIMUM_SQUARED_DISTANCE} squared pixels for each sample. Improvements
 * that can be explained by rounding errors are ignored.
 */
final class RelativePoseRefinement {

    /**
     * Minimum number of samples needed to fit the 5 parameters of the pose.
     */
    private static final int MINIMUM_SAMPLES = 5;

    /**
     * Number of coordinates of a matched sample: two on each view.
     */
    private static final int SAMPLE_COORDINATES = 4;

    /**
     * Position of the vertical coordinate on the right view of a matched sample, which is its last coordinate.
     */
    private static final int RIGHT_Y = SAMPLE_COORDINATES - 1;

    /**
     * Number of parameters of the pose: 3 for the rotation and 2 for the direction of the translation.
     */
    private static final int PARAMETERS = 5;

    /**
     * Number of coordinates of a rotation vector or a translation.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Factor applied to the median distance to obtain the threshold of the samples being used: 3 standard deviations,
     * the standard deviation being estimated as 1.4826 times the median absolute distance.
     */
    private static final double MEDIAN_FACTOR = 3.0 * 1.4826;

    /**
     * Minimum threshold, in pixels, of the samples being used, so that exact samples are not discarded because of
     * rounding errors.
     */
    private static final double MINIMUM_THRESHOLD = 1e-6;

    /**
     * Maximum number of times that the samples are selected again.
     */
    private static final int MAXIMUM_ROUNDS = 10;

    /**
     * Maximum number of iterations of each fit.
     */
    private static final int MAXIMUM_ITERATIONS = 200;

    /**
     * Tolerance of each fit. The default one stops too early in the flat valley of this problem.
     */
    private static final double TOLERANCE = 1e-10;

    /**
     * Maximum squared distance, in squared pixels, that a sample adds to the cost of a pose.
     */
    private static final int MAXIMUM_SQUARED_DISTANCE = 9;

    /**
     * Number of additional directions of the translation where the refinement starts.
     */
    private static final int STARTS = 16;

    /**
     * Maximum number of samples used by the additional starts.
     */
    private static final int MAXIMUM_START_SAMPLES = 200;

    /**
     * Angle between consecutive points of a Fibonacci spiral.
     */
    private static final double GOLDEN_ANGLE = Math.PI * (3.0 - Math.sqrt(5.0));

    /**
     * Threshold to accept a refined rotation matrix as orthonormal.
     */
    private static final double ROTATION_THRESHOLD = 1e-8;

    /**
     * Inverse of the intrinsic parameters matrix of the left camera.
     */
    private final Matrix leftInverseIntrinsic;

    /**
     * Transposed inverse of the intrinsic parameters matrix of the right camera.
     */
    private final Matrix rightInverseTransposedIntrinsic;

    /**
     * Fundamental matrix used to select the samples when each start begins.
     */
    private final Matrix givenFundamentalMatrix;

    /**
     * Matched samples with finite coordinates, as {@code {leftX, leftY, rightX, rightY}}.
     */
    private final double[][] samples;

    /**
     * Constructor.
     *
     * @param fundamentalMatrix given fundamental matrix.
     * @param leftIntrinsic     intrinsic parameters of the left camera.
     * @param rightIntrinsic    intrinsic parameters of the right camera.
     * @param leftPoints        samples on the left view.
     * @param rightPoints       samples on the right view, matched with the left ones.
     * @throws AlgebraException      if the intrinsic parameters cannot be inverted.
     * @throws NotAvailableException if the fundamental matrix is not available.
     */
    private RelativePoseRefinement(
            final FundamentalMatrix fundamentalMatrix, final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic, final List<Point2D> leftPoints,
            final List<Point2D> rightPoints) throws AlgebraException, NotAvailableException {
        leftInverseIntrinsic = Utils.inverse(leftIntrinsic.getInternalMatrix());
        rightInverseTransposedIntrinsic = Utils.inverse(rightIntrinsic.getInternalMatrix()).transposeAndReturnNew();
        givenFundamentalMatrix = fundamentalMatrix.getInternalMatrix();

        final var all = new double[leftPoints.size()][];
        var count = 0;
        for (var i = 0; i < all.length; i++) {
            final var left = leftPoints.get(i);
            final var right = rightPoints.get(i);
            final var sample = new double[]{left.getInhomX(), left.getInhomY(), right.getInhomX(),
                    right.getInhomY()};
            if (areFinite(sample)) {
                all[count] = sample;
                count++;
            }
        }
        samples = Arrays.copyOf(all, count);
    }

    /**
     * Refines the pose between two views.
     * <p>
     * The given instances are returned when the refined pose does not fit the samples better, when there are fewer than
     * {@value #MINIMUM_SAMPLES} different usable samples, or when the refinement cannot be computed. None of the
     * arguments is modified.
     *
     * @param fundamentalMatrix fundamental matrix of the two views, used to select the first samples.
     * @param leftIntrinsic     intrinsic parameters of the left camera.
     * @param rightIntrinsic    intrinsic parameters of the right camera.
     * @param rotation          rotation of the right camera with respect to the left one.
     * @param translation       translation of the right camera, in homogeneous coordinates. Only its direction matters.
     * @param leftPoints        samples on the left view.
     * @param rightPoints       samples on the right view, matched with the left ones.
     * @return the refined pose along with its fundamental matrix, or the given ones.
     * @throws IllegalArgumentException if the lists of samples do not have the same size.
     */
    static Result refine(
            final FundamentalMatrix fundamentalMatrix, final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic, final Rotation3D rotation,
            final Point2D translation, final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        if (leftPoints.size() != rightPoints.size()) {
            throw new IllegalArgumentException("leftPoints and rightPoints must have the same size");
        }

        final var given = new Result(rotation, translation, fundamentalMatrix);
        try {
            final var direction = new double[]{translation.getHomX(), translation.getHomY(), translation.getHomW()};
            if (!normalize(direction)) {
                return given;
            }

            final var refinement = new RelativePoseRefinement(fundamentalMatrix, leftIntrinsic, rightIntrinsic,
                    leftPoints, rightPoints);
            final var best = refinement.search(rotation.asInhomogeneousMatrix(), direction);
            if (best == null) {
                return given;
            }

            final var t = best.translation();
            return new Result(new MatrixRotation3D(best.rotation(), ROTATION_THRESHOLD),
                    new HomogeneousPoint2D(t[0], t[1], t[2]),
                    new FundamentalMatrix(refinement.fundamentalMatrix(best.rotation(), t)));
        } catch (final AlgebraException | NotAvailableException | InvalidRotationMatrixException
                       | InvalidFundamentalMatrixException | SortingException e) {
            return given;
        }
    }

    /**
     * Searches the pose that best fits the samples, starting at the given one and at several directions of the
     * translation.
     *
     * @param rotation    given rotation matrix.
     * @param translation given unit translation.
     * @return the best pose, or null if none fits the samples better than the given one.
     * @throws AlgebraException if matrices cannot be computed.
     * @throws SortingException if the median distance cannot be computed.
     */
    private Pose search(final Matrix rotation, final double[] translation) throws AlgebraException, SortingException {
        // repeated samples do not determine a pose, although many of them could be fitted exactly
        final var distinct = new TreeSet<double[]>(Arrays::compare);
        distinct.addAll(Arrays.asList(samples));
        if (distinct.size() < MINIMUM_SAMPLES) {
            return null;
        }

        final var givenCost = cost(fundamentalMatrix(rotation, translation), samples);
        var best = iterate(rotation, translation, givenFundamentalMatrix, samples);

        final var subset = startSamples();
        var bestSubsetCost = best != null
                ? cost(fundamentalMatrix(best.rotation(), best.translation()), subset) : Double.POSITIVE_INFINITY;
        Pose bestStart = null;
        final var startRotation = best != null ? best.rotation() : rotation;
        for (var i = 0; i < STARTS; i++) {
            final var candidate = iterate(startRotation, spiralDirection(i), givenFundamentalMatrix, subset);
            if (candidate != null && candidate.cost() < bestSubsetCost) {
                bestSubsetCost = candidate.cost();
                bestStart = candidate;
            }
        }

        if (bestStart != null) {
            final var full = subset.length == samples.length ? bestStart
                    : iterate(bestStart.rotation(), bestStart.translation(),
                    fundamentalMatrix(bestStart.rotation(), bestStart.translation()), samples);
            if (full != null && (best == null || full.cost() < best.cost())) {
                best = full;
            }
        }

        // when the samples lie on a plane, two different poses fit them exactly, so differences of cost due to rounding
        // errors must not replace the given pose
        final var roundingCost = samples.length * MINIMUM_THRESHOLD * MINIMUM_THRESHOLD;
        return best != null && best.cost() < givenCost - roundingCost ? best : null;
    }

    /**
     * Fits a pose to the samples close to its epipolar geometry, selecting them again until they do not change.
     *
     * @param rotation    initial rotation matrix.
     * @param translation initial unit translation.
     * @param selector    fundamental matrix used to select the first samples.
     * @param data        samples.
     * @return the fitted pose with its cost over all the given samples, or null if it cannot be fitted.
     * @throws AlgebraException if matrices cannot be computed.
     * @throws SortingException if the median distance cannot be computed.
     */
    private Pose iterate(
            final Matrix rotation, final double[] translation, final Matrix selector, final double[][] data)
            throws AlgebraException, SortingException {
        var selected = select(selector, data);
        var currentRotation = rotation;
        var currentTranslation = translation;
        for (var round = 0; round < MAXIMUM_ROUNDS; round++) {
            if (selected.cardinality() < MINIMUM_SAMPLES) {
                return null;
            }

            final var fitted = fit(currentRotation, currentTranslation, selected.stream()
                    .mapToObj(i -> data[i]).toArray(double[][]::new));
            if (fitted == null) {
                return null;
            }
            currentRotation = fitted.rotation();
            currentTranslation = fitted.translation();

            final var next = select(fundamentalMatrix(currentRotation, currentTranslation), data);
            if (next.equals(selected)) {
                break;
            }
            selected = next;
        }

        return new Pose(currentRotation, currentTranslation,
                cost(fundamentalMatrix(currentRotation, currentTranslation), data));
    }

    /**
     * Fits a pose to samples.
     *
     * @param rotation    initial rotation matrix.
     * @param translation initial unit translation.
     * @param data        samples.
     * @return the fitted pose, whose cost is not computed, or null if the fit fails or is not finite.
     * @throws AlgebraException if matrices cannot be computed.
     */
    private Pose fit(final Matrix rotation, final double[] translation, final double[][] data)
            throws AlgebraException {
        final var x = new Matrix(data.length, SAMPLE_COORDINATES);
        for (var i = 0; i < data.length; i++) {
            for (var j = 0; j < SAMPLE_COORDINATES; j++) {
                x.setElementAt(i, j, data[i][j]);
            }
        }

        final var evaluator = new SampsonEvaluator(
                leftInverseIntrinsic, rightInverseTransposedIntrinsic, rotation, translation);
        final double[] parameters;
        try {
            final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, new double[data.length], 1.0);
            fitter.setItmax(MAXIMUM_ITERATIONS);
            fitter.setTol(TOLERANCE);
            fitter.setCovarianceAdjusted(false);
            try {
                fitter.fit();
            } catch (final FittingException e) {
                // an exception without cause means that the maximum number of iterations has been exceeded, in which
                // case the parameters that have been reached are used
                if (e.getCause() != null) {
                    return null;
                }
            }
            parameters = fitter.getA();
        } catch (final FittingException | NotReadyException e) {
            return null;
        }

        if (!areFinite(parameters)) {
            return null;
        }

        final var fittedTranslation = evaluator.translation(parameters);
        return normalize(fittedTranslation)
                ? new Pose(evaluator.rotation(parameters), fittedTranslation, Double.NaN) : null;
    }

    /**
     * Computes the fundamental matrix of a pose.
     *
     * @param rotation    rotation matrix.
     * @param translation translation.
     * @return the fundamental matrix.
     * @throws AlgebraException if it cannot be computed.
     */
    private Matrix fundamentalMatrix(final Matrix rotation, final double[] translation) throws AlgebraException {
        return fundamentalMatrix(leftInverseIntrinsic, rightInverseTransposedIntrinsic, rotation, translation);
    }

    /**
     * Computes the fundamental matrix K2^-T [t]x R K1^-1.
     *
     * @param leftInverseIntrinsic            inverse of the left intrinsic parameters.
     * @param rightInverseTransposedIntrinsic transposed inverse of the right intrinsic parameters.
     * @param rotation                        rotation matrix, or its derivative.
     * @param translation                     translation, or its derivative.
     * @return the fundamental matrix, or its derivative.
     * @throws AlgebraException if it cannot be computed.
     */
    private static Matrix fundamentalMatrix(
            final Matrix leftInverseIntrinsic, final Matrix rightInverseTransposedIntrinsic, final Matrix rotation,
            final double[] translation) throws AlgebraException {
        return rightInverseTransposedIntrinsic.multiplyAndReturnNew(Utils.skewMatrix(translation))
                .multiplyAndReturnNew(rotation).multiplyAndReturnNew(leftInverseIntrinsic);
    }

    /**
     * Gets the samples used by the additional starts.
     *
     * @return all samples, or evenly spaced ones when there are too many.
     */
    private double[][] startSamples() {
        if (samples.length <= MAXIMUM_START_SAMPLES) {
            return samples;
        }

        final var result = new double[MAXIMUM_START_SAMPLES][];
        for (var i = 0; i < result.length; i++) {
            result[i] = samples[(int) ((long) i * samples.length / MAXIMUM_START_SAMPLES)];
        }
        return result;
    }

    /**
     * Computes the signed Sampson distance of a matched sample to an epipolar geometry.
     *
     * @param f      fundamental matrix.
     * @param sample matched sample.
     * @return the distance in pixels, or infinity if it is not defined.
     */
    private static double distance(final Matrix f, final double[] sample) {
        var error = 0.0;
        var squaredGradient = 0.0;
        for (var i = 0; i < DIMENSIONS; i++) {
            final var line = f.getElementAt(i, 0) * sample[0] + f.getElementAt(i, 1) * sample[1]
                    + f.getElementAt(i, 2);
            if (i < 2) {
                final var otherLine = f.getElementAt(0, i) * sample[2] + f.getElementAt(1, i) * sample[RIGHT_Y]
                        + f.getElementAt(2, i);
                squaredGradient += line * line + otherLine * otherLine;
                error += sample[2 + i] * line;
            } else {
                error += line;
            }
        }
        return squaredGradient > 0.0 ? error / Math.sqrt(squaredGradient) : Double.POSITIVE_INFINITY;
    }

    /**
     * Selects the samples close to an epipolar geometry, with a threshold relative to their median distance.
     *
     * @param f    fundamental matrix.
     * @param data samples.
     * @return the indices of the selected samples.
     * @throws SortingException if the median distance cannot be computed.
     */
    private static BitSet select(final Matrix f, final double[][] data) throws SortingException {
        final var distances = Arrays.stream(data).mapToDouble(sample -> Math.abs(distance(f, sample))).toArray();
        final var median = Sorter.<Double>create().median(distances.clone());
        final var threshold = Math.max(MINIMUM_THRESHOLD, MEDIAN_FACTOR * median);

        final var result = new BitSet(data.length);
        for (var i = 0; i < data.length; i++) {
            if (distances[i] <= threshold) {
                result.set(i);
            }
        }
        return result;
    }

    /**
     * Computes the truncated cost of an epipolar geometry.
     *
     * @param f    fundamental matrix.
     * @param data samples.
     * @return the sum of the squared distances, each of them limited.
     */
    private static double cost(final Matrix f, final double[][] data) {
        return Arrays.stream(data).mapToDouble(sample -> {
            final var distance = distance(f, sample);
            return Math.min(MAXIMUM_SQUARED_DISTANCE, distance * distance);
        }).sum();
    }

    /**
     * Gets a direction of a Fibonacci spiral, which spreads the starts evenly on a half sphere. The opposite half is
     * not needed, because the sign of the translation does not change the distances.
     *
     * @param index index of the direction.
     * @return a unit vector.
     */
    private static double[] spiralDirection(final int index) {
        final var z = (index + 0.5) / STARTS;
        final var radius = Math.sqrt(1.0 - z * z);
        return new double[]{radius * Math.cos(GOLDEN_ANGLE * index), radius * Math.sin(GOLDEN_ANGLE * index), z};
    }

    /**
     * Normalizes a vector in place.
     *
     * @param vector vector.
     * @return false if it cannot be normalized, because its length is zero or not finite.
     */
    private static boolean normalize(final double[] vector) {
        final var norm = Utils.normF(vector);
        if (!(norm > 0.0 && Double.isFinite(norm))) {
            return false;
        }
        Arrays.setAll(vector, i -> vector[i] / norm);
        return true;
    }

    /**
     * Indicates whether all values are finite.
     *
     * @param values values.
     * @return true if none is infinite or NaN.
     */
    private static boolean areFinite(final double[] values) {
        return Arrays.stream(values).allMatch(Double::isFinite);
    }

    /**
     * Relative pose between two views.
     *
     * @param rotation          rotation of the right camera with respect to the left one.
     * @param translation       translation of the right camera, in homogeneous coordinates.
     * @param fundamentalMatrix fundamental matrix of the two views.
     */
    record Result(Rotation3D rotation, Point2D translation, FundamentalMatrix fundamentalMatrix) {
    }

    /**
     * Signed Sampson distance of matched samples as a function of an increment of a pose. The first 3 parameters are a
     * rotation vector w, so that the rotation is exp(w) R0, and the other 2 are the coordinates of the increment of the
     * translation in the plane tangent to the initial one. The distance does not depend on the length of the
     * translation, so it is not normalized.
     * <p>
     * It is package-private so that its derivatives can be tested.
     */
    static final class SampsonEvaluator implements LevenbergMarquardtMultiDimensionFunctionEvaluator {

        /**
         * Inverse of the left intrinsic parameters.
         */
        private final Matrix leftInverseIntrinsic;

        /**
         * Transposed inverse of the right intrinsic parameters.
         */
        private final Matrix rightInverseTransposedIntrinsic;

        /**
         * Initial rotation matrix.
         */
        private final Matrix initialRotation;

        /**
         * Initial unit translation.
         */
        private final double[] initialTranslation;

        /**
         * Basis of the plane tangent to the initial translation.
         */
        private final double[][] tangents = new double[2][];

        /**
         * Parameters of the cached matrices, or null if none has been computed.
         */
        private double[] cachedParameters;

        /**
         * Fundamental matrix of the cached parameters.
         */
        private Matrix fundamentalMatrix;

        /**
         * Derivatives of the fundamental matrix with respect to each parameter.
         */
        private final Matrix[] fundamentalDerivatives = new Matrix[PARAMETERS];

        /**
         * Constructor.
         *
         * @param leftInverseIntrinsic            inverse of the left intrinsic parameters.
         * @param rightInverseTransposedIntrinsic transposed inverse of the right intrinsic parameters.
         * @param initialRotation                 initial rotation matrix.
         * @param initialTranslation              initial unit translation.
         */
        SampsonEvaluator(
                final Matrix leftInverseIntrinsic, final Matrix rightInverseTransposedIntrinsic,
                final Matrix initialRotation, final double[] initialTranslation) {
            this.leftInverseIntrinsic = leftInverseIntrinsic;
            this.rightInverseTransposedIntrinsic = rightInverseTransposedIntrinsic;
            this.initialRotation = initialRotation;
            this.initialTranslation = initialTranslation.clone();

            // the axis farthest from the translation gives a well conditioned basis
            var axis = 0;
            for (var i = 1; i < DIMENSIONS; i++) {
                if (Math.abs(initialTranslation[i]) < Math.abs(initialTranslation[axis])) {
                    axis = i;
                }
            }
            final var axisVector = new double[DIMENSIONS];
            axisVector[axis] = 1.0;
            tangents[0] = cross(initialTranslation, axisVector);
            normalize(tangents[0]);
            tangents[1] = cross(initialTranslation, tangents[0]);
        }

        @Override
        public int getNumberOfDimensions() {
            return SAMPLE_COORDINATES;
        }

        @Override
        public double[] createInitialParametersArray() {
            return new double[PARAMETERS];
        }

        @Override
        public double evaluate(
                final int i, final double[] point, final double[] params, final double[] derivatives)
                throws EvaluationException {
            update(params);

            final var x = new double[]{point[0], point[1], 1.0};
            final var y = new double[]{point[2], point[RIGHT_Y], 1.0};
            final var line = multiply(fundamentalMatrix, x, false);
            final var otherLine = multiply(fundamentalMatrix, y, true);
            final var error = Utils.dotProduct(y, line);
            final var squaredGradient = line[0] * line[0] + line[1] * line[1]
                    + otherLine[0] * otherLine[0] + otherLine[1] * otherLine[1];
            if (!(squaredGradient > 0.0)) {
                // the sample gives no information
                Arrays.fill(derivatives, 0.0);
                return 0.0;
            }

            final var gradient = Math.sqrt(squaredGradient);
            for (var k = 0; k < PARAMETERS; k++) {
                final var lineDerivative = multiply(fundamentalDerivatives[k], x, false);
                final var otherLineDerivative = multiply(fundamentalDerivatives[k], y, true);
                final var errorDerivative = Utils.dotProduct(y, lineDerivative);
                final var gradientDerivative = (line[0] * lineDerivative[0] + line[1] * lineDerivative[1]
                        + otherLine[0] * otherLineDerivative[0] + otherLine[1] * otherLineDerivative[1])
                        / gradient;
                derivatives[k] = (errorDerivative - error * gradientDerivative / gradient) / gradient;
            }
            return error / gradient;
        }

        /**
         * Computes the rotation of some parameters.
         *
         * @param params parameters.
         * @return the rotation matrix exp(w) R0.
         * @throws AlgebraException if it cannot be computed.
         */
        Matrix rotation(final double[] params) throws AlgebraException {
            final var increment = new Matrix(DIMENSIONS, DIMENSIONS);
            Quaternion.rotationVectorToMatrixRotation(Arrays.copyOf(params, DIMENSIONS), increment);
            return increment.multiplyAndReturnNew(initialRotation);
        }

        /**
         * Computes the translation of some parameters.
         *
         * @param params parameters.
         * @return the translation, which is not normalized.
         */
        double[] translation(final double[] params) {
            final var result = new double[DIMENSIONS];
            Arrays.setAll(result, i -> initialTranslation[i] + params[DIMENSIONS] * tangents[0][i]
                    + params[DIMENSIONS + 1] * tangents[1][i]);
            return result;
        }

        /**
         * Computes the fundamental matrix and its derivatives, unless they are already computed for the parameters.
         *
         * @param params parameters.
         * @throws EvaluationException if they cannot be computed.
         */
        private void update(final double[] params) throws EvaluationException {
            if (Arrays.equals(cachedParameters, params)) {
                return;
            }

            try {
                final var rotation = rotation(params);
                final var translation = translation(params);
                fundamentalMatrix = fundamentalMatrix(
                        leftInverseIntrinsic, rightInverseTransposedIntrinsic, rotation, translation);

                final var jacobian = new Matrix(DIMENSIONS, DIMENSIONS);
                RotationIncrement.leftJacobian(params, jacobian);
                for (var j = 0; j < DIMENSIONS; j++) {
                    final var rotationDerivative = Utils.skewMatrix(jacobian.getSubmatrixAsArray(
                            0, j, DIMENSIONS - 1, j)).multiplyAndReturnNew(rotation);
                    fundamentalDerivatives[j] = fundamentalMatrix(
                            leftInverseIntrinsic, rightInverseTransposedIntrinsic, rotationDerivative, translation);
                }
                for (var j = 0; j < tangents.length; j++) {
                    fundamentalDerivatives[DIMENSIONS + j] = fundamentalMatrix(
                            leftInverseIntrinsic, rightInverseTransposedIntrinsic, rotation, tangents[j]);
                }
            } catch (final AlgebraException e) {
                throw new EvaluationException(e);
            }

            cachedParameters = params.clone();
        }

        /**
         * Multiplies a 3x3 matrix, or its transpose, by a vector.
         *
         * @param matrix     matrix.
         * @param vector     vector of length 3.
         * @param transposed whether the transpose of the matrix is used.
         * @return the product.
         */
        private static double[] multiply(final Matrix matrix, final double[] vector, final boolean transposed) {
            final var result = new double[DIMENSIONS];
            for (var i = 0; i < DIMENSIONS; i++) {
                for (var j = 0; j < DIMENSIONS; j++) {
                    result[i] += (transposed ? matrix.getElementAt(j, i) : matrix.getElementAt(i, j)) * vector[j];
                }
            }
            return result;
        }

        /**
         * Computes the cross product of two vectors of length 3.
         *
         * @param first  first vector.
         * @param second second vector.
         * @return the cross product.
         */
        private static double[] cross(final double[] first, final double[] second) {
            return new double[]{first[1] * second[2] - first[2] * second[1],
                    first[2] * second[0] - first[0] * second[2], first[0] * second[1] - first[1] * second[0]};
        }
    }

    /**
     * A pose along with its cost.
     *
     * @param rotation    rotation matrix.
     * @param translation unit translation.
     * @param cost        truncated cost over the samples it was fitted to.
     */
    private record Pose(Matrix rotation, double[] translation, double cost) {
    }
}
