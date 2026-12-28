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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.JacobianEstimator;
import com.irurueta.numerical.MultiVariateFunctionEvaluatorListener;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * Propagates the covariances of the inputs of a calibration (homographies, fundamental matrix or cameras) to the
 * covariance of the estimated intrinsic parameters, to first order.
 * <p>
 * The 5 x 5 covariances are expressed respect to the horizontal focal length, the vertical focal length, the
 * horizontal principal point, the vertical principal point and the skewness, in that order. The inputs are
 * considered to be independent from each other.
 */
final class IntrinsicCovariancePropagation {

    /**
     * Number of intrinsic parameters.
     */
    private static final int PARAMETERS = 5;

    /**
     * Position of the horizontal focal length.
     */
    private static final int HORIZONTAL_FOCAL_LENGTH = 0;

    /**
     * Position of the vertical focal length.
     */
    private static final int VERTICAL_FOCAL_LENGTH = 1;

    /**
     * Position of the horizontal principal point.
     */
    private static final int HORIZONTAL_PRINCIPAL_POINT = 2;

    /**
     * Position of the vertical principal point.
     */
    private static final int VERTICAL_PRINCIPAL_POINT = 3;

    /**
     * Position of the skewness.
     */
    private static final int SKEWNESS = 4;

    /**
     * Step used to differentiate, relative to the magnitude of each element.
     */
    private static final double RELATIVE_STEP = 1e-7;

    /**
     * Minimum step used to differentiate, relative to the norm of the input. It keeps derivatives stable for
     * elements near zero, while being small enough for the elements of a homography or a camera whose magnitude
     * is much smaller than the norm of the whole matrix.
     */
    private static final double MIN_STEP_TO_NORM = 1e-10;

    /**
     * Factor to average a matrix and its transpose.
     */
    private static final double HALF = 0.5;

    /**
     * Constructor.
     * Prevents instantiation of this utility class.
     */
    private IntrinsicCovariancePropagation() {
    }

    /**
     * Checks the size of the provided covariances.
     *
     * @param covariances covariances of the inputs. Both the list and its elements can be null.
     * @param size        expected number of rows and columns of each covariance.
     * @throws IllegalArgumentException if a non-null covariance is not {@code size x size}.
     */
    static void checkCovariances(final List<Matrix> covariances, final int size) {
        if (covariances == null) {
            return;
        }

        for (final var covariance : covariances) {
            if (covariance != null && (covariance.getRows() != size || covariance.getColumns() != size)) {
                throw new IllegalArgumentException("covariances must be " + size + " x " + size);
            }
        }
    }

    /**
     * Indicates whether the covariances are enough to compute the covariance of the intrinsic parameters.
     *
     * @param covariances covariances of the inputs. Both the list and its elements can be null.
     * @param inputs      number of inputs.
     * @return true if there is one non-null covariance for each input, false otherwise.
     */
    static boolean areUsable(final List<Matrix> covariances, final int inputs) {
        return covariances != null && covariances.size() == inputs
                && covariances.stream().noneMatch(Objects::isNull);
    }

    /**
     * Computes the covariance of the intrinsic parameters as the sum of {@code J C J'} for every input, where
     * {@code J} is the Jacobian of the intrinsic parameters respect to the elements of that input and {@code C}
     * is its covariance. Fixed parameters of the layout have zero covariance and, when focal lengths are tied,
     * the vertical focal length varies as the aspect ratio times the horizontal one.
     *
     * @param inputs      elements of each input, in row order.
     * @param covariances covariance of the elements of each input. There must be one for each input, having as
     *                    many rows and columns as elements the input has.
     * @param function    computes the intrinsic parameters from the inputs.
     * @param layout      indicates which parameters are estimated.
     * @return a symmetric 5 x 5 matrix, or null if the function fails or the result is not finite.
     */
    static Matrix propagate(final List<double[]> inputs, final List<Matrix> covariances,
                            final IntrinsicsFunction function, final Layout layout) {
        try {
            var sum = new Matrix(PARAMETERS, PARAMETERS);
            for (var i = 0; i < inputs.size(); i++) {
                final var jacobian = jacobian(inputs, i, function);
                applyLayout(jacobian, layout);

                final var term = jacobian.multiplyAndReturnNew(covariances.get(i));
                term.multiply(jacobian.transposeAndReturnNew());
                sum.add(term);
            }

            // remove rounding errors so that the result is exactly symmetric
            sum.add(sum.transposeAndReturnNew());
            sum.multiplyByScalar(HALF);

            return isFinite(sum) ? sum : null;
        } catch (final AlgebraException | EvaluationException e) {
            return null;
        }
    }

    /**
     * Estimates the Jacobian of the intrinsic parameters respect to one of the inputs.
     *
     * @param inputs   all inputs.
     * @param index    position of the input to differentiate.
     * @param function computes the intrinsic parameters from the inputs.
     * @return a matrix with one row for each parameter and one column for each element of the input.
     * @throws EvaluationException if the function fails.
     */
    private static Matrix jacobian(final List<double[]> inputs, final int index, final IntrinsicsFunction function)
            throws EvaluationException {
        final var input = inputs.get(index);
        final var listener = new MultiVariateFunctionEvaluatorListener() {
            @Override
            public void evaluate(final double[] point, final double[] result) throws EvaluationException {
                final var perturbed = new ArrayList<>(inputs);
                // the estimator reuses its arrays, hence a copy is provided to the function
                perturbed.set(index, point.clone());
                try {
                    System.arraycopy(function.evaluate(perturbed), 0, result, 0, PARAMETERS);
                } catch (final Exception e) {
                    throw new EvaluationException(e);
                }
            }

            @Override
            public int getNumberOfVariables() {
                return PARAMETERS;
            }
        };

        final var minStep = MIN_STEP_TO_NORM * Utils.normF(input);
        return new JacobianEstimator(listener, RELATIVE_STEP, minStep).jacobian(input);
    }

    /**
     * Zeroes the rows of the fixed parameters and ties the row of the vertical focal length to the one of the
     * horizontal focal length, according to the layout.
     *
     * @param jacobian Jacobian of the intrinsic parameters, which is modified.
     * @param layout   indicates which parameters are estimated.
     */
    private static void applyLayout(final Matrix jacobian, final Layout layout) {
        for (var column = 0; column < jacobian.getColumns(); column++) {
            if (layout.tiedFocalLengths()) {
                jacobian.setElementAt(VERTICAL_FOCAL_LENGTH, column,
                        layout.aspectRatio() * jacobian.getElementAt(HORIZONTAL_FOCAL_LENGTH, column));
            }
            if (layout.fixedPrincipalPoint()) {
                jacobian.setElementAt(HORIZONTAL_PRINCIPAL_POINT, column, 0.0);
                jacobian.setElementAt(VERTICAL_PRINCIPAL_POINT, column, 0.0);
            }
            if (layout.fixedSkewness()) {
                jacobian.setElementAt(SKEWNESS, column, 0.0);
            }
        }
    }

    /**
     * Indicates whether every element of a matrix is finite.
     *
     * @param matrix matrix to be checked.
     * @return true if no element is infinite or NaN, false otherwise.
     */
    private static boolean isFinite(final Matrix matrix) {
        for (final var value : matrix.getBuffer()) {
            if (!Double.isFinite(value)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Computes intrinsic parameters from the inputs of a calibration.
     */
    interface IntrinsicsFunction {
        /**
         * Computes the intrinsic parameters.
         *
         * @param inputs elements of each input, in row order.
         * @return horizontal focal length, vertical focal length, horizontal principal point, vertical principal
         * point and skewness.
         * @throws Exception if the parameters cannot be computed.
         */
        double[] evaluate(List<double[]> inputs) throws Exception;
    }

    /**
     * Indicates which intrinsic parameters are estimated by a calibration.
     *
     * @param tiedFocalLengths    true if the vertical focal length is the aspect ratio times the horizontal one.
     * @param aspectRatio         ratio between the vertical and the horizontal focal lengths. Only used when focal
     *                            lengths are tied.
     * @param fixedPrincipalPoint true if the principal point is not estimated.
     * @param fixedSkewness       true if the skewness is not estimated.
     */
    record Layout(boolean tiedFocalLengths, double aspectRatio, boolean fixedPrincipalPoint,
                  boolean fixedSkewness) {
    }
}
