/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.epipolar.refiners;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.AxisRotation3D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.refiners.PairMatchesAndInliersDataRefiner;
import com.irurueta.geometry.refiners.RefinerException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.JacobianEstimator;
import com.irurueta.numerical.MultiVariateFunctionEvaluatorListener;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.robust.InliersData;

import java.util.Arrays;
import java.util.BitSet;
import java.util.List;

/**
 * Refines a fundamental matrix by taking into account an initial estimation,
 * inlier matches and their residuals.
 * This class can be used to find a solution that minimizes error of inliers
 * in LMSE terms.
 * <p>
 * The fit keeps the matrix at rank 2 by construction. Given the singular value decomposition of the initial matrix,
 * the refined matrix is {@code U0 exp(a) diag(cos t, sin t, 0) (V0 exp(b))^T}, where the 7 fitted parameters are the
 * rotation vectors {@code a} and {@code b}, and the increment of the angle {@code t}. Each inlier contributes its
 * mean distance to the epipolar lines, with the sign of its algebraic epipolar error.
 * <p>
 * Typically, a refiner is used by a robust estimator, however it can also be
 * useful in some other situations.
 */
public class FundamentalMatrixRefiner extends PairMatchesAndInliersDataRefiner<FundamentalMatrix, Point2D, Point2D> {

    /**
     * Number of fitted parameters: two rotation vectors and one angle.
     */
    private static final int PARAMETERS = 7;

    /**
     * Position of the right rotation vector within the fitted parameters.
     */
    private static final int RIGHT_ROTATION_POSITION = 3;

    /**
     * Position of the angle of the singular values within the fitted parameters.
     */
    private static final int ANGLE_POSITION = 6;

    /**
     * Number of elements of a fundamental matrix.
     */
    private static final int ELEMENTS = FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS
            * FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS;

    /**
     * Convergence tolerance of Levenberg-Marquardt fitting.
     */
    private static final double TOLERANCE = 1e-8;

    /**
     * Factor to compute the mean of the left and right distances.
     */
    private static final double MEAN_FACTOR = 0.5;

    /**
     * Step used to differentiate the matrix respect to its parameters. It is absolute because parameters are zero
     * at the initial matrix, where a step relative to their value would vanish.
     */
    private static final double DIFFERENCE_STEP = 1e-7;

    /**
     * Test line to compute epipolar residuals.
     */
    private final Line2D testLine = new Line2D();

    /**
     * Standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * Returned value gives an indication of how much variance each residual
     * has.
     * Typically, this value is related to the threshold used on each robust
     * estimation, since residuals of found inliers are within the range of
     * such threshold.
     */
    private double refinementStandardDeviation;

    /**
     * Constructor.
     */
    public FundamentalMatrixRefiner() {
    }

    /**
     * Constructor.
     *
     * @param initialEstimation           initial estimation to be set.
     * @param keepCovariance              true if covariance of estimation must be kept after
     *                                    refinement, false otherwise.
     * @param inliers                     set indicating which of the provided matches are inliers.
     * @param residuals                   residuals for matched samples.
     * @param numInliers                  number of inliers on initial estimation.
     * @param samples1                    1st set of paired samples.
     * @param samples2                    2nd set of paired samples.
     * @param refinementStandardDeviation standard deviation used for
     *                                    Levenberg-Marquardt fitting.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public FundamentalMatrixRefiner(
            final FundamentalMatrix initialEstimation, final boolean keepCovariance, final BitSet inliers,
            final double[] residuals, final int numInliers, final List<Point2D> samples1, final List<Point2D> samples2,
            final double refinementStandardDeviation) {
        super(initialEstimation, keepCovariance, inliers, residuals, numInliers, samples1, samples2);
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Constructor.
     *
     * @param initialEstimation           initial estimation to be set.
     * @param keepCovariance              true if covariance of estimation must be kept after
     *                                    refinement, false otherwise.
     * @param inliersData                 inlier data, typically obtained from a robust
     *                                    estimator.
     * @param samples1                    1st set of paired samples.
     * @param samples2                    2nd set of paired samples.
     * @param refinementStandardDeviation standard deviation used for
     *                                    Levenberg-Marquardt fitting.
     */
    public FundamentalMatrixRefiner(
            final FundamentalMatrix initialEstimation, final boolean keepCovariance, final InliersData inliersData,
            final List<Point2D> samples1, final List<Point2D> samples2, final double refinementStandardDeviation) {
        super(initialEstimation, keepCovariance, inliersData, samples1, samples2);
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Gets standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * Returned value gives an indication of how much variance each residual
     * has.
     * Typically, this value is related to the threshold used on each robust
     * estimation, since residuals of found inliers are within the range of such
     * threshold.
     *
     * @return standard deviation used for refinement.
     */
    public double getRefinementStandardDeviation() {
        return refinementStandardDeviation;
    }

    /**
     * Sets standard deviation used for Levenberg-Marquardt fitting during
     * refinement.
     * Returned value gives an indication of how much variance each residual
     * has.
     * Typically, this value is related to the threshold used on each robust
     * estimation, since residuals of found inliers are within the range of such
     * threshold.
     *
     * @param refinementStandardDeviation standard deviation used for
     *                                    refinement.
     * @throws LockedException if estimator is locked.
     */
    public void setRefinementStandardDeviation(final double refinementStandardDeviation) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.refinementStandardDeviation = refinementStandardDeviation;
    }

    /**
     * Refines provided initial estimation.
     *
     * @return refined estimation.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if estimator is locked because refinement is
     *                           already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. unable
     *                           to converge to a result).
     */
    @Override
    public FundamentalMatrix refine() throws NotReadyException, LockedException, RefinerException {
        final var result = new FundamentalMatrix();
        refine(result);
        return result;
    }

    /**
     * Refines provided initial estimation.
     * This method always sets a value into provided result instance regardless
     * of the fact that error has actually improved in LMSE terms or not.
     *
     * @param result instance where refined estimation will be stored.
     * @return true if result improves (decreases) in LMSE terms respect to
     * initial estimation, false if no improvement has been achieved.
     * @throws NotReadyException if not enough input data has been provided.
     * @throws LockedException   if estimator is locked because refinement is
     *                           already in progress.
     * @throws RefinerException  if refinement fails for some reason (e.g. unable
     *                           to converge to a result).
     */
    @Override
    public boolean refine(final FundamentalMatrix result) throws NotReadyException, LockedException, RefinerException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        locked = true;

        if (listener != null) {
            listener.onRefineStart(this, initialEstimation);
        }

        initialEstimation.normalize();

        final var initialTotalResidual = totalResidual(initialEstimation);

        try {
            final var parameterization = new Parameterization(initialEstimation.getInternalMatrix());

            // input values will contain 2 points to compute residuals
            final var nDims = 2 * Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH;
            final var x = new Matrix(numInliers, nDims);
            final var y = new double[numInliers];
            RefinementSupport.fillInliers(inliers, samples1, samples2, residuals, true, x, y);
            // the fitted values are the signed epipolar distances, which must vanish
            Arrays.fill(y, 0.0);

            final var fitter = new LevenbergMarquardtMultiDimensionFitter(new Evaluator(parameterization), x, y,
                    getRefinementStandardDeviation());
            fitter.setTol(TOLERANCE);
            fitter.fit();

            // obtain estimated params
            final var params = fitter.getA();

            // update fundamental matrix
            result.setInternalMatrix(parameterization.matrix(params));

            if (keepCovariance) {
                // keep covariance, propagated from the fitted parameters to the elements of the matrix
                final var jacobian = parameterization.jacobian(params);
                covariance = jacobian.multiplyAndReturnNew(fitter.getCovar())
                        .multiplyAndReturnNew(jacobian.transposeAndReturnNew());
            }

            final var finalTotalResidual = totalResidual(result);
            final var errorDecreased = finalTotalResidual < initialTotalResidual;

            if (listener != null) {
                listener.onRefineEnd(this, initialEstimation, result, errorDecreased);
            }

            return errorDecreased;

        } catch (final Exception e) {
            throw new RefinerException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Computes total residual among all provided inlier samples.
     *
     * @param fundamentalMatrix a fundamental matrix.
     * @return total residual.
     */
    private double totalResidual(final FundamentalMatrix fundamentalMatrix) {
        return RefinementSupport.totalResidual(fundamentalMatrix, inliers, samples1, samples2, testLine);
    }

    /**
     * Fundamental matrices of rank 2 and unit Frobenius norm around an initial one, as a function of 7 parameters
     * which are all zero at the initial matrix.
     */
    private static final class Parameterization implements MultiVariateFunctionEvaluatorListener {

        /**
         * Left singular vectors of the initial matrix.
         */
        private final Matrix u;

        /**
         * Right singular vectors of the initial matrix.
         */
        private final Matrix v;

        /**
         * Angle whose cosine and sine are proportional to the two non-zero singular values of the initial matrix.
         */
        private final double angle;

        /**
         * Computes the derivatives of the elements of the matrix respect to the parameters.
         */
        private final JacobianEstimator jacobianEstimator = new JacobianEstimator(
                this, JacobianEstimator.EPS, DIFFERENCE_STEP);

        /**
         * Constructor.
         *
         * @param initialMatrix internal matrix of the initial fundamental matrix.
         * @throws AlgebraException if the matrix cannot be decomposed.
         */
        private Parameterization(final Matrix initialMatrix) throws AlgebraException {
            final var decomposer = new SingularValueDecomposer(initialMatrix);
            decomposer.decompose();
            u = decomposer.getU();
            v = decomposer.getV();
            final var singularValues = decomposer.getSingularValues();
            angle = Math.atan2(singularValues[1], singularValues[0]);
        }

        @Override
        public int getNumberOfVariables() {
            return ELEMENTS;
        }

        @Override
        public void evaluate(final double[] point, final double[] result) throws EvaluationException {
            try {
                final var buffer = matrix(point).getBuffer();
                System.arraycopy(buffer, 0, result, 0, ELEMENTS);
            } catch (final AlgebraException e) {
                throw new EvaluationException(e);
            }
        }

        /**
         * Builds the matrix corresponding to some parameters.
         *
         * @param params 7 parameters.
         * @return a 3x3 matrix of rank 2.
         * @throws AlgebraException if matrices cannot be operated.
         */
        private Matrix matrix(final double[] params) throws AlgebraException {
            final var singularValues = new Matrix(FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS,
                    FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS);
            final var t = angle + params[ANGLE_POSITION];
            singularValues.setElementAt(0, 0, Math.cos(t));
            singularValues.setElementAt(1, 1, Math.sin(t));

            final var left = u.multiplyAndReturnNew(rotation(params, 0));
            final var right = v.multiplyAndReturnNew(rotation(params, RIGHT_ROTATION_POSITION));
            return left.multiplyAndReturnNew(singularValues).multiplyAndReturnNew(right.transposeAndReturnNew());
        }

        /**
         * Computes the derivatives of the elements of the matrix, in the order of its internal buffer, respect to the
         * parameters.
         *
         * @param params 7 parameters.
         * @return a 9x7 matrix.
         * @throws EvaluationException if the matrix cannot be evaluated.
         */
        private Matrix jacobian(final double[] params) throws EvaluationException {
            return jacobianEstimator.jacobian(params);
        }

        /**
         * Builds the rotation matrix of a rotation vector contained in the parameters.
         *
         * @param params   7 parameters.
         * @param position position of the first coordinate of the rotation vector.
         * @return a 3x3 rotation matrix.
         * @throws AlgebraException if the matrix cannot be created.
         */
        private static Matrix rotation(final double[] params, final int position) throws AlgebraException {
            final var x = params[position];
            final var y = params[position + 1];
            final var z = params[position + 2];
            final var theta = Math.sqrt(x * x + y * y + z * z);
            if (theta == 0.0) {
                return Matrix.identity(FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS,
                        FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS);
            }
            return new AxisRotation3D(x / theta, y / theta, z / theta, theta).asInhomogeneousMatrix();
        }
    }

    /**
     * Model fitted by Levenberg-Marquardt: the signed mean distance of a pair of matched points to their epipolar
     * lines. Its absolute value is the residual of the pair, and unlike the latter it is differentiable at zero.
     */
    private static final class Evaluator implements LevenbergMarquardtMultiDimensionFunctionEvaluator {

        /**
         * Matrices being fitted.
         */
        private final Parameterization parameterization;

        /**
         * Parameters of the last built matrix, or null if none has been built yet.
         */
        private double[] lastParams;

        /**
         * Elements of the matrix for the last parameters.
         */
        private double[] elements;

        /**
         * Derivatives of the elements of the matrix for the last parameters.
         */
        private Matrix jacobian;

        /**
         * Constructor.
         *
         * @param parameterization matrices being fitted.
         */
        private Evaluator(final Parameterization parameterization) {
            this.parameterization = parameterization;
        }

        @Override
        public int getNumberOfDimensions() {
            return 2 * Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH;
        }

        @Override
        public double[] createInitialParametersArray() {
            return new double[PARAMETERS];
        }

        @Override
        public double evaluate(final int i, final double[] point, final double[] params, final double[] derivatives)
                throws EvaluationException {
            update(params);

            // epipolar line of the left point on the right view, and vice versa
            final var rightLine = new double[Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH];
            final var leftLine = new double[Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH];
            for (var r = 0; r < FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS; r++) {
                for (var c = 0; c < FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS; c++) {
                    final var element = elements[r + c * FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS];
                    rightLine[r] += element * point[c];
                    leftLine[c] += element * point[RefinementSupport.RIGHT_HOMOGENEOUS_X_INDEX + r];
                }
            }

            var error = 0.0;
            for (var r = 0; r < FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS; r++) {
                error += point[RefinementSupport.RIGHT_HOMOGENEOUS_X_INDEX + r] * rightLine[r];
            }

            // the distance of each point to its line is the error divided by these values
            final var rightW = point[RefinementSupport.RIGHT_HOMOGENEOUS_W_INDEX];
            final var leftW = point[2];
            final var rightScale = Math.abs(rightW) * Math.hypot(rightLine[0], rightLine[1]);
            final var leftScale = Math.abs(leftW) * Math.hypot(leftLine[0], leftLine[1]);
            final var inverseScales = 1.0 / rightScale + 1.0 / leftScale;
            final var rightFactor = rightW * rightW / (rightScale * rightScale * rightScale);
            final var leftFactor = leftW * leftW / (leftScale * leftScale * leftScale);

            Arrays.fill(derivatives, 0.0);
            for (var r = 0; r < FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS; r++) {
                for (var c = 0; c < FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS; c++) {
                    final var right = point[RefinementSupport.RIGHT_HOMOGENEOUS_X_INDEX + r];
                    var scaleDerivative = 0.0;
                    // only the first 2 coordinates of a line take part in its norm
                    if (r < Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH) {
                        scaleDerivative += rightFactor * rightLine[r] * point[c];
                    }
                    if (c < Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH) {
                        scaleDerivative += leftFactor * leftLine[c] * right;
                    }
                    final var elementDerivative = MEAN_FACTOR
                            * (right * point[c] * inverseScales - error * scaleDerivative);

                    final var element = r + c * FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS;
                    for (var k = 0; k < PARAMETERS; k++) {
                        derivatives[k] += elementDerivative * jacobian.getElementAt(element, k);
                    }
                }
            }

            return MEAN_FACTOR * error * inverseScales;
        }

        /**
         * Builds the matrix and its derivatives when parameters change.
         *
         * @param params parameters of the model.
         * @throws EvaluationException if the matrix cannot be built.
         */
        private void update(final double[] params) throws EvaluationException {
            if (lastParams != null && Arrays.equals(lastParams, params)) {
                return;
            }

            elements = new double[ELEMENTS];
            parameterization.evaluate(params, elements);
            jacobian = parameterization.jacobian(params);
            lastParams = params.clone();
        }
    }
}
