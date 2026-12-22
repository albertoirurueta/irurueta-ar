/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Complex;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NormalizerException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.roots.FirstDegreePolynomialRootsEstimator;
import com.irurueta.numerical.roots.SecondDegreePolynomialRootsEstimator;
import com.irurueta.numerical.roots.ThirdDegreePolynomialRootsEstimator;

import java.util.ArrayList;
import java.util.List;

/**
 * Non-robust fundamental matrix estimator that uses 7 matched 2D points on
 * left and right views.
 * Although this algorithm requires one less point than the 8 points algorithm,
 * it might return up to three different fundamental matrices that must be
 * later checked (i.e. using a robust algorithm to maximize inliers) so that
 * the correct solution is picked.
 * If the correct solution is found, it typically obtains results with higher
 * accuracy than the 8 points algorithm, because rank-2 is not approximated
 * using SVD, and rather it is accurately enforced.
 */
public class SevenPointsFundamentalMatrixEstimator extends LinearFundamentalMatrixEstimator {

    /**
     * Constant indicating that by default an LMSE solution is not allowed.
     */
    public static final boolean DEFAULT_ALLOW_LMSE_SOLUTION = false;

    /**
     * Minimum number of matched 2D points to start the estimation.
     */
    public static final int MIN_REQUIRED_POINTS = 7;

    /**
     * Indicates if by default provided point correspondences are normalized to
     * increase the accuracy of the estimation.
     */
    public static final boolean DEFAULT_NORMALIZE_POINT_CORRESPONDENCES = true;

    /**
     * Tiniest value closest to zero.
     */
    public static final double EPS = Double.MIN_VALUE;

    /**
     * Number of coefficients of the third degree polynomial obtained by enforcing det(F) = 0.
     */
    private static final int POLYNOMIAL_COEFFICIENTS = 4;

    /**
     * Index of the coefficient of the third degree term of the polynomial, when coefficients are stored in
     * ascending order of degree.
     */
    private static final int CUBIC_COEFFICIENT_INDEX = POLYNOMIAL_COEFFICIENTS - 1;

    /**
     * Factor of the terms of the third degree expansion that are multiplied by three.
     */
    private static final double CUBIC_EXPANSION_FACTOR = 3.0;

    /**
     * Constructor.
     */
    public SevenPointsFundamentalMatrixEstimator() {
        super();
    }

    /**
     * Constructor with matched 2D points.
     *
     * @param leftPoints  2D points on left view.
     * @param rightPoints 2D points on right view.
     * @throws IllegalArgumentException if provided list of points do not
     *                                  have the same length.
     */
    public SevenPointsFundamentalMatrixEstimator(final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        super(leftPoints, rightPoints);
    }

    /**
     * Estimates all possible fundamental matrices found using provided points.
     * Because the algorithm uses 7 points and enforces rank 2 by solving a
     * third degree polynomial, the algorithm might return 1 real solution
     * (and 2 imaginary ones which are discarded), 3 real solutions, or 1 real
     * solution with triple multiplicity.
     *
     * @return all possible fundamental matrices found using provided points.
     * @throws LockedException                     if estimator is locked doing an estimation.
     * @throws NotReadyException                   if estimator is not ready because required
     *                                             input points have not already been provided.
     * @throws FundamentalMatrixEstimatorException if configuration of provided
     *                                             2D points is degenerate and fundamental matrix
     *                                             estimation fails.
     */
    public List<FundamentalMatrix> estimateAll() throws LockedException, NotReadyException,
            FundamentalMatrixEstimatorException {
        final var result = new ArrayList<FundamentalMatrix>();
        estimateAll(result);
        return result;
    }

    /**
     * Estimates all possible fundamental matrices found using provided points
     * and adds the result to provided result list.
     * Because the algorithm uses 7 points and enforces rank 2 by solving a
     * third degree polynomial, the algorithm might return 1 real solution
     * (and 2 imaginary ones which are discarded), 3 real solutions, or 1 real
     * solution with triple multiplicity.
     *
     * @param result list where results will be stored.
     * @throws LockedException                     if estimator is locked doing an estimation.
     * @throws NotReadyException                   if estimator is not ready because required
     *                                             input points have not already been provided.
     * @throws FundamentalMatrixEstimatorException if configuration of provided
     *                                             2D points is degenerate and fundamental matrix
     *                                             estimation fails.
     */
    public void estimateAll(final List<FundamentalMatrix> result) throws LockedException, NotReadyException,
            FundamentalMatrixEstimatorException {

        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        locked = true;

        result.clear();

        if (listener != null) {
            listener.onEstimateStart(this);
        }

        try {
            final var points = normalizeInputPoints();
            final var a = buildLinearSystem(points, 9, LinearFundamentalMatrixEstimator::fillFullRow);

            final var decomposer = new SingularValueDecomposer(a);

            decomposer.decompose();

            // having 7 points for 9 variables means that rank can be as high as
            // 7, and nullity must be 2, so that the final fundamental matrix
            // can be found as a linear combination of the null-space.
            // If nullity is bigger than 2, then geometry is degenerate, usually
            // due to co-linearities or co-planarities on projected image points.
            // In this case we throw an exception
            if (decomposer.getNullity() > 2) {
                throw new FundamentalMatrixEstimatorException();
            }

            final var v = decomposer.getV();

            // The last two column vectors of V contain the "base" matrices
            // to be used for the retrieval of the true fundamental matrix, since
            // the fundamental matrix we are looking for will be a linear
            // combination of such matrices after reshaping the vectors into 3x3
            // matrices.
            // If points were normalized, the matrices are denormalized
            final var fundMatrix1 = denormalize(reshapeColumn(v, 8), points);
            final var fundMatrix2 = denormalize(reshapeColumn(v, 7), points);

            // because fundMatrix1, and fundMatrix2 have been obtained as
            // columns of V, then its Frobenius norm will be 1 because SVD
            // already returns normalized singular vectors, and there is no need
            // to normalize by Frobenius norm if points are NOT normalized

            // The last thing we need to do is to enforce rank 2 on fundamental
            // matrix, since we know it is always a rank 2 matrix. For that
            // reason we know that det(F) = 0.
            // Since the fundamental matrix F is a linear combination of the
            // two matrices F1, F2 we have found then: F = b * F1 + (1.0 - b) *F2
            // where b will range from 0 to 1.
            // Hence: det(b * F1 + (1.0 - b) * F2) = 0
            // This produces a third degree polynomial as follows:

            // coefficients of polynomial: a*x^3 + b*x^2 + c*x + d
            var aPoly = 0.0;
            var bPoly = 0.0;
            var cPoly = 0.0;
            var dPoly = 0.0;
            final var params = new double[POLYNOMIAL_COEFFICIENTS];

            computeParams(fundMatrix1.getElementAt(0, 0),
                    fundMatrix2.getElementAt(0, 0),
                    fundMatrix1.getElementAt(1, 1),
                    fundMatrix2.getElementAt(1, 1),
                    fundMatrix1.getElementAt(2, 2),
                    fundMatrix2.getElementAt(2, 2), params);

            aPoly += params[0];
            bPoly += params[1];
            cPoly += params[2];
            dPoly += params[CUBIC_COEFFICIENT_INDEX];

            computeParams(fundMatrix1.getElementAt(2, 1),
                    fundMatrix2.getElementAt(2, 1),
                    fundMatrix1.getElementAt(1, 0),
                    fundMatrix2.getElementAt(1, 0),
                    fundMatrix1.getElementAt(0, 2),
                    fundMatrix2.getElementAt(0, 2), params);

            aPoly += params[0];
            bPoly += params[1];
            cPoly += params[2];
            dPoly += params[CUBIC_COEFFICIENT_INDEX];

            computeParams(fundMatrix1.getElementAt(2, 0),
                    fundMatrix2.getElementAt(2, 0),
                    fundMatrix1.getElementAt(0, 1),
                    fundMatrix2.getElementAt(0, 1),
                    fundMatrix1.getElementAt(1, 2),
                    fundMatrix2.getElementAt(1, 2), params);

            aPoly += params[0];
            bPoly += params[1];
            cPoly += params[2];
            dPoly += params[CUBIC_COEFFICIENT_INDEX];

            computeParams(fundMatrix1.getElementAt(2, 0),
                    fundMatrix2.getElementAt(2, 0),
                    fundMatrix1.getElementAt(1, 1),
                    fundMatrix2.getElementAt(1, 1),
                    fundMatrix1.getElementAt(0, 2),
                    fundMatrix2.getElementAt(0, 2), params);

            aPoly -= params[0];
            bPoly -= params[1];
            cPoly -= params[2];
            dPoly -= params[CUBIC_COEFFICIENT_INDEX];

            computeParams(fundMatrix1.getElementAt(1, 2),
                    fundMatrix2.getElementAt(1, 2),
                    fundMatrix1.getElementAt(2, 1),
                    fundMatrix2.getElementAt(2, 1),
                    fundMatrix1.getElementAt(0, 0),
                    fundMatrix2.getElementAt(0, 0), params);

            aPoly -= params[0];
            bPoly -= params[1];
            cPoly -= params[2];
            dPoly -= params[CUBIC_COEFFICIENT_INDEX];

            computeParams(fundMatrix1.getElementAt(1, 0),
                    fundMatrix2.getElementAt(1, 0),
                    fundMatrix1.getElementAt(0, 1),
                    fundMatrix2.getElementAt(0, 1),
                    fundMatrix1.getElementAt(2, 2),
                    fundMatrix2.getElementAt(2, 2), params);

            aPoly -= params[0];
            bPoly -= params[1];
            cPoly -= params[2];
            dPoly -= params[CUBIC_COEFFICIENT_INDEX];

            // normalize polynomial coefficients to increase accuracy
            final var coeffNorm = Math.sqrt(Math.pow(aPoly, 2.0)
                    + Math.pow(bPoly, 2.0) + Math.pow(cPoly, 2.0)
                    + Math.pow(dPoly, 2.0));
            aPoly /= coeffNorm;
            bPoly /= coeffNorm;
            cPoly /= coeffNorm;
            dPoly /= coeffNorm;

            // store polynomial coefficients into array and find its roots to
            // enforce det(F) = 0. The solution must be unique and real!
            params[0] = dPoly;
            params[1] = cPoly;
            params[2] = bPoly;
            params[CUBIC_COEFFICIENT_INDEX] = aPoly;

            var beta1 = 0.0;
            var beta2 = 0.0;
            var beta3 = 0.0;
            var beta1Available = false;
            var beta2Available = false;
            var beta3Available = false;
            final Complex[] roots;
            final Complex root1;
            final Complex root2;
            final Complex root3;

            if (ThirdDegreePolynomialRootsEstimator.isThirdDegree(params)) {
                // solve third degree polynomial
                final var estimator = new ThirdDegreePolynomialRootsEstimator(params);
                estimator.estimate();
                roots = estimator.getRoots();
                root1 = roots[0];
                root2 = roots[1];
                root3 = roots[2];

                if (Math.abs(root1.getImaginary()) <= EPS) {
                    // 1st root is real, so we keep it
                    beta1 = root1.getReal();
                    beta1Available = true;
                }
                if (Math.abs(root2.getImaginary()) <= EPS) {
                    // 2nd root is real, so we keep it
                    beta2 = root2.getReal();
                    beta2Available = true;
                }
                if (Math.abs(root3.getImaginary()) <= EPS) {
                    // 3rd root is real, so we keep it
                    beta3 = root3.getReal();
                    beta3Available = true;
                }
            } else if (SecondDegreePolynomialRootsEstimator.isSecondDegree(params)) {
                // solve second degree polynomial
                final var estimator = new SecondDegreePolynomialRootsEstimator(params);
                estimator.estimate();
                roots = estimator.getRoots();
                root1 = roots[0];
                root2 = roots[1];
                if (Math.abs(root1.getImaginary()) <= EPS) {
                    // 1st root is real, so we keep it
                    beta1 = root1.getReal();
                    beta1Available = true;
                }
                if (Math.abs(root2.getImaginary()) <= EPS) {
                    // 2nd root is real, so we keep it
                    beta2 = root2.getReal();
                    beta2Available = true;
                }
            } else if (FirstDegreePolynomialRootsEstimator.isFirstDegree(params)) {
                // solve first degree polynomial
                final var estimator = new FirstDegreePolynomialRootsEstimator(params);
                estimator.estimate();
                roots = estimator.getRoots();
                // this is the only solution and is real
                // because coefficients are real
                root1 = roots[0];
                beta1 = root1.getReal();
                beta1Available = true;
            } else {
                // invalid polynomial degree
                throw new FundamentalMatrixEstimatorException();
            }

            if (!beta1Available && !beta2Available && !beta3Available) {
                // No solution was found
                throw new FundamentalMatrixEstimatorException();
            }

            // Once the polynomial is solved we compute the linear combination
            // F = b * F1 + (1 - b) * F2 which has rank 2 using all available
            // solutions
            Matrix fundMatrix;
            FundamentalMatrix f;
            // clear previous values
            result.clear();
            if (beta1Available) {
                fundMatrix = fundMatrix1.multiplyByScalarAndReturnNew(beta1).addAndReturnNew(
                        fundMatrix2.multiplyByScalarAndReturnNew(1.0 - beta1));
                if (enforceRank2(fundMatrix, decomposer)) {
                    throw new FundamentalMatrixEstimatorException();
                }

                f = new FundamentalMatrix(fundMatrix);
                result.add(f);
            }
            if (beta2Available) {
                fundMatrix = fundMatrix1.multiplyByScalarAndReturnNew(beta2).addAndReturnNew(
                        fundMatrix2.multiplyByScalarAndReturnNew(1.0 - beta2));
                if (enforceRank2(fundMatrix, decomposer)) {
                    throw new FundamentalMatrixEstimatorException();
                }

                f = new FundamentalMatrix(fundMatrix);
                result.add(f);
            }
            if (beta3Available) {
                fundMatrix = fundMatrix1.multiplyByScalarAndReturnNew(beta3).addAndReturnNew(
                        fundMatrix2.multiplyByScalarAndReturnNew(1.0 - beta3));
                if (enforceRank2(fundMatrix, decomposer)) {
                    throw new FundamentalMatrixEstimatorException();
                }

                f = new FundamentalMatrix(fundMatrix);
                result.add(f);
            }

            if (listener != null) {
                listener.onEstimateEnd(this, result.getFirst());
            }

        } catch (final InvalidFundamentalMatrixException | AlgebraException | NumericalException
                       | NormalizerException e) {
            throw new FundamentalMatrixEstimatorException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Estimates a fundamental matrix using provided lists of matched points on
     * left and right views.
     * This method returns a solution only if one possible solution exists.
     * If more than one solution is available, this method will fail.
     * Because this algorithm might return more than one solution, it is highly
     * encouraged to use estimateAll method instead.
     *
     * @return a fundamental matrix.
     * @throws LockedException                     if estimator is locked doing an estimation.
     * @throws NotReadyException                   if estimator is not ready because required
     *                                             input points have not already been provided.
     * @throws FundamentalMatrixEstimatorException if configuration of provided
     *                                             2D points is degenerate and fundamental matrix
     *                                             estimation fails or more than one solution exists.
     */
    @Override
    public FundamentalMatrix estimate() throws LockedException, NotReadyException, FundamentalMatrixEstimatorException {
        final var list = estimateAll();
        if (list.size() > 1) {
            throw new FundamentalMatrixEstimatorException();
        }

        return list.getFirst();
    }

    /**
     * Returns method of non-robust fundamental matrix estimator.
     *
     * @return method of fundamental matrix estimator.
     */
    @Override
    public FundamentalMatrixEstimatorMethod getMethod() {
        return FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM;
    }

    /**
     * Returns minimum number of matched pair of points required to start
     * the estimation. This implementation requires a minimum of 7 points.
     *
     * @return minimum number of matched pair of points required to start
     * the estimation. Always returns 7.
     */
    @Override
    public int getMinRequiredPoints() {
        return MIN_REQUIRED_POINTS;
    }

    /**
     * Enforces rank 2 into provided matrix.
     * This method modifies provided matrix.
     *
     * @param matrix     matrix to be enforced to have rank 2.
     * @param decomposer an SVD decomposer.
     * @return false if rank was successfully enforced, true otherwise.
     * @throws AlgebraException if an error occurs during SVD decomposition
     *                          because of numerical instabilities.
     */
    private boolean enforceRank2(final Matrix matrix, final SingularValueDecomposer decomposer)
            throws AlgebraException {

        decomposer.setInputMatrix(matrix);
        decomposer.decompose();

        final var rank = decomposer.getRank();
        if (rank > FundamentalMatrix.FUNDAMENTAL_MATRIX_RANK) {
            // rank needs to be reduced
            final var u = decomposer.getU();
            final var w = decomposer.getW();
            final var v = decomposer.getV();

            // transpose V
            v.transpose();

            // set last singular value to zero to enforce rank 2
            w.setElementAt(2, 2, 0.0);

            // compute matrix = U * W * V'
            w.multiply(v);
            u.multiply(w);
            matrix.copyFrom(u);
            return false;
        } else {
            // if rank is 2, rank is ok, otherwise rank is lower than fundamental
            // matrix rank (rank 1) and estimation has failed because of
            // co-planarities
            return rank != FundamentalMatrix.FUNDAMENTAL_MATRIX_RANK;
        }
    }

    /**
     * Computes parameters of third degree polynomial to obtain possible
     * solutions.
     *
     * @param a   1st param.
     * @param b   2nd param.
     * @param c   3rd param.
     * @param d   4th param.
     * @param e   5th param.
     * @param f   6th param.
     * @param out array of length 4 where partial parameters of third degree
     *            polynomial are stored.
     */
    private void computeParams(
            final double a, final double b, final double c, final double d, final double e, final double f,
            final double[] out) {

        final var ace = a * c * e;
        final var ade = a * d * e;
        final var bce = b * c * e;
        final var bde = b * d * e;
        final var acf = a * c * f;
        final var adf = a * d * f;
        final var bcf = b * c * f;
        final var bdf = b * d * f;

        out[0] = ace - ade - bce + bde - acf + adf + bcf - bdf;
        out[1] = ade + bce - 2.0 * bde + acf - 2.0 * adf - 2.0 * bcf + CUBIC_EXPANSION_FACTOR * bdf;
        out[2] = bde + adf + bcf - CUBIC_EXPANSION_FACTOR * bdf;
        out[CUBIC_COEFFICIENT_INDEX] = bdf;
    }
}
