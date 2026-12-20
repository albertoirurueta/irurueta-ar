/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NormalizerException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.Point2DNormalizer;

import java.util.List;

/**
 * Base class of the non-robust fundamental matrix estimators that solve a homogeneous linear system built from
 * (optionally normalized) matched 2D points.
 * It holds the settings shared by the affine, seven points and eight points estimators, and the point
 * normalization and linear system set-up they have in common.
 * This class is package-private on purpose: all its public members are reachable through the public estimators.
 */
abstract class LinearFundamentalMatrixEstimator extends FundamentalMatrixEstimator {

    /**
     * Default value indicating whether an LMSE solution is allowed.
     */
    static final boolean DEFAULT_ALLOW_LMSE_SOLUTION = false;

    /**
     * Default value indicating whether point correspondences are normalized.
     */
    static final boolean DEFAULT_NORMALIZE_POINT_CORRESPONDENCES = true;

    /**
     * Number of unknowns of the full linear system, which are the elements of the fundamental matrix stored by rows.
     */
    static final int FULL_UNKNOWNS =
            FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS * FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS;

    /**
     * Column of V (of the SVD decomposition) containing the solution of the full linear system.
     */
    static final int NULL_SPACE_COLUMN = FULL_UNKNOWNS - 1;

    /**
     * Index of the unknown corresponding to element (1, 1) of the fundamental matrix in the full linear system.
     */
    static final int F11_INDEX = 0;

    /**
     * Index of the unknown corresponding to element (1, 2) of the fundamental matrix in the full linear system.
     */
    static final int F12_INDEX = F11_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (1, 3) of the fundamental matrix in the full linear system.
     */
    static final int F13_INDEX = F12_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (2, 1) of the fundamental matrix in the full linear system.
     */
    static final int F21_INDEX = F13_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (2, 2) of the fundamental matrix in the full linear system.
     */
    static final int F22_INDEX = F21_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (2, 3) of the fundamental matrix in the full linear system.
     */
    static final int F23_INDEX = F22_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (3, 1) of the fundamental matrix in the full linear system.
     */
    static final int F31_INDEX = F23_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (3, 2) of the fundamental matrix in the full linear system.
     */
    static final int F32_INDEX = F31_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (3, 3) of the fundamental matrix in the full linear system.
     */
    static final int F33_INDEX = F32_INDEX + 1;

    /**
     * Indicates whether an LMSE (the Least Mean Square Error) solution is allowed or not. When an LMSE solution is
     * allowed, more than the minimum number of matched points can be used for fundamental matrix estimation.
     * If LMSE solution is not allowed then only the former matched points required by the algorithm will be taken
     * into account.
     */
    private boolean allowLMSESolution = DEFAULT_ALLOW_LMSE_SOLUTION;

    /**
     * Indicates whether provided matched 2D points must be normalized to increase the accuracy of the estimation.
     */
    private boolean normalizePoints = DEFAULT_NORMALIZE_POINT_CORRESPONDENCES;

    /**
     * Constructor.
     */
    LinearFundamentalMatrixEstimator() {
        super();
    }

    /**
     * Constructor with matched 2D points.
     *
     * @param leftPoints  2D points on left view.
     * @param rightPoints 2D points on right view.
     * @throws IllegalArgumentException if provided list of points do not have the same length.
     */
    LinearFundamentalMatrixEstimator(final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        super(leftPoints, rightPoints);
    }

    /**
     * Returns boolean indicating whether an LMSE (the Least Mean Square Error) solution is allowed or not.
     * When an LMSE solution is allowed, more than the minimum number of matched points can be used for fundamental
     * matrix estimation. If LMSE solution is not allowed then only the former matched points required by the
     * algorithm will be taken into account.
     *
     * @return true if an LMSE solution is allowed, false otherwise.
     */
    public boolean isLMSESolutionAllowed() {
        return allowLMSESolution;
    }

    /**
     * Sets boolean indicating whether an LMSE (the Least Mean Square Error) solution is allowed or not.
     * When an LMSE solution is allowed, more than the minimum number of matched points can be used for fundamental
     * matrix estimation. If LMSE solution is not allowed then only the former matched points required by the
     * algorithm will be taken into account.
     *
     * @param allowed true if an LMSE solution is allowed, false otherwise.
     * @throws LockedException if this instance is locked because an estimation is in progress.
     */
    public void setLMSESolutionAllowed(final boolean allowed) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        allowLMSESolution = allowed;
    }

    /**
     * Indicates whether provided matched 2D points must be normalized to increase the accuracy of the estimation.
     *
     * @return true if points must be normalized, false otherwise.
     */
    public boolean arePointsNormalized() {
        return normalizePoints;
    }

    /**
     * Sets boolean indicating whether provided matched 2D points must be normalized to increase the accuracy of the
     * estimation.
     *
     * @param newNormalizePoints true if points must be normalized, false otherwise.
     * @throws LockedException if this instance is locked because an estimation is in progress.
     */
    public void setPointsNormalized(final boolean newNormalizePoints) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.normalizePoints = newNormalizePoints;
    }

    /**
     * Returns boolean indicating whether estimator is ready to start the fundamental matrix estimation.
     * This is true when the required minimum number of matched points is provided to obtain a solution and both
     * left and right views have the same number of matched points.
     *
     * @return true if estimator is ready to start the fundamental matrix estimation, false otherwise.
     */
    @Override
    public boolean isReady() {
        return leftPoints != null && rightPoints != null && leftPoints.size() == rightPoints.size()
                && leftPoints.size() >= getMinRequiredPoints();
    }

    /**
     * Normalizes the points of both views if normalization is enabled, otherwise the original points are used.
     *
     * @return points to be used to build the linear system and the transformations used to normalize them (null
     * when points are not normalized).
     * @throws NormalizerException if normalization fails.
     * @throws LockedException     if the normalizer is locked.
     * @throws NotReadyException   if the normalizer is not ready.
     */
    NormalizedPoints normalizeInputPoints() throws NormalizerException, LockedException, NotReadyException {
        if (!normalizePoints) {
            return new NormalizedPoints(leftPoints, rightPoints, null, null);
        }

        // normalize points on left view
        final var normalizer = new Point2DNormalizer(leftPoints);
        normalizer.compute();

        final var leftNormalization = normalizer.getTransformation();

        // normalize points on right view
        normalizer.setPoints(rightPoints);
        normalizer.compute();

        final var rightNormalization = normalizer.getTransformation();

        // normalize to increase accuracy
        leftNormalization.normalize();
        rightNormalization.normalize();

        return new NormalizedPoints(leftNormalization.transformPointsAndReturnNew(leftPoints),
                rightNormalization.transformPointsAndReturnNew(rightPoints), leftNormalization, rightNormalization);
    }

    /**
     * Builds the linear system whose null-space contains the fundamental matrix. Each row is normalized to
     * increase accuracy.
     *
     * @param points  points to be used (normalized or not).
     * @param columns number of columns of the system.
     * @param filler  fills the values of a row from the homogeneous coordinates of a pair of points.
     * @return linear system.
     * @throws AlgebraException if the system cannot be built.
     */
    Matrix buildLinearSystem(final NormalizedPoints points, final int columns, final RowFiller filler)
            throws AlgebraException {
        final var nPoints = leftPoints.size();
        final Matrix a;
        if (isLMSESolutionAllowed()) {
            a = new Matrix(nPoints, columns);
        } else {
            a = new Matrix(getMinRequiredPoints(), columns);
        }

        final var values = new double[columns];
        for (var i = 0; i < nPoints; i++) {
            final var leftPoint = points.left().get(i);
            final var rightPoint = points.right().get(i);

            // normalize points to increase accuracy
            leftPoint.normalize();
            rightPoint.normalize();

            // set a row values
            filler.fill(leftPoint.getHomX(), leftPoint.getHomY(), leftPoint.getHomW(),
                    rightPoint.getHomX(), rightPoint.getHomY(), rightPoint.getHomW(), values);

            // normalize row to increase accuracy
            var squares = Math.pow(values[0], 2.0);
            for (var j = 1; j < columns; j++) {
                squares += Math.pow(values[j], 2.0);
            }
            final var rowNorm = Math.sqrt(squares);

            for (var j = 0; j < columns; j++) {
                a.setElementAt(i, j, values[j] / rowNorm);
            }

            if (!isLMSESolutionAllowed() && i == (getMinRequiredPoints() - 1)) {
                break;
            }
        }

        return a;
    }

    /**
     * Fills the 9 values of a row of the linear system of the full (non-affine) epipolar constraint.
     *
     * @param leftX  homogeneous x coordinate of left point.
     * @param leftY  homogeneous y coordinate of left point.
     * @param leftW  homogeneous w coordinate of left point.
     * @param rightX homogeneous x coordinate of right point.
     * @param rightY homogeneous y coordinate of right point.
     * @param rightW homogeneous w coordinate of right point.
     * @param values array of length 9 where the values are stored.
     */
    static void fillFullRow(final double leftX, final double leftY, final double leftW,
                            final double rightX, final double rightY, final double rightW, final double[] values) {
        values[F11_INDEX] = leftX * rightX;
        values[F12_INDEX] = leftY * rightX;
        values[F13_INDEX] = leftW * rightX;

        values[F21_INDEX] = leftX * rightY;
        values[F22_INDEX] = leftY * rightY;
        values[F23_INDEX] = leftW * rightY;

        values[F31_INDEX] = leftX * rightW;
        values[F32_INDEX] = leftY * rightW;
        values[F33_INDEX] = leftW * rightW;
    }

    /**
     * Reshapes the vector stored on a column of provided matrix (typically V of an SVD decomposition) into a 3x3
     * matrix by rows.
     *
     * @param v      matrix having 9 rows.
     * @param column column containing the vector.
     * @return reshaped 3x3 matrix.
     * @throws AlgebraException if the matrix cannot be built.
     */
    static Matrix reshapeColumn(final Matrix v, final int column) throws AlgebraException {
        final var result = new Matrix(FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS,
                FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS);
        result.setElementAt(0, 0, v.getElementAt(F11_INDEX, column));
        result.setElementAt(0, 1, v.getElementAt(F12_INDEX, column));
        result.setElementAt(0, 2, v.getElementAt(F13_INDEX, column));
        result.setElementAt(1, 0, v.getElementAt(F21_INDEX, column));
        result.setElementAt(1, 1, v.getElementAt(F22_INDEX, column));
        result.setElementAt(1, 2, v.getElementAt(F23_INDEX, column));
        result.setElementAt(2, 0, v.getElementAt(F31_INDEX, column));
        result.setElementAt(2, 1, v.getElementAt(F32_INDEX, column));
        result.setElementAt(2, 2, v.getElementAt(F33_INDEX, column));
        return result;
    }

    /**
     * Denormalizes provided matrix when points were normalized, and normalizes the result by its Frobenius norm to
     * increase accuracy.
     * Provided matrix is modified when points were normalized.
     *
     * @param fundMatrix matrix to be denormalized.
     * @param points     normalized points and their transformations.
     * @return denormalized matrix (provided one if points were not normalized).
     * @throws AlgebraException if matrix sizes are wrong.
     */
    static Matrix denormalize(final Matrix fundMatrix, final NormalizedPoints points) throws AlgebraException {
        final var leftNormalization = points.leftNormalization();
        if (leftNormalization == null) {
            return fundMatrix;
        }

        // denormalize fundMatrix
        final var transposedRightTransformationMatrix =
                points.rightNormalization().asMatrix().transposeAndReturnNew();
        final var leftTransformationMatrix = leftNormalization.asMatrix();

        // compute fundMatrix = transposedRightTransformationMatrix * fundMatrix * leftTransformationMatrix
        fundMatrix.multiply(leftTransformationMatrix);
        final var result = transposedRightTransformationMatrix.multiplyAndReturnNew(fundMatrix);

        // normalize by Frobenius norm to increase accuracy after point de-normalization
        final var norm = Utils.normF(result);
        result.multiplyByScalar(1.0 / norm);
        return result;
    }

    /**
     * Solves the linear system when its null-space must have dimension 1, and enforces rank 2 on the solution.
     *
     * @param a        linear system.
     * @param points   points used to build the system.
     * @param reshaper obtains the fundamental matrix from matrix V of the SVD decomposition of the system.
     * @return estimated fundamental matrix.
     * @throws AlgebraException                     if decomposition fails.
     * @throws InvalidFundamentalMatrixException    if the result is not a valid fundamental matrix.
     * @throws FundamentalMatrixEstimatorException if configuration of points is degenerate.
     */
    FundamentalMatrix solveSingleNullSpace(
            final Matrix a, final NormalizedPoints points, final Reshaper reshaper)
            throws AlgebraException, InvalidFundamentalMatrixException, FundamentalMatrixEstimatorException {
        final var decomposer = new SingularValueDecomposer(a);

        decomposer.decompose();

        // if nullity of provided a matrix is not of dimension 1 (number of
        // dimensions of null-space), then epipolar geometry is degenerate
        // because there is more than one possible solution (up to scale).
        // This is typically due to co-linearities or co-planarities on
        // projected 2D points. In this case we throw an exception
        if (decomposer.getNullity() > 1) {
            throw new FundamentalMatrixEstimatorException();
        }

        // The fundamental matrix is contained in vector form on the last
        // column of V, we reshape such vector into a 3x3 matrix
        var fundMatrix = denormalize(reshaper.apply(decomposer.getV()), points);

        // enforce rank 2
        decomposer.setInputMatrix(fundMatrix);

        decomposer.decompose();

        // if rank is not already correct, then we enforce it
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

            // compute fundMatrix = U * W * V'
            w.multiply(v);
            u.multiply(w);
            fundMatrix = u;
        } else if (rank < FundamentalMatrix.FUNDAMENTAL_MATRIX_RANK) {
            // rank is 1, which is lower than required fundamental matrix
            // rank (rank 2)
            throw new FundamentalMatrixEstimatorException();
        }

        return new FundamentalMatrix(fundMatrix);
    }

    /**
     * Obtains a fundamental matrix from the matrix V of the SVD decomposition of the linear system.
     */
    @FunctionalInterface
    interface Reshaper {
        /**
         * Obtains a fundamental matrix from the matrix V of the SVD decomposition of the linear system.
         *
         * @param v matrix V.
         * @return fundamental matrix.
         * @throws AlgebraException if the matrix cannot be built.
         */
        Matrix apply(Matrix v) throws AlgebraException;
    }

    /**
     * Fills the values of a row of the linear system.
     */
    @FunctionalInterface
    interface RowFiller {
        /**
         * Fills the values of a row of the linear system.
         *
         * @param leftX  homogeneous x coordinate of left point.
         * @param leftY  homogeneous y coordinate of left point.
         * @param leftW  homogeneous w coordinate of left point.
         * @param rightX homogeneous x coordinate of right point.
         * @param rightY homogeneous y coordinate of right point.
         * @param rightW homogeneous w coordinate of right point.
         * @param values array where the values of the row are stored.
         */
        void fill(double leftX, double leftY, double leftW, double rightX, double rightY, double rightW,
                  double[] values);
    }

    /**
     * Points used to build the linear system and the transformations that normalized them.
     *
     * @param left               points on left view (normalized if normalization is enabled).
     * @param right              points on right view (normalized if normalization is enabled).
     * @param leftNormalization  transformation applied to the left points, or null if not normalized.
     * @param rightNormalization transformation applied to the right points, or null if not normalized.
     */
    record NormalizedPoints(List<Point2D> left, List<Point2D> right, ProjectiveTransformation2D leftNormalization,
                            ProjectiveTransformation2D rightNormalization) {
    }
}
