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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NormalizerException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.List;

/**
 * Non-robust fundamental matrix estimator for Affine camera projection model.
 * This implementation uses 4 matched 2D points on left and right views.
 */
public class AffineFundamentalMatrixEstimator extends LinearFundamentalMatrixEstimator {

    /**
     * Constant indicating that by default an LMSE solution is not allowed.
     */
    public static final boolean DEFAULT_ALLOW_LMSE_SOLUTION = false;

    /**
     * Minimum number of matched 2D points to start the estimation.
     */
    public static final int MIN_REQUIRED_POINTS = 4;

    /**
     * Indicates if by default provided point correspondences are normalized to
     * increase the accuracy of the estimation.
     */
    public static final boolean DEFAULT_NORMALIZE_POINT_CORRESPONDENCES = true;

    /**
     * Number of unknowns of the linear system, which are the elements of the fundamental matrix that are not zero for affine cameras.
     */
    private static final int AFFINE_UNKNOWNS = 5;

    /**
     * Column of V (of the SVD decomposition) containing the solution of the linear system.
     */
    private static final int AFFINE_NULL_SPACE_COLUMN = AFFINE_UNKNOWNS - 1;

    /**
     * Index of the unknown corresponding to element (1, 3) of the fundamental matrix.
     */
    private static final int AFFINE_F13_INDEX = 0;

    /**
     * Index of the unknown corresponding to element (2, 3) of the fundamental matrix.
     */
    private static final int AFFINE_F23_INDEX = AFFINE_F13_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (3, 1) of the fundamental matrix.
     */
    private static final int AFFINE_F31_INDEX = AFFINE_F23_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (3, 2) of the fundamental matrix.
     */
    private static final int AFFINE_F32_INDEX = AFFINE_F31_INDEX + 1;

    /**
     * Index of the unknown corresponding to element (3, 3) of the fundamental matrix.
     */
    private static final int AFFINE_F33_INDEX = AFFINE_F32_INDEX + 1;

    /**
     * Constructor.
     */
    public AffineFundamentalMatrixEstimator() {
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
    public AffineFundamentalMatrixEstimator(final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        super(leftPoints, rightPoints);
    }

    /**
     * Estimates a fundamental matrix using provided lists of matched points on
     * left and right views.
     *
     * @return a fundamental matrix.
     * @throws LockedException                     if estimator is locked doing an estimation.
     * @throws NotReadyException                   if estimator is not ready because required
     *                                             input points have not already been provided.
     * @throws FundamentalMatrixEstimatorException if configuration of provided
     *                                             2D points is degenerate and fundamental matrix
     *                                             estimation fails.
     */
    @Override
    public FundamentalMatrix estimate() throws LockedException, NotReadyException, FundamentalMatrixEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        locked = true;

        if (listener != null) {
            listener.onEstimateStart(this);
        }

        try {
            final var points = normalizeInputPoints();
            final var a = buildLinearSystem(points, AFFINE_UNKNOWNS, (
                    leftX, leftY, leftW, rightX, rightY, rightW, values) -> {
                values[AFFINE_F13_INDEX] = leftW * rightX;
                values[AFFINE_F23_INDEX] = leftW * rightY;
                values[AFFINE_F31_INDEX] = leftX * rightW;
                values[AFFINE_F32_INDEX] = leftY * rightW;
                values[AFFINE_F33_INDEX] = leftW * rightW;
            });
            final var result = solveSingleNullSpace(a, points, v -> {
                final var fundMatrix = new Matrix(FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS,
                        FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS);
                fundMatrix.setElementAt(0, 2, v.getElementAt(AFFINE_F13_INDEX, AFFINE_NULL_SPACE_COLUMN));
                fundMatrix.setElementAt(1, 2, v.getElementAt(AFFINE_F23_INDEX, AFFINE_NULL_SPACE_COLUMN));
                fundMatrix.setElementAt(2, 0, v.getElementAt(AFFINE_F31_INDEX, AFFINE_NULL_SPACE_COLUMN));
                fundMatrix.setElementAt(2, 1, v.getElementAt(AFFINE_F32_INDEX, AFFINE_NULL_SPACE_COLUMN));
                fundMatrix.setElementAt(2, 2, v.getElementAt(AFFINE_F33_INDEX, AFFINE_NULL_SPACE_COLUMN));
                return fundMatrix;
            });

            if (listener != null) {
                listener.onEstimateEnd(this, result);
            }

            return result;

        } catch (final InvalidFundamentalMatrixException | AlgebraException | NormalizerException e) {
            throw new FundamentalMatrixEstimatorException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Returns method of non-robust fundamental matrix estimator.
     *
     * @return method of fundamental matrix estimator.
     */
    @Override
    public FundamentalMatrixEstimatorMethod getMethod() {
        return FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM;
    }

    /**
     * Returns minimum number of matched pair of points required to start
     * the estimation. This implementation requires a minimum of 4 points
     *
     * @return minimum number of matched pair of points required to start
     * the estimation. Always returns 4.
     */
    @Override
    public int getMinRequiredPoints() {
        return MIN_REQUIRED_POINTS;
    }
}
