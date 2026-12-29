/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.CholeskyDecomposer;
import com.irurueta.algebra.Complex;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.calibration.DualImageOfAbsoluteConic;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.InvalidPinholeCameraIntrinsicParametersException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.polynomials.Polynomial;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.stream.IntStream;

/**
 * Estimates the DIAC (Dual Image of Absolute Conic) by solving Kruppa's
 * equations and assuming known principal point and zero skewness.
 * This estimator allows enforcing a known aspect ratio as well.
 * The DIAC can be used to obtain the intrinsic parameters of a pair of
 * cameras related by a fundamental matrix.
 * Hence, this class can be used for auto-calibration purposes.
 * Notice that the {@link DualAbsoluteQuadricEstimator} is a more robust method of
 * auto-calibration.
 * <p>
 * When the aspect ratio is unknown, up to three pairs of focal lengths can satisfy the equations of a fundamental
 * matrix equally well, so the actual one cannot be told apart. This happens for about one of every five pairs of
 * cameras. The pair having the aspect ratio closest to 1 (square pixels) is then returned, which is the actual one if
 * pixels are square, but might not be otherwise. The value of the aspect ratio set in this estimator is ignored in
 * this case. Set the aspect ratio as known whenever it is. When the optical axes of both cameras are on a plane that
 * contains the horizontal or vertical axes of the images, infinitely many pairs satisfy the equations and estimation
 * fails.
 * <p>
 * When the covariance of the elements of the fundamental matrix is provided, the covariance of the estimated
 * intrinsic parameters is computed too.
 * <p>
 * The equations are described in R. Hartley &amp; A. Zisserman. Multiple View Geometry in Computer Vision, section
 * 19.4, and in <a href="https://doi.org/10.1109/34.574792">R. Hartley. Kruppa's equations derived from the
 * fundamental matrix</a>. The assumptions on the intrinsic parameters are those of <a
 * href="https://doi.org/10.5244/C.8.76">S.D. Hippisley-Cox &amp; J. Porrill. Auto-calibration - Kruppa's equations
 * and the intrinsic parameters of a camera</a>. When the aspect ratio is unknown, that paper solves a polynomial of
 * degree 4, and this class solves one of degree 3 on the common value of the terms of the equations instead, which
 * does not have the additional root of the former.
 */
@SuppressWarnings("DuplicatedCode")
public class KruppaDualImageOfAbsoluteConicEstimator extends AspectRatioSettings {

    /**
     * Default value for horizontal principal point coordinate.
     */
    public static final double DEFAULT_PRINCIPAL_POINT_X = 0.0;

    /**
     * Default value for vertical principal point coordinate.
     */
    public static final double DEFAULT_PRINCIPAL_POINT_Y = 0.0;

    /**
     * Maximum ratio between the imaginary part and the absolute value of a root considered to be real.
     */
    private static final double MAX_IMAGINARY_RATIO = 1e-6;

    /**
     * Number of steps of Newton's method used to refine the roots of a polynomial.
     */
    private static final int ROOT_REFINEMENTS = 3;

    /**
     * Largest element of a singular vector considered to be a rounding error. Actual elements are at least about the
     * inverse of the focal length.
     */
    private static final double NEGLIGIBLE_ELEMENT = 1e-12;

    /**
     * Largest element of a unit norm matrix relating both views considered to be a rounding error. Actual elements are
     * at least about the inverse of the squared focal length.
     */
    private static final double NEGLIGIBLE_MATRIX_ELEMENT = 1e-14;

    /**
     * Norm of a row of the equations used when aspect ratio is unknown, whose columns have a maximum of one, below
     * which the row only contains rounding errors. Rounding leaves norms up to about 3e-7, and actual ones are above
     * 5e-5 for focal lengths up to 10000.
     */
    private static final double NEGLIGIBLE_ROW = 1e-6;

    /**
     * Ratio between a parameter of a determinant and the size of the terms it is made of, below which the parameter is
     * a rounding error.
     */
    private static final double NEGLIGIBLE_PARAMETER_RATIO = 1e-10;

    /**
     * Ratio between the last term of a polynomial and the previous one, below which the former is considered to be
     * caused by rounding errors.
     */
    private static final double NEGLIGIBLE_TERM_RATIO = 1e-4;

    /**
     * Maximum ratio between the parameters of one of Kruppa's equations and the size of the terms they are made of, for
     * the equation to be considered to vanish. Rounding leaves ratios up to about 1e-6 when the cameras only differ in
     * a translation, and other movements give ratios above 1e-4. It is also the minimum norm of the vector product of
     * two equations that determine the focal lengths.
     */
    private static final double VANISHING_EQUATION_RATIO = 1e-5;

    /**
     * Number of rows and columns of the covariance of the elements of the fundamental matrix.
     */
    private static final int FUNDAMENTAL_MATRIX_COVARIANCE_SIZE =
            FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS * FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS;

    /**
     * Known horizontal principal point coordinate.
     */
    private double principalPointX;

    /**
     * Known vertical principal point coordinate.
     */
    private double principalPointY;

    /**
     * Listener to be notified of events such as when estimation starts, ends or
     * estimation progress changes.
     */
    private KruppaDualImageOfAbsoluteConicEstimatorListener listener;

    /**
     * Fundamental matrix to estimate DIAC from.
     */
    private FundamentalMatrix fundamentalMatrix;

    /**
     * Covariance of the elements of the fundamental matrix, as a list of one matrix, or null if not provided.
     */
    private List<Matrix> covariances;

    /**
     * Covariance of the intrinsic parameters of the last estimation, or null if not available.
     */
    private Matrix intrinsicParametersCovariance;

    /**
     * Constructor.
     */
    public KruppaDualImageOfAbsoluteConicEstimator() {
        principalPointX = DEFAULT_PRINCIPAL_POINT_X;
        principalPointY = DEFAULT_PRINCIPAL_POINT_Y;

        listener = null;
        fundamentalMatrix = null;
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    public KruppaDualImageOfAbsoluteConicEstimator(final KruppaDualImageOfAbsoluteConicEstimatorListener listener) {
        this();
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix to estimate DIAC from.
     */
    public KruppaDualImageOfAbsoluteConicEstimator(final FundamentalMatrix fundamentalMatrix) {
        this();
        this.fundamentalMatrix = fundamentalMatrix;
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix to estimate DIAC from.
     * @param listener          listener to be notified of events such as when estimation
     *                          starts, ends or estimation progress changes.
     */
    public KruppaDualImageOfAbsoluteConicEstimator(
            final FundamentalMatrix fundamentalMatrix, final KruppaDualImageOfAbsoluteConicEstimatorListener listener) {
        this(fundamentalMatrix);
        this.listener = listener;
    }

    /**
     * Gets known horizontal principal point coordinate.
     *
     * @return known horizontal principal point coordinate.
     */
    public double getPrincipalPointX() {
        return principalPointX;
    }

    /**
     * Sets known horizontal principal point coordinate.
     *
     * @param principalPointX known horizontal principal point coordinate to be
     *                        set.
     * @throws LockedException if estimator is locked.
     */
    public void setPrincipalPointX(final double principalPointX) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.principalPointX = principalPointX;
    }

    /**
     * Gets known vertical principal point coordinate.
     *
     * @return known vertical principal point coordinate.
     */
    public double getPrincipalPointY() {
        return principalPointY;
    }

    /**
     * Sets known vertical principal point coordinate.
     *
     * @param principalPointY known vertical principal point coordinate to be
     *                        set.
     * @throws LockedException if estimator is locked.
     */
    public void setPrincipalPointY(final double principalPointY) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.principalPointY = principalPointY;
    }

    /**
     * Returns listener to be notified of events such as when estimation starts,
     * ends or estimation progress changes.
     *
     * @return listener to be notified of events.
     */
    public KruppaDualImageOfAbsoluteConicEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or estimation progress changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(
            final KruppaDualImageOfAbsoluteConicEstimatorListener listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Gets fundamental matrix to estimate DIAC from.
     *
     * @return fundamental matrix to estimate DIAC from.
     */
    public FundamentalMatrix getFundamentalMatrix() {
        return fundamentalMatrix;
    }

    /**
     * Sets fundamental matrix to estimate DIAC from.
     *
     * @param fundamentalMatrix fundamental matrix to estimate DIAC from.
     * @throws LockedException if estimator is locked.
     */
    public void setFundamentalMatrix(final FundamentalMatrix fundamentalMatrix) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.fundamentalMatrix = fundamentalMatrix;
    }

    /**
     * Gets the covariance of the elements of the fundamental matrix.
     *
     * @return a list containing one 9 x 9 covariance, or null if not provided.
     */
    public List<Matrix> getCovariances() {
        return covariances;
    }

    /**
     * Sets the covariance of the elements of the fundamental matrix, which is used to compute the covariance of the
     * estimated intrinsic parameters.
     * <p>
     * The rows and columns of the covariance follow the row order of the 3 x 3 internal matrix (m11, m12, m13, m21,
     * ...), with the elements as they are when the estimation starts.
     * <p>
     * Notice that the covariance returned by
     * {@link com.irurueta.ar.epipolar.refiners.FundamentalMatrixRefiner#getCovariance()} follows the column order of
     * the matrix (the order of its internal buffer: m11, m21, m31, m12, ...), so its rows and columns must be
     * reordered before being provided here.
     *
     * @param covariances a list containing one 9 x 9 covariance (which can be null if unknown), or null if not
     *                    available.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if the list does not contain exactly one element, or if that element is not a
     *                                  9 x 9 matrix.
     */
    public void setCovariances(final List<Matrix> covariances) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (covariances != null && covariances.size() != 1) {
            throw new IllegalArgumentException("covariances must contain exactly one element");
        }
        IntrinsicCovariancePropagation.checkCovariances(covariances, FUNDAMENTAL_MATRIX_COVARIANCE_SIZE);
        this.covariances = covariances;
    }

    /**
     * Gets the covariance of the intrinsic parameters obtained in the last estimation, respect to the horizontal
     * focal length, the vertical focal length, the horizontal principal point, the vertical principal point and the
     * skewness, in that order.
     * Since principal point and skewness are fixed, their rows and columns are zero. When the aspect ratio is known,
     * the vertical focal length is tied to the horizontal one.
     *
     * @return a 5 x 5 matrix, or null if no covariance of the fundamental matrix was provided, if it could not be
     * computed or if no estimation has succeeded.
     */
    public Matrix getIntrinsicParametersCovariance() {
        return intrinsicParametersCovariance;
    }

    /**
     * Returns value indicating whether required data has been provided so that
     * DIAC estimation can start.
     * If true, estimator is ready to compute the DIAC, otherwise more data
     * needs to be provided.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return fundamentalMatrix != null;
    }

    /**
     * Estimates Dual Image of Absolute Conic (DIAC).
     *
     * @return estimated DIAC.
     * @throws LockedException                                  if estimator is locked.
     * @throws NotReadyException                                if input has not yet been provided.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if an error
     *                                                          occurs during estimation, usually because
     *                                                          fundamental matrix corresponds to
     *                                                          degenerate camera movements, or because of
     *                                                          numerical instabilities.
     */
    public DualImageOfAbsoluteConic estimate() throws LockedException, NotReadyException,
            KruppaDualImageOfAbsoluteConicEstimatorException {
        final var result = new DualImageOfAbsoluteConic(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        estimate(result);
        return result;
    }

    /**
     * Estimates Dual Image of Absolute Conic (DIAC).
     *
     * @param result instance where estimated DIAC will be stored.
     * @throws LockedException                                  if estimator is locked.
     * @throws NotReadyException                                if input has not yet been provided.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if an error
     *                                                          occurs during estimation, usually because
     *                                                          fundamental matrix corresponds to
     *                                                          degenerate camera movements, or because of
     *                                                          numerical instabilities.
     */
    public void estimate(final DualImageOfAbsoluteConic result) throws LockedException, NotReadyException,
            KruppaDualImageOfAbsoluteConicEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        try {
            locked = true;
            intrinsicParametersCovariance = null;

            if (listener != null) {
                listener.onEstimateStart(this);
            }

            final var matrix = copyFundamentalMatrix();
            // elements as given, which are the ones the covariance refers to
            final var elements = matrix.toArray(false);
            if (!fundamentalMatrix.isNormalized()) {
                normalize(matrix);
            }
            estimate(matrix, result);
            intrinsicParametersCovariance = propagateCovariance(elements);

            if (listener != null) {
                listener.onEstimateEnd(this);
            }
        } finally {
            locked = false;
        }
    }

    /**
     * Estimates the DIAC from a matrix.
     *
     * @param matrix normalised 3 x 3 matrix relating both views. It does not need to have rank 2.
     * @param result instance where estimated DIAC will be stored.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if an error occurs during estimation.
     */
    private void estimate(final Matrix matrix, final DualImageOfAbsoluteConic result)
            throws KruppaDualImageOfAbsoluteConicEstimatorException {
        if (focalDistanceAspectRatioKnown) {
            estimateKnownAspectRatio(matrix, result);
        } else {
            estimateUnknownAspectRatio(matrix, result);
        }
    }

    /**
     * Copies the internal matrix of the fundamental matrix, so that the latter is not modified.
     *
     * @return a copy of the internal matrix.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if the fundamental matrix has no internal matrix.
     */
    private Matrix copyFundamentalMatrix() throws KruppaDualImageOfAbsoluteConicEstimatorException {
        try {
            return fundamentalMatrix.getInternalMatrix();
        } catch (final NotAvailableException ex) {
            throw new KruppaDualImageOfAbsoluteConicEstimatorException(ex);
        }
    }

    /**
     * Scales a matrix to have unit Frobenius norm.
     *
     * @param matrix matrix to be normalised, which is modified.
     */
    private static void normalize(final Matrix matrix) {
        matrix.multiplyByScalar(1.0 / Utils.normF(matrix));
    }

    /**
     * Computes the covariance of the intrinsic parameters from the covariance of the fundamental matrix, to first
     * order.
     *
     * @param elements elements of the fundamental matrix in row order, as given to the estimation.
     * @return a 5 x 5 matrix, or null if no covariance was provided or it cannot be computed.
     */
    private Matrix propagateCovariance(final double[] elements) {
        if (!IntrinsicCovariancePropagation.areUsable(covariances, 1)) {
            return null;
        }

        final var layout = new IntrinsicCovariancePropagation.Layout(focalDistanceAspectRatioKnown,
                focalDistanceAspectRatio, true, true);
        return IntrinsicCovariancePropagation.propagate(List.of(elements), covariances,
                this::intrinsicParameters, layout);
    }

    /**
     * Computes the intrinsic parameters obtained from the elements of a fundamental matrix.
     *
     * @param inputs a list containing the elements of a 3 x 3 matrix in row order, which are not modified.
     * @return horizontal focal length, vertical focal length, horizontal principal point, vertical principal point
     * and skewness.
     * @throws AlgebraException                                 if the matrix cannot be created.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if the DIAC cannot be estimated.
     * @throws InvalidPinholeCameraIntrinsicParametersException if the DIAC has no intrinsic parameters.
     */
    private double[] intrinsicParameters(final List<double[]> inputs) throws AlgebraException,
            KruppaDualImageOfAbsoluteConicEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        final var matrix = new Matrix(FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS,
                FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS);
        matrix.fromArray(inputs.getFirst(), false);
        normalize(matrix);

        final var diac = new DualImageOfAbsoluteConic(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        estimate(matrix, diac);

        final var intrinsic = diac.getIntrinsicParameters();
        return new double[]{
                intrinsic.getHorizontalFocalLength(), intrinsic.getVerticalFocalLength(),
                intrinsic.getHorizontalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                intrinsic.getSkewness()
        };
    }

    /**
     * Builds the coefficients of Kruppa's equations from the SVD decomposition of a fundamental matrix. Only the two
     * largest singular values and their vectors are used.
     *
     * @param matrix 3 x 3 matrix to be decomposed.
     * @param x0     horizontal principal point coordinate.
     * @param y0     vertical principal point coordinate.
     * @return coefficients of Kruppa's equations.
     * @throws AlgebraException if SVD decomposition fails.
     */
    private static KruppaCoefficients buildCoefficients(final Matrix matrix, final double x0, final double y0)
            throws AlgebraException {
        // SVD decompose fundamental matrix
        final var decomposer = new SingularValueDecomposer(matrix);
        decomposer.decompose();

        final var sigmas = decomposer.getSingularValues();
        final var u = decomposer.getU();
        final var v = decomposer.getV();

        final var sigma1 = sigmas[0];
        final var sigma2 = sigmas[1];

        // Column u1
        final var u11 = withoutRounding(u.getElementAt(0, 0), NEGLIGIBLE_ELEMENT);
        final var u21 = withoutRounding(u.getElementAt(1, 0), NEGLIGIBLE_ELEMENT);
        final var u31 = withoutRounding(u.getElementAt(2, 0), NEGLIGIBLE_ELEMENT);

        // Column u2
        final var u12 = withoutRounding(u.getElementAt(0, 1), NEGLIGIBLE_ELEMENT);
        final var u22 = withoutRounding(u.getElementAt(1, 1), NEGLIGIBLE_ELEMENT);
        final var u32 = withoutRounding(u.getElementAt(2, 1), NEGLIGIBLE_ELEMENT);

        // Column v1
        final var v11 = withoutRounding(v.getElementAt(0, 0), NEGLIGIBLE_ELEMENT);
        final var v21 = withoutRounding(v.getElementAt(1, 0), NEGLIGIBLE_ELEMENT);
        final var v31 = withoutRounding(v.getElementAt(2, 0), NEGLIGIBLE_ELEMENT);

        // Column v2
        final var v12 = withoutRounding(v.getElementAt(0, 1), NEGLIGIBLE_ELEMENT);
        final var v22 = withoutRounding(v.getElementAt(1, 1), NEGLIGIBLE_ELEMENT);
        final var v32 = withoutRounding(v.getElementAt(2, 1), NEGLIGIBLE_ELEMENT);

        // build Kruppa equations
        final var polyA = u12 * u11;
        final var polyB = u22 * u21;
        final var polyC = Math.pow(x0, 2.0) * u12 * u11 + x0 * y0 * u22 * u11 + x0 * u32 * u11
                + x0 * y0 * u12 * u21 + Math.pow(y0, 2.0) * u22 * u21 + y0 * u32 * u21
                + x0 * u12 * u31 + y0 * u22 * u31 + u32 * u31;
        final var polyD = Math.pow(sigma2, 2.0) * v12 * v12;
        final var polyE = Math.pow(sigma2, 2.0) * v22 * v22;
        final var polyF = Math.pow(sigma2 * x0, 2.0) * v12 * v12
                + Math.pow(sigma2, 2.0) * x0 * y0 * v22 * v12
                + Math.pow(sigma2, 2.0) * x0 * v32 * v12
                + Math.pow(sigma2, 2.0) * x0 * y0 * v12 * v22
                + Math.pow(sigma2 * y0, 2.0) * v22 * v22
                + Math.pow(sigma2, 2.0) * y0 * v32 * v22
                + Math.pow(sigma2, 2.0) * x0 * v12 * v32
                + Math.pow(sigma2, 2.0) * y0 * v22 * v32
                + Math.pow(sigma2, 2.0) * v32 * v32;
        final var polyG = u11 * u11;
        final var polyH = u21 * u21;
        final var polyI = Math.pow(x0, 2.0) * u11 * u11 + x0 * y0 * u21 * u11 + x0 * u31 * u11
                + x0 * y0 * u11 * u21 + Math.pow(y0, 2.0) * u21 * u21 + y0 * u31 * u21
                + x0 * u11 * u31 + y0 * u21 * u31 + u31 * u31;
        final var polyJ = sigma1 * sigma2 * v12 * v11;
        final var polyK = sigma1 * sigma2 * v22 * v21;
        final var polyL = sigma1 * sigma2 * Math.pow(x0, 2.0) * v12 * v11
                + sigma1 * sigma2 * x0 * y0 * v22 * v11 + sigma1 * sigma2 * x0 * v32 * v11
                + sigma1 * sigma2 * x0 * y0 * v12 * v21
                + sigma1 * sigma2 * Math.pow(y0, 2.0) * v22 * v21
                + sigma1 * sigma2 * y0 * v32 * v21 + sigma1 * sigma2 * x0 * v12 * v31
                + sigma1 * sigma2 * y0 * v22 * v31 + sigma1 * sigma2 * v32 * v31;
        final var polyM = Math.pow(sigma1, 2.0) * v11 * v11;
        final var polyN = Math.pow(sigma1, 2.0) * v21 * v21;
        final var polyO = Math.pow(sigma1 * x0, 2.0) * v11 * v11
                + Math.pow(sigma1, 2.0) * x0 * y0 * v21 * v11
                + Math.pow(sigma1, 2.0) * x0 * v31 * v11
                + Math.pow(sigma1, 2.0) * x0 * y0 * v11 * v21
                + Math.pow(sigma1 * y0, 2.0) * v21 * v21
                + Math.pow(sigma1, 2.0) * y0 * v31 * v21
                + Math.pow(sigma1, 2.0) * x0 * v11 * v31
                + Math.pow(sigma1, 2.0) * y0 * v21 * v31
                + Math.pow(sigma1, 2.0) * v31 * v31;
        final var polyP = u12 * u12;
        final var polyQ = u22 * u22;
        final var polyR = Math.pow(x0, 2.0) * u12 * u12 + x0 * y0 * u22 * u12 + x0 * u32 * u12
                + x0 * y0 * u12 * u22 + Math.pow(y0, 2.0) * u22 * u22 + y0 * u32 * u22
                + x0 * u12 * u32 + y0 * u22 * u32 + u32 * u32;

        return new KruppaCoefficients(polyA, polyB, polyC, polyD, polyE, polyF, polyG, polyH, polyI, polyJ, polyK,
                polyL, polyM, polyN, polyO, polyP, polyQ, polyR);
    }

    /**
     * Replaces an element that is only a rounding error by zero. Otherwise equations that vanish for cameras aligned
     * with the axes would seem to have solutions.
     *
     * @param element   element of a matrix or singular vector.
     * @param tolerance largest absolute value considered to be a rounding error.
     * @return the element, or zero if it is negligible.
     */
    private static double withoutRounding(final double element, final double tolerance) {
        return Math.abs(element) > tolerance ? element : 0.0;
    }

    /**
     * Picks the first pair of focal lengths that produces a valid (positive definite) DIAC and stores it into result.
     *
     * @param candidates squared horizontal and vertical focal lengths of each solution, the preferred ones first.
     * @param result     instance where estimated DIAC will be stored.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if no valid DIAC could be found.
     */
    private void selectDiac(final List<double[]> candidates, final DualImageOfAbsoluteConic result)
            throws KruppaDualImageOfAbsoluteConicEstimatorException {
        // pick the best x, y values that produce a positive definite DIAC matrix
        final var diac = new DualImageOfAbsoluteConic(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        var valid = false;
        for (final var candidate : candidates) {
            final var x = candidate[0];
            final var y = candidate[1];

            // build DIAC matrix and check if it is positive definite
            if (x >= 0.0 && y >= 0.0) {
                final var horizontalFocalLength = Math.sqrt(x);
                final var verticalFocalLength = Math.sqrt(y);
                valid = buildDiac(horizontalFocalLength, verticalFocalLength, diac);
            }

            if (valid) {
                break;
            }
        }

        if (!valid) {
            // no valid DIAC could be found
            throw new KruppaDualImageOfAbsoluteConicEstimatorException();
        }

        // copy to result
        result.setParameters(diac.getA(), diac.getB(), diac.getC(), diac.getD(), diac.getE(), diac.getF());
    }

    /**
     * Builds a DIAC from estimated focal length components and current
     * principal point assuming zero skewness.
     *
     * @param horizontalFocalLength estimated horizontal focal length component.
     * @param verticalFocalLength   estimated vertical focal length component.
     * @param result                instance where estimated DIAC will be stored.
     * @return true if estimated DIAC is valid, false otherwise.
     */
    private boolean buildDiac(final double horizontalFocalLength, final double verticalFocalLength,
                              final DualImageOfAbsoluteConic result) {

        try {
            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    principalPointX, principalPointY, 0.0);
            result.setFromPinholeCameraIntrinsicParameters(intrinsic);

            final var m = result.asMatrix();
            final var decomposer = new CholeskyDecomposer(m);
            decomposer.decompose();
            return decomposer.isSPD();
        } catch (final AlgebraException e) {
            // there are numerical instabilities
            return false;
        }
    }

    /**
     * Estimates the DIAC assuming unknown aspect ratio.
     *
     * @param matrix 3 x 3 matrix to be decomposed.
     * @param result instance where estimated DIAC will be stored.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if an error
     *                                                          occurs during estimation, usually because
     *                                                          fundamental matrix corresponds to
     *                                                          degenerate camera movements, or because of
     *                                                          numerical instabilities.
     */
    private void estimateUnknownAspectRatio(final Matrix matrix, final DualImageOfAbsoluteConic result)
            throws KruppaDualImageOfAbsoluteConicEstimatorException {
        try {
            final var candidates = unknownAspectRatioSolutions(
                    buildCoefficients(centerAtPrincipalPoint(matrix), 0.0, 0.0));

            // several solutions can satisfy the equations equally well. The one with the squarest pixels is preferred
            candidates.sort(Comparator.comparingDouble(candidate -> Math.abs(Math.log(candidate[1] / candidate[0]))));
            selectDiac(candidates, result);

        } catch (final KruppaDualImageOfAbsoluteConicEstimatorException ex) {
            throw ex;
        } catch (final Exception ex) {
            throw new KruppaDualImageOfAbsoluteConicEstimatorException(ex);
        }
    }

    /**
     * Obtains the matrix that relates both views when the origin of the coordinates of their images is the principal
     * point. Rounding errors are smaller with it, which allows detecting the cameras whose focal lengths are not
     * determined.
     *
     * @param matrix 3 x 3 matrix relating both views, which is not modified.
     * @return a new matrix of unit norm.
     * @throws AlgebraException never happens.
     */
    private Matrix centerAtPrincipalPoint(final Matrix matrix) throws AlgebraException {
        final var translation = Matrix.identity(matrix.getRows(), matrix.getColumns());
        translation.setElementAt(0, 2, principalPointX);
        translation.setElementAt(1, 2, principalPointY);

        final var result = translation.transposeAndReturnNew().multiplyAndReturnNew(matrix)
                .multiplyAndReturnNew(translation);
        normalize(result);
        final var elements = result.getBuffer();
        for (var i = 0; i < elements.length; i++) {
            elements[i] = withoutRounding(elements[i], NEGLIGIBLE_MATRIX_ELEMENT);
        }
        return result;
    }

    /**
     * Solves Kruppa's equations when aspect ratio is unknown.
     * The equations state that three quotients of linear functions of the squared focal lengths are equal. For the
     * common value t of the quotients they become three linear equations on (x, y, 1), where x and y are the squared
     * focal lengths. Those have a solution when the determinant of their matrix, which is a polynomial of degree 3 on
     * t, is zero.
     *
     * @param c coefficients of Kruppa's equations.
     * @return squared horizontal and vertical focal lengths of each solution where both are positive, 3 at most.
     * @throws AlgebraException   if there are numerical instabilities.
     * @throws NumericalException if there are numerical instabilities.
     */
    private static List<double[]> unknownAspectRatioSolutions(final KruppaCoefficients c) throws AlgebraException,
            NumericalException {
        // the matrix is constant + t * linear
        final var constant = new double[][]{
                {c.polyP, c.polyQ, c.polyR}, {c.polyA, c.polyB, c.polyC}, {c.polyG, c.polyH, c.polyI}};
        final var linear = new double[][]{
                {-c.polyM, -c.polyN, -c.polyO}, {c.polyJ, c.polyK, c.polyL}, {-c.polyD, -c.polyE, -c.polyF}};
        final var scales = normalizeColumns(constant, linear);

        final var result = new ArrayList<double[]>();
        for (var row = 0; row < constant.length; row++) {
            if (Utils.normF(constant[row]) + Utils.normF(linear[row]) < NEGLIGIBLE_ROW) {
                // the remaining equations have infinitely many solutions
                return result;
            }
        }

        // the first and last quotients only have squares, so t is at most the largest quotient of their coefficients
        final var last = constant.length - 1;
        final var maxT = Math.min(maxQuotient(constant[0], linear[0]), maxQuotient(constant[last], linear[last]));
        for (final var t : realRoots(determinant(constant, linear), maxT)) {
            final var solution = nullVector(constant, linear, t);
            final var x = solution[0] / solution[2] * scales[2] / scales[0];
            final var y = solution[1] / solution[2] * scales[2] / scales[1];
            // comparisons are false when the solution is not determined, and infinite values give no valid DIAC
            if (x > 0.0 && y > 0.0) {
                result.add(new double[]{x, y});
            }
        }
        return result;
    }

    /**
     * Divides each column of two matrices by the largest absolute value that it has in any of them, because the sizes
     * of the columns are very different when focal lengths are large.
     *
     * @param first  rows of the first matrix, which is modified.
     * @param second rows of the second matrix, which is modified.
     * @return the value by which each column has been divided.
     */
    private static double[] normalizeColumns(final double[][] first, final double[][] second) {
        final var result = new double[first.length];
        for (var column = 0; column < result.length; column++) {
            for (var row = 0; row < result.length; row++) {
                result[column] = Math.max(result[column],
                        Math.max(Math.abs(first[row][column]), Math.abs(second[row][column])));
            }
            for (var row = 0; row < result.length; row++) {
                first[row][column] /= result[column];
                second[row][column] /= result[column];
            }
        }
        return result;
    }

    /**
     * Computes the determinant of constant + t * linear.
     *
     * @param constant rows of the constant 3 x 3 matrix.
     * @param linear   rows of the 3 x 3 matrix multiplied by t.
     * @return parameters of the polynomial of degree 3 on t.
     * @throws AlgebraException never happens.
     */
    private static double[] determinant(final double[][] constant, final double[][] linear) throws AlgebraException {
        final var result = new double[1 + constant.length];
        final var sizes = new double[result.length];
        // each row is taken from one of the matrices
        for (var choice = 0; choice < 1 << constant.length; choice++) {
            final var rows = new double[constant.length][];
            for (var row = 0; row < rows.length; row++) {
                rows[row] = (choice >> row & 1) == 0 ? constant[row] : linear[row];
            }
            final var degree = Integer.bitCount(choice);
            result[degree] += ArrayUtils.dotProduct(rows[0], Utils.crossProduct(rows[1], rows[2]));
            sizes[degree] += Utils.normF(rows[0]) * Utils.normF(rows[1]) * Utils.normF(rows[2]);
        }
        for (var degree = 0; degree < result.length; degree++) {
            result[degree] = withoutRounding(result[degree], NEGLIGIBLE_PARAMETER_RATIO * sizes[degree]);
        }
        return result;
    }

    /**
     * Obtains the largest quotient between the absolute values of the elements of two arrays.
     *
     * @param numerators   numerators. Null ones are ignored.
     * @param denominators denominators.
     * @return the largest quotient, which is infinite if a denominator is zero and its numerator is not.
     */
    private static double maxQuotient(final double[] numerators, final double[] denominators) {
        return IntStream.range(0, numerators.length)
                .filter(i -> numerators[i] != 0.0)
                .mapToDouble(i -> Math.abs(numerators[i] / denominators[i]))
                .max().orElse(0.0);
    }

    /**
     * Obtains the real roots of a polynomial.
     *
     * @param parameters parameters of the polynomial, starting by the constant one. The last ones can be zero.
     * @param maxRoot    maximum absolute value of the roots of interest. Much larger ones might not be returned.
     * @return real roots, or none if all of them are zero.
     * @throws NumericalException if there are numerical instabilities.
     */
    private static double[] realRoots(final double[] parameters, final double maxRoot) throws NumericalException {
        var degree = parameters.length - 1;
        while (degree > 0 && (parameters[degree] == 0.0 || Math.abs(parameters[degree]) * maxRoot
                < NEGLIGIBLE_TERM_RATIO * Math.abs(parameters[degree - 1]))) {
            // the last parameter only adds a root that is too large, and makes the others inaccurate
            degree--;
        }

        // solve for t divided by a scale, so that the last parameter is one and none of the others is larger
        var scale = 0.0;
        for (var i = 0; i < degree; i++) {
            scale = Math.max(scale, Math.pow(Math.abs(parameters[i] / parameters[degree]), 1.0 / (degree - i)));
        }
        if (scale == 0.0) {
            // there are no roots, or all of them are zero, which no camera has
            return new double[0];
        }
        final var scaled = new double[degree + 1];
        for (var i = 0; i <= degree; i++) {
            scaled[i] = parameters[i] / parameters[degree] / Math.pow(scale, (double) degree - i);
        }

        final var polynomial = new Polynomial(scaled);
        final var result = Arrays.stream(polynomial.getRoots())
                .filter(root -> Math.abs(root.getImaginary()) <= MAX_IMAGINARY_RATIO * root.getModulus())
                .mapToDouble(root -> refineRoot(polynomial, root.getReal()))
                .toArray();
        ArrayUtils.multiplyByScalar(result, scale, result);
        return result;
    }

    /**
     * Refines a root of a polynomial with Newton's method.
     *
     * @param polynomial polynomial.
     * @param root       approximate root.
     * @return refined root.
     */
    private static double refineRoot(final Polynomial polynomial, final double root) {
        var result = root;
        for (var i = 0; i < ROOT_REFINEMENTS; i++) {
            final var next = result - polynomial.evaluate(result) / polynomial.evaluateDerivative(result);
            if (!(Math.abs(polynomial.evaluate(next)) < Math.abs(polynomial.evaluate(result)))) {
                break;
            }
            result = next;
        }
        return result;
    }

    /**
     * Obtains the vector orthogonal to the rows of constant + t * linear, which is singular.
     *
     * @param constant rows of the constant 3 x 3 matrix.
     * @param linear   rows of the 3 x 3 matrix multiplied by t.
     * @param t        value that makes the matrix singular.
     * @return a vector orthogonal to the rows, up to scale, or zero if there are infinitely many of them. This happens
     * for example when the cameras only differ in a translation or when their optical axes are coplanar.
     * @throws AlgebraException never happens.
     */
    private static double[] nullVector(final double[][] constant, final double[][] linear, final double t)
            throws AlgebraException {
        // divide each row by the size of its terms, so that rows whose terms cancel are negligible
        final var rows = new double[constant.length][];
        for (var row = 0; row < rows.length; row++) {
            final var scaled = ArrayUtils.multiplyByScalarAndReturnNew(linear[row], t);
            final var size = Utils.normF(constant[row]) + Utils.normF(scaled);
            rows[row] = ArrayUtils.sumAndReturnNew(constant[row], scaled);
            ArrayUtils.multiplyByScalar(rows[row], 1.0 / size, rows[row]);
        }

        // use the pair of rows that best determines the vector
        var result = new double[rows.length];
        var norm = VANISHING_EQUATION_RATIO;
        for (var row = 0; row < rows.length; row++) {
            final var candidate = Utils.crossProduct(rows[row], rows[(row + 1) % rows.length]);
            final var candidateNorm = Utils.normF(candidate);
            if (candidateNorm > norm) {
                result = candidate;
                norm = candidateNorm;
            }
        }
        return result;
    }

    /**
     * Estimates the DIAC assuming known aspect ratio.
     *
     * @param matrix 3 x 3 matrix to be decomposed.
     * @param result instance where estimated DIAC will be stored.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if an error
     *                                                          occurs during estimation, usually because
     *                                                          fundamental matrix corresponds to
     *                                                          degenerate camera movements, or because of
     *                                                          numerical instabilities.
     */
    private void estimateKnownAspectRatio(final Matrix matrix, final DualImageOfAbsoluteConic result)
            throws KruppaDualImageOfAbsoluteConicEstimatorException {
        try {
            final var c = buildCoefficients(matrix, principalPointX, principalPointY);

            // try to solve any of Kruppa's equations
            final var equations = buildKnownAspectRatioEquations(c);
            final var roots = knownAspectRatioRoots(equations, c);
            sortByConsistency(roots, equations);

            // roots contain possible x values. We use only their real part
            final var r = focalDistanceAspectRatio;
            final var r2 = r * r;
            selectDiac(Arrays.stream(roots).map(root -> new double[]{root.getReal(), r2 * root.getReal()}).toList(),
                    result);

        } catch (final KruppaDualImageOfAbsoluteConicEstimatorException ex) {
            throw ex;
        } catch (final Exception ex) {
            throw new KruppaDualImageOfAbsoluteConicEstimatorException(ex);
        }
    }

    /**
     * Builds the three Kruppa's equations when aspect ratio is known.
     *
     * @param c coefficients of Kruppa's equations.
     * @return polynomials of degree 2 on the squared horizontal focal length.
     */
    private Polynomial[] buildKnownAspectRatioEquations(final KruppaCoefficients c) {
        return new Polynomial[]{
                buildPolynomial3(c.polyA, c.polyB, c.polyC, c.polyD, c.polyE, c.polyF, c.polyG, c.polyH, c.polyI,
                        c.polyJ, c.polyK, c.polyL),
                buildPolynomial4(c.polyD, c.polyE, c.polyF, c.polyG, c.polyH, c.polyI, c.polyM, c.polyN, c.polyO,
                        c.polyP, c.polyQ, c.polyR),
                buildPolynomial5(c.polyA, c.polyB, c.polyC, c.polyJ, c.polyK, c.polyL, c.polyM, c.polyN, c.polyO,
                        c.polyP, c.polyQ, c.polyR)
        };
    }

    /**
     * Sorts the roots of one of Kruppa's equations so that the ones that best satisfy all the equations go first.
     * Each equation is quadratic and has up to two valid roots, but only the actual squared focal length satisfies all
     * of them.
     * This method is only used when aspect ratio is known.
     *
     * @param roots     roots to be sorted in place. Only their real part is used.
     * @param equations Kruppa's equations.
     */
    private static void sortByConsistency(final Complex[] roots, final Polynomial[] equations) {
        Arrays.sort(roots, Comparator.comparingDouble(root -> Arrays.stream(equations)
                .mapToDouble(equation -> relativeResidual(equation, root.getReal())).sum()));
    }

    /**
     * Evaluates a polynomial relative to the size of its terms, so that the result does not depend on the scale of its
     * parameters.
     *
     * @param polynomial polynomial to be evaluated.
     * @param x          value where the polynomial is evaluated.
     * @return a value between 0.0, when x is a root, and 1.0, when no term cancels another.
     */
    private static double relativeResidual(final Polynomial polynomial, final double x) {
        var sum = 0.0;
        var size = 0.0;
        var power = 1.0;
        for (final var parameter : polynomial.getPolyParams()) {
            final var term = parameter * power;
            sum += term;
            size += Math.abs(term);
            power *= x;
        }
        return size > 0.0 ? Math.abs(sum) / size : 0.0;
    }

    /**
     * Another of Kruppa's equations expressed as a polynomial of degree 2 to
     * solve x value, which is the squared value of horizontal focal length.
     * This method is only used when aspect ratio is known.
     *
     * @param a internal value from Kruppa's equations.
     * @param b internal value from Kruppa's equations.
     * @param c internal value from Kruppa's equations.
     * @param d internal value from Kruppa's equations.
     * @param e internal value from Kruppa's equations.
     * @param f internal value from Kruppa's equations.
     * @param g internal value from Kruppa's equations.
     * @param h internal value from Kruppa's equations.
     * @param i internal value from Kruppa's equations.
     * @param j internal value from Kruppa's equations.
     * @param k internal value from Kruppa's equations.
     * @param l internal value from Kruppa's equations.
     * @return a polynomial.
     */
    // the parameters are the coefficients of the published formula
    @SuppressWarnings("checkstyle:ParameterNumber")
    private Polynomial buildPolynomial3(
            final double a, final double b, final double c, final double d,
            final double e, final double f, final double g, final double h,
            final double i, final double j, final double k, final double l) {

        // x^2*((-A*D - G*J) + r^4*(-B*E - H*K) + r^2*(-A*E - B*D - G*K - H*J)) +
        // x*((-A*F - D*C - G*L - J*I) + r^2*(-B*F - E*C - H*L - K*I)) +
        // (- F*C - L*I) = 0
        final var r = focalDistanceAspectRatio;
        final var r2 = r * r;
        final var r4 = r2 * r2;
        return new Polynomial(-f * c - l * i,
                -a * f - d * c - g * l - j * i + r2 * (-b * f - e * c - h * l - k * i),
                -a * d - g * j + r4 * (-b * e - h * k) + r2 * (-a * e - b * d - g * k - h * j));
    }

    /**
     * Another of Kruppa's equations expressed as a polynomial of degree 2 to
     * solve x value, which is the squared value of horizontal focal length.
     * This method is only used when aspect ratio is known.
     *
     * @param d internal value from Kruppa's equations.
     * @param e internal value from Kruppa's equations.
     * @param f internal value from Kruppa's equations.
     * @param g internal value from Kruppa's equations.
     * @param h internal value from Kruppa's equations.
     * @param i internal value from Kruppa's equations.
     * @param m internal value from Kruppa's equations.
     * @param n internal value from Kruppa's equations.
     * @param o internal value from Kruppa's equations.
     * @param p internal value from Kruppa's equations.
     * @param q internal value from Kruppa's equations.
     * @param r internal value from Kruppa's equations.
     * @return a polynomial.
     */
    // the parameters are the coefficients of the published formula
    @SuppressWarnings("checkstyle:ParameterNumber")
    private Polynomial buildPolynomial4(
            final double d, final double e, final double f, final double g,
            final double h, final double i, final double m, final double n,
            final double o, final double p, final double q, final double r) {

        // x^2*((G*M - P*D) + r^4*(H*N - Q*E) + r^2*(G*N + H*M - P*E - Q*D)) +
        // x*((G*O + M*I - P*F - D*R) + r^2*(H*O + N*I - Q*F - E*R)) +
        // (O*I - F*R) = 0
        final var r1 = focalDistanceAspectRatio;
        final var r2 = r1 * r1;
        final var r4 = r2 * r2;
        return new Polynomial(o * i - f * r,
                g * o + m * i - p * f - d * r + r2 * (h * o + n * i - q * f - e * r),
                g * m - p * d + r4 * (h * n - q * e) + r2 * (g * n + h * m - p * e - q * d));
    }

    /**
     * Another of Kruppa's equations expressed as a polynomial of degree 2 to
     * solve x value, which is the squared value of horizontal focal length.
     * This method is only used when aspect ratio is known.
     *
     * @param a internal value from Kruppa's equations.
     * @param b internal value from Kruppa's equations.
     * @param c internal value from Kruppa's equations.
     * @param j internal value from Kruppa's equations.
     * @param k internal value from Kruppa's equations.
     * @param l internal value from Kruppa's equations.
     * @param m internal value from Kruppa's equations.
     * @param n internal value from Kruppa's equations.
     * @param o internal value from Kruppa's equations.
     * @param p internal value from Kruppa's equations.
     * @param q internal value from Kruppa's equations.
     * @param r internal value from Kruppa's equations.
     * @return a polynomial.
     */
    // the parameters are the coefficients of the published formula
    @SuppressWarnings("checkstyle:ParameterNumber")
    private Polynomial buildPolynomial5(
            final double a, final double b, final double c, final double j,
            final double k, final double l, final double m, final double n,
            final double o, final double p, final double q, final double r) {

        // x^2*((P*J + A*M) + r^4*(Q*K + B*N) + r^2*(P*K + Q*J + A*N + B*M)) +
        // x*((P*L + J*R + A*O + M*C) + r^2*(Q*L + K*R + B*O + N*C)) +
        // (L*R + O*C) = 0
        final var r1 = focalDistanceAspectRatio;
        final var r2 = r1 * r1;
        final var r4 = r2 * r2;
        return new Polynomial(l * r + o * c,
                p * l + j * r + a * o + m * c + r2 * (q * l + k * r + b * o + n * c),
                p * j + a * m + r4 * (q * k + b * n) + r2 * (p * k + q * j + a * n + b * m));
    }

    /**
     * Solves the first of Kruppa's equations that does not vanish, when aspect ratio is known.
     *
     * @param equations    Kruppa's equations.
     * @param coefficients coefficients of Kruppa's equations.
     * @return roots of the equation.
     * @throws NumericalException                               if there are numerical instabilities.
     * @throws KruppaDualImageOfAbsoluteConicEstimatorException if all the equations vanish, because any focal length
     *                                                          satisfies them. This happens when the cameras only
     *                                                          differ in a translation.
     */
    private Complex[] knownAspectRatioRoots(final Polynomial[] equations, final KruppaCoefficients coefficients)
            throws NumericalException, KruppaDualImageOfAbsoluteConicEstimatorException {
        // the terms of the second equation containing P, Q or R are subtracted, and the ones of the others are added
        final var sizes = buildKnownAspectRatioEquations(coefficients.magnitudes(1.0));
        sizes[1] = buildKnownAspectRatioEquations(coefficients.magnitudes(-1.0))[1];

        for (var i = 0; i < equations.length; i++) {
            if (!isVanishing(equations[i], sizes[i])) {
                return quadraticRoots(equations[i]);
            }
        }
        throw new KruppaDualImageOfAbsoluteConicEstimatorException();
    }

    /**
     * Indicates whether an equation vanishes, except for rounding errors, because the terms of each one of its
     * parameters cancel.
     *
     * @param equation equation to be checked.
     * @param size     the same equation, with the terms of its parameters replaced by their absolute values.
     * @return true if the equation vanishes, false otherwise.
     */
    private static boolean isVanishing(final Polynomial equation, final Polynomial size) {
        final var parameters = equation.getPolyParams();
        final var sizes = size.getPolyParams();
        return IntStream.range(0, parameters.length)
                .allMatch(i -> Math.abs(parameters[i]) <= VANISHING_EQUATION_RATIO * Math.abs(sizes[i]));
    }

    /**
     * Obtains the roots of one of Kruppa's equations when aspect ratio is known.
     * The parameters of the equation decrease with the powers of the squared focal length, and soon become smaller than
     * the absolute tolerance that {@link Polynomial} uses to find its degree. For that reason, the equation is solved
     * for x divided by a scale that makes its last parameter one and none of the others larger.
     *
     * @param polynomial polynomial of degree 2.
     * @return roots of the polynomial.
     * @throws NumericalException if there are numerical instabilities.
     */
    private static Complex[] quadraticRoots(final Polynomial polynomial) throws NumericalException {
        final var parameters = polynomial.getPolyParams();
        final var constant = parameters[0] / parameters[2];
        final var linear = parameters[1] / parameters[2];
        final var scale = Math.max(Math.abs(linear), Math.sqrt(Math.abs(constant)));

        final var roots = new Polynomial(constant / (scale * scale), linear / scale, 1.0).getRoots();
        for (final var root : roots) {
            root.multiplyByScalar(scale);
        }
        return roots;
    }

    /**
     * Coefficients of Kruppa's equations.
     *
     * @param polyA coefficient A.
     * @param polyB coefficient B.
     * @param polyC coefficient C.
     * @param polyD coefficient D.
     * @param polyE coefficient E.
     * @param polyF coefficient F.
     * @param polyG coefficient G.
     * @param polyH coefficient H.
     * @param polyI coefficient I.
     * @param polyJ coefficient J.
     * @param polyK coefficient K.
     * @param polyL coefficient L.
     * @param polyM coefficient M.
     * @param polyN coefficient N.
     * @param polyO coefficient O.
     * @param polyP coefficient P.
     * @param polyQ coefficient Q.
     * @param polyR coefficient R.
     */
    private record KruppaCoefficients(double polyA, double polyB, double polyC, double polyD, double polyE,
                                      double polyF, double polyG, double polyH, double polyI, double polyJ,
                                      double polyK, double polyL, double polyM, double polyN, double polyO,
                                      double polyP, double polyQ, double polyR) {

        /**
         * Obtains the absolute values of the coefficients.
         *
         * @param sign sign of the returned coefficients P, Q and R.
         * @return coefficients without the sign of the original ones.
         */
        private KruppaCoefficients magnitudes(final double sign) {
            return new KruppaCoefficients(Math.abs(polyA), Math.abs(polyB), Math.abs(polyC), Math.abs(polyD),
                    Math.abs(polyE), Math.abs(polyF), Math.abs(polyG), Math.abs(polyH), Math.abs(polyI),
                    Math.abs(polyJ), Math.abs(polyK), Math.abs(polyL), Math.abs(polyM), Math.abs(polyN),
                    Math.abs(polyO), sign * Math.abs(polyP), sign * Math.abs(polyQ), sign * Math.abs(polyR));
        }
    }
}
