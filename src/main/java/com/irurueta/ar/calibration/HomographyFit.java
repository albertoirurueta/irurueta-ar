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
package com.irurueta.ar.calibration;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.Transformation2D;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

/**
 * Least squares fit of a homography to point correspondences, minimizing the distances between the transformed ideal
 * points and the markers.
 * The fit is made with Gauss-Newton on the 8 parameters of the homography, whose last element is kept equal to 1. A
 * fixed number of iterations is done, without any stopping criterion depending on the data, so that the result is a
 * smooth function of the points and can be differentiated numerically.
 */
final class HomographyFit {

    /**
     * Number of rows and columns of the matrix of a homography.
     */
    private static final int SIZE = 3;

    /**
     * Number of elements of the matrix of a homography.
     */
    private static final int ELEMENTS = SIZE * SIZE;

    /**
     * Number of parameters being fitted: all the elements but the last one, in row order.
     */
    private static final int PARAMETERS = ELEMENTS - 1;

    /**
     * Minimum number of correspondences required to determine a homography.
     */
    private static final int MIN_POINTS = 4;

    /**
     * Minimum reciprocal condition number of the normal equations, once scaled to have a unit diagonal. Below this
     * value the points do not determine the homography.
     */
    private static final double MIN_RECIPROCAL_CONDITION = 1e-13;

    /**
     * Position of the horizontal coordinate of the marker within the coordinates of a correspondence.
     */
    private static final int MARKER_X = 2;

    /**
     * Position of the vertical coordinate of the marker within the coordinates of a correspondence.
     */
    private static final int MARKER_Y = 3;

    /**
     * Factor to average the two elements on both sides of a diagonal.
     */
    private static final double HALF = 0.5;

    /**
     * Fitted homography, whose matrix has its last element equal to 1.
     */
    private final ProjectiveTransformation2D homography;

    /**
     * Inverse of J'J expanded to the 9 elements of the homography.
     */
    private final Matrix unscaledCovariance;

    /**
     * Sum of squared residuals of the fitted homography.
     */
    private final double sumOfSquares;

    /**
     * Number of residuals minus number of parameters.
     */
    private final int degreesOfFreedom;

    /**
     * Constructor.
     *
     * @param homography         fitted homography.
     * @param unscaledCovariance inverse of J'J expanded to the 9 elements of the homography.
     * @param sumOfSquares       sum of squared residuals.
     * @param degreesOfFreedom   number of residuals minus number of parameters.
     */
    private HomographyFit(final ProjectiveTransformation2D homography, final Matrix unscaledCovariance,
                          final double sumOfSquares, final int degreesOfFreedom) {
        this.homography = homography;
        this.unscaledCovariance = unscaledCovariance;
        this.sumOfSquares = sumOfSquares;
        this.degreesOfFreedom = degreesOfFreedom;
    }

    /**
     * Fits the homography transforming ideal points into markers.
     *
     * @param initial     initial guess of the homography.
     * @param idealPoints points before being transformed.
     * @param markers     observed points, in the same order as the ideal ones.
     * @param used        indices of the correspondences to be used, or {@code null} to use all of them. Correspondences
     *                    having a point which is not finite are never used.
     * @param iterations  number of Gauss-Newton iterations to be done.
     * @return the fit, or {@code null} if fewer than 4 correspondences are used, the last element of the initial
     * homography is zero, the used points do not determine the homography or the result is not finite.
     * @throws IllegalArgumentException if both lists of points do not have the same size.
     */
    static HomographyFit fit(final Transformation2D initial, final List<Point2D> idealPoints,
                             final List<Point2D> markers, final BitSet used, final int iterations) {
        if (idealPoints.size() != markers.size()) {
            throw new IllegalArgumentException("idealPoints and markers must have the same size");
        }

        final var points = usedCorrespondences(idealPoints, markers, used);
        if (points.size() < MIN_POINTS) {
            return null;
        }

        final var initialMatrix = initial.asMatrix();
        final var last = initialMatrix.getElementAt(SIZE - 1, SIZE - 1);
        final var h = new double[PARAMETERS];
        for (var i = 0; i < PARAMETERS; i++) {
            h[i] = initialMatrix.getElementAt(i / SIZE, i % SIZE) / last;
        }

        try {
            for (var iteration = 0; iteration < iterations; iteration++) {
                final var equations = NormalEquations.of(h, points);
                final var inverse = equations == null ? null : equations.invert();
                if (inverse == null) {
                    return null;
                }

                for (var i = 0; i < PARAMETERS; i++) {
                    for (var j = 0; j < PARAMETERS; j++) {
                        h[i] -= inverse.getElementAt(i, j) * equations.gradient[j];
                    }
                }
            }

            // covariance and residuals at the final parameters
            final var equations = NormalEquations.of(h, points);
            final var inverse = equations == null ? null : equations.invert();
            if (inverse == null) {
                return null;
            }

            final var matrix = new Matrix(SIZE, SIZE);
            for (var i = 0; i < PARAMETERS; i++) {
                matrix.setElementAt(i / SIZE, i % SIZE, h[i]);
            }
            matrix.setElementAt(SIZE - 1, SIZE - 1, 1.0);

            final var covariance = new Matrix(ELEMENTS, ELEMENTS);
            covariance.setSubmatrix(0, 0, PARAMETERS - 1, PARAMETERS - 1, inverse);

            // the matrix is set afterwards because the constructor taking a matrix normalizes it
            final var homography = new ProjectiveTransformation2D();
            homography.setT(matrix);

            return new HomographyFit(homography, covariance, equations.sumOfSquares,
                    2 * points.size() - PARAMETERS);
        } catch (final AlgebraException e) {
            return null;
        }
    }

    /**
     * Gets the fitted homography. The last element of its matrix is equal to 1, which is the scale the covariance
     * refers to.
     *
     * @return fitted homography.
     */
    ProjectiveTransformation2D getHomography() {
        return homography;
    }

    /**
     * Gets the covariance of the elements of the homography, in row order, for a unit variance of the noise of each
     * coordinate of the markers. This is the inverse of J'J, with zeros in the row and column of the last element.
     *
     * @return a 9 x 9 matrix.
     */
    Matrix getUnscaledCovariance() {
        return unscaledCovariance;
    }

    /**
     * Gets the sum of squared distances between the transformed ideal points and the used markers.
     *
     * @return sum of squared residuals.
     */
    double getSumOfSquares() {
        return sumOfSquares;
    }

    /**
     * Gets the number of residuals minus the number of parameters of the fit.
     *
     * @return degrees of freedom, which are zero when only 4 correspondences are used.
     */
    int getDegreesOfFreedom() {
        return degreesOfFreedom;
    }

    /**
     * Gets the coordinates of the correspondences taking part in the fit.
     *
     * @param idealPoints points before being transformed.
     * @param markers     observed points.
     * @param used        indices of the correspondences to be used, or {@code null} to use all of them.
     * @return a list containing the ideal x, ideal y, marker x and marker y of each used correspondence.
     */
    private static List<double[]> usedCorrespondences(final List<Point2D> idealPoints, final List<Point2D> markers,
                                                      final BitSet used) {
        final var result = new ArrayList<double[]>();
        for (var i = 0; i < idealPoints.size(); i++) {
            if (used == null || used.get(i)) {
                final var ideal = idealPoints.get(i);
                final var marker = markers.get(i);
                final var coordinates = new double[]{
                        ideal.getInhomX(), ideal.getInhomY(), marker.getInhomX(), marker.getInhomY()};
                if (isFinite(coordinates)) {
                    result.add(coordinates);
                }
            }
        }
        return result;
    }

    /**
     * Indicates whether all the values are finite.
     *
     * @param values values to be checked.
     * @return true if none of them is infinite or NaN.
     */
    private static boolean isFinite(final double[] values) {
        for (final var value : values) {
            if (!Double.isFinite(value)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Normal equations of the least squares problem linearized at some parameters.
     *
     * @param hessian      approximation J'J of half the hessian of the sum of squares.
     * @param gradient     J'r, half the gradient of the sum of squares.
     * @param sumOfSquares sum of squared residuals.
     */
    private record NormalEquations(double[][] hessian, double[] gradient, double sumOfSquares) {

        /**
         * Builds the normal equations.
         *
         * @param h      parameters of the homography.
         * @param points coordinates of the used correspondences.
         * @return the normal equations, or {@code null} if they are not finite.
         */
        private static NormalEquations of(final double[] h, final List<double[]> points) {
            final var hessian = new double[PARAMETERS][PARAMETERS];
            final var gradient = new double[PARAMETERS];
            var sumOfSquares = 0.0;
            for (final var point : points) {
                final var x = point[0];
                final var y = point[1];
                final var w = h[2 * SIZE] * x + h[2 * SIZE + 1] * y + 1.0;
                final var u = (h[0] * x + h[1] * y + h[2]) / w;
                final var v = (h[SIZE] * x + h[SIZE + 1] * y + h[SIZE + 2]) / w;
                final var du = u - point[MARKER_X];
                final var dv = v - point[MARKER_Y];
                sumOfSquares += du * du + dv * dv;

                final var rowU = new double[]{x / w, y / w, 1.0 / w, 0.0, 0.0, 0.0, -u * x / w, -u * y / w};
                final var rowV = new double[]{0.0, 0.0, 0.0, x / w, y / w, 1.0 / w, -v * x / w, -v * y / w};
                for (var i = 0; i < PARAMETERS; i++) {
                    gradient[i] += rowU[i] * du + rowV[i] * dv;
                    for (var j = 0; j < PARAMETERS; j++) {
                        hessian[i][j] += rowU[i] * rowU[j] + rowV[i] * rowV[j];
                    }
                }
            }

            if (!Double.isFinite(sumOfSquares) || !isFinite(gradient)) {
                return null;
            }
            return new NormalEquations(hessian, gradient, sumOfSquares);
        }

        /**
         * Inverts J'J. The matrix is first scaled to have a unit diagonal, because the parameters have very different
         * magnitudes.
         *
         * @return the inverse, exactly symmetric, or {@code null} if the matrix is singular or not finite.
         * @throws AlgebraException if the matrix cannot be decomposed.
         */
        private Matrix invert() throws AlgebraException {
            final var scale = new double[PARAMETERS];
            for (var i = 0; i < PARAMETERS; i++) {
                scale[i] = 1.0 / Math.sqrt(hessian[i][i]);
            }

            final var scaled = new Matrix(PARAMETERS, PARAMETERS);
            for (var i = 0; i < PARAMETERS; i++) {
                for (var j = 0; j < PARAMETERS; j++) {
                    final var value = scale[i] * hessian[i][j] * scale[j];
                    // a null column or an overflow produce a non finite value
                    if (!Double.isFinite(value)) {
                        return null;
                    }
                    scaled.setElementAt(i, j, value);
                }
            }

            final var decomposer = new SingularValueDecomposer(scaled);
            decomposer.decompose();
            if (decomposer.getReciprocalConditionNumber() < MIN_RECIPROCAL_CONDITION) {
                return null;
            }

            final var scaledInverse = decomposer.solve(Matrix.identity(PARAMETERS, PARAMETERS));
            final var result = new Matrix(PARAMETERS, PARAMETERS);
            for (var i = 0; i < PARAMETERS; i++) {
                for (var j = 0; j < PARAMETERS; j++) {
                    result.setElementAt(i, j, HALF * scale[i] * scale[j]
                            * (scaledInverse.getElementAt(i, j) + scaledInverse.getElementAt(j, i)));
                }
            }
            return result;
        }
    }
}
