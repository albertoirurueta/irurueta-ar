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
package com.irurueta.ar.epipolar.rectification;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.NotReadyException;

/**
 * Pencils of epipolar lines of a pair of images, expressed in normalized coordinates. It contains the computations shared
 * by the rectification methods.
 * <p>
 * Each image covers {@code [0, width] x [0, height]}, borders included, and is normalized by the similarity N which
 * moves its center to the origin and makes half of its diagonal equal to 1. The fundamental matrix of the normalized
 * coordinates is f = N'^-T F N^-1, scaled to unit Frobenius norm. Its right and left null vectors are the unit epipoles
 * e and e', chosen with a non-negative third coordinate, so that epipoles at infinity need no special treatment.
 * <p>
 * In each image, a line through the epipole is c1 * a + c2 * b, where a and b are orthonormal vectors orthogonal to the
 * epipole with b = e x a. The line of the right image corresponding to the line l of the left image is f [e]x l.
 */
final class EpipolarPencil {

    /**
     * Number of homogeneous coordinates of a 2D point or line.
     */
    private static final int SIZE = 3;

    /**
     * Factor to obtain half of a length.
     */
    private static final double HALF = 0.5;

    /**
     * Fundamental matrix in normalized coordinates.
     */
    private final FundamentalMatrix fundamentalMatrix;

    /**
     * Matrix f [e]x, which takes left epipolar lines to their corresponding right epipolar lines.
     */
    private final Matrix lineTransfer;

    /**
     * Left image.
     */
    private final View left;

    /**
     * Right image.
     */
    private final View right;

    /**
     * Constructor.
     *
     * @param pixelFundamentalMatrix fundamental matrix in pixel coordinates. It is not modified.
     * @param leftWidth              width of the left image, in pixels.
     * @param leftHeight             height of the left image, in pixels.
     * @param rightWidth             width of the right image, in pixels.
     * @param rightHeight            height of the right image, in pixels.
     * @throws RectificationException if the computation fails for numerical reasons.
     */
    EpipolarPencil(final FundamentalMatrix pixelFundamentalMatrix, final int leftWidth, final int leftHeight,
                   final int rightWidth, final int rightHeight) throws RectificationException {
        try {
            final var leftDenormalization = denormalization(leftWidth, leftHeight);
            final var rightDenormalization = denormalization(rightWidth, rightHeight);
            fundamentalMatrix = new FundamentalMatrix(enforceRank(rightDenormalization.transposeAndReturnNew()
                    .multiplyAndReturnNew(pixelFundamentalMatrix.getInternalMatrix())
                    .multiplyAndReturnNew(leftDenormalization)));
            fundamentalMatrix.normalize();
            fundamentalMatrix.computeEpipoles();

            left = new View(leftWidth, leftHeight, unitEpipole(fundamentalMatrix.getLeftEpipole()));
            right = new View(rightWidth, rightHeight, unitEpipole(fundamentalMatrix.getRightEpipole()));

            // lines given by the fundamental matrix are not used, because they are normalized one by one, so that their
            // relative scale and sign, which are needed to combine them, would be lost
            lineTransfer = fundamentalMatrix.getInternalMatrix()
                    .multiplyAndReturnNew(Utils.skewMatrix(left.epipole));
        } catch (final AlgebraException | InvalidFundamentalMatrixException | NotAvailableException
                       | NotReadyException e) {
            throw new RectificationException(e);
        }
    }

    /**
     * Gets the left image.
     *
     * @return the left image.
     */
    View left() {
        return left;
    }

    /**
     * Gets the right image.
     *
     * @return the right image.
     */
    View right() {
        return right;
    }

    /**
     * Gets the fundamental matrix in normalized coordinates.
     *
     * @return the fundamental matrix, which has unit Frobenius norm and its epipoles available. It must not be modified.
     */
    FundamentalMatrix getFundamentalMatrix() {
        return fundamentalMatrix;
    }

    /**
     * Gets the right epipolar line corresponding to a left epipolar line, computed as f [e]x l.
     *
     * @param leftLine line through the left epipole, in normalized coordinates.
     * @return the line through the right epipole, in normalized coordinates.
     */
    double[] correspondingRightLine(final double[] leftLine) {
        final var result = new double[SIZE];
        for (var i = 0; i < SIZE; i++) {
            for (var j = 0; j < SIZE; j++) {
                result[i] += lineTransfer.getElementAt(i, j) * leftLine[j];
            }
        }
        return result;
    }

    /**
     * Computes the matrix which takes normalized coordinates of an image back to pixel coordinates.
     *
     * @param width  width of the image.
     * @param height height of the image.
     * @return the denormalization matrix.
     * @throws WrongSizeException never thrown.
     */
    private static Matrix denormalization(final int width, final int height) throws WrongSizeException {
        final var halfDiagonal = HALF * Math.hypot(width, height);
        final var result = new Matrix(SIZE, SIZE);
        result.setElementAt(0, 0, halfDiagonal);
        result.setElementAt(1, 1, halfDiagonal);
        result.setElementAt(0, 2, HALF * width);
        result.setElementAt(1, 2, HALF * height);
        result.setElementAt(2, 2, 1.0);
        return result;
    }

    /**
     * Gets the closest matrix having the rank of a fundamental matrix. Tiny errors of a valid fundamental matrix in pixel
     * coordinates become larger in normalized coordinates, where the matrix might not be accepted as a fundamental matrix
     * otherwise.
     *
     * @param matrix 3x3 matrix.
     * @return a new matrix, whose smallest singular value is zero.
     * @throws AlgebraException if the matrix cannot be decomposed for numerical reasons.
     */
    private static Matrix enforceRank(final Matrix matrix) throws AlgebraException {
        final var decomposer = new SingularValueDecomposer(matrix);
        decomposer.decompose();
        final var singularValues = decomposer.getW();
        singularValues.setElementAt(SIZE - 1, SIZE - 1, 0.0);
        return decomposer.getU().multiplyAndReturnNew(singularValues)
                .multiplyAndReturnNew(decomposer.getV().transposeAndReturnNew());
    }

    /**
     * Gets the homogeneous coordinates of an epipole as a unit vector with a non-negative third coordinate.
     *
     * @param epipole epipole computed by a fundamental matrix.
     * @return the coordinates, with their sign changed if needed.
     */
    private static double[] unitEpipole(final Point2D epipole) {
        epipole.normalize();
        final var result = epipole.asArray();
        if (result[SIZE - 1] < 0.0) {
            for (var i = 0; i < SIZE; i++) {
                result[i] = -result[i];
            }
        }
        return result;
    }

    /**
     * One of the images of the pair, with its epipole and the basis of its pencil of epipolar lines. All points, lines
     * and vectors are expressed in the normalized coordinates of this image.
     */
    static final class View {

        /**
         * Width of the image, in pixels.
         */
        private final int width;

        /**
         * Height of the image, in pixels.
         */
        private final int height;

        /**
         * Factor converting pixel distances into normalized distances.
         */
        private final double scale;

        /**
         * Unit epipole, with a non-negative third coordinate.
         */
        private final double[] epipole;

        /**
         * First vector of the basis of the pencil.
         */
        private final double[] basisA;

        /**
         * Second vector of the basis of the pencil.
         */
        private final double[] basisB;

        /**
         * Constructor.
         *
         * @param width   width of the image, in pixels.
         * @param height  height of the image, in pixels.
         * @param epipole unit epipole in normalized coordinates, with a non-negative third coordinate.
         * @throws WrongSizeException never thrown.
         */
        private View(final int width, final int height, final double[] epipole) throws WrongSizeException {
            this.width = width;
            this.height = height;
            this.epipole = epipole;
            scale = 2.0 / Math.hypot(width, height);

            // coordinate axis which is the farthest from being parallel to the epipole
            var smallest = 0;
            for (var i = 1; i < SIZE; i++) {
                if (Math.abs(epipole[i]) < Math.abs(epipole[smallest])) {
                    smallest = i;
                }
            }
            final var axis = new double[SIZE];
            axis[smallest] = 1.0;

            basisA = Utils.crossProduct(epipole, axis);
            final var norm = Utils.normF(basisA);
            for (var i = 0; i < SIZE; i++) {
                basisA[i] /= norm;
            }
            basisB = Utils.crossProduct(epipole, basisA);
        }

        /**
         * Gets the width of the image.
         *
         * @return the width, in pixels.
         */
        int getWidth() {
            return width;
        }

        /**
         * Gets the height of the image.
         *
         * @return the height, in pixels.
         */
        int getHeight() {
            return height;
        }

        /**
         * Gets the factor converting pixel distances into normalized distances.
         *
         * @return the scale of the normalization.
         */
        double getScale() {
            return scale;
        }

        /**
         * Gets the matrix N, which takes pixel coordinates into normalized coordinates.
         *
         * @return a new normalization matrix.
         * @throws WrongSizeException never thrown.
         */
        Matrix getNormalization() throws WrongSizeException {
            final var result = new Matrix(SIZE, SIZE);
            result.setElementAt(0, 0, scale);
            result.setElementAt(1, 1, scale);
            result.setElementAt(0, 2, -HALF * scale * width);
            result.setElementAt(1, 2, -HALF * scale * height);
            result.setElementAt(2, 2, 1.0);
            return result;
        }

        /**
         * Converts a point in pixel coordinates into normalized coordinates.
         *
         * @param x horizontal coordinate, in pixels.
         * @param y vertical coordinate, in pixels.
         * @return the homogeneous normalized coordinates, with a third coordinate equal to 1.
         */
        double[] normalize(final double x, final double y) {
            return new double[]{scale * (x - HALF * width), scale * (y - HALF * height), 1.0};
        }

        /**
         * Gets the four corners of the image, going around it, starting at the pixel origin.
         *
         * @return the homogeneous normalized coordinates of the corners.
         */
        double[][] getCorners() {
            return new double[][]{
                    normalize(0.0, 0.0),
                    normalize(width, 0.0),
                    normalize(width, height),
                    normalize(0.0, height)
            };
        }

        /**
         * Gets the epipole.
         *
         * @return a copy of the unit epipole, with a non-negative third coordinate.
         */
        double[] getEpipole() {
            return epipole.clone();
        }

        /**
         * Gets the first vector of the basis of the pencil.
         *
         * @return a copy of the vector a.
         */
        double[] getBasisA() {
            return basisA.clone();
        }

        /**
         * Gets the second vector of the basis of the pencil.
         *
         * @return a copy of the vector b = e x a.
         */
        double[] getBasisB() {
            return basisB.clone();
        }

        /**
         * Gets a line of the pencil.
         *
         * @param c1 coefficient of the vector a.
         * @param c2 coefficient of the vector b.
         * @return the line c1 * a + c2 * b.
         */
        double[] line(final double c1, final double c2) {
            final var result = new double[SIZE];
            for (var i = 0; i < SIZE; i++) {
                result[i] = c1 * basisA[i] + c2 * basisB[i];
            }
            return result;
        }

        /**
         * Gets the coefficients of a line of the pencil in its basis.
         *
         * @param line a line through the epipole.
         * @return the coefficients of the vectors a and b.
         */
        double[] coefficients(final double[] line) {
            return new double[]{Utils.dotProduct(basisA, line), Utils.dotProduct(basisB, line)};
        }

        /**
         * Indicates whether the epipole lies inside the image, borders included.
         *
         * @return true if the epipole is inside the image, false if it is outside or at infinity.
         */
        boolean isEpipoleInside() {
            // the third coordinate is not negative, hence no division is needed
            final var w = epipole[SIZE - 1];
            return Math.abs(epipole[0]) <= w * HALF * scale * width
                    && Math.abs(epipole[1]) <= w * HALF * scale * height;
        }
    }
}
