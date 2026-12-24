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
import com.irurueta.algebra.Utils;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;

import java.util.List;

/**
 * Computes the 2x2 matrix which takes the coefficients of an oriented half line of the pencil of the left image into the
 * coefficients of the corresponding half line of the right image.
 * <p>
 * The epipolar geometry only determines that matrix up to its sign, which is obtained from the cameras if available,
 * else from matched points, else by assuming that the relative roll of both views is below 90 degrees.
 */
final class PolarOrientation {

    /**
     * Last row or column of the left 3x3 block of a camera matrix.
     */
    private static final int LAST = 2;

    /**
     * Column of a camera matrix which does not belong to its left 3x3 block.
     */
    private static final int TRANSLATION_COLUMN = 3;

    /**
     * Factor to obtain half of a length.
     */
    private static final double HALF = 0.5;

    /**
     * Pencils of epipolar lines.
     */
    private final EpipolarPencil pencil;

    /**
     * Transfer matrix in row order, whose sign is not determined yet.
     */
    private final double[] matrix;

    /**
     * Constructor.
     *
     * @param pencil pencils of epipolar lines.
     */
    PolarOrientation(final EpipolarPencil pencil) {
        this.pencil = pencil;

        final var first = pencil.right().coefficients(pencil.correspondingRightLine(pencil.left().getBasisA()));
        final var second = pencil.right().coefficients(pencil.correspondingRightLine(pencil.left().getBasisB()));
        matrix = new double[]{-first[0], -second[0], -first[1], -second[1]};
    }

    /**
     * Gets the transfer matrix with its sign determined by a pair of cameras.
     *
     * @param leftCamera  camera of the left view.
     * @param rightCamera camera of the right view.
     * @return the matrix in row order.
     * @throws AlgebraException if the left camera cannot be inverted.
     * @throws CameraException  if the sign of any camera cannot be computed.
     */
    double[] fromCameras(final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws AlgebraException, CameraException {
        final var left = signFixedMatrix(leftCamera);
        final var right = signFixedMatrix(rightCamera);

        final var inverse = Utils.inverse(leftBlock(left));
        final var center = inverse.multiplyAndReturnNew(translation(left));
        center.multiplyByScalar(-1.0);

        final var normalization = pencil.right().getNormalization();
        final var epipole = normalization.multiplyAndReturnNew(
                leftBlock(right).multiplyAndReturnNew(center).addAndReturnNew(translation(right))).toArray();
        final var homography = normalization.multiplyAndReturnNew(leftBlock(right)).multiplyAndReturnNew(inverse);
        final var sign = Math.signum(Utils.dotProduct(pencil.right().getEpipole(), epipole));

        final var width = pencil.left().getWidth();
        final var height = pencil.left().getHeight();
        var score = 0.0;
        // the center alone is not enough, because it might be the epipole
        for (final var pixel : referencePixels(width, height)) {
            final var mapped = homography.multiplyAndReturnNew(Matrix.newFromArray(pixel)).toArray();
            final var halfLine = Utils.crossProduct(epipole, mapped);
            score += sign * Utils.dotProduct(halfLine, transferredLine(pencil.left().normalize(pixel[0], pixel[1])));
        }
        return signed(score);
    }

    /**
     * Gets the transfer matrix with its sign determined by the majority of a set of matched points.
     *
     * @param leftPoints  points of the left image, or null.
     * @param rightPoints points of the right image, or null.
     * @return the matrix in row order. When points give no information, the relative roll is assumed to be below 90
     * degrees.
     * @throws AlgebraException never thrown.
     */
    double[] fromMatches(final List<Point2D> leftPoints, final List<Point2D> rightPoints) throws AlgebraException {
        var score = 0;
        if (leftPoints != null) {
            for (var i = 0; i < leftPoints.size(); i++) {
                final var left = leftPoints.get(i);
                final var right = rightPoints.get(i);
                final var halfLine = Utils.crossProduct(pencil.right().getEpipole(),
                        pencil.right().normalize(right.getInhomX(), right.getInhomY()));
                final var agreement = Utils.dotProduct(halfLine,
                        transferredLine(pencil.left().normalize(left.getInhomX(), left.getInhomY())));
                if (agreement > 0.0) {
                    score++;
                } else if (agreement < 0.0) {
                    score--;
                }
            }
        }
        return score != 0 ? signed(score) : fromSmallRoll();
    }

    /**
     * Gets the transfer matrix whose sign makes corresponding half lines point in similar directions, taking into
     * account that columns of the right image are reversed when the matrix reverses the orientation.
     *
     * @return the matrix in row order.
     * @throws AlgebraException never thrown.
     */
    private double[] fromSmallRoll() throws AlgebraException {
        final var flip = Math.signum(matrix[0] * matrix[PolarImage.LAST_ELEMENT] - matrix[1] * matrix[2]);
        var score = 0.0;
        for (final var pixel : referencePixels(pencil.left().getWidth(), pencil.left().getHeight())) {
            final var point = pencil.left().normalize(pixel[0], pixel[1]);
            final var line = Utils.crossProduct(pencil.left().getEpipole(), point);
            final var rightLine = transferredLine(point);
            final var norms = Math.hypot(line[0], line[1]) * Math.hypot(rightLine[0], rightLine[1]);
            // there is no half line through the epipole
            if (norms > 0.0) {
                score += flip * (line[0] * rightLine[0] + line[1] * rightLine[1]) / norms;
            }
        }
        return signed(score);
    }

    /**
     * Gets the right line obtained by applying the matrix, with its current sign, to the half line of a left point.
     *
     * @param point left point in normalized coordinates.
     * @return the line of the right image.
     * @throws AlgebraException never thrown.
     */
    private double[] transferredLine(final double[] point) throws AlgebraException {
        final var p = pencil.left().coefficients(Utils.crossProduct(pencil.left().getEpipole(), point));
        return pencil.right().line(matrix[0] * p[0] + matrix[1] * p[1],
                matrix[2] * p[0] + matrix[PolarImage.LAST_ELEMENT] * p[1]);
    }

    /**
     * Gets the matrix with the sign given by a score.
     *
     * @param score positive to keep the current sign, negative to reverse it.
     * @return the matrix in row order.
     */
    private double[] signed(final double score) {
        final var sign = score < 0.0 ? -1.0 : 1.0;
        return new double[]{
            sign * matrix[0], sign * matrix[1],
            sign * matrix[2], sign * matrix[PolarImage.LAST_ELEMENT]
        };
    }

    /**
     * Gets the center and the corners of an image.
     *
     * @param width  width of the image.
     * @param height height of the image.
     * @return homogeneous pixel coordinates.
     */
    private static double[][] referencePixels(final int width, final int height) {
        return new double[][]{
                {HALF * width, HALF * height, 1.0},
                {0.0, 0.0, 1.0},
                {width, 0.0, 1.0},
                {width, height, 1.0},
                {0.0, height, 1.0}
        };
    }

    /**
     * Gets the matrix of a camera with a left 3x3 block of positive determinant.
     *
     * @param camera camera, which is not modified.
     * @return a new 3x4 matrix.
     * @throws CameraException if the sign of the camera cannot be computed.
     */
    private static Matrix signFixedMatrix(final PinholeCamera camera) throws CameraException {
        final var result = new PinholeCamera(camera);
        result.fixCameraSign();
        return result.getInternalMatrix();
    }

    /**
     * Gets the left 3x3 block of a camera matrix.
     *
     * @param camera camera matrix.
     * @return a new 3x3 matrix.
     */
    private static Matrix leftBlock(final Matrix camera) {
        return camera.getSubmatrix(0, 0, LAST, LAST);
    }

    /**
     * Gets the last column of a camera matrix.
     *
     * @param camera camera matrix.
     * @return a new column vector.
     */
    private static Matrix translation(final Matrix camera) {
        return camera.getSubmatrix(0, TRANSLATION_COLUMN, LAST, TRANSLATION_COLUMN);
    }
}
