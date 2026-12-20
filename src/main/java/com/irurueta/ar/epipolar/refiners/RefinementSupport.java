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
package com.irurueta.ar.epipolar.refiners;

import com.irurueta.algebra.Matrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.BitSet;
import java.util.List;

/**
 * Computations shared by the refiners of fundamental matrices and right epipoles: residuals of a fundamental matrix
 * respect to matched points, and the input data used by Levenberg-Marquardt fitting.
 */
final class RefinementSupport {

    /**
     * Index of the homogeneous x coordinate of the right point in the input values of the fitting, when homogeneous
     * coordinates are used (left point is followed by right point).
     */
    static final int RIGHT_HOMOGENEOUS_X_INDEX = 3;

    /**
     * Index of the homogeneous y coordinate of the right point in the input values of the fitting.
     */
    static final int RIGHT_HOMOGENEOUS_Y_INDEX = RIGHT_HOMOGENEOUS_X_INDEX + 1;

    /**
     * Index of the homogeneous w coordinate of the right point in the input values of the fitting.
     */
    static final int RIGHT_HOMOGENEOUS_W_INDEX = RIGHT_HOMOGENEOUS_Y_INDEX + 1;

    /**
     * Index of the inhomogeneous x coordinate of the right point in the input values of the fitting, when
     * inhomogeneous coordinates are used (left point is followed by right point).
     */
    static final int RIGHT_INHOMOGENEOUS_X_INDEX = 2;

    /**
     * Index of the inhomogeneous y coordinate of the right point in the input values of the fitting.
     */
    static final int RIGHT_INHOMOGENEOUS_Y_INDEX = RIGHT_INHOMOGENEOUS_X_INDEX + 1;

    /**
     * Factor to compute the mean of the left and right distances.
     */
    private static final double MEAN_FACTOR = 0.5;

    /**
     * Constructor.
     */
    private RefinementSupport() {
    }

    /**
     * Computes the residual between a fundamental matrix and a pair of matched points.
     *
     * @param fundamentalMatrix a fundamental matrix.
     * @param leftPoint         left 2D point.
     * @param rightPoint        right 2D point.
     * @param testLine          test line used to compute epipolar residuals.
     * @return residual (distance of point to epipolar line).
     */
    static double residual(final FundamentalMatrix fundamentalMatrix, final Point2D leftPoint,
                           final Point2D rightPoint, final Line2D testLine) {
        try {
            leftPoint.normalize();
            rightPoint.normalize();
            fundamentalMatrix.normalize();
            fundamentalMatrix.leftEpipolarLine(rightPoint, testLine);
            final var leftDistance = Math.abs(testLine.signedDistance(leftPoint));
            fundamentalMatrix.rightEpipolarLine(leftPoint, testLine);
            final var rightDistance = Math.abs(testLine.signedDistance(rightPoint));
            // return average distance as an error residual
            return MEAN_FACTOR * (leftDistance + rightDistance);
        } catch (final NotReadyException ignored) {
            return Double.MAX_VALUE;
        }
    }

    /**
     * Computes total residual among all provided inlier samples.
     *
     * @param fundamentalMatrix a fundamental matrix.
     * @param inliers           set indicating which of the provided matches are inliers.
     * @param samples1          1st set of paired samples.
     * @param samples2          2nd set of paired samples.
     * @param testLine          test line used to compute epipolar residuals.
     * @return total residual.
     */
    static double totalResidual(final FundamentalMatrix fundamentalMatrix, final BitSet inliers,
                                final List<Point2D> samples1, final List<Point2D> samples2, final Line2D testLine) {
        var result = 0.0;

        final var nSamples = inliers.length();
        for (var i = 0; i < nSamples; i++) {
            if (inliers.get(i)) {
                // sample is inlier
                final var leftPoint = samples1.get(i);
                final var rightPoint = samples2.get(i);
                leftPoint.normalize();
                rightPoint.normalize();
                result += residual(fundamentalMatrix, leftPoint, rightPoint, testLine);
            }
        }

        return result;
    }

    /**
     * Fills the input values of Levenberg-Marquardt fitting with the coordinates of the inlier pairs of points, and
     * the output values with their residuals.
     *
     * @param inliers     set indicating which of the provided matches are inliers.
     * @param samples1    1st set of paired samples.
     * @param samples2    2nd set of paired samples.
     * @param residuals   residuals for matched samples.
     * @param homogeneous true to use homogeneous coordinates (6 values per pair), false to use inhomogeneous
     *                    ones (4 values per pair).
     * @param x           input values, with one row per inlier.
     * @param y           output values, with one value per inlier.
     */
    static void fillInliers(final BitSet inliers, final List<Point2D> samples1, final List<Point2D> samples2,
                            final double[] residuals, final boolean homogeneous, final Matrix x, final double[] y) {
        final var nSamples = inliers.length();
        var pos = 0;
        for (var i = 0; i < nSamples; i++) {
            if (inliers.get(i)) {
                // sample is inlier
                final var leftPoint = samples1.get(i);
                final var rightPoint = samples2.get(i);
                leftPoint.normalize();
                rightPoint.normalize();
                if (homogeneous) {
                    x.setElementAt(pos, 0, leftPoint.getHomX());
                    x.setElementAt(pos, 1, leftPoint.getHomY());
                    x.setElementAt(pos, 2, leftPoint.getHomW());
                    x.setElementAt(pos, RIGHT_HOMOGENEOUS_X_INDEX, rightPoint.getHomX());
                    x.setElementAt(pos, RIGHT_HOMOGENEOUS_Y_INDEX, rightPoint.getHomY());
                    x.setElementAt(pos, RIGHT_HOMOGENEOUS_W_INDEX, rightPoint.getHomW());
                } else {
                    x.setElementAt(pos, 0, leftPoint.getInhomX());
                    x.setElementAt(pos, 1, leftPoint.getInhomY());
                    x.setElementAt(pos, RIGHT_INHOMOGENEOUS_X_INDEX, rightPoint.getInhomX());
                    x.setElementAt(pos, RIGHT_INHOMOGENEOUS_Y_INDEX, rightPoint.getInhomY());
                }

                y[pos] = residuals[i];
                pos++;
            }
        }
    }
}
