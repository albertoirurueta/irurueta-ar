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
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Planar rectification of a pair of images using only their epipolar geometry, following the method of Hartley (1999).
 * <p>
 * Both images are transformed with homographies which send their epipoles to infinity along the horizontal direction, so
 * that corresponding points lie on the same row. It can be used with any of the inputs accepted by {@link Rectifier}.
 * <p>
 * The pair of corresponding epipolar lines which are sent to infinity must not intersect their images. Hence, this method
 * cannot be used when an epipole is inside its image, and it can also fail when both epipoles are very close to their
 * images.
 * <p>
 * Matched points are optional. When at least three of them are provided, they are only used to reduce the horizontal
 * disparity between both rectified images, without changing rows. When fitting them would strongly distort the right image,
 * only their mean disparity is removed.
 */
public class HartleyRectifier extends Rectifier {

    /**
     * Number of homogeneous coordinates of a 2D point or line.
     */
    private static final int SIZE = 3;

    /**
     * Minimum width, in radians, of a range of angles of epipolar lines to be taken into account.
     */
    private static final double MIN_INTERVAL_WIDTH = 1e-9;

    /**
     * Fraction of a range of free angles which is avoided at each of its ends.
     */
    private static final double INTERVAL_MARGIN = 0.1;

    /**
     * Factor to obtain half of a length.
     */
    private static final double HALF = 0.5;

    /**
     * Minimum number of matched points required to reduce the disparity with a least squares fit.
     */
    private static final int MIN_MATCHES = 3;

    /**
     * Smallest ratio between the smallest and the largest singular values of a least squares system which is not
     * considered to be singular.
     */
    private static final double SINGULAR_THRESHOLD = 1e-9;

    /**
     * Smallest horizontal scale of the right image, relative to the vertical one, accepted from a least squares fit.
     */
    private static final double MIN_HORIZONTAL_SCALE = 0.5;

    /**
     * Largest horizontal scale of the right image, relative to the vertical one, accepted from a least squares fit.
     */
    private static final double MAX_HORIZONTAL_SCALE = 2.0;

    /**
     * Largest absolute horizontal displacement per row of the right image accepted from a least squares fit.
     */
    private static final double MAX_SHEAR = 1.0;

    /**
     * Constructor.
     */
    public HartleyRectifier() {
        super();
    }

    /**
     * Gets the method of this rectifier.
     *
     * @return {@link RectifierMethod#HARTLEY}.
     */
    @Override
    public RectifierMethod getMethod() {
        return RectifierMethod.HARTLEY;
    }

    /**
     * Computes the rectification of the pair of images.
     *
     * @return the rectification.
     * @throws com.irurueta.geometry.estimators.NotReadyException if not enough data has been provided.
     * @throws EpipoleInsideImageException                        if any epipole is inside its image.
     * @throws RectificationException                             if there is no pair of corresponding epipolar lines
     *                                                            missing both images, or the computation fails.
     */
    @Override
    public PlanarRectification rectify() throws NotReadyException, RectificationException {
        final var pencil = createPencil();
        PlanarFrame.requireEpipolesOutside(pencil);
        final var angle = selectAngle(pencil);

        try {
            final var leftRows = leftRows(pencil.left(), angle);
            final var rightRows = rightRows(pencil.getFundamentalMatrix(), leftRows);
            reduceDisparity(leftRows, rightRows, pencil);

            final var scale = pencil.left().getScale();
            final var frame = new PlanarFrame(homography(leftRows, pencil.left(), scale),
                    homography(rightRows, pencil.right(), scale), pencil);
            return new PlanarRectification(getMethod(), frame.createLeftMapping(), frame.createRightMapping(),
                    frame.getWidth(), frame.getHeight());
        } catch (final AlgebraException e) {
            throw new RectificationException(e);
        }
    }

    /**
     * Selects the angle of the left epipolar line which is sent to infinity, so that neither that line nor its
     * corresponding right line intersect their images. The angle preferred by Hartley, which gives the least distortion
     * at the center of the image, is used when it is possible.
     *
     * @param pencil pencils of epipolar lines.
     * @return the selected angle.
     * @throws RectificationException if every pair of corresponding epipolar lines intersects an image.
     */
    private static double selectAngle(final EpipolarPencil pencil) throws RectificationException {
        final var preferred = preferredAngle(pencil.left());
        final var angles = criticalAngles(pencil);

        var widest = 0.0;
        var middleOfWidest = 0.0;
        var clamped = Double.NaN;
        for (var i = 0; i < angles.length - 1; i++) {
            final var start = angles[i];
            final var end = angles[i + 1];
            final var width = end - start;
            final var middle = HALF * (start + end);
            if (width < MIN_INTERVAL_WIDTH || !isFree(pencil, middle)) {
                continue;
            }

            if (width > widest) {
                widest = width;
                middleOfWidest = middle;
            }

            // angles have period pi, and the last range goes beyond pi
            final var candidate = preferred > start ? preferred : preferred + Math.PI;
            if (candidate < end) {
                final var margin = INTERVAL_MARGIN * width;
                clamped = Math.min(Math.max(candidate, start + margin), end - margin);
            }
        }

        if (widest == 0.0) {
            throw new RectificationException("Every pair of corresponding epipolar lines intersects an image");
        }
        return Double.isNaN(clamped) ? middleOfWidest : clamped;
    }

    /**
     * Gets the angle of the line through the epipole which is perpendicular to the direction from the center of the image
     * to the epipole.
     *
     * @param view left image.
     * @return the angle, in the range [0, pi).
     */
    private static double preferredAngle(final EpipolarPencil.View view) {
        final var e = view.getEpipole();
        final var line = new double[]{e[0] * e[2], e[1] * e[2], -(e[0] * e[0] + e[1] * e[1])};
        final var coefficients = view.coefficients(line);
        return modPi(Math.atan2(coefficients[1], coefficients[0]));
    }

    /**
     * Gets the angles at which a left epipolar line, or its corresponding right line, goes through a corner of its image.
     *
     * @param pencil pencils of epipolar lines.
     * @return the angles sorted in the range [0, pi), followed by the first one increased by pi.
     */
    private static double[] criticalAngles(final EpipolarPencil pencil) {
        final var a = pencil.left().getBasisA();
        final var b = pencil.left().getBasisB();

        final var angles = new ArrayList<Double>();
        addCriticalAngles(angles, a, b, pencil.left());
        addCriticalAngles(angles, pencil.correspondingRightLine(a), pencil.correspondingRightLine(b), pencil.right());

        final var result = new double[angles.size() + 1];
        for (var i = 0; i < angles.size(); i++) {
            result[i] = angles.get(i);
        }
        Arrays.sort(result, 0, angles.size());
        result[angles.size()] = result[0] + Math.PI;
        return result;
    }

    /**
     * Adds the angles at which the line cos(angle) * first + sin(angle) * second goes through a corner of an image.
     *
     * @param angles list where the angles are added.
     * @param first  line at angle 0.
     * @param second line at angle pi / 2.
     * @param view   image.
     */
    private static void addCriticalAngles(final List<Double> angles, final double[] first, final double[] second,
                                          final EpipolarPencil.View view) {
        for (final var corner : view.getCorners()) {
            angles.add(modPi(Math.atan2(-Utils.dotProduct(first, corner), Utils.dotProduct(second, corner))));
        }
    }

    /**
     * Indicates whether neither the left epipolar line at an angle nor its corresponding right line intersect their
     * images.
     *
     * @param pencil pencils of epipolar lines.
     * @param angle  angle of the left line.
     * @return true if both lines miss their images.
     */
    private static boolean isFree(final EpipolarPencil pencil, final double angle) {
        final var line = pencil.left().line(Math.cos(angle), Math.sin(angle));
        return misses(line, pencil.left()) && misses(pencil.correspondingRightLine(line), pencil.right());
    }

    /**
     * Indicates whether a line does not intersect an image, which happens when all corners of the image are on the same
     * side of the line.
     *
     * @param line line in normalized coordinates.
     * @param view image.
     * @return true if the line misses the image.
     */
    private static boolean misses(final double[] line, final EpipolarPencil.View view) {
        var positive = 0;
        var negative = 0;
        for (final var corner : view.getCorners()) {
            final var value = Utils.dotProduct(line, corner);
            if (value > 0.0) {
                positive++;
            } else if (value < 0.0) {
                negative++;
            }
        }
        final var corners = view.getCorners().length;
        return positive == corners || negative == corners;
    }

    /**
     * Gets an angle modulo pi.
     *
     * @param angle angle.
     * @return the equivalent angle in the range [0, pi).
     */
    private static double modPi(final double angle) {
        final var result = angle % Math.PI;
        return result < 0.0 ? result + Math.PI : result;
    }

    /**
     * Computes the rows of the transformation of the left image, in normalized coordinates. The transformation is a
     * rotation near the center of the image.
     *
     * @param view  left image.
     * @param angle angle of the line sent to infinity.
     * @return the three rows.
     * @throws WrongSizeException never thrown.
     */
    private static double[][] leftRows(final EpipolarPencil.View view, final double angle) throws WrongSizeException {
        final var h3 = view.line(Math.cos(angle), Math.sin(angle));
        // the line misses the image, hence it does not go through its center and its third coordinate is not zero
        divide(h3, h3[2]);

        final var h2 = Utils.crossProduct(view.getEpipole(), new double[]{0.0, 0.0, 1.0});
        final var norm = Math.hypot(h2[0], h2[1]);
        divide(h2, h2[1] < 0.0 ? -norm : norm);

        final var h1 = new double[]{h2[1], -h2[0], 0.0};
        return new double[][]{h1, h2, h3};
    }

    /**
     * Computes the rows of the transformation of the right image matching the one of the left image, in normalized
     * coordinates, so that corresponding points have equal rows.
     *
     * @param fundamentalMatrix fundamental matrix in normalized coordinates.
     * @param leftRows          rows of the transformation of the left image.
     * @return the three rows.
     */
    private static double[][] rightRows(final Matrix fundamentalMatrix, final double[][] leftRows) {
        final var h2 = leftRows[1];
        final var h3 = leftRows[2];
        final var u = multiply(fundamentalMatrix, h2);
        final var v = multiply(fundamentalMatrix, h3);

        // f = [h3', -h2'] P^T with P = [h2, h3], solved as [h3', -h2'] = f P (P^T P)^-1
        final var a = Utils.dotProduct(h2, h2);
        final var b = Utils.dotProduct(h2, h3);
        final var d = Utils.dotProduct(h3, h3);
        final var determinant = a * d - b * b;

        final var rightH2 = new double[SIZE];
        final var rightH3 = new double[SIZE];
        for (var i = 0; i < SIZE; i++) {
            rightH3[i] = (u[i] * d - v[i] * b) / determinant;
            rightH2[i] = (u[i] * b - v[i] * a) / determinant;
        }
        final var scale = rightH3[2];
        divide(rightH2, scale);
        divide(rightH3, scale);

        // gradient of the row at the center of the image
        final var gx = rightH2[0] - rightH2[2] * rightH3[0];
        final var gy = rightH2[1] - rightH2[2] * rightH3[1];
        final var rightH1 = new double[]{gy, -gx, 0.0};
        return new double[][]{rightH1, rightH2, rightH3};
    }

    /**
     * Modifies the first row of the transformation of the right image to reduce the horizontal disparity of matched
     * points, if they are available.
     * <p>
     * With enough matches, the horizontal coordinate of rectified right points is replaced by the affine function of
     * their rectified coordinates which is closest to the one of the left points. If that function cannot be computed,
     * or would mirror or strongly distort the image, only the mean disparity is removed. With too few matches, the row is
     * not modified.
     *
     * @param leftRows  rows of the transformation of the left image.
     * @param rightRows rows of the transformation of the right image, whose first row is modified.
     * @param pencil    pencils of epipolar lines.
     * @throws AlgebraException if the least squares system cannot be solved.
     */
    private void reduceDisparity(final double[][] leftRows, final double[][] rightRows, final EpipolarPencil pencil)
            throws AlgebraException {
        final var leftPoints = getLeftPoints();
        final var rightPoints = getRightPoints();
        if (leftPoints == null || leftPoints.size() < MIN_MATCHES) {
            return;
        }

        final var size = leftPoints.size();
        final var system = new Matrix(size, SIZE);
        final var target = new double[size];
        var meanDisparity = 0.0;
        for (var i = 0; i < size; i++) {
            final var leftPoint = leftPoints.get(i);
            final var rightPoint = rightPoints.get(i);
            final var left = transform(leftRows,
                    pencil.left().normalize(leftPoint.getInhomX(), leftPoint.getInhomY()));
            final var right = transform(rightRows,
                    pencil.right().normalize(rightPoint.getInhomX(), rightPoint.getInhomY()));

            system.setElementAt(i, 0, right[0]);
            system.setElementAt(i, 1, right[1]);
            system.setElementAt(i, 2, 1.0);
            target[i] = left[0];
            meanDisparity += (left[0] - right[0]) / size;
        }

        var coefficients = fit(system, target);
        if (coefficients == null || !isAcceptable(coefficients)) {
            coefficients = new double[]{1.0, 0.0, meanDisparity};
        }

        final var h1 = rightRows[0];
        final var result = new double[SIZE];
        for (var i = 0; i < SIZE; i++) {
            result[i] = coefficients[0] * h1[i] + coefficients[1] * rightRows[1][i] + coefficients[2] * rightRows[2][i];
        }
        rightRows[0] = result;
    }

    /**
     * Solves a system of linear equations with three unknowns in the least squares sense.
     *
     * @param system matrix of the system.
     * @param target independent terms.
     * @return the solution, or null if the system is singular.
     * @throws AlgebraException if the system cannot be decomposed, for instance, because it contains values which are not
     *                          finite.
     */
    private static double[] fit(final Matrix system, final double[] target) throws AlgebraException {
        final var decomposer = new SingularValueDecomposer(system);
        decomposer.decompose();
        final var singularValues = decomposer.getSingularValues();
        final var threshold = SINGULAR_THRESHOLD * singularValues[0];
        return decomposer.getRank(threshold) < SIZE ? null : decomposer.solve(target);
    }

    /**
     * Indicates whether a fitted function keeps the shape of the right image. Matches which are almost aligned, or whose
     * disparities mostly depend on their depths, can be fitted by a function which collapses, mirrors or shears the
     * image.
     *
     * @param coefficients horizontal scale, horizontal displacement per row and translation.
     * @return true if the function can be used.
     */
    private static boolean isAcceptable(final double[] coefficients) {
        return coefficients[0] >= MIN_HORIZONTAL_SCALE && coefficients[0] <= MAX_HORIZONTAL_SCALE
                && Math.abs(coefficients[1]) <= MAX_SHEAR;
    }

    /**
     * Applies a transformation to a point.
     *
     * @param rows  rows of the transformation.
     * @param point homogeneous coordinates of the point.
     * @return the inhomogeneous coordinates of the transformed point.
     */
    private static double[] transform(final double[][] rows, final double[] point) {
        final var w = Utils.dotProduct(rows[2], point);
        return new double[]{Utils.dotProduct(rows[0], point) / w, Utils.dotProduct(rows[1], point) / w};
    }

    /**
     * Computes the homography from pixels to rectified pixels of an image.
     *
     * @param rows  rows of the transformation in normalized coordinates.
     * @param view  image.
     * @param scale scale of the normalization of the left image, which defines the size of the rectified pixels of both
     *              images.
     * @return the homography.
     * @throws WrongSizeException never thrown.
     */
    private static Matrix homography(final double[][] rows, final EpipolarPencil.View view, final double scale)
            throws WrongSizeException {
        final var matrix = new Matrix(SIZE, SIZE);
        for (var i = 0; i < SIZE; i++) {
            final var factor = i < 2 ? 1.0 / scale : 1.0;
            for (var j = 0; j < SIZE; j++) {
                matrix.setElementAt(i, j, factor * rows[i][j]);
            }
        }
        return matrix.multiplyAndReturnNew(view.getNormalization());
    }

    /**
     * Multiplies a 3x3 matrix by a vector.
     *
     * @param matrix matrix.
     * @param vector vector.
     * @return the product.
     */
    private static double[] multiply(final Matrix matrix, final double[] vector) {
        final var result = new double[SIZE];
        for (var i = 0; i < SIZE; i++) {
            for (var j = 0; j < SIZE; j++) {
                result[i] += matrix.getElementAt(i, j) * vector[j];
            }
        }
        return result;
    }

    /**
     * Divides all the elements of a vector by a value.
     *
     * @param vector vector, which is modified.
     * @param value  divisor.
     */
    private static void divide(final double[] vector, final double value) {
        for (var i = 0; i < vector.length; i++) {
            vector[i] /= value;
        }
    }
}
