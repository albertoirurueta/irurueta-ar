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

import com.irurueta.geometry.Point2D;

/**
 * Geometry of one image of a polar rectification.
 * <p>
 * The angles used by this class are those of the oriented half lines of the pencil of the left image, so that
 * corresponding half lines of both images have the same angle. A 2x2 transfer matrix takes the coefficients of a left
 * half line in its pencil into the coefficients of the corresponding half line of this image.
 * <p>
 * Columns are signed distances in pixels to the epipole, minus the distance from the epipole to the image center,
 * which is also defined for epipoles at infinity. Their sign is reversed when the transfer matrix reverses the
 * orientation, so that rectified images are never mirrored.
 * <p>
 * No method allocates instances, except for those only used while the rectification is computed.
 */
final class PolarImage {

    /**
     * Length of a full turn, in radians.
     */
    static final double FULL_TURN = 2.0 * Math.PI;

    /**
     * Index of the last element of a 2x2 matrix stored in row order.
     */
    static final int LAST_ELEMENT = 3;

    /**
     * Tolerance to compare angles, in radians.
     */
    private static final double ANGLE_TOLERANCE = 1e-12;

    /**
     * A point is considered to be the epipole when the coefficients of its line are not larger than this value.
     */
    private static final double EPIPOLE_THRESHOLD = 1e-12;

    /**
     * Factor to obtain half of a length.
     */
    private static final double HALF = 0.5;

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
     * Unit epipole in normalized coordinates, with a non-negative third coordinate.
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
     * Corners of the image in normalized coordinates.
     */
    private final double[][] corners;

    /**
     * Transfer matrix from the left pencil to the pencil of this image, in row order.
     */
    private final double[] transfer;

    /**
     * Inverse of {@link #transfer}, in row order.
     */
    private final double[] inverseTransfer;

    /**
     * Sign of the columns, which is the sign of the determinant of the transfer matrix.
     */
    private final double columnSign;

    /**
     * Arc of half lines crossing the image, or null if the epipole is inside it, so that all of them do.
     */
    private final Arc arc;

    /**
     * Constructor.
     *
     * @param view     image.
     * @param transfer invertible 2x2 matrix, in row order, from the left pencil to the pencil of this image.
     */
    PolarImage(final EpipolarPencil.View view, final double[] transfer) {
        width = view.getWidth();
        height = view.getHeight();
        scale = view.getScale();
        epipole = view.getEpipole();
        basisA = view.getBasisA();
        basisB = view.getBasisB();
        corners = view.getCorners();
        this.transfer = transfer.clone();

        final var determinant = transfer[0] * transfer[LAST_ELEMENT] - transfer[1] * transfer[2];
        inverseTransfer = new double[]{
            transfer[LAST_ELEMENT] / determinant, -transfer[1] / determinant,
            -transfer[2] / determinant, transfer[0] / determinant
        };
        columnSign = Math.signum(determinant);

        arc = view.isEpipoleInside() ? null : computeArc();
    }

    /**
     * Gets the arc of half lines crossing the image.
     *
     * @return the arc, or null if the epipole is inside the image.
     */
    Arc getArc() {
        return arc;
    }

    /**
     * Converts a horizontal pixel coordinate into a normalized coordinate.
     *
     * @param x horizontal coordinate, in pixels.
     * @return the normalized coordinate.
     */
    double normalizeX(final double x) {
        return scale * (x - HALF * width);
    }

    /**
     * Converts a vertical pixel coordinate into a normalized coordinate.
     *
     * @param y vertical coordinate, in pixels.
     * @return the normalized coordinate.
     */
    double normalizeY(final double y) {
        return scale * (y - HALF * height);
    }

    /**
     * Indicates whether a point is the epipole, which belongs to no half line.
     *
     * @param x normalized horizontal coordinate.
     * @param y normalized vertical coordinate.
     * @return true if the point is the epipole.
     */
    boolean isEpipole(final double x, final double y) {
        return Math.hypot(dot(basisB, x, y), dot(basisA, x, y)) <= EPIPOLE_THRESHOLD;
    }

    /**
     * Gets the angle of the half line through a point.
     *
     * @param x normalized horizontal coordinate.
     * @param y normalized vertical coordinate.
     * @return the angle in the pencil of the left image, between -pi and pi.
     */
    double angle(final double x, final double y) {
        // the coefficients of the line e x point in the basis (a, b) are (-b . point, a . point)
        final var p1 = -dot(basisB, x, y);
        final var p2 = dot(basisA, x, y);
        return Math.atan2(inverseTransfer[2] * p1 + inverseTransfer[LAST_ELEMENT] * p2,
                inverseTransfer[0] * p1 + inverseTransfer[1] * p2);
    }

    /**
     * Gets the column of a point, before adding any offset.
     *
     * @param x normalized horizontal coordinate.
     * @param y normalized vertical coordinate.
     * @return the column, in pixels.
     */
    double column(final double x, final double y) {
        final var ex = epipole[0];
        final var ey = epipole[1];
        final var w = epipole[2];

        final var denominator = Math.hypot(w * x - ex, w * y - ey) + Math.hypot(ex, ey);
        if (denominator == 0.0) {
            // the point is an epipole placed at the image center
            return 0.0;
        }
        return columnSign * (x * (w * x - 2.0 * ex) + y * (w * y - 2.0 * ey)) / (denominator * scale);
    }

    /**
     * Gets the point of the original image having a given angle and column.
     *
     * @param angle  angle in the pencil of the left image.
     * @param column column, without any offset.
     * @param result instance where the point in pixel coordinates is stored.
     * @return false if no point exists, in which case {@code result} is left unchanged, true otherwise.
     */
    boolean toPixel(final double angle, final double column, final Point2D result) {
        final var cos = Math.cos(angle);
        final var sin = Math.sin(angle);
        final var p1 = transfer[0] * cos + transfer[1] * sin;
        final var p2 = transfer[2] * cos + transfer[LAST_ELEMENT] * sin;
        final var lx = p1 * basisA[0] + p2 * basisB[0];
        final var ly = p1 * basisA[1] + p2 * basisB[1];
        final var lz = p1 * basisA[2] + p2 * basisB[2];

        final var ex = epipole[0];
        final var ey = epipole[1];
        final var w = epipole[2];
        final var epipoleNorm = Math.hypot(ex, ey);
        final var distance = columnSign * column * scale;
        if (w * distance + epipoleNorm <= 0.0) {
            // the column is at the epipole or behind it
            return false;
        }

        final var norm = Math.hypot(lx, ly);
        final var dx = ly / norm;
        final var dy = -lx / norm;
        // point of the line closest to the image center
        final var footX = -lz * lx / (norm * norm);
        final var footY = -lz * ly / (norm * norm);

        // position of the zero column along the line, avoiding cancellation when the epipole is far away
        final var projection = ex * dx + ey * dy;
        final var offset = projection < 0.0
                ? -(footX * footX + footY * footY) * w / (epipoleNorm - projection)
                : -(projection + epipoleNorm) / w;
        final var position = distance - offset;

        final var x = (footX + position * dx) / scale + HALF * width;
        final var y = (footY + position * dy) / scale + HALF * height;
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            // the line is at infinity, or it does not leave an epipole at infinity in this direction
            return false;
        }

        result.setInhomogeneousCoordinates(x, y);
        return true;
    }

    /**
     * Gets the number of rows per radian needed around an angle so that no pixel of this image is lost.
     *
     * @param angle angle in the pencil of the left image.
     * @return the number of rows per radian, or 0 if the half line does not cross the image.
     */
    double rowsPerRadian(final double angle) {
        if (arc != null && !arc.contains(angle)) {
            return 0.0;
        }

        final var cos = Math.cos(angle);
        final var sin = Math.sin(angle);
        final var p1 = transfer[0] * cos + transfer[1] * sin;
        final var p2 = transfer[2] * cos + transfer[LAST_ELEMENT] * sin;
        final var d1 = transfer[1] * cos - transfer[0] * sin;
        final var d2 = transfer[LAST_ELEMENT] * cos - transfer[2] * sin;
        final var lx = p1 * basisA[0] + p2 * basisB[0];
        final var ly = p1 * basisA[1] + p2 * basisB[1];
        final var lz = p1 * basisA[2] + p2 * basisB[2];
        final var dlx = d1 * basisA[0] + d2 * basisB[0];
        final var dly = d1 * basisA[1] + d2 * basisB[1];
        final var dlz = d1 * basisA[2] + d2 * basisB[2];

        final var squaredNorm = lx * lx + ly * ly;
        final var factor = (dlx * lx + dly * ly) / squaredNorm;
        var result = 0.0;
        for (final var corner : corners) {
            final var displacement = (dlx - factor * lx) * corner[0] + (dly - factor * ly) * corner[1]
                    + dlz - factor * lz;
            result = Math.max(result, Math.abs(displacement));
        }
        return result / (Math.sqrt(squaredNorm) * scale);
    }

    /**
     * Extends a range of columns with those of this image, which are reached at its corners and at its point closest to
     * the epipole.
     *
     * @param range minimum and maximum columns, which are updated.
     */
    void extendColumnRange(final double[] range) {
        for (final var corner : corners) {
            extend(range, column(corner[0], corner[1]));
        }

        final var w = epipole[2];
        if (w > 0.0) {
            final var halfWidth = HALF * scale * width;
            final var halfHeight = HALF * scale * height;
            extend(range, column(Math.clamp(epipole[0] / w, -halfWidth, halfWidth),
                    Math.clamp(epipole[1] / w, -halfHeight, halfHeight)));
        }
    }

    /**
     * Indicates whether the epipole is outside the image and the half line through the image center points to the left.
     *
     * @return true if the image would be upside down and reversed without correction.
     */
    boolean pointsLeft() {
        // the direction of the half line through the center is opposite to the epipole
        return arc != null && epipole[0] > 0.0;
    }

    /**
     * Gets the angle of a full turn equivalent to an angle.
     *
     * @param angle an angle, in radians.
     * @return the equivalent angle between 0 and 2 pi.
     */
    static double positiveAngle(final double angle) {
        final var result = angle % FULL_TURN;
        return result < 0.0 ? result + FULL_TURN : result;
    }

    /**
     * Computes the arc of half lines crossing the image, when the epipole is outside it.
     *
     * @return the arc.
     */
    private Arc computeArc() {
        // the arc is shorter than half a turn, hence it can be unwrapped around the angle of the center
        final var center = angle(0.0, 0.0);
        var minimum = 0.0;
        var maximum = 0.0;
        for (final var corner : corners) {
            final var difference = Math.IEEEremainder(angle(corner[0], corner[1]) - center, FULL_TURN);
            minimum = Math.min(minimum, difference);
            maximum = Math.max(maximum, difference);
        }
        return new Arc(center + minimum, maximum - minimum);
    }

    /**
     * Multiplies a vector by a point having a third coordinate equal to 1.
     *
     * @param vector vector.
     * @param x      horizontal coordinate of the point.
     * @param y      vertical coordinate of the point.
     * @return the dot product.
     */
    private static double dot(final double[] vector, final double x, final double y) {
        return vector[0] * x + vector[1] * y + vector[2];
    }

    /**
     * Extends a range with a value.
     *
     * @param range minimum and maximum, which are updated.
     * @param value value to be included.
     */
    private static void extend(final double[] range, final double value) {
        range[0] = Math.min(range[0], value);
        range[1] = Math.max(range[1], value);
    }

    /**
     * Arc of angles.
     *
     * @param start  first angle of the arc, in radians.
     * @param length length of the arc, in radians.
     */
    record Arc(double start, double length) {

        /**
         * Indicates whether an angle belongs to this arc.
         *
         * @param angle angle, in radians.
         * @return true if the angle belongs to the arc.
         */
        boolean contains(final double angle) {
            return positiveAngle(angle - start + ANGLE_TOLERANCE) <= length + 2.0 * ANGLE_TOLERANCE;
        }
    }
}
