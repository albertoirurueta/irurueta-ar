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

import java.util.Arrays;

/**
 * Relation between the angles of the half lines of the pencil of the left image and the rows of a polar rectification.
 * Both images share the same table, so that corresponding points have the same row.
 * <p>
 * Each row covers the angle needed so that no pixel of any image is lost, and rows are linearly interpolated.
 */
final class PolarRowTable {

    /**
     * Largest number of rows of a table.
     */
    private static final int MAX_ROWS = 4_194_304;

    /**
     * Initial capacity of the table.
     */
    private static final int INITIAL_CAPACITY = 1024;

    /**
     * Smallest distance to the start of an arc which is considered, in radians.
     */
    private static final double ANGLE_TOLERANCE = 1e-12;

    /**
     * Factor to obtain half of a length or angle.
     */
    private static final double HALF = 0.5;

    /**
     * Angle of the first row.
     */
    private final double start;

    /**
     * Angle covered by all rows.
     */
    private final double range;

    /**
     * Increasing angle of each row, measured from {@link #start}. The first value is 0 and the last one is
     * {@link #range}.
     */
    private final double[] angles;

    /**
     * Constructor.
     *
     * @param left  left image.
     * @param right right image.
     * @throws RectificationException if the table would have too many rows.
     */
    PolarRowTable(final PolarImage left, final PolarImage right) throws RectificationException {
        final var span = span(left.getArc(), right.getArc());
        start = span.start();
        range = span.length();
        angles = computeAngles(left, right);
    }

    /**
     * Gets the number of rows.
     *
     * @return the number of rows.
     */
    int getHeight() {
        return angles.length - 1;
    }

    /**
     * Gets the row of an angle. Angles outside the range of the table are extrapolated from its closest end.
     *
     * @param angle angle in the pencil of the left image.
     * @return the row.
     */
    double row(final double angle) {
        var relative = PolarImage.positiveAngle(angle - start);
        if (relative - range > PolarImage.FULL_TURN - relative) {
            relative -= PolarImage.FULL_TURN;
        }

        final var found = Arrays.binarySearch(angles, relative);
        final var index = segment(found >= 0 ? found : -found - 2);
        return index + (relative - angles[index]) / (angles[index + 1] - angles[index]);
    }

    /**
     * Gets the angle of a row.
     *
     * @param row row, which may be fractional.
     * @return the angle in the pencil of the left image.
     */
    double angle(final double row) {
        final var index = segment((int) Math.floor(row));
        return start + angles[index] + (row - index) * (angles[index + 1] - angles[index]);
    }

    /**
     * Limits an index to those of the segments of the table.
     *
     * @param index index of a segment.
     * @return the limited index.
     */
    private int segment(final int index) {
        return Math.clamp(index, 0, angles.length - 2);
    }

    /**
     * Computes the angle of each row.
     *
     * @param left  left image.
     * @param right right image.
     * @return the angles, measured from the start.
     * @throws RectificationException if there would be too many rows.
     */
    private double[] computeAngles(final PolarImage left, final PolarImage right) throws RectificationException {
        var result = new double[INITIAL_CAPACITY];
        var size = 1;
        var current = 0.0;
        while (current < range) {
            if (size > MAX_ROWS) {
                throw new RectificationException("Rectified images would have too many rows");
            }
            if (size == result.length) {
                result = Arrays.copyOf(result, 2 * size);
            }
            current = next(left, right, current);
            result[size] = current;
            size++;
        }
        return Arrays.copyOf(result, size);
    }

    /**
     * Computes the angle of the row following another one.
     *
     * @param left    left image.
     * @param right   right image.
     * @param current angle of a row, measured from the start.
     * @return angle of the following row, measured from the start.
     */
    private double next(final PolarImage left, final PolarImage right, final double current) {
        final var angle = start + current;
        final var rows = Math.max(1.0, Math.max(left.rowsPerRadian(angle), right.rowsPerRadian(angle)));

        // a step must not jump into an arc, where more rows might be needed
        final var step = Math.min(1.0 / rows,
                Math.min(distanceToArc(left.getArc(), angle), distanceToArc(right.getArc(), angle)));

        final var remaining = range - current;
        if (remaining <= step) {
            return range;
        }
        // the last two rows are balanced, so that the last one does not become too thin
        return current + (remaining < 2.0 * step ? HALF * remaining : step);
    }

    /**
     * Gets the angle to be turned to reach the start of an arc.
     *
     * @param arc   an arc, or null.
     * @param angle current angle.
     * @return the distance, or infinity if there is no arc or the angle is already at its start.
     */
    private static double distanceToArc(final PolarImage.Arc arc, final double angle) {
        if (arc == null) {
            return Double.POSITIVE_INFINITY;
        }
        final var distance = PolarImage.positiveAngle(arc.start() - angle);
        return distance > ANGLE_TOLERANCE ? distance : Double.POSITIVE_INFINITY;
    }

    /**
     * Gets the arc of angles covered by the table.
     *
     * @param left  arc of the left image, or null if it covers a full turn.
     * @param right arc of the right image, or null if it covers a full turn.
     * @return the arc covered by the table.
     */
    private static PolarImage.Arc span(final PolarImage.Arc left, final PolarImage.Arc right) {
        if (left == null) {
            return fullTurn(right);
        }
        if (right == null) {
            return fullTurn(left);
        }

        // the range is what remains after removing the largest gap which is not covered by any arc
        var result = new PolarImage.Arc(0.0, PolarImage.FULL_TURN);
        var largest = 0.0;
        for (final var arc : new PolarImage.Arc[]{left, right}) {
            final var end = arc.start() + arc.length();
            final var gap = gapAfter(end, left, right);
            if (gap > largest) {
                largest = gap;
                result = new PolarImage.Arc(end + gap, PolarImage.FULL_TURN - gap);
            }
        }
        return result;
    }

    /**
     * Gets a full turn which does not split the arc of the other image.
     *
     * @param other arc of the image which does not cover a full turn, or null.
     * @return a full turn starting opposite to the middle of the arc, or at 0 when there is no arc.
     */
    private static PolarImage.Arc fullTurn(final PolarImage.Arc other) {
        final var start = other != null ? other.start() + HALF * other.length() + Math.PI : 0.0;
        return new PolarImage.Arc(start, PolarImage.FULL_TURN);
    }

    /**
     * Gets the length of the gap not covered by any arc which starts at the end of one of them.
     *
     * @param end   end of one arc.
     * @param left  arc of the left image.
     * @param right arc of the right image.
     * @return the length of the gap, or 0 if the other arc covers the end.
     */
    private static double gapAfter(final double end, final PolarImage.Arc left, final PolarImage.Arc right) {
        var result = PolarImage.FULL_TURN;
        for (final var arc : new PolarImage.Arc[]{left, right}) {
            if (PolarImage.positiveAngle(end - arc.start()) < arc.length() - ANGLE_TOLERANCE) {
                return 0.0;
            }
            result = Math.min(result, PolarImage.positiveAngle(arc.start() - end));
        }
        return result;
    }
}
