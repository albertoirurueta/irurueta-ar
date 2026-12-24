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
 * Rectification mapping of one image of a polar rectification, where each row of the rectified image is a half line
 * leaving the epipole and columns are distances along it. Both images of a pair share the same table of rows.
 * <p>
 * The epipole itself, and the columns at it or behind it, have no counterpart.
 */
final class PolarRectificationMapping implements RectificationMapping {

    /**
     * Geometry of the image.
     */
    private final PolarImage image;

    /**
     * Table of rows shared by both images.
     */
    private final PolarRowTable table;

    /**
     * Column of the image geometry which is placed at the first column of the rectified image.
     */
    private final double firstColumn;

    /**
     * Width of the rectified image, in pixels.
     */
    private final int width;

    /**
     * Indicates whether rows and columns are reversed.
     */
    private final boolean reversed;

    /**
     * Constructor.
     *
     * @param image       geometry of the image.
     * @param table       table of rows.
     * @param firstColumn column of the image geometry placed at the first column of the rectified image.
     * @param width       width of the rectified image, in pixels.
     * @param reversed    true to reverse rows and columns.
     */
    PolarRectificationMapping(final PolarImage image, final PolarRowTable table, final double firstColumn,
                              final int width, final boolean reversed) {
        this.image = image;
        this.table = table;
        this.firstColumn = firstColumn;
        this.width = width;
        this.reversed = reversed;
    }

    /**
     * {@inheritDoc}
     */
    @Override
    public boolean toRectified(final Point2D original, final Point2D result) {
        final var x = image.normalizeX(original.getInhomX());
        final var y = image.normalizeY(original.getInhomY());
        if (!Double.isFinite(x) || !Double.isFinite(y) || image.isEpipole(x, y)) {
            return false;
        }

        final var row = table.row(image.angle(x, y));
        final var column = image.column(x, y) - firstColumn;
        result.setInhomogeneousCoordinates(reversed ? width - column : column,
                reversed ? table.getHeight() - row : row);
        return true;
    }

    /**
     * {@inheritDoc}
     */
    @Override
    public boolean toOriginal(final Point2D rectified, final Point2D result) {
        final var x = rectified.getInhomX();
        final var y = rectified.getInhomY();
        if (!Double.isFinite(x) || !Double.isFinite(y)) {
            return false;
        }

        final var column = reversed ? width - x : x;
        final var row = reversed ? table.getHeight() - y : y;
        return image.toPixel(table.angle(row), column + firstColumn, result);
    }
}
