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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.ProjectiveTransformation2D;

/**
 * Common frame of the two rectified images of a planar rectification. It contains the computations shared by the planar
 * methods.
 * <p>
 * Both homographies are translated by the same offsets, so that the bounding box of the eight mapped corners of the
 * original images starts at the origin. Hence, both rectified images have the same size and rows are preserved.
 */
final class PlanarFrame {

    /**
     * Number of homogeneous coordinates of a 2D point.
     */
    private static final int SIZE = 3;

    /**
     * Position of the minimum horizontal coordinate in the array of bounds.
     */
    private static final int MIN_X = 0;

    /**
     * Position of the minimum vertical coordinate in the array of bounds.
     */
    private static final int MIN_Y = 1;

    /**
     * Position of the maximum horizontal coordinate in the array of bounds.
     */
    private static final int MAX_X = 2;

    /**
     * Position of the maximum vertical coordinate in the array of bounds.
     */
    private static final int MAX_Y = 3;

    /**
     * Translated homography of the left image.
     */
    private final Matrix leftHomography;

    /**
     * Translated homography of the right image.
     */
    private final Matrix rightHomography;

    /**
     * Horizontal translation applied to both homographies, in rectified pixels.
     */
    private final double offsetX;

    /**
     * Vertical translation applied to both homographies, in rectified pixels.
     */
    private final double offsetY;

    /**
     * Width of both rectified images, in pixels.
     */
    private final int width;

    /**
     * Height of both rectified images, in pixels.
     */
    private final int height;

    /**
     * Constructor.
     *
     * @param leftHomography  3x3 homography of the left image, from pixels to rectified pixels. It is not modified.
     * @param rightHomography 3x3 homography of the right image, from pixels to rectified pixels. It is not modified.
     * @param pencil          pencils of epipolar lines, providing the sizes of both images.
     * @throws RectificationException if any homography sends a point of its image to infinity, or the size of the
     *                                rectified images cannot be represented.
     */
    PlanarFrame(final Matrix leftHomography, final Matrix rightHomography, final EpipolarPencil pencil)
            throws RectificationException {
        // minimum x, minimum y, maximum x and maximum y
        final var bounds = new double[]{Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
        extend(bounds, leftHomography, pencil.left());
        extend(bounds, rightHomography, pencil.right());

        width = size(bounds[MAX_X] - bounds[MIN_X]);
        height = size(bounds[MAX_Y] - bounds[MIN_Y]);
        offsetX = -bounds[MIN_X];
        offsetY = -bounds[MIN_Y];

        try {
            final var translation = Matrix.identity(SIZE, SIZE);
            translation.setElementAt(0, 2, offsetX);
            translation.setElementAt(1, 2, offsetY);
            this.leftHomography = translation.multiplyAndReturnNew(leftHomography);
            this.rightHomography = translation.multiplyAndReturnNew(rightHomography);
        } catch (final WrongSizeException e) {
            throw new RectificationException(e);
        }
    }

    /**
     * Checks that both epipoles are outside their images, which is required by planar rectification.
     *
     * @param pencil pencils of epipolar lines.
     * @throws EpipoleInsideImageException if any epipole is inside its image.
     */
    static void requireEpipolesOutside(final EpipolarPencil pencil) throws EpipoleInsideImageException {
        if (pencil.left().isEpipoleInside() || pencil.right().isEpipoleInside()) {
            throw new EpipoleInsideImageException("An epipole is inside its image");
        }
    }

    /**
     * Gets the horizontal translation applied to both homographies.
     *
     * @return the horizontal offset, in rectified pixels.
     */
    double getOffsetX() {
        return offsetX;
    }

    /**
     * Gets the vertical translation applied to both homographies.
     *
     * @return the vertical offset, in rectified pixels.
     */
    double getOffsetY() {
        return offsetY;
    }

    /**
     * Gets the width of both rectified images.
     *
     * @return the width, in pixels.
     */
    int getWidth() {
        return width;
    }

    /**
     * Gets the height of both rectified images.
     *
     * @return the height, in pixels.
     */
    int getHeight() {
        return height;
    }

    /**
     * Creates the mapping of the left image.
     *
     * @return the mapping of the left image.
     * @throws RectificationException if the homography cannot be inverted.
     */
    HomographyRectificationMapping createLeftMapping() throws RectificationException {
        return mapping(leftHomography);
    }

    /**
     * Creates the mapping of the right image.
     *
     * @return the mapping of the right image.
     * @throws RectificationException if the homography cannot be inverted.
     */
    HomographyRectificationMapping createRightMapping() throws RectificationException {
        return mapping(rightHomography);
    }

    /**
     * Extends a bounding box with the mapped corners of an image.
     *
     * @param bounds     minimum x, minimum y, maximum x and maximum y, which are updated.
     * @param homography homography of the image.
     * @param view       image.
     * @throws RectificationException if the line sent to infinity by the homography intersects the image.
     */
    private static void extend(final double[] bounds, final Matrix homography, final EpipolarPencil.View view)
            throws RectificationException {
        final var cornersX = new double[]{0.0, view.getWidth(), view.getWidth(), 0.0};
        final var cornersY = new double[]{0.0, 0.0, view.getHeight(), view.getHeight()};
        var sign = 0.0;
        for (var i = 0; i < cornersX.length; i++) {
            final var x = cornersX[i];
            final var y = cornersY[i];
            final var w = row(homography, 2, x, y);
            // the image is convex, hence it misses the line at infinity when w has the same sign at all corners
            if (w == 0.0 || w * sign < 0.0) {
                throw new RectificationException("The line sent to infinity intersects an image");
            }
            sign = Math.signum(w);

            final var mappedX = row(homography, 0, x, y) / w;
            final var mappedY = row(homography, 1, x, y) / w;
            bounds[MIN_X] = Math.min(bounds[MIN_X], mappedX);
            bounds[MIN_Y] = Math.min(bounds[MIN_Y], mappedY);
            bounds[MAX_X] = Math.max(bounds[MAX_X], mappedX);
            bounds[MAX_Y] = Math.max(bounds[MAX_Y], mappedY);
        }
    }

    /**
     * Multiplies a row of a homography by a point.
     *
     * @param homography homography.
     * @param row        row to be used.
     * @param x          horizontal coordinate of the point.
     * @param y          vertical coordinate of the point.
     * @return the homogeneous coordinate of the mapped point corresponding to the row.
     */
    private static double row(final Matrix homography, final int row, final double x, final double y) {
        return homography.getElementAt(row, 0) * x + homography.getElementAt(row, 1) * y
                + homography.getElementAt(row, 2);
    }

    /**
     * Converts the length of a side of the bounding box into a size in pixels.
     *
     * @param length length of the side.
     * @return the size, in pixels.
     * @throws RectificationException if the size cannot be represented.
     */
    private static int size(final double length) throws RectificationException {
        final var result = Math.ceil(length);
        // also rejects values which are not a number
        if (!(result >= 1.0 && result <= Integer.MAX_VALUE)) {
            throw new RectificationException("The size of the rectified images cannot be represented");
        }
        return (int) result;
    }

    /**
     * Creates the mapping of a homography.
     *
     * @param homography 3x3 homography matrix.
     * @return the mapping.
     * @throws RectificationException if the homography cannot be inverted.
     */
    private static HomographyRectificationMapping mapping(final Matrix homography) throws RectificationException {
        try {
            // the transformation keeps and rescales the provided matrix, hence a copy is given to it
            return new HomographyRectificationMapping(new ProjectiveTransformation2D(new Matrix(homography)));
        } catch (final AlgebraException e) {
            throw new RectificationException(e);
        }
    }
}
