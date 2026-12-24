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
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;

/**
 * Rectification mapping defined by a homography, as used by planar rectification methods.
 * <p>
 * The provided transformation takes points of the original image into the rectified image, and its inverse takes them
 * back. Both are copied when the instance is created, so instances are immutable.
 * <p>
 * A point has no counterpart when the homography sends it to the line at infinity.
 */
public final class HomographyRectificationMapping implements RectificationMapping {

    /**
     * A mapped point is considered to be at infinity when the absolute value of its homogeneous coordinate w is not
     * larger than this fraction of the largest absolute value of its coordinates x and y.
     */
    private static final double INFINITY_THRESHOLD = 1e-12;

    /**
     * 3x3 matrix of the homography from the original image to the rectified image.
     */
    private final Matrix forward;

    /**
     * Inverse of {@link #forward}, kept so that it is computed only once.
     */
    private final Matrix backward;

    /**
     * Constructor.
     *
     * @param transformation homography from the original image to the rectified image.
     * @throws AlgebraException     if the transformation cannot be inverted.
     * @throws NullPointerException if the transformation is null.
     */
    public HomographyRectificationMapping(final ProjectiveTransformation2D transformation) throws AlgebraException {
        forward = transformation.asMatrix();
        backward = Utils.inverse(forward);
    }

    /**
     * Gets the homography from the original image to the rectified image.
     *
     * @return a new copy of the homography.
     */
    public ProjectiveTransformation2D getTransformation() {
        // the transformation keeps and rescales the provided matrix, hence a copy is given to it
        return new ProjectiveTransformation2D(new Matrix(forward));
    }

    /**
     * {@inheritDoc}
     */
    @Override
    public boolean toRectified(final Point2D original, final Point2D result) {
        return map(forward, original, result);
    }

    /**
     * {@inheritDoc}
     */
    @Override
    public boolean toOriginal(final Point2D rectified, final Point2D result) {
        return map(backward, rectified, result);
    }

    /**
     * Maps a point using a 3x3 homography matrix, without allocating any instance.
     *
     * @param h      homography matrix.
     * @param point  point to be mapped.
     * @param result instance where the mapped point is stored. It may be the same instance as {@code point}.
     * @return false if the point is mapped to infinity, in which case {@code result} is left unchanged, true otherwise.
     */
    private static boolean map(final Matrix h, final Point2D point, final Point2D result) {
        final var x = point.getHomX();
        final var y = point.getHomY();
        final var w = point.getHomW();

        final var mappedX = h.getElementAt(0, 0) * x + h.getElementAt(0, 1) * y + h.getElementAt(0, 2) * w;
        final var mappedY = h.getElementAt(1, 0) * x + h.getElementAt(1, 1) * y + h.getElementAt(1, 2) * w;
        final var mappedW = h.getElementAt(2, 0) * x + h.getElementAt(2, 1) * y + h.getElementAt(2, 2) * w;

        if (Math.abs(mappedW) <= INFINITY_THRESHOLD * Math.max(Math.abs(mappedX), Math.abs(mappedY))) {
            return false;
        }

        result.setInhomogeneousCoordinates(mappedX / mappedW, mappedY / mappedW);
        return true;
    }
}
