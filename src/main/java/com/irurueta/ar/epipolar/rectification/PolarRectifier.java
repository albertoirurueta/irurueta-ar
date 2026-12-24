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
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.estimators.NotReadyException;

/**
 * Rectifies a pair of images using the polar method of Pollefeys et al., which works for any camera motion, including
 * the cases where an epipole is inside its image, such as forward motion.
 * <p>
 * Each row of the rectified images is a half line leaving the epipole, and columns are distances along it. Rows are
 * spaced so that no pixel of any image is lost, hence the size of the rectified images remains bounded wherever the
 * epipoles are. Mappings are not homographies.
 * <p>
 * The epipolar geometry does not determine which half of an epipolar line matches which half of the other one. That is
 * taken from the cameras if they are provided, else from the matched points if provided, else it is assumed that the
 * relative roll of both views is below 90 degrees.
 */
public class PolarRectifier extends Rectifier {

    /**
     * Constructor.
     */
    public PolarRectifier() {
        super();
    }

    /**
     * {@inheritDoc}
     */
    @Override
    public RectifierMethod getMethod() {
        return RectifierMethod.POLAR;
    }

    /**
     * Computes the rectification of the pair of images.
     *
     * @return the rectification.
     * @throws NotReadyException      if not enough data has been provided.
     * @throws RectificationException if the computation fails for numerical reasons, or the rectified images would have
     *                                too many rows.
     */
    @Override
    public Rectification rectify() throws NotReadyException, RectificationException {
        final var pencil = createPencil();
        final var left = new PolarImage(pencil.left(), new double[]{1.0, 0.0, 0.0, 1.0});
        final var right = new PolarImage(pencil.right(), transfer(pencil));
        final var table = new PolarRowTable(left, right);

        // minimum and maximum columns of both images
        final var columns = new double[]{Double.MAX_VALUE, -Double.MAX_VALUE};
        left.extendColumnRange(columns);
        right.extendColumnRange(columns);
        final var width = (int) Math.ceil(columns[1] - columns[0]);

        final var reversed = left.pointsLeft();
        return new Rectification(getMethod(),
                new PolarRectificationMapping(left, table, columns[0], width, reversed),
                new PolarRectificationMapping(right, table, columns[0], width, reversed),
                width, table.getHeight());
    }

    /**
     * Gets the matrix relating the half lines of both images.
     *
     * @param pencil pencils of epipolar lines.
     * @return the 2x2 matrix in row order.
     * @throws RectificationException if the computation fails for numerical reasons.
     */
    private double[] transfer(final EpipolarPencil pencil) throws RectificationException {
        final var orientation = new PolarOrientation(pencil);
        final var leftCamera = getLeftCamera();
        try {
            return leftCamera != null
                    ? orientation.fromCameras(leftCamera, getRightCamera())
                    : orientation.fromMatches(getLeftPoints(), getRightPoints());
        } catch (final AlgebraException | CameraException e) {
            throw new RectificationException(e);
        }
    }
}
