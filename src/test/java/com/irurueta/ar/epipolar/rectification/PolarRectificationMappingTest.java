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

import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PolarRectificationMapping}, using a forward motion whose epipoles are at the image centers.
 */
class PolarRectificationMappingTest {

    /**
     * Width of the images.
     */
    private static final int WIDTH = 640;

    /**
     * Height of the images.
     */
    private static final int HEIGHT = 480;

    /**
     * Allowed error, in pixels.
     */
    private static final double PIXEL_ERROR = 1e-6;

    /**
     * Horizontal coordinate of a test point.
     */
    private static final double POINT_X = 100.0;

    /**
     * Vertical coordinate of a test point.
     */
    private static final double POINT_Y = 50.0;

    /**
     * Value of a result which must remain unchanged.
     */
    private static final double UNCHANGED = -7.0;

    /**
     * A row of the rectified image.
     */
    private static final double ROW = 10.0;

    /**
     * The epipole has no counterpart.
     *
     * @throws Exception never thrown.
     */
    @Test
    void toRectified_whenPointIsEpipole_returnsFalse() throws Exception {
        final var mapping = createMapping();
        final var result = new InhomogeneousPoint2D(UNCHANGED, UNCHANGED);

        assertFalse(mapping.toRectified(new InhomogeneousPoint2D(WIDTH / 2.0, HEIGHT / 2.0), result));
        assertUnchanged(result);
    }

    /**
     * A point at infinity has no counterpart.
     *
     * @throws Exception never thrown.
     */
    @Test
    void toRectified_whenPointIsAtInfinity_returnsFalse() throws Exception {
        final var mapping = createMapping();
        final var result = new InhomogeneousPoint2D(UNCHANGED, UNCHANGED);

        assertFalse(mapping.toRectified(new HomogeneousPoint2D(1.0, 1.0, 0.0), result));
        assertFalse(mapping.toRectified(new HomogeneousPoint2D(0.0, 1.0, 0.0), result));
        assertUnchanged(result);
    }

    /**
     * A point outside the image is mapped and can be recovered, using the same instance.
     *
     * @throws Exception never thrown.
     */
    @Test
    void toRectified_whenPointIsOutsideImage_canBeRecovered() throws Exception {
        final var mapping = createMapping();
        final var point = new InhomogeneousPoint2D(-POINT_X, -POINT_Y);

        assertTrue(mapping.toRectified(point, point));
        assertTrue(mapping.toOriginal(point, point));

        assertEquals(-POINT_X, point.getInhomX(), PIXEL_ERROR);
        assertEquals(-POINT_Y, point.getInhomY(), PIXEL_ERROR);
    }

    /**
     * Columns are distances to the epipole.
     *
     * @throws Exception never thrown.
     */
    @Test
    void toRectified_whenEpipoleAtCenter_columnIsDistanceToEpipole() throws Exception {
        final var mapping = createMapping();
        final var result = new InhomogeneousPoint2D();

        assertTrue(mapping.toRectified(new InhomogeneousPoint2D(POINT_X, POINT_Y), result));

        assertEquals(Math.hypot(POINT_X - WIDTH / 2.0, POINT_Y - HEIGHT / 2.0), result.getInhomX(), PIXEL_ERROR);
    }

    /**
     * Columns at the epipole or behind it have no counterpart.
     *
     * @throws Exception never thrown.
     */
    @Test
    void toOriginal_whenColumnIsNotBeyondEpipole_returnsFalse() throws Exception {
        final var mapping = createMapping();
        final var result = new InhomogeneousPoint2D(UNCHANGED, UNCHANGED);

        assertFalse(mapping.toOriginal(new InhomogeneousPoint2D(-1.0, ROW), result));
        assertFalse(mapping.toOriginal(new InhomogeneousPoint2D(0.0, ROW), result));
        assertUnchanged(result);
    }

    /**
     * A rectified point at infinity has no counterpart.
     *
     * @throws Exception never thrown.
     */
    @Test
    void toOriginal_whenPointIsAtInfinity_returnsFalse() throws Exception {
        final var mapping = createMapping();
        final var result = new InhomogeneousPoint2D(UNCHANGED, UNCHANGED);

        assertFalse(mapping.toOriginal(new HomogeneousPoint2D(1.0, 1.0, 0.0), result));
        assertFalse(mapping.toOriginal(new HomogeneousPoint2D(0.0, 1.0, 0.0), result));
        assertUnchanged(result);
    }

    /**
     * Creates the left mapping of a forward motion.
     *
     * @return the mapping.
     * @throws Exception never thrown.
     */
    private static RectificationMapping createMapping() throws Exception {
        // fundamental matrix [e]x, where e is the image center
        final var matrix = new Matrix(3, 3);
        matrix.setElementAt(0, 1, -1.0);
        matrix.setElementAt(1, 0, 1.0);
        matrix.setElementAt(0, 2, HEIGHT / 2.0);
        matrix.setElementAt(2, 0, -HEIGHT / 2.0);
        matrix.setElementAt(1, 2, -WIDTH / 2.0);
        matrix.setElementAt(2, 1, WIDTH / 2.0);
        final var rectifier = new PolarRectifier();
        rectifier.setFundamentalMatrix(new FundamentalMatrix(matrix));
        rectifier.setLeftImageSize(WIDTH, HEIGHT);
        rectifier.setRightImageSize(WIDTH, HEIGHT);

        final var result = rectifier.rectify().getLeftMapping();
        assertTrue(result instanceof PolarRectificationMapping);
        return result;
    }

    /**
     * Checks that a result has not been written.
     *
     * @param result result.
     */
    private static void assertUnchanged(final Point2D result) {
        assertEquals(UNCHANGED, result.getInhomX(), 0.0);
        assertEquals(UNCHANGED, result.getInhomY(), 0.0);
    }
}
