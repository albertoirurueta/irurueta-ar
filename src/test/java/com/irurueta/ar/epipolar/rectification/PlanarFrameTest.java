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
import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.InhomogeneousPoint2D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PlanarFrame}.
 */
class PlanarFrameTest {

    /**
     * Width of the images.
     */
    private static final int WIDTH = 640;

    /**
     * Height of the images.
     */
    private static final int HEIGHT = 480;

    /**
     * Number of rows and columns of a homography.
     */
    private static final int SIZE = 3;

    /**
     * Horizontal translation of a homography.
     */
    private static final double TRANSLATION_X = 30.0;

    /**
     * Vertical translation of a homography.
     */
    private static final double TRANSLATION_Y = -20.0;

    /**
     * Scale which makes the size of the rectified images too large.
     */
    private static final double HUGE_SCALE = 1e10;

    /**
     * Allowed error.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Coordinates of an epipole at the center of the images.
     */
    private static final double[] INSIDE = {320.0, 240.0, 1.0};

    /**
     * Coordinates of an epipole outside the images.
     */
    private static final double[] OUTSIDE = {10000.0, 240.0, 1.0};

    /**
     * Coordinates of the epipoles of a horizontal translation.
     */
    private static final double[] AT_INFINITY = {1.0, 0.0, 0.0};

    /**
     * With epipoles outside both images nothing is thrown.
     *
     * @throws Exception never thrown.
     */
    @Test
    void requireEpipolesOutside_whenBothAreOutside_doesNotThrow() throws Exception {
        final var pencil = createPencil(OUTSIDE, OUTSIDE);

        assertDoesNotThrow(() -> PlanarFrame.requireEpipolesOutside(pencil));
    }

    /**
     * An epipole inside the left image is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void requireEpipolesOutside_whenLeftIsInside_throwsEpipoleInsideImageException() throws Exception {
        final var pencil = createPencil(INSIDE, OUTSIDE);

        assertThrows(EpipoleInsideImageException.class, () -> PlanarFrame.requireEpipolesOutside(pencil));
    }

    /**
     * An epipole inside the right image is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void requireEpipolesOutside_whenRightIsInside_throwsEpipoleInsideImageException() throws Exception {
        final var pencil = createPencil(OUTSIDE, INSIDE);

        assertThrows(EpipoleInsideImageException.class, () -> PlanarFrame.requireEpipolesOutside(pencil));
    }

    /**
     * Both homographies are translated so that the mapped corners start at the origin.
     *
     * @throws Exception never thrown.
     */
    @Test
    void constructor_whenHomographiesAreTranslated_computesOffsetsAndSize() throws Exception {
        final var translated = Matrix.identity(SIZE, SIZE);
        translated.setElementAt(0, 2, TRANSLATION_X);
        translated.setElementAt(1, 2, TRANSLATION_Y);

        final var frame = new PlanarFrame(Matrix.identity(SIZE, SIZE), translated,
                createPencil(AT_INFINITY, AT_INFINITY));

        assertEquals(0.0, frame.getOffsetX(), ABSOLUTE_ERROR);
        assertEquals(-TRANSLATION_Y, frame.getOffsetY(), ABSOLUTE_ERROR);
        assertEquals((int) (WIDTH + TRANSLATION_X), frame.getWidth());
        assertEquals((int) (HEIGHT - TRANSLATION_Y), frame.getHeight());
        final var point = new InhomogeneousPoint2D();
        assertTrue(frame.createRightMapping().toRectified(new InhomogeneousPoint2D(), point));
        assertEquals(TRANSLATION_X, point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, point.getInhomY(), ABSOLUTE_ERROR);
        assertTrue(frame.createLeftMapping().toRectified(new InhomogeneousPoint2D(), point));
        assertEquals(-TRANSLATION_Y, point.getInhomY(), ABSOLUTE_ERROR);
    }

    /**
     * A line sent to infinity crossing an image is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void constructor_whenLineAtInfinityCrossesImage_throwsRectificationException() throws Exception {
        final var homography = Matrix.identity(SIZE, SIZE);
        homography.setElementAt(2, 0, 1.0);
        homography.setElementAt(2, 2, -WIDTH / 2.0);
        final var pencil = createPencil(AT_INFINITY, AT_INFINITY);

        assertThrows(RectificationException.class,
                () -> new PlanarFrame(homography, Matrix.identity(SIZE, SIZE), pencil));
    }

    /**
     * A line sent to infinity through a corner of an image is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void constructor_whenLineAtInfinityTouchesImage_throwsRectificationException() throws Exception {
        final var homography = Matrix.identity(SIZE, SIZE);
        homography.setElementAt(2, 0, 1.0);
        homography.setElementAt(2, 2, 0.0);
        final var pencil = createPencil(AT_INFINITY, AT_INFINITY);

        assertThrows(RectificationException.class,
                () -> new PlanarFrame(Matrix.identity(SIZE, SIZE), homography, pencil));
    }

    /**
     * A size which does not fit in an integer is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void constructor_whenSizeIsTooLarge_throwsRectificationException() throws Exception {
        final var homography = Matrix.identity(SIZE, SIZE);
        homography.setElementAt(0, 0, HUGE_SCALE);
        final var pencil = createPencil(AT_INFINITY, AT_INFINITY);

        assertThrows(RectificationException.class, () -> new PlanarFrame(homography, homography, pencil));
    }

    /**
     * An empty rectified image is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void constructor_whenImagesCollapse_throwsRectificationException() throws Exception {
        final var homography = new Matrix(SIZE, SIZE);
        homography.setElementAt(2, 2, 1.0);
        final var pencil = createPencil(AT_INFINITY, AT_INFINITY);

        assertThrows(RectificationException.class, () -> new PlanarFrame(homography, homography, pencil));
    }

    /**
     * A homography without inverse has no mappings.
     *
     * @throws Exception never thrown.
     */
    @Test
    void createLeftMapping_whenHomographyIsSingular_throwsRectificationException() throws Exception {
        final var homography = createSingularHomography();

        final var frame = new PlanarFrame(homography, homography, createPencil(AT_INFINITY, AT_INFINITY));

        assertThrows(RectificationException.class, frame::createLeftMapping);
    }

    /**
     * A homography without inverse has no mappings.
     *
     * @throws Exception never thrown.
     */
    @Test
    void createRightMapping_whenHomographyIsSingular_throwsRectificationException() throws Exception {
        final var homography = createSingularHomography();

        final var frame = new PlanarFrame(homography, homography, createPencil(AT_INFINITY, AT_INFINITY));

        assertThrows(RectificationException.class, frame::createRightMapping);
    }

    /**
     * Creates a homography which maps both coordinates to the horizontal one.
     *
     * @return a singular matrix.
     * @throws AlgebraException never thrown.
     */
    private static Matrix createSingularHomography() throws AlgebraException {
        final var result = Matrix.identity(SIZE, SIZE);
        result.setElementAt(1, 0, 1.0);
        result.setElementAt(1, 1, 0.0);
        return result;
    }

    /**
     * Creates the pencils of a pair of images with the given epipoles.
     *
     * @param left  epipole of the left image.
     * @param right epipole of the right image.
     * @return the pencils.
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    private static EpipolarPencil createPencil(final double[] left, final double[] right)
            throws AlgebraException, EpipolarException {
        // when both epipoles are equal the matrix is skew, otherwise [e']x [e]x has e and e' as its null vectors
        final var matrix = left == right
                ? Utils.skewMatrix(left)
                : Utils.skewMatrix(right).multiplyAndReturnNew(Utils.skewMatrix(left));
        return new EpipolarPencil(new FundamentalMatrix(matrix), WIDTH, HEIGHT, WIDTH, HEIGHT);
    }
}
