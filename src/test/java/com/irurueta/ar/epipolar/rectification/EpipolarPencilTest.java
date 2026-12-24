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
import com.irurueta.geometry.NotAvailableException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link EpipolarPencil}.
 */
class EpipolarPencilTest {

    /**
     * Width of the left image.
     */
    private static final int WIDTH = 640;

    /**
     * Height of the left image.
     */
    private static final int HEIGHT = 480;

    /**
     * Width of the right image.
     */
    private static final int RIGHT_WIDTH = 800;

    /**
     * Height of the right image.
     */
    private static final int RIGHT_HEIGHT = 600;

    /**
     * Allowed error.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Horizontal coordinate of a test point.
     */
    private static final double POINT_X = 100.0;

    /**
     * Vertical coordinate of a test point.
     */
    private static final double POINT_Y = 50.0;

    /**
     * Horizontal coordinate of the right epipole used in correspondence tests.
     */
    private static final double EPIPOLE_X = 1200.0;

    /**
     * Vertical coordinate of the right epipole used in correspondence tests.
     */
    private static final double EPIPOLE_Y = 100.0;

    /**
     * Horizontal displacement of the homography used in correspondence tests.
     */
    private static final double SHIFT_X = 30.0;

    /**
     * Vertical displacement of the homography used in correspondence tests.
     */
    private static final double SHIFT_Y = -20.0;

    /**
     * Half of the diagonal of the left image.
     */
    private static final double HALF_DIAGONAL = 400.0;

    /**
     * Error added to an element of a fundamental matrix.
     */
    private static final double TINY_ERROR = 1e-13;

    /**
     * Allowed error when a fundamental matrix is not exact.
     */
    private static final double LARGE_ERROR = 1e-6;

    /**
     * Number of corners of an image.
     */
    private static final int CORNERS = 4;

    /**
     * A fundamental matrix without internal matrix cannot be used.
     */
    @Test
    void constructor_whenMatrixIsNotAvailable_throwsRectificationException() {
        final var matrix = new FundamentalMatrix();

        assertThrows(RectificationException.class,
                () -> new EpipolarPencil(matrix, WIDTH, HEIGHT, RIGHT_WIDTH, RIGHT_HEIGHT));
    }

    /**
     * The provided matrix is not modified.
     *
     * @throws AlgebraException      never thrown.
     * @throws EpipolarException     never thrown.
     * @throws NotAvailableException never thrown.
     */
    @Test
    void constructor_whenCalled_doesNotModifyMatrix()
            throws AlgebraException, EpipolarException, NotAvailableException {
        final var internalMatrix = skew(EPIPOLE_X, EPIPOLE_Y, 1.0);
        final var matrix = new FundamentalMatrix(internalMatrix);

        assertNotNull(new EpipolarPencil(matrix, WIDTH, HEIGHT, RIGHT_WIDTH, RIGHT_HEIGHT));

        assertEquals(internalMatrix, matrix.getInternalMatrix());
        assertFalse(matrix.isNormalized());
        assertFalse(matrix.areEpipolesAvailable());
    }

    /**
     * A valid fundamental matrix with tiny errors, such as the ones of a matrix which has been stored with a limited
     * number of decimals, is accepted, although normalizing coordinates makes its errors larger.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void constructor_whenMatrixHasTinyErrors_keepsEpipoles() throws AlgebraException, EpipolarException {
        final var matrix = correspondenceMatrix();
        matrix.multiplyByScalar(1.0 / Utils.normF(matrix));
        final var expected = create(matrix);
        matrix.setElementAt(0, 0, matrix.getElementAt(0, 0) + TINY_ERROR);

        final var pencil = create(matrix);

        assertArrayEquals(expected.left().getEpipole(), pencil.left().getEpipole(), LARGE_ERROR);
        assertArrayEquals(expected.right().getEpipole(), pencil.right().getEpipole(), LARGE_ERROR);
    }

    /**
     * The normalized fundamental matrix has unit norm, and both epipoles are its null vectors.
     *
     * @throws AlgebraException      never thrown.
     * @throws EpipolarException     never thrown.
     * @throws NotAvailableException never thrown.
     */
    @Test
    void getFundamentalMatrix_whenCalled_returnsNormalizedMatrixWithEpipolesAsNullVectors()
            throws AlgebraException, EpipolarException, NotAvailableException {
        final var pencil = create(correspondenceMatrix());

        final var f = pencil.getFundamentalMatrix().getInternalMatrix();
        final var e = Matrix.newFromArray(pencil.left().getEpipole(), true);
        final var rightE = Matrix.newFromArray(pencil.right().getEpipole(), false);

        assertEquals(1.0, Utils.normF(f), ABSOLUTE_ERROR);
        assertEquals(0.0, Utils.normF(f.multiplyAndReturnNew(e)), ABSOLUTE_ERROR);
        assertEquals(0.0, Utils.normF(rightE.multiplyAndReturnNew(f)), ABSOLUTE_ERROR);
        assertEquals(1.0, Utils.normF(pencil.left().getEpipole()), ABSOLUTE_ERROR);
        assertTrue(pencil.left().getEpipole()[2] >= 0.0);
        assertTrue(pencil.right().getEpipole()[2] >= 0.0);
    }

    /**
     * The basis of each pencil is orthonormal and orthogonal to the epipole.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void getBasisB_whenCalled_returnsOrthonormalBasis() throws AlgebraException, EpipolarException {
        final var view = create(correspondenceMatrix()).left();

        final var a = view.getBasisA();
        final var b = view.getBasisB();
        final var e = view.getEpipole();

        assertEquals(1.0, Utils.normF(a), ABSOLUTE_ERROR);
        assertEquals(1.0, Utils.normF(b), ABSOLUTE_ERROR);
        assertEquals(0.0, Utils.dotProduct(a, b), ABSOLUTE_ERROR);
        assertEquals(0.0, Utils.dotProduct(a, e), ABSOLUTE_ERROR);
        assertArrayEquals(Utils.crossProduct(e, a), b, ABSOLUTE_ERROR);
    }

    /**
     * The coefficients of a line built from them are recovered.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void coefficients_whenLineBuiltFromThem_returnsThem() throws AlgebraException, EpipolarException {
        final var view = create(correspondenceMatrix()).left();

        final var result = view.coefficients(view.line(2.0, -3.0));

        assertArrayEquals(new double[]{2.0, -3.0}, result, ABSOLUTE_ERROR);
    }

    /**
     * The line corresponding to the left epipolar line of a point passes through the corresponding right point.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void correspondingRightLine_whenPointsMatch_passesThroughRightPoint()
            throws AlgebraException, EpipolarException {
        final var pencil = create(correspondenceMatrix());
        final var x = pencil.left().normalize(POINT_X, POINT_Y);
        final var rightX = pencil.right().normalize(POINT_X + SHIFT_X, POINT_Y + SHIFT_Y);

        final var line = Utils.crossProduct(pencil.left().getEpipole(), x);
        final var rightLine = pencil.correspondingRightLine(line);

        assertTrue(Utils.normF(rightLine) > ABSOLUTE_ERROR);
        assertEquals(0.0, Utils.dotProduct(rightLine, rightX), ABSOLUTE_ERROR);
        assertEquals(0.0, Utils.dotProduct(rightLine, pencil.right().getEpipole()), ABSOLUTE_ERROR);
    }

    /**
     * The sizes of each image are kept, and the scale is the inverse of half of the diagonal.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void getScale_whenCalled_returnsInverseOfHalfDiagonal() throws AlgebraException, EpipolarException {
        final var pencil = create(correspondenceMatrix());

        assertEquals(WIDTH, pencil.left().getWidth());
        assertEquals(HEIGHT, pencil.left().getHeight());
        assertEquals(RIGHT_WIDTH, pencil.right().getWidth());
        assertEquals(RIGHT_HEIGHT, pencil.right().getHeight());
        assertEquals(1.0 / HALF_DIAGONAL, pencil.left().getScale(), ABSOLUTE_ERROR);
    }

    /**
     * Normalizing a point gives the same result as applying the normalization matrix.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void normalize_whenCalled_matchesNormalizationMatrix() throws AlgebraException, EpipolarException {
        final var view = create(correspondenceMatrix()).left();

        final var expected = view.getNormalization()
                .multiplyAndReturnNew(Matrix.newFromArray(new double[]{POINT_X, POINT_Y, 1.0}, true));

        assertArrayEquals(expected.getBuffer(), view.normalize(POINT_X, POINT_Y), ABSOLUTE_ERROR);
    }

    /**
     * The corners of an image are at unit distance from the origin.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void getCorners_whenCalled_returnsCornersAtUnitDistance() throws AlgebraException, EpipolarException {
        final var view = create(correspondenceMatrix()).left();

        final var corners = view.getCorners();

        assertEquals(CORNERS, corners.length);
        assertArrayEquals(view.normalize(0.0, 0.0), corners[0], ABSOLUTE_ERROR);
        assertArrayEquals(view.normalize(WIDTH, HEIGHT), corners[2], ABSOLUTE_ERROR);
        for (final var corner : corners) {
            assertEquals(1.0, Math.hypot(corner[0], corner[1]), ABSOLUTE_ERROR);
        }
    }

    /**
     * An epipole inside the image, or close to a border from inside, is detected.
     *
     * @param x horizontal coordinate of the epipole.
     * @param y vertical coordinate of the epipole.
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @ParameterizedTest
    @CsvSource({"320.0,240.0", "1.0,240.0", "639.0,479.0"})
    void isEpipoleInside_whenEpipoleInImage_returnsTrue(final double x, final double y)
            throws AlgebraException, EpipolarException {
        assertTrue(create(skew(x, y, 1.0)).left().isEpipoleInside());
    }

    /**
     * An epipole outside the image is detected.
     *
     * @param x horizontal coordinate of the epipole.
     * @param y vertical coordinate of the epipole.
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @ParameterizedTest
    @CsvSource({"-1.0,240.0", "641.0,240.0", "320.0,-1.0", "320.0,481.0"})
    void isEpipoleInside_whenEpipoleOutsideImage_returnsFalse(final double x, final double y)
            throws AlgebraException, EpipolarException {
        assertFalse(create(skew(x, y, 1.0)).left().isEpipoleInside());
    }

    /**
     * An epipole at infinity is outside the image.
     *
     * @throws AlgebraException  never thrown.
     * @throws EpipolarException never thrown.
     */
    @Test
    void isEpipoleInside_whenEpipoleAtInfinity_returnsFalse() throws AlgebraException, EpipolarException {
        final var pencil = create(skew(1.0, 0.0, 0.0));

        assertFalse(pencil.left().isEpipoleInside());
        assertFalse(pencil.right().isEpipoleInside());
    }

    /**
     * Creates the pencils of a fundamental matrix with the test image sizes.
     *
     * @param matrix fundamental matrix.
     * @return the pencils.
     * @throws EpipolarException if the computation fails.
     */
    private static EpipolarPencil create(final Matrix matrix) throws EpipolarException {
        return new EpipolarPencil(new FundamentalMatrix(matrix), WIDTH, HEIGHT, RIGHT_WIDTH, RIGHT_HEIGHT);
    }

    /**
     * Creates the skew matrix of a homogeneous point, which is the fundamental matrix of a pair of views related by a
     * forward motion with both epipoles at that point.
     *
     * @param x first coordinate.
     * @param y second coordinate.
     * @param w third coordinate.
     * @return the skew matrix.
     * @throws AlgebraException never thrown.
     */
    private static Matrix skew(final double x, final double y, final double w) throws AlgebraException {
        return Utils.skewMatrix(new double[]{x, y, w});
    }

    /**
     * Creates the fundamental matrix [e']x H, where H is a translation, so that H x corresponds to x.
     *
     * @return the fundamental matrix.
     * @throws AlgebraException never thrown.
     */
    private static Matrix correspondenceMatrix() throws AlgebraException {
        final var homography = Matrix.identity(3, 3);
        homography.setElementAt(0, 2, SHIFT_X);
        homography.setElementAt(1, 2, SHIFT_Y);
        return skew(EPIPOLE_X, EPIPOLE_Y, 1.0).multiplyAndReturnNew(homography);
    }
}
