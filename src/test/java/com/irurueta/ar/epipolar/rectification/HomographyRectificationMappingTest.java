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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link HomographyRectificationMapping}.
 */
class HomographyRectificationMappingTest {

    /**
     * Number of rows and columns of the matrix of a 2D homography.
     */
    private static final int HOMOGRAPHY_SIZE = 3;

    /**
     * Tolerance used to compare coordinates, in pixels.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Horizontal coordinate, in both images, of the points sent to infinity by the homography of
     * {@link #createPerspective()} and by its inverse.
     */
    private static final double INFINITY_X = 128.0;

    /**
     * Horizontal coordinate of a point outside any image.
     */
    private static final double OUTSIDE_X = -50.0;

    /**
     * Vertical coordinate of a test point.
     */
    private static final double TEST_Y = 32.0;

    /**
     * Value used to initialize results that must be left unchanged.
     */
    private static final double UNCHANGED = 7.0;

    /**
     * A null transformation is rejected.
     */
    @Test
    void constructor_whenTransformationIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new HomographyRectificationMapping(null));
    }

    /**
     * A transformation that cannot be inverted is rejected.
     *
     * @throws WrongSizeException never thrown.
     */
    @Test
    void constructor_whenTransformationIsNotInvertible_throwsAlgebraException() throws WrongSizeException {
        final var m = Matrix.identity(HOMOGRAPHY_SIZE, HOMOGRAPHY_SIZE);
        m.setElementAt(2, 2, 0.0);
        final var transformation = new ProjectiveTransformation2D(m);

        assertThrows(AlgebraException.class, () -> new HomographyRectificationMapping(transformation));
    }

    /**
     * A point is mapped as the transformation does, even if it lies outside the image.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void toRectified_whenPointOutsideImage_returnsTransformedPoint() throws AlgebraException {
        final var transformation = createPerspective();
        final var mapping = new HomographyRectificationMapping(transformation);
        final var original = new InhomogeneousPoint2D(OUTSIDE_X, TEST_Y);
        final var expected = new InhomogeneousPoint2D();
        transformation.transform(new InhomogeneousPoint2D(OUTSIDE_X, TEST_Y), expected);
        final var result = new InhomogeneousPoint2D();

        assertTrue(mapping.toRectified(original, result));

        assertCoordinates(expected.getInhomX(), expected.getInhomY(), result);
    }

    /**
     * Mapping back a rectified point returns the original point.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void toOriginal_whenPointWasRectified_returnsOriginalPoint() throws AlgebraException {
        final var mapping = new HomographyRectificationMapping(createPerspective());
        final var point = new InhomogeneousPoint2D(OUTSIDE_X, TEST_Y);

        assertTrue(mapping.toRectified(point, point));
        assertTrue(mapping.toOriginal(point, point));

        assertCoordinates(OUTSIDE_X, TEST_Y, point);
    }

    /**
     * A point sent to the line at infinity has no rectified counterpart and the result is not modified.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void toRectified_whenPointGoesToInfinity_returnsFalseAndKeepsResult() throws AlgebraException {
        final var mapping = new HomographyRectificationMapping(createPerspective());
        final var result = new InhomogeneousPoint2D(UNCHANGED, UNCHANGED);

        assertFalse(mapping.toRectified(new InhomogeneousPoint2D(-INFINITY_X, TEST_Y), result));

        assertCoordinates(UNCHANGED, UNCHANGED, result);
    }

    /**
     * A rectified point coming from infinity has no original counterpart and the result is not modified.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void toOriginal_whenPointGoesToInfinity_returnsFalseAndKeepsResult() throws AlgebraException {
        final var mapping = new HomographyRectificationMapping(createPerspective());
        final var result = new InhomogeneousPoint2D(UNCHANGED, UNCHANGED);

        assertFalse(mapping.toOriginal(new InhomogeneousPoint2D(INFINITY_X, TEST_Y), result));

        assertCoordinates(UNCHANGED, UNCHANGED, result);
    }

    /**
     * The returned transformation is a copy, hence modifying it does not change the mapping.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void getTransformation_whenReturnedInstanceIsModified_keepsMapping() throws AlgebraException {
        final var mapping = new HomographyRectificationMapping(createPerspective());

        mapping.getTransformation().setT(Matrix.identity(HOMOGRAPHY_SIZE, HOMOGRAPHY_SIZE));

        final var expected = createPerspective().asMatrix();
        assertTrue(expected.equals(mapping.getTransformation().asMatrix(), ABSOLUTE_ERROR));
    }

    /**
     * The provided transformation is copied, hence modifying it afterwards does not change the mapping.
     *
     * @throws AlgebraException never thrown.
     */
    @Test
    void constructor_whenTransformationIsModifiedLater_keepsMapping() throws AlgebraException {
        final var transformation = createPerspective();
        final var mapping = new HomographyRectificationMapping(transformation);

        transformation.setT(Matrix.identity(HOMOGRAPHY_SIZE, HOMOGRAPHY_SIZE));

        final var expected = createPerspective().asMatrix();
        assertTrue(expected.equals(mapping.getTransformation().asMatrix(), ABSOLUTE_ERROR));
    }

    /**
     * Creates a homography that sends the points with horizontal coordinate {@code -INFINITY_X} to infinity, and whose
     * inverse does the same with the points with horizontal coordinate {@code INFINITY_X}.
     *
     * @return a new projective transformation.
     * @throws WrongSizeException never thrown.
     */
    private static ProjectiveTransformation2D createPerspective() throws WrongSizeException {
        final var m = Matrix.identity(HOMOGRAPHY_SIZE, HOMOGRAPHY_SIZE);
        m.setElementAt(2, 0, 1.0 / INFINITY_X);
        return new ProjectiveTransformation2D(m);
    }

    /**
     * Checks the inhomogeneous coordinates of a point.
     *
     * @param expectedX expected horizontal coordinate.
     * @param expectedY expected vertical coordinate.
     * @param point     point to be checked.
     */
    private static void assertCoordinates(final double expectedX, final double expectedY, final Point2D point) {
        assertEquals(expectedX, point.getInhomX(), ABSOLUTE_ERROR);
        assertEquals(expectedY, point.getInhomY(), ABSOLUTE_ERROR);
    }
}
