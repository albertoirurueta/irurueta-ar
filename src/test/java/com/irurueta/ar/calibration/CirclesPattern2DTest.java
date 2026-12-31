/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.calibration;

import com.irurueta.ar.SerializationHelper;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link CirclesPattern2D}.
 */
class CirclesPattern2DTest {

    /**
     * Number of columns and rows of the grid used to check ideal points.
     */
    private static final int GRID_SIZE = 3;

    /**
     * Point separation set on copied patterns.
     */
    private static final double NEW_POINT_SEPARATION = 0.5;

    /**
     * Number of columns set on copied patterns.
     */
    private static final int NEW_COLS = 5;

    /**
     * Number of rows set on copied patterns.
     */
    private static final int NEW_ROWS = 6;

    /**
     * Checks the default values of a new pattern.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var pattern = new CirclesPattern2D();

        // check default values
        assertEquals(CirclesPattern2D.DEFAULT_POINT_SEPARATION, pattern.getPointSeparation(), 0.0);
        assertEquals(CirclesPattern2D.DEFAULT_COLS, pattern.getCols());
        assertEquals(CirclesPattern2D.DEFAULT_ROWS, pattern.getRows());
        assertEquals(Pattern2DType.CIRCLES, pattern.getType());
        assertEquals(CirclesPattern2D.DEFAULT_NUMBER_OF_POINTS, pattern.getNumberOfPoints());
    }

    /**
     * Checks the default point separation.
     */
    @Test
    void getPointSeparation_whenDefault_returnsDefaultValue() {
        final var pattern = new CirclesPattern2D();

        assertEquals(CirclesPattern2D.DEFAULT_POINT_SEPARATION, pattern.getPointSeparation(), 0.0);
    }

    /**
     * Checks that the point separation can be modified.
     */
    @Test
    void setPointSeparation_whenValid_updatesValue() {
        final var pattern = new CirclesPattern2D();

        pattern.setPointSeparation(1.0);

        assertEquals(1.0, pattern.getPointSeparation(), 0.0);
    }

    /**
     * Checks that an invalid point separation is rejected.
     */
    @Test
    void setPointSeparation_whenTooSmall_throwsIllegalArgumentException() {
        final var pattern = new CirclesPattern2D();

        assertThrows(IllegalArgumentException.class, () -> pattern.setPointSeparation(0.0));
    }

    /**
     * Checks the default number of columns.
     */
    @Test
    void getCols_whenDefault_returnsDefaultValue() {
        final var pattern = new CirclesPattern2D();

        assertEquals(CirclesPattern2D.DEFAULT_COLS, pattern.getCols());
        assertEquals(CirclesPattern2D.DEFAULT_NUMBER_OF_POINTS, pattern.getNumberOfPoints());
    }

    /**
     * Checks that the number of columns can be modified.
     */
    @Test
    void setCols_whenValid_updatesValue() {
        final var pattern = new CirclesPattern2D();

        pattern.setCols(2);

        assertEquals(2, pattern.getCols());
        assertEquals(pattern.getRows() * pattern.getCols(), pattern.getNumberOfPoints());
    }

    /**
     * Checks that an invalid number of columns is rejected.
     */
    @Test
    void setCols_whenTooSmall_throwsIllegalArgumentException() {
        final var pattern = new CirclesPattern2D();

        assertThrows(IllegalArgumentException.class, () -> pattern.setCols(1));
    }

    /**
     * Checks the default number of rows.
     */
    @Test
    void getRows_whenDefault_returnsDefaultValue() {
        final var pattern = new CirclesPattern2D();

        assertEquals(CirclesPattern2D.DEFAULT_ROWS, pattern.getRows());
        assertEquals(CirclesPattern2D.DEFAULT_NUMBER_OF_POINTS, pattern.getNumberOfPoints());
    }

    /**
     * Checks that the number of rows can be modified.
     */
    @Test
    void setRows_whenValid_updatesValue() {
        final var pattern = new CirclesPattern2D();

        pattern.setRows(2);

        assertEquals(2, pattern.getRows());
        assertEquals(pattern.getRows() * pattern.getCols(), pattern.getNumberOfPoints());
    }

    /**
     * Checks that an invalid number of rows is rejected.
     */
    @Test
    void setRows_whenTooSmall_throwsIllegalArgumentException() {
        final var pattern = new CirclesPattern2D();

        assertThrows(IllegalArgumentException.class, () -> pattern.setRows(1));
    }

    /**
     * Checks the positions of the ideal points.
     */
    @Test
    void getIdealPoints_whenSquareGrid_returnsAsymmetricGridPositions() {
        final var pattern = new CirclesPattern2D();
        pattern.setPointSeparation(1.0);
        pattern.setCols(GRID_SIZE);
        pattern.setRows(GRID_SIZE);

        final var points = pattern.getIdealPoints();

        // markers are placed on an asymmetric grid, listed row by row
        final var expected = new double[][]{
                {0.0, 0.0}, {2.0, 0.0}, {4.0, 0.0},
                {1.0, 1.0}, {3.0, 1.0}, {5.0, 1.0},
                {0.0, 2.0}, {2.0, 2.0}, {4.0, 2.0}};
        for (var i = 0; i < expected.length; i++) {
            final var point = points.get(i);
            assertEquals(expected[i][0], point.getInhomX(), 0.0);
            assertEquals(expected[i][1], point.getInhomY(), 0.0);
        }

        assertEquals(points.size(), pattern.getNumberOfPoints());
    }

    /**
     * Checks that serialization preserves the grid settings.
     */
    @Test
    void serialize_whenDeserialized_preservesValues() throws IOException, ClassNotFoundException {
        final var pattern1 = new CirclesPattern2D();

        // set new values
        pattern1.setPointSeparation(1.0);
        pattern1.setCols(2);
        pattern1.setRows(2);

        // check
        assertEquals(1.0, pattern1.getPointSeparation(), 0.0);
        assertEquals(2, pattern1.getCols());
        assertEquals(2, pattern1.getRows());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(pattern1);
        final var pattern2 = SerializationHelper.<CirclesPattern2D>deserialize(bytes);

        // check
        assertEquals(pattern1.getPointSeparation(), pattern2.getPointSeparation(), 0.0);
        assertEquals(pattern1.getCols(), pattern2.getCols());
        assertEquals(pattern1.getRows(), pattern2.getRows());
    }

    /**
     * Checks that the copy constructor creates another pattern with the same values.
     */
    @Test
    void constructor_whenCopy_copiesAllValues() {
        final var pattern1 = new CirclesPattern2D();
        pattern1.setPointSeparation(NEW_POINT_SEPARATION);
        pattern1.setCols(NEW_COLS);
        pattern1.setRows(NEW_ROWS);

        final var pattern2 = new CirclesPattern2D(pattern1);

        assertNotSame(pattern1, pattern2);
        assertEquals(NEW_POINT_SEPARATION, pattern2.getPointSeparation(), 0.0);
        assertEquals(NEW_COLS, pattern2.getCols());
        assertEquals(NEW_ROWS, pattern2.getRows());
    }

    /**
     * Checks that the copy constructor rejects a null pattern.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new CirclesPattern2D(null));
    }

    /**
     * Checks that a copy is another pattern of the same class with the same values.
     */
    @Test
    void copy_whenNonDefaultValues_returnsEqualPatternOfSameClass() {
        final var pattern1 = new CirclesPattern2D();
        pattern1.setPointSeparation(NEW_POINT_SEPARATION);
        pattern1.setCols(NEW_COLS);
        pattern1.setRows(NEW_ROWS);

        final var pattern2 = pattern1.copy();

        assertNotSame(pattern1, pattern2);
        assertEquals(pattern1.getClass(), pattern2.getClass());
        assertEquals(NEW_POINT_SEPARATION, pattern2.getPointSeparation(), 0.0);
        assertEquals(NEW_COLS, pattern2.getCols());
        assertEquals(NEW_ROWS, pattern2.getRows());
    }

    /**
     * Checks that modifying a copy does not modify the original pattern.
     */
    @Test
    void copy_whenCopyIsModified_keepsOriginal() {
        final var pattern1 = new CirclesPattern2D();
        final var pattern2 = pattern1.copy();

        pattern2.setPointSeparation(NEW_POINT_SEPARATION);
        pattern2.setCols(NEW_COLS);
        pattern2.setRows(NEW_ROWS);

        assertEquals(CirclesPattern2D.DEFAULT_POINT_SEPARATION, pattern1.getPointSeparation(), 0.0);
        assertEquals(CirclesPattern2D.DEFAULT_COLS, pattern1.getCols());
        assertEquals(CirclesPattern2D.DEFAULT_ROWS, pattern1.getRows());
    }

    /**
     * Checks that copying from another pattern replaces all values.
     */
    @Test
    void copyFrom_whenSameClass_replacesAllValues() {
        final var pattern1 = new CirclesPattern2D();
        pattern1.setPointSeparation(NEW_POINT_SEPARATION);
        pattern1.setCols(NEW_COLS);
        pattern1.setRows(NEW_ROWS);

        final var pattern2 = new CirclesPattern2D();

        pattern2.copyFrom(pattern1);

        assertEquals(NEW_POINT_SEPARATION, pattern2.getPointSeparation(), 0.0);
        assertEquals(NEW_COLS, pattern2.getCols());
        assertEquals(NEW_ROWS, pattern2.getRows());
    }

    /**
     * Checks that copying a pattern into itself keeps its values.
     */
    @Test
    void copyFrom_whenSameInstance_keepsValues() {
        final var pattern = new CirclesPattern2D();
        pattern.setPointSeparation(NEW_POINT_SEPARATION);
        pattern.setCols(NEW_COLS);
        pattern.setRows(NEW_ROWS);

        pattern.copyFrom(pattern);

        assertEquals(NEW_POINT_SEPARATION, pattern.getPointSeparation(), 0.0);
        assertEquals(NEW_COLS, pattern.getCols());
        assertEquals(NEW_ROWS, pattern.getRows());
    }

    /**
     * Checks that copying from a null pattern is rejected.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var pattern = new CirclesPattern2D();

        assertThrows(NullPointerException.class, () -> pattern.copyFrom(null));
    }

    /**
     * Checks that copying from a pattern of another class is rejected, keeping the values.
     */
    @Test
    void copyFrom_whenOtherClass_throwsIllegalArgumentExceptionAndKeepsValues() {
        final var pattern = new CirclesPattern2D();
        pattern.setPointSeparation(NEW_POINT_SEPARATION);
        pattern.setCols(NEW_COLS);
        pattern.setRows(NEW_ROWS);
        final var other = new QRPattern2D();

        assertThrows(IllegalArgumentException.class, () -> pattern.copyFrom(other));

        assertEquals(NEW_POINT_SEPARATION, pattern.getPointSeparation(), 0.0);
        assertEquals(NEW_COLS, pattern.getCols());
        assertEquals(NEW_ROWS, pattern.getRows());
    }

    /**
     * Checks that copying to another pattern replaces all its values.
     */
    @Test
    void copyTo_whenSameClass_replacesAllValuesOfResult() {
        final var pattern1 = new CirclesPattern2D();
        pattern1.setPointSeparation(NEW_POINT_SEPARATION);
        pattern1.setCols(NEW_COLS);
        pattern1.setRows(NEW_ROWS);

        final var pattern2 = new CirclesPattern2D();

        pattern1.copyTo(pattern2);

        assertEquals(NEW_POINT_SEPARATION, pattern2.getPointSeparation(), 0.0);
        assertEquals(NEW_COLS, pattern2.getCols());
        assertEquals(NEW_ROWS, pattern2.getRows());
    }
}
