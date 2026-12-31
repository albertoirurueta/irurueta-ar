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
 * Tests for {@link QRPattern2D}.
 */
class QRPattern2DTest {

    /**
     * Tolerance used to compare coordinates.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Expected number of points of the pattern.
     */
    private static final int EXPECTED_NUMBER_OF_POINTS = 4;

    /**
     * Expected number of modules of each side of the code.
     */
    private static final int EXPECTED_NUMBER_OF_MODULES = 25;

    /**
     * Expected offset of the finder pattern origin, in modules.
     */
    private static final int EXPECTED_ORIGIN_OFFSET = 4;

    /**
     * Expected default width and height of the code, in meters.
     */
    private static final double EXPECTED_CODE_SIZE = 1.1e-2;

    /**
     * Width set on the pattern.
     */
    private static final double NEW_CODE_WIDTH = 5.0;

    /**
     * Height set on the pattern.
     */
    private static final double NEW_CODE_HEIGHT = 10.0;

    /**
     * Coordinate of the far finder patterns, in meters.
     */
    private static final double FINDER_PATTERN_COORDINATE = 0.00792;

    /**
     * Coordinate of the bottom-right pattern, in meters.
     */
    private static final double BOTTOM_RIGHT_COORDINATE = 0.0066;

    /**
     * Position of the bottom-right pattern in the list of points.
     */
    private static final int BOTTOM_RIGHT_INDEX = 3;

    /**
     * Checks the values of the public constants.
     */
    @Test
    void constants_whenRead_haveExpectedValues() {
        assertEquals(EXPECTED_NUMBER_OF_POINTS, QRPattern2D.NUMBER_OF_POINTS);
        assertEquals(2, QRPattern2D.QR_VERSION);
        assertEquals(EXPECTED_NUMBER_OF_MODULES, QRPattern2D.NUMBER_OF_MODULES);
        assertEquals(EXPECTED_ORIGIN_OFFSET, QRPattern2D.ORIGIN_OFFSET);
        assertEquals(EXPECTED_CODE_SIZE, QRPattern2D.DEFAULT_QR_CODE_WIDTH, 0.0);
        assertEquals(EXPECTED_CODE_SIZE, QRPattern2D.DEFAULT_QR_CODE_HEIGHT, 0.0);
    }

    /**
     * Checks the default values of a new pattern.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var pattern = new QRPattern2D();

        // check default values
        assertEquals(QRPattern2D.DEFAULT_QR_CODE_WIDTH, pattern.getCodeWidth(), 0.0);
        assertEquals(QRPattern2D.DEFAULT_QR_CODE_HEIGHT, pattern.getCodeHeight(), 0.0);
        assertEquals(Pattern2DType.QR, pattern.getType());
        assertEquals(QRPattern2D.NUMBER_OF_POINTS, pattern.getNumberOfPoints());
    }

    /**
     * Checks the default code width.
     */
    @Test
    void getCodeWidth_whenDefault_returnsDefaultValue() {
        final var pattern = new QRPattern2D();

        assertEquals(QRPattern2D.DEFAULT_QR_CODE_WIDTH, pattern.getCodeWidth(), 0.0);
    }

    /**
     * Checks that the code width can be modified.
     */
    @Test
    void setCodeWidth_whenValid_updatesValue() {
        final var pattern = new QRPattern2D();

        pattern.setCodeWidth(NEW_CODE_WIDTH);

        assertEquals(NEW_CODE_WIDTH, pattern.getCodeWidth(), 0.0);
    }

    /**
     * Checks that an invalid code width is rejected.
     */
    @Test
    void setCodeWidth_whenTooSmall_throwsIllegalArgumentException() {
        final var pattern = new QRPattern2D();

        assertThrows(IllegalArgumentException.class, () -> pattern.setCodeWidth(0.0));
    }

    /**
     * Checks the default code height.
     */
    @Test
    void getCodeHeight_whenDefault_returnsDefaultValue() {
        final var pattern = new QRPattern2D();

        assertEquals(QRPattern2D.DEFAULT_QR_CODE_HEIGHT, pattern.getCodeHeight(), 0.0);
    }

    /**
     * Checks that the code height can be modified.
     */
    @Test
    void setCodeHeight_whenValid_updatesValue() {
        final var pattern = new QRPattern2D();

        pattern.setCodeHeight(NEW_CODE_HEIGHT);

        assertEquals(NEW_CODE_HEIGHT, pattern.getCodeHeight(), 0.0);
    }

    /**
     * Checks that an invalid code height is rejected.
     */
    @Test
    void setCodeHeight_whenTooSmall_throwsIllegalArgumentException() {
        final var pattern = new QRPattern2D();

        assertThrows(IllegalArgumentException.class, () -> pattern.setCodeHeight(0.0));
    }

    /**
     * Checks the positions of the ideal points.
     */
    @Test
    void getIdealPoints_whenDefaultSize_returnsFinderPatternPositions() {
        final var pattern = new QRPattern2D();

        // check correctness
        final var points = pattern.getIdealPoints();

        // check correctness
        assertEquals(EXPECTED_NUMBER_OF_POINTS, points.size());

        // by default QR codes are assumed to be 1.1 x 1.1 centimeters

        // 1st point is bottom-left finder pattern, which is located at:
        // (0cm, 0.792cm)
        assertEquals(0.0, points.get(0).getInhomX(), 0.0);
        assertEquals(FINDER_PATTERN_COORDINATE, points.get(0).getInhomY(), ABSOLUTE_ERROR);

        // 2nd point is top-left finder pattern, which is located at:
        // (0cm, 0cm)
        assertEquals(0.0, points.get(1).getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, points.get(1).getInhomY(), ABSOLUTE_ERROR);

        // 3rd point is top-right finder pattern, which is located at:
        // (0.792cm, 0cm)
        assertEquals(FINDER_PATTERN_COORDINATE, points.get(2).getInhomX(), ABSOLUTE_ERROR);
        assertEquals(0.0, points.get(2).getInhomY(), ABSOLUTE_ERROR);

        // 4th point is bottom-right finder pattern, which is located at:
        // (0.66cm, 0.66cm)
        assertEquals(BOTTOM_RIGHT_COORDINATE, points.get(BOTTOM_RIGHT_INDEX).getInhomX(), ABSOLUTE_ERROR);
        assertEquals(BOTTOM_RIGHT_COORDINATE, points.get(BOTTOM_RIGHT_INDEX).getInhomY(), ABSOLUTE_ERROR);

        assertEquals(points.size(), pattern.getNumberOfPoints());
    }

    /**
     * Checks that serialization preserves the code size.
     */
    @Test
    void serialize_whenDeserialized_preservesValues() throws IOException, ClassNotFoundException {
        final var pattern1 = new QRPattern2D();

        // set new values
        pattern1.setCodeWidth(1.0);
        pattern1.setCodeHeight(2.0);

        // check
        assertEquals(1.0, pattern1.getCodeWidth(), 0.0);
        assertEquals(2.0, pattern1.getCodeHeight(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(pattern1);
        final var pattern2 = SerializationHelper.<QRPattern2D>deserialize(bytes);

        // check
        assertEquals(pattern1.getCodeWidth(), pattern2.getCodeWidth(), 0.0);
        assertEquals(pattern1.getCodeHeight(), pattern2.getCodeHeight(), 0.0);
    }

    /**
     * Checks that the copy constructor creates another pattern with the same values.
     */
    @Test
    void constructor_whenCopy_copiesAllValues() {
        final var pattern1 = new QRPattern2D();
        pattern1.setCodeWidth(NEW_CODE_WIDTH);
        pattern1.setCodeHeight(NEW_CODE_HEIGHT);

        final var pattern2 = new QRPattern2D(pattern1);

        assertNotSame(pattern1, pattern2);
        assertEquals(NEW_CODE_WIDTH, pattern2.getCodeWidth(), 0.0);
        assertEquals(NEW_CODE_HEIGHT, pattern2.getCodeHeight(), 0.0);
    }

    /**
     * Checks that the copy constructor rejects a null pattern.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new QRPattern2D(null));
    }

    /**
     * Checks that a copy is another pattern of the same class with the same values.
     */
    @Test
    void copy_whenNonDefaultValues_returnsEqualPatternOfSameClass() {
        final var pattern1 = new QRPattern2D();
        pattern1.setCodeWidth(NEW_CODE_WIDTH);
        pattern1.setCodeHeight(NEW_CODE_HEIGHT);

        final var pattern2 = pattern1.copy();

        assertNotSame(pattern1, pattern2);
        assertEquals(pattern1.getClass(), pattern2.getClass());
        assertEquals(NEW_CODE_WIDTH, pattern2.getCodeWidth(), 0.0);
        assertEquals(NEW_CODE_HEIGHT, pattern2.getCodeHeight(), 0.0);
    }

    /**
     * Checks that modifying a copy does not modify the original pattern.
     */
    @Test
    void copy_whenCopyIsModified_keepsOriginal() {
        final var pattern1 = new QRPattern2D();
        final var pattern2 = pattern1.copy();

        pattern2.setCodeWidth(NEW_CODE_WIDTH);
        pattern2.setCodeHeight(NEW_CODE_HEIGHT);

        assertEquals(QRPattern2D.DEFAULT_QR_CODE_WIDTH, pattern1.getCodeWidth(), 0.0);
        assertEquals(QRPattern2D.DEFAULT_QR_CODE_HEIGHT, pattern1.getCodeHeight(), 0.0);
    }

    /**
     * Checks that copying from another pattern replaces all values.
     */
    @Test
    void copyFrom_whenSameClass_replacesAllValues() {
        final var pattern1 = new QRPattern2D();
        pattern1.setCodeWidth(NEW_CODE_WIDTH);
        pattern1.setCodeHeight(NEW_CODE_HEIGHT);

        final var pattern2 = new QRPattern2D();

        pattern2.copyFrom(pattern1);

        assertEquals(NEW_CODE_WIDTH, pattern2.getCodeWidth(), 0.0);
        assertEquals(NEW_CODE_HEIGHT, pattern2.getCodeHeight(), 0.0);
    }

    /**
     * Checks that copying a pattern into itself keeps its values.
     */
    @Test
    void copyFrom_whenSameInstance_keepsValues() {
        final var pattern = new QRPattern2D();
        pattern.setCodeWidth(NEW_CODE_WIDTH);
        pattern.setCodeHeight(NEW_CODE_HEIGHT);

        pattern.copyFrom(pattern);

        assertEquals(NEW_CODE_WIDTH, pattern.getCodeWidth(), 0.0);
        assertEquals(NEW_CODE_HEIGHT, pattern.getCodeHeight(), 0.0);
    }

    /**
     * Checks that copying from a null pattern is rejected.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var pattern = new QRPattern2D();

        assertThrows(NullPointerException.class, () -> pattern.copyFrom(null));
    }

    /**
     * Checks that copying from a pattern of another class is rejected, keeping the values.
     */
    @Test
    void copyFrom_whenOtherClass_throwsIllegalArgumentExceptionAndKeepsValues() {
        final var pattern = new QRPattern2D();
        pattern.setCodeWidth(NEW_CODE_WIDTH);
        pattern.setCodeHeight(NEW_CODE_HEIGHT);
        final var other = new CirclesPattern2D();

        assertThrows(IllegalArgumentException.class, () -> pattern.copyFrom(other));

        assertEquals(NEW_CODE_WIDTH, pattern.getCodeWidth(), 0.0);
        assertEquals(NEW_CODE_HEIGHT, pattern.getCodeHeight(), 0.0);
    }

    /**
     * Checks that copying to another pattern replaces all its values.
     */
    @Test
    void copyTo_whenSameClass_replacesAllValuesOfResult() {
        final var pattern1 = new QRPattern2D();
        pattern1.setCodeWidth(NEW_CODE_WIDTH);
        pattern1.setCodeHeight(NEW_CODE_HEIGHT);

        final var pattern2 = new QRPattern2D();

        pattern1.copyTo(pattern2);

        assertEquals(NEW_CODE_WIDTH, pattern2.getCodeWidth(), 0.0);
        assertEquals(NEW_CODE_HEIGHT, pattern2.getCodeHeight(), 0.0);
    }
}
