/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.sfm;

import com.irurueta.ar.SerializationHelper;
import com.irurueta.geometry.Copyable;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.io.ObjectStreamClass;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link PointColorData}.
 */
class PointColorDataTest {

    /** Quality score set on the instances under test. */
    private static final double NEW_QUALITY_SCORE = 5.0;

    /** Identifier set on the instances under test. */
    private static final String ID = "id";

    /** Identifier of the instances that receive a copy. */
    private static final String OTHER_ID = "other";

    /** Value of the state of the subclass of the instances under test. */
    private static final int NEW_VALUE = 3;

    /** Value of the state of the subclass of the instances that receive a copy. */
    private static final int OTHER_VALUE = 7;

    /** Serialization version of earlier builds. */
    private static final long SERIAL_VERSION_UID = -9215353403980405929L;

    /**
     * Checks the values of a newly created instance.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var data = createPointColorData();

        // check default value
        assertNull(data.getId());
        assertEquals(PointColorData.DEFAULT_QUALITY_SCORE, data.getQualityScore(), 0.0);
    }

    /**
     * Checks the default identifier.
     */
    @Test
    void getId_whenDefault_returnsNull() {
        final var data = createPointColorData();

        assertNull(data.getId());
    }

    /**
     * Checks that the identifier can be modified.
     */
    @Test
    void setId_whenValid_updatesValue() {
        final var data = createPointColorData();

        data.setId("id");

        assertEquals("id", data.getId());
    }

    /**
     * Checks the default quality score.
     */
    @Test
    void getQualityScore_whenDefault_returnsDefaultValue() {
        final var data = createPointColorData();

        assertEquals(PointColorData.DEFAULT_QUALITY_SCORE, data.getQualityScore(), 0.0);
    }

    /**
     * Checks that the quality score can be modified.
     */
    @Test
    void setQualityScore_whenValid_updatesValue() {
        final var data = createPointColorData();

        data.setQualityScore(NEW_QUALITY_SCORE);

        assertEquals(NEW_QUALITY_SCORE, data.getQualityScore(), 0.0);
    }

    /**
     * Checks that averaging color data can be invoked.
     */
    @Test
    void average_whenInvoked_doesNotFail() {
        final var data1 = createPointColorData();
        final var data2 = createPointColorData();
        final var data3 = createPointColorData();

        data1.average(data2, data3);

        assertNotNull(data1);
        assertNotNull(data2);
        assertNotNull(data3);
    }

    /**
     * Checks that the serialized form keeps the version of earlier builds, whose data must still be readable.
     */
    @Test
    void serialVersionUid_whenLookedUp_keepsValueOfEarlierBuilds() {
        assertEquals(SERIAL_VERSION_UID, ObjectStreamClass.lookup(PointColorData.class).getSerialVersionUID());
    }

    /**
     * Checks that all values survive serialization and deserialization.
     */
    @Test
    void serialize_whenAllValuesSet_preservesValues() throws IOException, ClassNotFoundException {
        final var data1 = new CustomPointColorData();

        // set new values
        data1.setId("id");
        data1.setQualityScore(NEW_QUALITY_SCORE);

        // check correctness
        assertEquals("id", data1.getId());
        assertEquals(NEW_QUALITY_SCORE, data1.getQualityScore(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(data1);
        final var data2 = SerializationHelper.<PointColorData>deserialize(bytes);

        assertEquals(data1.getId(), data2.getId());
        assertEquals(data1.getQualityScore(), data2.getQualityScore(), 0.0);
    }

    /**
     * Checks that a new instance is assignable to the copyable interface.
     */
    @Test
    void constructor_whenNoArguments_createsCopyable() {
        assertInstanceOf(Copyable.class, createPointColorData());
    }

    /**
     * Checks that the copy constructor copies the identifier and the quality score.
     */
    @Test
    void constructor_whenCopy_copiesValues() {
        final var data1 = createStatefulColorData(ID, NEW_QUALITY_SCORE, NEW_VALUE);

        final var data2 = new StatefulColorData(data1);

        assertNotSame(data1, data2);
        assertState(data2, ID, NEW_QUALITY_SCORE, NEW_VALUE);
    }

    /**
     * Checks that the copy constructor fails on a null instance.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new StatefulColorData(null));
    }

    /**
     * Checks that a copy is another instance of the same class with the same values.
     */
    @Test
    void copy_whenAllValuesSet_returnsEqualInstanceOfSameClass() {
        final var data1 = createStatefulColorData(ID, NEW_QUALITY_SCORE, NEW_VALUE);

        final var data2 = data1.copy();

        assertNotSame(data1, data2);
        assertState(assertInstanceOf(StatefulColorData.class, data2), ID, NEW_QUALITY_SCORE, NEW_VALUE);
    }

    /**
     * Checks that null values stay null in a copy.
     */
    @Test
    void copy_whenDefaultValues_keepsNullValues() {
        final var data = new StatefulColorData().copy();

        assertNull(data.getId());
        assertEquals(PointColorData.DEFAULT_QUALITY_SCORE, data.getQualityScore(), 0.0);
    }

    /**
     * Checks that copying from another instance replaces the whole state.
     */
    @Test
    void copyFrom_whenSameClass_replacesState() {
        final var data1 = createStatefulColorData(ID, NEW_QUALITY_SCORE, NEW_VALUE);
        final var data2 = createStatefulColorData(OTHER_ID, PointColorData.DEFAULT_QUALITY_SCORE, OTHER_VALUE);

        data2.copyFrom(data1);

        assertState(data2, ID, NEW_QUALITY_SCORE, NEW_VALUE);
    }

    /**
     * Checks that copying from an instance with default values resets the identifier.
     */
    @Test
    void copyFrom_whenNullIdentifier_setsNullIdentifier() {
        final var data = createStatefulColorData(OTHER_ID, NEW_QUALITY_SCORE, OTHER_VALUE);

        data.copyFrom(new StatefulColorData());

        assertState(data, null, PointColorData.DEFAULT_QUALITY_SCORE, 0);
    }

    /**
     * Checks that copying from a null instance fails.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var data = createPointColorData();

        assertThrows(NullPointerException.class, () -> data.copyFrom(null));
    }

    /**
     * Checks that copying an instance into itself keeps its state.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() {
        final var data = createStatefulColorData(ID, NEW_QUALITY_SCORE, NEW_VALUE);

        data.copyFrom(data);

        assertState(data, ID, NEW_QUALITY_SCORE, NEW_VALUE);
    }

    /**
     * Checks that copying from another class fails and keeps the state.
     */
    @Test
    void copyFrom_whenAnotherClass_throwsIllegalArgumentExceptionAndKeepsState() {
        final var data = createStatefulColorData(ID, NEW_QUALITY_SCORE, NEW_VALUE);
        final var other = new CustomPointColorData();

        assertThrows(IllegalArgumentException.class, () -> data.copyFrom(other));

        assertState(data, ID, NEW_QUALITY_SCORE, NEW_VALUE);
    }

    /**
     * Checks that copying into another instance replaces its whole state.
     */
    @Test
    void copyTo_whenSameClass_replacesStateOfResult() {
        final var data1 = createStatefulColorData(ID, NEW_QUALITY_SCORE, NEW_VALUE);
        final var data2 = createStatefulColorData(OTHER_ID, PointColorData.DEFAULT_QUALITY_SCORE, OTHER_VALUE);

        data1.copyTo(data2);

        assertState(data2, ID, NEW_QUALITY_SCORE, NEW_VALUE);
    }

    /**
     * Checks that copying into a null instance fails.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var data = createPointColorData();

        assertThrows(NullPointerException.class, () -> data.copyTo(null));
    }

    /**
     * Checks that copying into another class fails and keeps the state of the result.
     */
    @Test
    void copyTo_whenAnotherClass_throwsIllegalArgumentException() {
        final var data = createStatefulColorData(ID, NEW_QUALITY_SCORE, NEW_VALUE);
        final var result = new CustomPointColorData();

        assertThrows(IllegalArgumentException.class, () -> data.copyTo(result));

        assertNull(result.getId());
    }

    /**
     * Creates a color data mock that runs the real constructor and concrete methods.
     *
     * @return a new color data mock.
     */
    private static PointColorData createPointColorData() {
        return mock(PointColorData.class, withSettings().useConstructor().defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Creates color data having state of its own.
     *
     * @param id           identifier.
     * @param qualityScore quality score.
     * @param value        value of the state of the subclass.
     * @return a new color data.
     */
    private static StatefulColorData createStatefulColorData(
            final String id, final double qualityScore, final int value) {
        final var data = new StatefulColorData();
        data.setId(id);
        data.setQualityScore(qualityScore);
        data.value = value;
        return data;
    }

    /**
     * Checks the whole state of color data.
     *
     * @param data         color data to check.
     * @param id           expected identifier.
     * @param qualityScore expected quality score.
     * @param value        expected value of the state of the subclass.
     */
    private static void assertState(
            final StatefulColorData data, final String id, final double qualityScore, final int value) {
        assertEquals(id, data.getId());
        assertEquals(qualityScore, data.getQualityScore(), 0.0);
        assertEquals(value, data.value);
    }

    /**
     * Serializable color data. A Mockito mock is not reliably serializable, so serialization tests use this subclass.
     */
    private static final class CustomPointColorData extends PointColorData {

        /**
         * Does nothing, since averaging is not exercised by these tests.
         *
         * @param other  color data to be averaged with this instance.
         * @param result instance where the average would be stored.
         */
        @Override
        public void average(final PointColorData other, final PointColorData result) {
            // no action needed
        }

        /**
         * Creates a copy of this color data.
         *
         * @return a new instance containing the same data.
         */
        @Override
        public CustomPointColorData copy() {
            final var result = new CustomPointColorData();
            result.copyFrom(this);
            return result;
        }
    }

    /**
     * Color data having state of its own.
     */
    private static final class StatefulColorData extends PointColorData {

        /**
         * State of this subclass.
         */
        private int value;

        /**
         * Constructor.
         */
        private StatefulColorData() {
        }

        /**
         * Copy constructor.
         *
         * @param other instance to be copied.
         */
        private StatefulColorData(final StatefulColorData other) {
            super(other);
            value = other.value;
        }

        /**
         * Does nothing, since averaging is not exercised by these tests.
         *
         * @param other  color data to be averaged with this instance.
         * @param result instance where the average would be stored.
         */
        @Override
        public void average(final PointColorData other, final PointColorData result) {
            // no action needed
        }

        /**
         * Creates a copy of this color data.
         *
         * @return a new instance containing the same data.
         */
        @Override
        public StatefulColorData copy() {
            return new StatefulColorData(this);
        }

        /**
         * Copies the data of another instance into this one.
         *
         * @param other instance to copy data from.
         */
        @Override
        public void copyFrom(final PointColorData other) {
            super.copyFrom(other);
            value = ((StatefulColorData) other).value;
        }
    }
}
