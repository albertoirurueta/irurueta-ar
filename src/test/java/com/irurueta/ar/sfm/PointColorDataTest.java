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
import org.junit.jupiter.api.Test;

import java.io.IOException;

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
     * Creates a color data mock that runs the real constructor and concrete methods.
     *
     * @return a new color data mock.
     */
    private static PointColorData createPointColorData() {
        return mock(PointColorData.class, withSettings().useConstructor().defaultAnswer(CALLS_REAL_METHODS));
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
    }
}
