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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.SerializationHelper;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link ReconstructedPoint3D}.
 */
class ReconstructedPoint3DTest {

    /** Quality score set on the instances under test. */
    private static final double NEW_QUALITY_SCORE = 5.0;

    /**
     * Checks the values of a newly created instance.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var rp = new ReconstructedPoint3D();

        // check default values
        assertNull(rp.getId());
        assertNull(rp.getPoint());
        assertEquals(ReconstructedPoint3D.DEFAULT_QUALITY_SCORE, rp.getQualityScore(), 0.0);
        assertNull(rp.getCovariance());
        assertNull(rp.getColorData());
    }

    /**
     * Checks the default identifier.
     */
    @Test
    void getId_whenDefault_returnsNull() {
        final var rp = new ReconstructedPoint3D();

        assertNull(rp.getId());
    }

    /**
     * Checks that the identifier can be modified.
     */
    @Test
    void setId_whenValid_updatesValue() {
        final var rp = new ReconstructedPoint3D();

        rp.setId("id");

        assertEquals("id", rp.getId());
    }

    /**
     * Checks the default point.
     */
    @Test
    void getPoint_whenDefault_returnsNull() {
        final var rp = new ReconstructedPoint3D();

        assertNull(rp.getPoint());
    }

    /**
     * Checks that the point can be modified.
     */
    @Test
    void setPoint_whenValid_updatesValue() {
        final var rp = new ReconstructedPoint3D();

        final var p = Point3D.create();
        rp.setPoint(p);

        assertSame(p, rp.getPoint());
    }

    /**
     * Checks the default quality score.
     */
    @Test
    void getQualityScore_whenDefault_returnsDefaultValue() {
        final var rp = new ReconstructedPoint3D();

        assertEquals(ReconstructedPoint3D.DEFAULT_QUALITY_SCORE, rp.getQualityScore(), 0.0);
    }

    /**
     * Checks that the quality score can be modified.
     */
    @Test
    void setQualityScore_whenValid_updatesValue() {
        final var rp = new ReconstructedPoint3D();

        rp.setQualityScore(NEW_QUALITY_SCORE);

        assertEquals(NEW_QUALITY_SCORE, rp.getQualityScore(), 0.0);
    }

    /**
     * Checks the default covariance.
     */
    @Test
    void getCovariance_whenDefault_returnsNull() {
        final var rp = new ReconstructedPoint3D();

        assertNull(rp.getCovariance());
    }

    /**
     * Checks that the covariance can be modified.
     */
    @Test
    void setCovariance_whenValid_updatesValue() throws WrongSizeException {
        final var rp = new ReconstructedPoint3D();

        final var cov = new Matrix(3, 3);
        rp.setCovariance(cov);

        assertSame(cov, rp.getCovariance());
    }

    /**
     * Checks the default color data.
     */
    @Test
    void getColorData_whenDefault_returnsNull() {
        final var rp = new ReconstructedPoint3D();

        assertNull(rp.getColorData());
    }

    /**
     * Checks that the color data can be modified.
     */
    @Test
    void setColorData_whenValid_updatesValue() {
        final var rp = new ReconstructedPoint3D();

        final var data = createPointColorData();
        rp.setColorData(data);

        assertSame(data, rp.getColorData());
    }

    /**
     * Checks that all values survive serialization and deserialization.
     */
    @Test
    void serialize_whenAllValuesSet_preservesValues() throws WrongSizeException, IOException, ClassNotFoundException {
        final var rp1 = new ReconstructedPoint3D();

        // set values
        rp1.setId("id");
        final var p = Point3D.create();
        rp1.setPoint(p);
        rp1.setQualityScore(NEW_QUALITY_SCORE);
        final var cov = new Matrix(3, 3);
        rp1.setCovariance(cov);
        final var data = new CustomPointColorData();
        rp1.setColorData(data);

        // check
        assertEquals("id", rp1.getId());
        assertSame(p, rp1.getPoint());
        assertEquals(NEW_QUALITY_SCORE, rp1.getQualityScore(), 0.0);
        assertSame(cov, rp1.getCovariance());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(rp1);
        final var rp2 = SerializationHelper.<ReconstructedPoint3D>deserialize(bytes);

        // check
        assertEquals(rp1.getId(), rp2.getId());
        assertEquals(rp1.getPoint(), rp2.getPoint());
        assertEquals(rp1.getQualityScore(), rp2.getQualityScore(), 0.0);
        assertEquals(rp1.getCovariance(), rp2.getCovariance());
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
