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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point2D;
import org.junit.jupiter.api.Test;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link Sample2D}.
 */
class Sample2DTest {

    /** View identifier set on the instance under test. */
    private static final int NEW_VIEW_ID = 5;
    /** Quality score set on the instance under test. */
    private static final double NEW_QUALITY_SCORE = 15.0;
    /** Sample identifier set on the instance under test. */
    private static final String NEW_ID = "sample";
    /** Point identifier set on the instance under test. */
    private static final String NEW_POINT_ID = "7";

    /**
     * Checks the values of a newly created instance.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var s = new Sample2D();

        // check default values
        assertNull(s.getId());
        assertEquals(0, s.getViewId());
        assertNull(s.getPoint());
        assertNull(s.getReconstructedPoint());
        assertEquals(Sample2D.DEFAULT_QUALITY_SCORE, s.getQualityScore(), 0.0);
        assertNull(s.getCovariance());
        assertNull(s.getColorData());
        assertNull(s.getPointId());
        assertTrue(s.isInlier());
    }

    /**
     * Checks that the copy has every value of the original, except the reconstructed point.
     */
    @Test
    void constructor_whenCopy_copiesAllFieldsButReconstructedPoint() throws WrongSizeException {
        final var s1 = new Sample2D();
        s1.setId(NEW_ID);
        s1.setViewId(NEW_VIEW_ID);
        final var point = Point2D.create();
        s1.setPoint(point);
        final var reconstructedPoint = new ReconstructedPoint3D();
        s1.setReconstructedPoint(reconstructedPoint);
        s1.setQualityScore(NEW_QUALITY_SCORE);
        final var cov = new Matrix(2, 2);
        s1.setCovariance(cov);
        final var data = createPointColorData();
        s1.setColorData(data);
        s1.setPointId(NEW_POINT_ID);
        s1.setInlier(false);

        final var s2 = new Sample2D(s1);

        assertEquals(NEW_ID, s2.getId());
        assertEquals(NEW_VIEW_ID, s2.getViewId());
        assertSame(point, s2.getPoint());
        assertNull(s2.getReconstructedPoint());
        assertEquals(NEW_QUALITY_SCORE, s2.getQualityScore(), 0.0);
        assertSame(cov, s2.getCovariance());
        assertSame(data, s2.getColorData());
        assertEquals(NEW_POINT_ID, s2.getPointId());
        assertFalse(s2.isInlier());
        assertSame(reconstructedPoint, s1.getReconstructedPoint());
    }

    /**
     * Checks the default identifier.
     */
    @Test
    void getId_whenDefault_returnsNull() {
        final var s = new Sample2D();

        assertNull(s.getId());
    }

    /**
     * Checks that the identifier can be modified.
     */
    @Test
    void setId_whenValid_updatesValue() {
        final var s = new Sample2D();

        s.setId("id");

        assertEquals("id", s.getId());
    }

    /**
     * Checks the default view identifier.
     */
    @Test
    void getViewId_whenDefault_returnsZero() {
        final var s = new Sample2D();

        assertEquals(0, s.getViewId());
    }

    /**
     * Checks that the view identifier can be modified.
     */
    @Test
    void setViewId_whenValid_updatesValue() {
        final var s = new Sample2D();

        s.setViewId(NEW_VIEW_ID);

        assertEquals(NEW_VIEW_ID, s.getViewId());
    }

    /**
     * Checks the default point.
     */
    @Test
    void getPoint_whenDefault_returnsNull() {
        final var s = new Sample2D();

        assertNull(s.getPoint());
    }

    /**
     * Checks that the point can be modified.
     */
    @Test
    void setPoint_whenValid_updatesValue() {
        final var s = new Sample2D();

        final var p = Point2D.create();
        s.setPoint(p);

        assertSame(p, s.getPoint());
    }

    /**
     * Checks the default reconstructed point.
     */
    @Test
    void getReconstructedPoint_whenDefault_returnsNull() {
        final var s = new Sample2D();

        assertNull(s.getReconstructedPoint());
    }

    /**
     * Checks that the reconstructed point can be modified.
     */
    @Test
    void setReconstructedPoint_whenValid_updatesValue() {
        final var s = new Sample2D();

        final var reconstructedPoint3D = new ReconstructedPoint3D();
        s.setReconstructedPoint(reconstructedPoint3D);

        assertSame(reconstructedPoint3D, s.getReconstructedPoint());
    }

    /**
     * Checks the default quality score.
     */
    @Test
    void getQualityScore_whenDefault_returnsDefaultValue() {
        final var s = new Sample2D();

        assertEquals(Sample2D.DEFAULT_QUALITY_SCORE, s.getQualityScore(), 0.0);
    }

    /**
     * Checks that the quality score can be modified.
     */
    @Test
    void setQualityScore_whenValid_updatesValue() {
        final var s = new Sample2D();

        s.setQualityScore(NEW_QUALITY_SCORE);

        assertEquals(NEW_QUALITY_SCORE, s.getQualityScore(), 0.0);
    }

    /**
     * Checks the default covariance.
     */
    @Test
    void getCovariance_whenDefault_returnsNull() {
        final var s = new Sample2D();

        assertNull(s.getCovariance());
    }

    /**
     * Checks that the covariance can be modified.
     */
    @Test
    void setCovariance_whenValid_updatesValue() throws WrongSizeException {
        final var s = new Sample2D();

        final var cov = new Matrix(2, 2);
        s.setCovariance(cov);

        assertSame(cov, s.getCovariance());
    }

    /**
     * Checks the default color data.
     */
    @Test
    void getColorData_whenDefault_returnsNull() {
        final var s = new Sample2D();

        assertNull(s.getColorData());
    }

    /**
     * Checks that the color data can be modified.
     */
    @Test
    void setColorData_whenValid_updatesValue() {
        final var s = new Sample2D();

        final var data = createPointColorData();
        s.setColorData(data);

        assertSame(data, s.getColorData());
    }

    /**
     * Checks the default point identifier.
     */
    @Test
    void getPointId_whenDefault_returnsNull() {
        final var s = new Sample2D();

        assertNull(s.getPointId());
    }

    /**
     * Checks that the point identifier can be modified.
     */
    @Test
    void setPointId_whenValid_updatesValue() {
        final var s = new Sample2D();

        s.setPointId(NEW_POINT_ID);

        assertEquals(NEW_POINT_ID, s.getPointId());
    }

    /**
     * Checks that a sample is an inlier by default.
     */
    @Test
    void isInlier_whenDefault_returnsTrue() {
        final var s = new Sample2D();

        assertTrue(s.isInlier());
    }

    /**
     * Checks that the inlier mark can be modified.
     */
    @Test
    void setInlier_whenFalse_updatesValue() {
        final var s = new Sample2D();

        s.setInlier(false);

        assertFalse(s.isInlier());
    }

    /**
     * Checks that all values survive serialization and deserialization.
     */
    @Test
    void serialize_whenAllValuesSet_preservesValues() throws WrongSizeException, IOException, ClassNotFoundException {
        final var s1 = new Sample2D();

        // set new values
        s1.setId("id");
        s1.setViewId(1);
        final var point = new InhomogeneousPoint2D(1.0, 2.0);
        s1.setPoint(point);
        final var reconstructedPoint = new ReconstructedPoint3D();
        reconstructedPoint.setPoint(new InhomogeneousPoint3D(1.0, 2.0, 3.0));
        reconstructedPoint.setId("2");
        reconstructedPoint.setInlier(true);
        s1.setReconstructedPoint(reconstructedPoint);
        s1.setQualityScore(1.0);
        final var cov = Matrix.identity(2, 2);
        s1.setCovariance(cov);
        final var data = new CustomPointColorData();
        data.setId("3");
        data.setQualityScore(1.0);
        s1.setColorData(data);
        s1.setPointId(NEW_POINT_ID);
        s1.setInlier(false);

        // check
        assertEquals("id", s1.getId());
        assertEquals(1, s1.getViewId());
        assertSame(point, s1.getPoint());
        assertSame(reconstructedPoint, s1.getReconstructedPoint());
        assertEquals(1.0, s1.getQualityScore(), 0.0);
        assertSame(cov, s1.getCovariance());
        assertSame(data, s1.getColorData());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(s1);
        final var s2 = SerializationHelper.<Sample2D>deserialize(bytes);

        // check
        assertEquals(s1.getId(), s2.getId());
        assertEquals(s1.getViewId(), s2.getViewId());
        assertEquals(s1.getPoint(), s2.getPoint());
        assertEquals(s1.getReconstructedPoint().getPoint(), s2.getReconstructedPoint().getPoint());
        assertEquals(s1.getReconstructedPoint().getId(), s2.getReconstructedPoint().getId());
        assertEquals(s1.getReconstructedPoint().isInlier(), s2.getReconstructedPoint().isInlier());
        assertEquals(s1.getQualityScore(), s2.getQualityScore(), 0.0);
        assertEquals(s1.getCovariance(), s2.getCovariance());
        assertEquals(s1.getColorData().getId(), s2.getColorData().getId());
        assertEquals(s1.getColorData().getQualityScore(), s2.getColorData().getQualityScore(), 0.0);
        assertEquals(NEW_POINT_ID, s2.getPointId());
        assertFalse(s2.isInlier());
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
