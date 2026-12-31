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
import org.mockito.MockMakers;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;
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
    /** Identifier of the reconstructed point of the sample being copied. */
    private static final String RECONSTRUCTED_ID = "reconstructed";
    /** Identifier of the color data of the sample being copied. */
    private static final String COLOR_ID = "color";
    /** Identifier set to modify a copy or an instance being overwritten. */
    private static final String OTHER_ID = "other";
    /** First inhomogeneous coordinate of the sampled point. */
    private static final double POINT_X = 1.0;
    /** Second inhomogeneous coordinate of the sampled point. */
    private static final double POINT_Y = 2.0;
    /** Third inhomogeneous coordinate of the reconstructed point. */
    private static final double POINT_Z = 3.0;
    /** Number of rows and columns of the covariance of a sample. */
    private static final int COVARIANCE_SIZE = 2;
    /** Variance set to modify the covariance of a copy. */
    private static final double OTHER_VARIANCE = 4.0;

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
     * Checks that the shallow copy has every value of the original, except the reconstructed point.
     */
    @Test
    void shallowCopyWithoutPoint_whenAllValuesSet_copiesAllFieldsButReconstructedPoint() throws WrongSizeException {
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

        final var s2 = Sample2D.shallowCopyWithoutPoint(s1);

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
     * Checks that the shallow copy rejects a null sample.
     */
    @Test
    void shallowCopyWithoutPoint_whenNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> Sample2D.shallowCopyWithoutPoint(null));
    }

    /**
     * Checks that the copy constructor copies every value.
     */
    @Test
    void constructor_whenCopy_copiesAllValues() {
        final var s = filledSample();

        final var result = new Sample2D(s);

        assertNotSame(s, result);
        assertSameState(s, result);
    }

    /**
     * Checks that the copy constructor does not share nested objects.
     */
    @Test
    void constructor_whenCopy_doesNotShareNestedObjects() {
        final var s = filledSample();

        final var result = new Sample2D(s);

        assertDifferentNestedObjects(s, result);
    }

    /**
     * Checks that the copy constructor keeps null values.
     */
    @Test
    void constructor_whenCopyOfDefaultInstance_keepsNullValues() {
        final var result = new Sample2D(new Sample2D());

        assertDefaultState(result);
    }

    /**
     * Checks that the copy constructor rejects a null instance.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new Sample2D(null));
    }

    /**
     * Checks that the copy constructor rejects an instance of a subclass.
     */
    @Test
    void constructor_whenCopyOfAnotherClass_throwsIllegalArgumentException() {
        final var other = mock(Sample2D.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> new Sample2D(other));
    }

    /**
     * Checks that a copy has the same class and values as the original instance.
     */
    @Test
    void copy_whenAllValuesSet_returnsEqualInstance() {
        final var s = filledSample();

        final var result = s.copy();

        assertNotSame(s, result);
        assertSame(s.getClass(), result.getClass());
        assertSameState(s, result);
    }

    /**
     * Checks that a copy of a default instance keeps null values.
     */
    @Test
    void copy_whenDefaultInstance_keepsNullValues() {
        final var result = new Sample2D().copy();

        assertDefaultState(result);
    }

    /**
     * Checks that a copy does not share nested objects.
     */
    @Test
    void copy_whenAllValuesSet_doesNotShareNestedObjects() {
        final var s = filledSample();

        final var result = s.copy();

        assertDifferentNestedObjects(s, result);
    }

    /**
     * Checks that modifying the point of a copy keeps the original one.
     */
    @Test
    void copy_whenPointOfCopyIsModified_keepsOriginal() {
        final var s = filledSample();
        final var result = s.copy();

        result.getPoint().setInhomogeneousCoordinates(POINT_Y, POINT_X);

        assertEquals(new InhomogeneousPoint2D(POINT_X, POINT_Y), s.getPoint());
    }

    /**
     * Checks that modifying the reconstructed point of a copy keeps the original one.
     */
    @Test
    void copy_whenReconstructedPointOfCopyIsModified_keepsOriginal() {
        final var s = filledSample();
        final var result = s.copy();

        result.getReconstructedPoint().setId(OTHER_ID);
        result.getReconstructedPoint().getPoint().setInhomogeneousCoordinates(POINT_Z, POINT_Y, POINT_X);

        assertEquals(RECONSTRUCTED_ID, s.getReconstructedPoint().getId());
        assertEquals(new InhomogeneousPoint3D(POINT_X, POINT_Y, POINT_Z), s.getReconstructedPoint().getPoint());
    }

    /**
     * Checks that modifying the covariance of a copy keeps the original one.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenCovarianceOfCopyIsModified_keepsOriginal() throws WrongSizeException {
        final var s = filledSample();
        final var result = s.copy();

        result.getCovariance().setElementAt(0, 0, OTHER_VARIANCE);

        assertEquals(Matrix.identity(COVARIANCE_SIZE, COVARIANCE_SIZE), s.getCovariance());
    }

    /**
     * Checks that modifying the color data of a copy keeps the original one.
     */
    @Test
    void copy_whenColorDataOfCopyIsModified_keepsOriginal() {
        final var s = filledSample();
        final var result = s.copy();

        result.getColorData().setId(OTHER_ID);

        assertEquals(COLOR_ID, s.getColorData().getId());
    }

    /**
     * Checks that all values are replaced when copying from another instance.
     */
    @Test
    void copyFrom_whenAllValuesSet_replacesState() {
        final var s = filledSample();
        final var result = new Sample2D();

        result.copyFrom(s);

        assertSameState(s, result);
        assertDifferentNestedObjects(s, result);
    }

    /**
     * Checks that copying from a default instance clears every value.
     */
    @Test
    void copyFrom_whenDefaultInstance_clearsState() {
        final var result = filledSample();

        result.copyFrom(new Sample2D());

        assertDefaultState(result);
    }

    /**
     * Checks that nested objects are replaced rather than overwritten.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenNestedObjectsPresent_replacesThem() throws WrongSizeException {
        final var result = filledSample();
        final var point = new InhomogeneousPoint2D(POINT_Y, POINT_X);
        final var reconstructedPoint = new ReconstructedPoint3D();
        final var covariance = new Matrix(COVARIANCE_SIZE, COVARIANCE_SIZE);
        final var colorData = new CustomPointColorData();
        result.setPoint(point);
        result.setReconstructedPoint(reconstructedPoint);
        result.setCovariance(covariance);
        result.setColorData(colorData);

        result.copyFrom(filledSample());

        assertNotSame(point, result.getPoint());
        assertEquals(new InhomogeneousPoint2D(POINT_Y, POINT_X), point);
        assertNotSame(reconstructedPoint, result.getReconstructedPoint());
        assertNull(reconstructedPoint.getId());
        assertNotSame(covariance, result.getCovariance());
        assertEquals(new Matrix(COVARIANCE_SIZE, COVARIANCE_SIZE), covariance);
        assertNotSame(colorData, result.getColorData());
        assertNull(colorData.getId());
    }

    /**
     * Checks that copying an instance from itself keeps its state.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() {
        final var s = filledSample();
        final var point = s.getPoint();
        final var reconstructedPoint = s.getReconstructedPoint();
        final var covariance = s.getCovariance();
        final var colorData = s.getColorData();

        s.copyFrom(s);

        assertEquals(NEW_ID, s.getId());
        assertSame(point, s.getPoint());
        assertSame(reconstructedPoint, s.getReconstructedPoint());
        assertSame(covariance, s.getCovariance());
        assertSame(colorData, s.getColorData());
    }

    /**
     * Checks that copying from a null instance is rejected.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var s = new Sample2D();

        assertThrows(NullPointerException.class, () -> s.copyFrom(null));
    }

    /**
     * Checks that copying from an instance of a subclass is rejected and keeps the state.
     */
    @Test
    void copyFrom_whenAnotherClass_throwsIllegalArgumentException() {
        final var s = filledSample();
        final var other = mock(Sample2D.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> s.copyFrom(other));
        assertSameState(filledSample(), s);
    }

    /**
     * Checks that the state is kept when a nested object of the other sample cannot be copied.
     */
    @Test
    void copyFrom_whenNestedCopyFails_keepsState() {
        final var s = filledSample();
        final var point = s.getPoint();
        final var other = new Sample2D();
        final var colorData = mock(PointColorData.class);
        when(colorData.copy()).thenThrow(IllegalArgumentException.class);
        other.setColorData(colorData);

        assertThrows(IllegalArgumentException.class, () -> s.copyFrom(other));
        assertSameState(filledSample(), s);
        assertSame(point, s.getPoint());
    }

    /**
     * Checks that all values are copied into the provided instance.
     */
    @Test
    void copyTo_whenAllValuesSet_replacesStateOfResult() {
        final var s = filledSample();
        final var result = new Sample2D();
        result.setId(OTHER_ID);

        s.copyTo(result);

        assertSameState(s, result);
        assertDifferentNestedObjects(s, result);
    }

    /**
     * Checks that a null result is rejected.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var s = new Sample2D();

        assertThrows(NullPointerException.class, () -> s.copyTo(null));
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
     * Creates a sample having all of its values set.
     *
     * @return the sample.
     */
    private static Sample2D filledSample() {
        final var reconstructedPoint = new ReconstructedPoint3D();
        reconstructedPoint.setId(RECONSTRUCTED_ID);
        reconstructedPoint.setPoint(new InhomogeneousPoint3D(POINT_X, POINT_Y, POINT_Z));

        final var colorData = new CustomPointColorData();
        colorData.setId(COLOR_ID);
        colorData.setQualityScore(NEW_QUALITY_SCORE);

        final var result = new Sample2D();
        result.setId(NEW_ID);
        result.setViewId(NEW_VIEW_ID);
        result.setPoint(new InhomogeneousPoint2D(POINT_X, POINT_Y));
        result.setReconstructedPoint(reconstructedPoint);
        result.setQualityScore(NEW_QUALITY_SCORE);
        result.setCovariance(identityCovariance());
        result.setColorData(colorData);
        result.setPointId(NEW_POINT_ID);
        result.setInlier(false);
        return result;
    }

    /**
     * Creates an identity covariance for a sample.
     *
     * @return the covariance.
     */
    private static Matrix identityCovariance() {
        try {
            return Matrix.identity(COVARIANCE_SIZE, COVARIANCE_SIZE);
        } catch (final WrongSizeException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Checks that two samples having all of their values set are equal.
     *
     * @param expected instance providing the expected values.
     * @param actual   instance to check.
     */
    private static void assertSameState(final Sample2D expected, final Sample2D actual) {
        assertEquals(expected.getId(), actual.getId());
        assertEquals(expected.getViewId(), actual.getViewId());
        assertEquals(expected.getPoint(), actual.getPoint());
        assertEquals(expected.getReconstructedPoint().getId(), actual.getReconstructedPoint().getId());
        assertEquals(expected.getReconstructedPoint().getPoint(), actual.getReconstructedPoint().getPoint());
        assertEquals(expected.getQualityScore(), actual.getQualityScore(), 0.0);
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertSame(expected.getColorData().getClass(), actual.getColorData().getClass());
        assertEquals(expected.getColorData().getId(), actual.getColorData().getId());
        assertEquals(expected.getColorData().getQualityScore(), actual.getColorData().getQualityScore(), 0.0);
        assertEquals(expected.getPointId(), actual.getPointId());
        assertEquals(expected.isInlier(), actual.isInlier());
    }

    /**
     * Checks that two samples do not share any mutable nested object.
     *
     * @param first  first instance.
     * @param second second instance.
     */
    private static void assertDifferentNestedObjects(final Sample2D first, final Sample2D second) {
        assertNotSame(first.getPoint(), second.getPoint());
        assertNotSame(first.getReconstructedPoint(), second.getReconstructedPoint());
        assertNotSame(first.getReconstructedPoint().getPoint(), second.getReconstructedPoint().getPoint());
        assertNotSame(first.getCovariance(), second.getCovariance());
        assertNotSame(first.getColorData(), second.getColorData());
    }

    /**
     * Checks that a sample has default values.
     *
     * @param actual instance to check.
     */
    private static void assertDefaultState(final Sample2D actual) {
        assertNull(actual.getId());
        assertEquals(0, actual.getViewId());
        assertNull(actual.getPoint());
        assertNull(actual.getReconstructedPoint());
        assertEquals(Sample2D.DEFAULT_QUALITY_SCORE, actual.getQualityScore(), 0.0);
        assertNull(actual.getCovariance());
        assertNull(actual.getColorData());
        assertNull(actual.getPointId());
        assertTrue(actual.isInlier());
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
}
