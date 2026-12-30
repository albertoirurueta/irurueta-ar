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
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.MockMakers;

import java.io.IOException;
import java.io.ObjectStreamClass;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link ReconstructedPoint3D}.
 */
class ReconstructedPoint3DTest {

    /**
     * Version of the serialized form of earlier builds.
     */
    private static final long SERIAL_VERSION_UID = 5404745238151066786L;

    /** Quality score set on the instances under test. */
    private static final double NEW_QUALITY_SCORE = 5.0;

    /** Confidence of the computed accuracies. */
    private static final double CONFIDENCE = 0.95;

    /** Variance of the x coordinate of the diagonal covariance. */
    private static final double VARIANCE_X = 1e-4;

    /** Variance of the y coordinate of the diagonal covariance. */
    private static final double VARIANCE_Y = 4e-4;

    /** Variance of the z coordinate of the diagonal covariance. */
    private static final double VARIANCE_Z = 9e-4;

    /** Smallest semi-axis of the ellipsoid of the diagonal covariance. */
    private static final double SMALLEST_SEMI_AXIS = 0.02795;

    /** Middle semi-axis of the ellipsoid of the diagonal covariance. */
    private static final double MIDDLE_SEMI_AXIS = 0.0559;

    /** Largest semi-axis of the ellipsoid of the diagonal covariance. */
    private static final double LARGEST_SEMI_AXIS = 0.08385;

    /** Negative confidence, which is invalid. */
    private static final double NEGATIVE_CONFIDENCE = -0.1;

    /** Confidence above 1, which is invalid. */
    private static final double EXCESSIVE_CONFIDENCE = 1.1;

    /** Negative relative scale error, which is invalid. */
    private static final double NEGATIVE_SCALE_ERROR = -0.01;

    /** Allowed error of the semi-axes. */
    private static final double SEMI_AXIS_TOLERANCE = 1e-4;

    /** Known baseline of the reconstruction. */
    private static final double BASELINE = 2.0;

    /** Standard deviation of the known baseline. */
    private static final double BASELINE_STANDARD_DEVIATION = 0.02;

    /** Relative scale error expected for the baseline and its standard deviation. */
    private static final double RELATIVE_SCALE_ERROR = 0.01;

    /** Inhomogeneous x coordinate of the point. */
    private static final double X = 3.0;

    /** Inhomogeneous y coordinate of the point. */
    private static final double Y = 4.0;

    /** Inhomogeneous z coordinate of the point. */
    private static final double Z = 12.0;

    /** Distance from the point to the origin. */
    private static final double DISTANCE = 13.0;

    /** Relative error allowed in the variances. */
    private static final double RELATIVE_TOLERANCE = 1e-9;

    /** Identifier of the point being copied. */
    private static final String COPIED_ID = "copied";

    /** Identifier of the color data being copied. */
    private static final String COLOR_ID = "color";

    /** Identifier set to modify a copy or an instance being overwritten. */
    private static final String OTHER_ID = "other";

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
     * Checks the semi-axes of the ellipsoid of a diagonal covariance.
     */
    @Test
    void getAccuracy_whenDiagonalCovariance_returnsExpectedSemiAxes() throws Exception {
        final var rp = new ReconstructedPoint3D();
        rp.setCovariance(createDiagonalCovariance());

        final var accuracy = rp.getAccuracy(CONFIDENCE);

        final var semiAxes = accuracy.toEllipsoid().getSemiAxesLengths().clone();
        Arrays.sort(semiAxes);
        assertArrayEquals(new double[]{SMALLEST_SEMI_AXIS, MIDDLE_SEMI_AXIS, LARGEST_SEMI_AXIS}, semiAxes,
                SEMI_AXIS_TOLERANCE);
    }

    /**
     * Checks that there is no accuracy without a covariance.
     */
    @Test
    void getAccuracy_whenNoCovariance_returnsNull() {
        final var rp = new ReconstructedPoint3D();

        assertNull(rp.getAccuracy(CONFIDENCE));
        assertNull(rp.getAccuracy(CONFIDENCE, RELATIVE_SCALE_ERROR));
    }

    /**
     * Checks that an invalid confidence is rejected, even without a covariance.
     *
     * @param confidence invalid confidence.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, NEGATIVE_CONFIDENCE, EXCESSIVE_CONFIDENCE, Double.NaN})
    void getAccuracy_whenInvalidConfidence_throwsIllegalArgumentException(final double confidence) {
        final var rp = new ReconstructedPoint3D();

        assertThrows(IllegalArgumentException.class, () -> rp.getAccuracy(confidence));
        assertThrows(IllegalArgumentException.class, () -> rp.getAccuracy(confidence, RELATIVE_SCALE_ERROR));
    }

    /**
     * Checks that an invalid scale error is rejected, even without a covariance.
     *
     * @param relativeScaleError invalid relative scale error.
     */
    @ParameterizedTest
    @ValueSource(doubles = {NEGATIVE_SCALE_ERROR, Double.NaN, Double.POSITIVE_INFINITY})
    void getAccuracy_whenInvalidRelativeScaleError_throwsIllegalArgumentException(final double relativeScaleError) {
        final var rp = new ReconstructedPoint3D();

        assertThrows(IllegalArgumentException.class, () -> rp.getAccuracy(CONFIDENCE, relativeScaleError));
    }

    /**
     * Checks that the scale error of a known baseline reconstruction only increases the variance along the direction
     * from the origin to the point, by the square of the error times the distance.
     */
    @Test
    void getAccuracy_whenRelativeScaleError_increasesVarianceAlongDirectionToOrigin() throws Exception {
        final var configuration = new KnownBaselineSparseReconstructorConfiguration()
                .setBaseline(BASELINE)
                .setBaselineStandardDeviation(BASELINE_STANDARD_DEVIATION);
        final var reconstructor = new KnownBaselineSparseReconstructor(configuration,
                mock(KnownBaselineSparseReconstructorListener.class));
        final var relativeScaleError = reconstructor.getRelativeScaleError();
        final var rp = new ReconstructedPoint3D();
        rp.setPoint(new InhomogeneousPoint3D(X, Y, Z));
        rp.setCovariance(createDiagonalCovariance());

        final var without = rp.getAccuracy(CONFIDENCE).getCovarianceMatrix();
        final var with = rp.getAccuracy(CONFIDENCE, relativeScaleError).getCovarianceMatrix();

        assertEquals(RELATIVE_SCALE_ERROR, relativeScaleError, 0.0);
        final var direction = new double[]{X / DISTANCE, Y / DISTANCE, Z / DISTANCE};
        final var expectedIncrease = Math.pow(RELATIVE_SCALE_ERROR * DISTANCE, 2.0);
        assertEquals(expectedIncrease, variance(with, direction) - variance(without, direction),
                RELATIVE_TOLERANCE * expectedIncrease);

        // two unit vectors that are perpendicular to the direction and to each other
        final var horizontal = Math.hypot(X, Y);
        final var perpendicular1 = new double[]{-Y / horizontal, X / horizontal, 0.0};
        final var perpendicular2 = new double[]{
            -X * Z / (horizontal * DISTANCE), -Y * Z / (horizontal * DISTANCE), horizontal / DISTANCE
        };
        for (final var perpendicular : new double[][]{perpendicular1, perpendicular2}) {
            final var expected = variance(without, perpendicular);
            assertEquals(expected, variance(with, perpendicular), RELATIVE_TOLERANCE * expected);
        }
    }

    /**
     * Checks that there is no accuracy with a scale error when there is no point.
     */
    @Test
    void getAccuracy_whenRelativeScaleErrorWithoutPoint_returnsNull() throws WrongSizeException {
        final var rp = new ReconstructedPoint3D();
        rp.setCovariance(createDiagonalCovariance());

        assertNull(rp.getAccuracy(CONFIDENCE, RELATIVE_SCALE_ERROR));
    }

    /**
     * Checks that a covariance that is not 3 x 3 is rejected.
     *
     * @param rows    number of rows of the covariance.
     * @param columns number of columns of the covariance.
     */
    @ParameterizedTest
    @CsvSource({"2, 2", "4, 4", "3, 4", "4, 3"})
    void getAccuracy_whenWrongCovarianceSize_throwsIllegalStateException(final int rows, final int columns)
            throws WrongSizeException {
        final var rp = new ReconstructedPoint3D();
        rp.setCovariance(new Matrix(rows, columns));

        assertThrows(IllegalStateException.class, () -> rp.getAccuracy(CONFIDENCE));
        assertThrows(IllegalStateException.class, () -> rp.getAccuracy(CONFIDENCE, RELATIVE_SCALE_ERROR));
    }

    /**
     * Checks that computing the accuracy with a scale error does not modify the covariance of the point.
     */
    @Test
    void getAccuracy_whenRelativeScaleError_keepsCovarianceUnchanged() throws WrongSizeException {
        final var rp = new ReconstructedPoint3D();
        rp.setPoint(new InhomogeneousPoint3D(X, Y, Z));
        final var covariance = createDiagonalCovariance();
        rp.setCovariance(covariance);

        rp.getAccuracy(CONFIDENCE, RELATIVE_SCALE_ERROR);

        assertSame(covariance, rp.getCovariance());
        assertEquals(createDiagonalCovariance(), covariance);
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
     * Checks that the serialized form keeps the version of earlier builds, whose data must still be readable.
     */
    @Test
    void serialVersionUid_whenLookedUp_keepsValueOfEarlierBuilds() {
        assertEquals(SERIAL_VERSION_UID, ObjectStreamClass.lookup(ReconstructedPoint3D.class).getSerialVersionUID());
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
     * Checks that the copy constructor copies every value.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void constructor_whenCopy_copiesAllValues() throws WrongSizeException {
        final var rp = filledPoint();

        final var result = new ReconstructedPoint3D(rp);

        assertNotSame(rp, result);
        assertSameState(rp, result);
    }

    /**
     * Checks that the copy constructor does not share nested objects.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void constructor_whenCopy_doesNotShareNestedObjects() throws WrongSizeException {
        final var rp = filledPoint();

        final var result = new ReconstructedPoint3D(rp);

        assertDifferentNestedObjects(rp, result);
    }

    /**
     * Checks that the copy constructor keeps null values.
     */
    @Test
    void constructor_whenCopyOfDefaultInstance_keepsNullValues() {
        final var result = new ReconstructedPoint3D(new ReconstructedPoint3D());

        assertDefaultState(result);
    }

    /**
     * Checks that the copy constructor rejects a null instance.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new ReconstructedPoint3D(null));
    }

    /**
     * Checks that the copy constructor rejects an instance of a subclass.
     */
    @Test
    void constructor_whenCopyOfAnotherClass_throwsIllegalArgumentException() {
        final var other = mock(ReconstructedPoint3D.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> new ReconstructedPoint3D(other));
    }

    /**
     * Checks that a copy has the same class and values as the original instance.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenAllValuesSet_returnsEqualInstance() throws WrongSizeException {
        final var rp = filledPoint();

        final var result = rp.copy();

        assertNotSame(rp, result);
        assertSame(rp.getClass(), result.getClass());
        assertSameState(rp, result);
    }

    /**
     * Checks that a copy of a default instance keeps null values.
     */
    @Test
    void copy_whenDefaultInstance_keepsNullValues() {
        final var result = new ReconstructedPoint3D().copy();

        assertDefaultState(result);
    }

    /**
     * Checks that a copy does not share nested objects.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenAllValuesSet_doesNotShareNestedObjects() throws WrongSizeException {
        final var rp = filledPoint();

        final var result = rp.copy();

        assertDifferentNestedObjects(rp, result);
    }

    /**
     * Checks that modifying the point of a copy keeps the original one.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenPointOfCopyIsModified_keepsOriginal() throws WrongSizeException {
        final var rp = filledPoint();
        final var result = rp.copy();

        result.getPoint().setInhomogeneousCoordinates(Z, Y, X);

        assertEquals(new InhomogeneousPoint3D(X, Y, Z), rp.getPoint());
    }

    /**
     * Checks that modifying the covariance of a copy keeps the original one.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenCovarianceOfCopyIsModified_keepsOriginal() throws WrongSizeException {
        final var rp = filledPoint();
        final var result = rp.copy();

        result.getCovariance().setElementAt(0, 0, VARIANCE_Z);

        assertEquals(createDiagonalCovariance(), rp.getCovariance());
    }

    /**
     * Checks that modifying the color data of a copy keeps the original one.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenColorDataOfCopyIsModified_keepsOriginal() throws WrongSizeException {
        final var rp = filledPoint();
        final var result = rp.copy();

        result.getColorData().setId(OTHER_ID);

        assertEquals(COLOR_ID, rp.getColorData().getId());
    }

    /**
     * Checks that all values are replaced when copying from another instance.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenAllValuesSet_replacesState() throws WrongSizeException {
        final var rp = filledPoint();
        final var result = new ReconstructedPoint3D();

        result.copyFrom(rp);

        assertSameState(rp, result);
        assertDifferentNestedObjects(rp, result);
    }

    /**
     * Checks that copying from a default instance clears every value.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenDefaultInstance_clearsState() throws WrongSizeException {
        final var result = filledPoint();

        result.copyFrom(new ReconstructedPoint3D());

        assertDefaultState(result);
    }

    /**
     * Checks that nested objects are replaced rather than overwritten.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenNestedObjectsPresent_replacesThem() throws WrongSizeException {
        final var result = filledPoint();
        final var point = new InhomogeneousPoint3D(Z, Y, X);
        final var covariance = new Matrix(3, 3);
        final var colorData = new CustomPointColorData();
        result.setPoint(point);
        result.setCovariance(covariance);
        result.setColorData(colorData);

        result.copyFrom(filledPoint());

        assertNotSame(point, result.getPoint());
        assertEquals(new InhomogeneousPoint3D(Z, Y, X), point);
        assertNotSame(covariance, result.getCovariance());
        assertEquals(new Matrix(3, 3), covariance);
        assertNotSame(colorData, result.getColorData());
        assertNull(colorData.getId());
    }

    /**
     * Checks that copying an instance from itself keeps its state.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() throws WrongSizeException {
        final var rp = filledPoint();
        final var point = rp.getPoint();
        final var covariance = rp.getCovariance();
        final var colorData = rp.getColorData();

        rp.copyFrom(rp);

        assertEquals(COPIED_ID, rp.getId());
        assertSame(point, rp.getPoint());
        assertSame(covariance, rp.getCovariance());
        assertSame(colorData, rp.getColorData());
    }

    /**
     * Checks that copying from a null instance is rejected.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var rp = new ReconstructedPoint3D();

        assertThrows(NullPointerException.class, () -> rp.copyFrom(null));
    }

    /**
     * Checks that copying from an instance of a subclass is rejected and keeps the state.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenAnotherClass_throwsIllegalArgumentException() throws WrongSizeException {
        final var rp = filledPoint();
        final var other = mock(ReconstructedPoint3D.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> rp.copyFrom(other));
        assertSameState(filledPoint(), rp);
    }

    /**
     * Checks that the state is kept when a nested object of the other point cannot be copied.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenNestedCopyFails_keepsState() throws WrongSizeException {
        final var rp = filledPoint();
        final var point = rp.getPoint();
        final var other = new ReconstructedPoint3D();
        final var colorData = mock(PointColorData.class);
        when(colorData.copy()).thenThrow(IllegalArgumentException.class);
        other.setColorData(colorData);

        assertThrows(IllegalArgumentException.class, () -> rp.copyFrom(other));
        assertSameState(filledPoint(), rp);
        assertSame(point, rp.getPoint());
    }

    /**
     * Checks that all values are copied into the provided instance.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyTo_whenAllValuesSet_replacesStateOfResult() throws WrongSizeException {
        final var rp = filledPoint();
        final var result = new ReconstructedPoint3D();
        result.setId(OTHER_ID);

        rp.copyTo(result);

        assertSameState(rp, result);
        assertDifferentNestedObjects(rp, result);
    }

    /**
     * Checks that a null result is rejected.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var rp = new ReconstructedPoint3D();

        assertThrows(NullPointerException.class, () -> rp.copyTo(null));
    }

    /**
     * Creates a point having all of its values set.
     *
     * @return the point.
     * @throws WrongSizeException never.
     */
    private static ReconstructedPoint3D filledPoint() throws WrongSizeException {
        final var colorData = new CustomPointColorData();
        colorData.setId(COLOR_ID);
        colorData.setQualityScore(NEW_QUALITY_SCORE);

        final var result = new ReconstructedPoint3D();
        result.setId(COPIED_ID);
        result.setPoint(new InhomogeneousPoint3D(X, Y, Z));
        result.setInlier(true);
        result.setQualityScore(NEW_QUALITY_SCORE);
        result.setCovariance(createDiagonalCovariance());
        result.setColorData(colorData);
        return result;
    }

    /**
     * Checks that two points having all of their values set are equal.
     *
     * @param expected instance providing the expected values.
     * @param actual   instance to check.
     */
    private static void assertSameState(final ReconstructedPoint3D expected, final ReconstructedPoint3D actual) {
        assertEquals(expected.getId(), actual.getId());
        assertEquals(expected.getPoint(), actual.getPoint());
        assertEquals(expected.isInlier(), actual.isInlier());
        assertEquals(expected.getQualityScore(), actual.getQualityScore(), 0.0);
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertSame(expected.getColorData().getClass(), actual.getColorData().getClass());
        assertEquals(expected.getColorData().getId(), actual.getColorData().getId());
        assertEquals(expected.getColorData().getQualityScore(), actual.getColorData().getQualityScore(), 0.0);
    }

    /**
     * Checks that two points do not share any mutable nested object.
     *
     * @param first  first instance.
     * @param second second instance.
     */
    private static void assertDifferentNestedObjects(final ReconstructedPoint3D first,
                                                     final ReconstructedPoint3D second) {
        assertNotSame(first.getPoint(), second.getPoint());
        assertNotSame(first.getCovariance(), second.getCovariance());
        assertNotSame(first.getColorData(), second.getColorData());
    }

    /**
     * Checks that a point has default values.
     *
     * @param actual instance to check.
     */
    private static void assertDefaultState(final ReconstructedPoint3D actual) {
        assertNull(actual.getId());
        assertNull(actual.getPoint());
        assertFalse(actual.isInlier());
        assertEquals(ReconstructedPoint3D.DEFAULT_QUALITY_SCORE, actual.getQualityScore(), 0.0);
        assertNull(actual.getCovariance());
        assertNull(actual.getColorData());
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
     * Creates a diagonal 3 x 3 covariance.
     *
     * @return a new covariance.
     */
    private static Matrix createDiagonalCovariance() throws WrongSizeException {
        return Matrix.diagonal(new double[]{VARIANCE_X, VARIANCE_Y, VARIANCE_Z});
    }

    /**
     * Computes the variance along a direction.
     *
     * @param covariance 3 x 3 covariance.
     * @param direction  unit vector.
     * @return variance along the direction.
     */
    private static double variance(final Matrix covariance, final double[] direction) {
        var result = 0.0;
        for (var row = 0; row < direction.length; row++) {
            for (var column = 0; column < direction.length; column++) {
                result += direction[row] * covariance.getElementAt(row, column) * direction[column];
            }
        }
        return result;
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
