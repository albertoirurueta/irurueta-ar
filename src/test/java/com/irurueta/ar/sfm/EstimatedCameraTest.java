/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.geometry.Accuracy3D;
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.MockMakers;

import java.io.IOException;
import java.io.ObjectStreamClass;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link EstimatedCamera}.
 */
class EstimatedCameraTest {

    /**
     * Version of the serialized form of earlier builds.
     */
    private static final long SERIAL_VERSION_UID = 6549034665573546450L;

    /** Minimum random rotation angle, in degrees. */
    private static final double MIN_ANGLE_DEGREES = -30.0;
    /** Maximum random rotation angle, in degrees. */
    private static final double MAX_ANGLE_DEGREES = 30.0;

    /** Minimum random focal length. */
    private static final double MIN_FOCAL_LENGTH = 1.0;
    /** Maximum random focal length. */
    private static final double MAX_FOCAL_LENGTH = 100.0;

    /** Minimum random skewness. */
    private static final double MIN_SKEWNESS = -1.0;
    /** Maximum random skewness. */
    private static final double MAX_SKEWNESS = 1.0;

    /** Minimum random principal point coordinate. */
    private static final double MIN_PRINCIPAL_POINT = 0.0;
    /** Maximum random principal point coordinate. */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /** Minimum random camera center coordinate. */
    private static final double MIN_RANDOM_VALUE = -100.0;
    /** Maximum random camera center coordinate. */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /** Quality score set on the instance under test. */
    private static final double NEW_QUALITY_SCORE = 5.0;
    /** Quality score of the serialized instance. */
    private static final double SERIALIZED_QUALITY_SCORE = 0.5;

    /**
     * A confidence below the valid range.
     */
    private static final double NEGATIVE_CONFIDENCE = -0.1;

    /**
     * A confidence above the valid range.
     */
    private static final double EXCESSIVE_CONFIDENCE = 1.1;

    /**
     * A relative scale error below the valid range.
     */
    private static final double NEGATIVE_SCALE_ERROR = -0.01;

    /**
     * Size smaller than the one of the covariance of a camera.
     */
    private static final int SMALL_WRONG_SIZE = 3;

    /**
     * Size larger than the one of the covariance of a camera.
     */
    private static final int LARGE_WRONG_SIZE = 12;

    /**
     * Size of a covariance that is not the one of a camera.
     */
    private static final int WRONG_SIZE = 4;

    /** Size of the covariance of the pose of a camera. */
    private static final int POSE_SIZE = 6;
    /** Size of the covariance of the pose and intrinsic parameters of a camera. */
    private static final int FULL_SIZE = 11;
    /** Position of the centre in the covariance of a camera. */
    private static final int CENTRE_START = 3;

    /** Confidence used by the accuracy tests. */
    private static final double CONFIDENCE = 0.95;
    /** Maximum confidence. */
    private static final double FULL_CONFIDENCE = 1.0;

    /** Variances of the centre used by the accuracy tests. */
    private static final double[] CENTRE_VARIANCES = {1e-4, 4e-4, 9e-4};
    /** Expected semi-axes of the centre at the confidence used by the tests. */
    private static final double[] CENTRE_SEMI_AXES = {0.02795, 0.0559, 0.08385};
    /** Tolerance of the expected semi-axes. */
    private static final double SEMI_AXES_TOLERANCE = 1e-4;

    /** Variances of the rotation used by the tests. */
    private static final double[] ROTATION_VARIANCES = {1e-6, 4e-6, 9e-6};
    /** Expected standard deviations of the rotation. */
    private static final double[] ROTATION_DEVIATIONS = {1e-3, 2e-3, 3e-3};
    /** Variances of the intrinsic parameters, having a fixed skewness. */
    private static final double[] INTRINSIC_VARIANCES = {4.0, 9.0, 16.0, 25.0, 0.0};
    /** Expected standard deviations of the intrinsic parameters. */
    private static final double[] INTRINSIC_DEVIATIONS = {2.0, 3.0, 4.0, 5.0, 0.0};

    /** Relative error of the scale used by the tests. */
    private static final double SCALE_ERROR = 0.01;
    /** Factor making a camera matrix not normalized. */
    private static final double MATRIX_SCALE = 7.0;
    /** Tolerance of the comparisons. */
    private static final double TOLERANCE = 1e-9;

    /** Identifier of the copied instance. */
    private static final String COPIED_ID = "copied";
    /** View identifier of the copied instance. */
    private static final int COPIED_VIEW_ID = 3;
    /** Value written to check that copies do not share data. */
    private static final double CHANGED_VALUE = 123.0;

    /**
     * Checks the values of a newly created instance.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var ec = new EstimatedCamera();

        // check default values
        assertNull(ec.getId());
        assertEquals(0, ec.getViewId());
        assertNull(ec.getCamera());
        assertEquals(EstimatedCamera.DEFAULT_QUALITY_SCORE, ec.getQualityScore(), 0.0);
        assertNull(ec.getCovariance());
    }

    /**
     * Checks the default identifier.
     */
    @Test
    void getId_whenDefault_returnsNull() {
        final var ec = new EstimatedCamera();

        assertNull(ec.getId());
    }

    /**
     * Checks that the identifier can be modified.
     */
    @Test
    void setId_whenValid_updatesValue() {
        final var ec = new EstimatedCamera();

        ec.setId("id");

        assertEquals("id", ec.getId());
    }

    /**
     * Checks the default view identifier.
     */
    @Test
    void getViewId_whenDefault_returnsZero() {
        final var ec = new EstimatedCamera();

        assertEquals(0, ec.getViewId());
    }

    /**
     * Checks that the view identifier can be modified.
     */
    @Test
    void setViewId_whenValid_updatesValue() {
        final var ec = new EstimatedCamera();

        ec.setViewId(1);

        assertEquals(1, ec.getViewId());
    }

    /**
     * Checks the default camera.
     */
    @Test
    void getCamera_whenDefault_returnsNull() {
        final var ec = new EstimatedCamera();

        assertNull(ec.getCamera());
    }

    /**
     * Checks that the camera can be modified.
     */
    @Test
    void setCamera_whenValid_updatesValue() {
        final var ec = new EstimatedCamera();

        final var camera = new PinholeCamera();
        ec.setCamera(camera);

        assertSame(camera, ec.getCamera());
    }

    /**
     * Checks the default quality score.
     */
    @Test
    void getQualityScore_whenDefault_returnsDefaultValue() {
        final var ec = new EstimatedCamera();

        assertEquals(EstimatedCamera.DEFAULT_QUALITY_SCORE, ec.getQualityScore(), 0.0);
    }

    /**
     * Checks that the quality score can be modified.
     */
    @Test
    void setQualityScore_whenValid_updatesValue() {
        final var ec = new EstimatedCamera();

        ec.setQualityScore(NEW_QUALITY_SCORE);

        assertEquals(NEW_QUALITY_SCORE, ec.getQualityScore(), 0.0);
    }

    /**
     * Checks the default covariance.
     */
    @Test
    void getCovariance_whenDefault_returnsNull() {
        final var ec = new EstimatedCamera();

        assertNull(ec.getCovariance());
    }

    /**
     * Checks that the covariance can be modified.
     */
    @Test
    void setCovariance_whenValid_updatesValue() throws WrongSizeException {
        final var ec = new EstimatedCamera();

        final var cov = new Matrix(12, 12);
        ec.setCovariance(cov);

        assertSame(cov, ec.getCovariance());
    }

    /**
     * Checks that the serialized form keeps the version of earlier builds, whose data must still be readable.
     */
    @Test
    void serialVersionUid_whenLookedUp_keepsValueOfEarlierBuilds() {
        assertEquals(SERIAL_VERSION_UID, ObjectStreamClass.lookup(EstimatedCamera.class).getSerialVersionUID());
    }

    /**
     * Checks that all values survive serialization and deserialization.
     */
    @Test
    void serialize_whenAllValuesSet_preservesValues() throws WrongSizeException, IOException, ClassNotFoundException {
        final var ec1 = new EstimatedCamera();

        // set new values
        ec1.setId("id");
        ec1.setViewId(1);

        final var randomizer = new UniformRandomizer();
        final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var center = new InhomogeneousPoint3D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

        final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

        final var camera = new PinholeCamera(intrinsic, rotation, center);

        ec1.setCamera(camera);
        ec1.setQualityScore(SERIALIZED_QUALITY_SCORE);

        final var cov = new Matrix(12, 12);
        ec1.setCovariance(cov);

        // check
        assertEquals("id", ec1.getId());
        assertEquals(1, ec1.getViewId());
        assertSame(camera, ec1.getCamera());
        assertEquals(SERIALIZED_QUALITY_SCORE, ec1.getQualityScore(), 0.0);
        assertSame(cov, ec1.getCovariance());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(ec1);
        final var ec2 = SerializationHelper.<EstimatedCamera>deserialize(bytes);

        // check
        assertEquals(ec1.getId(), ec2.getId());
        assertEquals(ec1.getViewId(), ec2.getViewId());
        assertEquals(ec1.getCamera().getInternalMatrix(), ec2.getCamera().getInternalMatrix());
        assertEquals(ec1.getQualityScore(), ec2.getQualityScore(), 0.0);
        assertEquals(ec1.getCovariance(), ec2.getCovariance());
    }

    /**
     * Checks the semi-axes obtained from the centre block of a covariance.
     *
     * @param size value being tested.
     * @throws WrongSizeException never.
     * @throws InvalidRotationMatrixException never.
     */
    @ParameterizedTest
    @ValueSource(ints = {POSE_SIZE, FULL_SIZE})
    void getCenterAccuracy_whenCovariance_returnsSemiAxesOfCentreBlock(final int size)
            throws WrongSizeException, InvalidRotationMatrixException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(size));

        final var accuracy = ec.getCenterAccuracy(CONFIDENCE);

        assertNotNull(accuracy);
        assertEquals(CONFIDENCE, accuracy.getConfidence(), 0.0);
        assertArrayEquals(CENTRE_SEMI_AXES, sortedSemiAxes(accuracy), SEMI_AXES_TOLERANCE);
    }

    /**
     * Checks that there is no accuracy without covariance.
     */
    @Test
    void getCenterAccuracy_whenNoCovariance_returnsNull() {
        final var ec = new EstimatedCamera();

        assertNull(ec.getCenterAccuracy(CONFIDENCE));
        assertNull(ec.getCenterAccuracy(CONFIDENCE, SCALE_ERROR));
    }

    /**
     * Checks that an invalid confidence is rejected, with and without covariance.
     *
     * @param confidence value being tested.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(doubles = {0.0, NEGATIVE_CONFIDENCE, EXCESSIVE_CONFIDENCE, Double.NaN})
    void getCenterAccuracy_whenInvalidConfidence_throwsIllegalArgumentException(final double confidence)
            throws WrongSizeException {
        final var ec = new EstimatedCamera();

        assertThrows(IllegalArgumentException.class, () -> ec.getCenterAccuracy(confidence));

        ec.setCovariance(covariance(POSE_SIZE));
        assertThrows(IllegalArgumentException.class, () -> ec.getCenterAccuracy(confidence));

        // arguments are checked before the size of the covariance
        ec.setCovariance(new Matrix(WRONG_SIZE, WRONG_SIZE));
        assertThrows(IllegalArgumentException.class, () -> ec.getCenterAccuracy(confidence));
    }

    /**
     * Checks that an invalid relative scale error is rejected.
     *
     * @param error value being tested.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(doubles = {NEGATIVE_SCALE_ERROR, Double.NaN, Double.POSITIVE_INFINITY})
    void getCenterAccuracy_whenInvalidScaleError_throwsIllegalArgumentException(final double error)
            throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(POSE_SIZE));
        ec.setCamera(new PinholeCamera());

        assertThrows(IllegalArgumentException.class, () -> ec.getCenterAccuracy(CONFIDENCE, error));
    }

    /**
     * Checks that the zero pose block of the reference camera gives an ellipsoid with semi-axes of length zero.
     *
     * @throws WrongSizeException never.
     * @throws InvalidRotationMatrixException never.
     */
    @Test
    void getCenterAccuracy_whenZeroPoseBlock_returnsZeroSemiAxes()
            throws WrongSizeException, InvalidRotationMatrixException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(new Matrix(FULL_SIZE, FULL_SIZE));

        final var accuracy = ec.getCenterAccuracy(CONFIDENCE);

        assertNotNull(accuracy);
        assertArrayEquals(new double[CENTRE_VARIANCES.length], sortedSemiAxes(accuracy), 0.0);
    }

    /**
     * Checks that the maximum confidence gives an infinite ellipsoid for a covariance of full rank.
     *
     * @throws WrongSizeException never.
     * @throws InvalidRotationMatrixException never.
     */
    @Test
    void getCenterAccuracy_whenFullConfidence_returnsInfiniteSemiAxes()
            throws WrongSizeException, InvalidRotationMatrixException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(POSE_SIZE));

        final var accuracy = ec.getCenterAccuracy(FULL_CONFIDENCE);

        assertNotNull(accuracy);
        assertTrue(Arrays.stream(sortedSemiAxes(accuracy)).allMatch(Double::isInfinite));
    }

    /**
     * Checks that the scale error gives the same result for decomposed and not decomposed cameras, which are not
     * modified.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getCenterAccuracy_whenScaleError_givesSameResultWithoutModifyingCamera() throws WrongSizeException {
        final var intrinsic = new PinholeCameraIntrinsicParameters(MAX_FOCAL_LENGTH, MAX_FOCAL_LENGTH,
                MIN_PRINCIPAL_POINT, MIN_PRINCIPAL_POINT, 0.0);
        final var rotation = new MatrixRotation3D(Math.toRadians(MIN_ANGLE_DEGREES),
                Math.toRadians(MAX_ANGLE_DEGREES), 0.0);
        final var centre = new InhomogeneousPoint3D(1.0, 2.0, 3.0);
        final var decomposed = new PinholeCamera(intrinsic, rotation, centre);

        final var matrix = decomposed.getInternalMatrix().multiplyByScalarAndReturnNew(MATRIX_SCALE);
        final var notDecomposed = new PinholeCamera(new Matrix(matrix));
        assertTrue(decomposed.isCameraCenterAvailable());
        assertFalse(notDecomposed.isCameraCenterAvailable());
        final var decomposedMatrix = new Matrix(decomposed.getInternalMatrix());

        final var ec1 = new EstimatedCamera();
        ec1.setCovariance(covariance(POSE_SIZE));
        ec1.setCamera(decomposed);
        final var ec2 = new EstimatedCamera();
        ec2.setCovariance(covariance(POSE_SIZE));
        ec2.setCamera(notDecomposed);

        final var accuracy1 = ec1.getCenterAccuracy(CONFIDENCE, SCALE_ERROR);
        final var accuracy2 = ec2.getCenterAccuracy(CONFIDENCE, SCALE_ERROR);

        assertNotNull(accuracy1);
        assertNotNull(accuracy2);
        final var expected = Matrix.diagonal(CENTRE_VARIANCES);
        final var coordinates = new double[]{centre.getInhomX(), centre.getInhomY(), centre.getInhomZ()};
        for (var i = 0; i < coordinates.length; i++) {
            for (var j = 0; j < coordinates.length; j++) {
                expected.setElementAt(i, j, expected.getElementAt(i, j)
                        + SCALE_ERROR * SCALE_ERROR * coordinates[i] * coordinates[j]);
            }
        }
        assertTrue(expected.equals(accuracy1.getCovarianceMatrix(), TOLERANCE));
        assertTrue(expected.equals(accuracy2.getCovarianceMatrix(), TOLERANCE));
        assertEquals(decomposedMatrix, decomposed.getInternalMatrix());
        assertEquals(matrix, notDecomposed.getInternalMatrix());
        assertFalse(notDecomposed.isCameraCenterAvailable());
    }

    /**
     * Checks that without camera there is only accuracy when the scale error is ignored.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getCenterAccuracy_whenNoCamera_returnsNullOnlyWithScaleError() throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(POSE_SIZE));

        assertNotNull(ec.getCenterAccuracy(CONFIDENCE));
        assertNull(ec.getCenterAccuracy(CONFIDENCE, SCALE_ERROR));
    }

    /**
     * Checks that a camera whose centre is at infinity has no accuracy with a scale error.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getCenterAccuracy_whenCentreAtInfinityAndScaleError_returnsNull() throws WrongSizeException {
        final var matrix = new Matrix(3, 4);
        matrix.setElementAt(0, 0, 1.0);
        matrix.setElementAt(1, 1, 1.0);
        matrix.setElementAt(2, 3, 1.0);
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(POSE_SIZE));
        ec.setCamera(new PinholeCamera(matrix));

        assertNull(ec.getCenterAccuracy(CONFIDENCE, SCALE_ERROR));
    }

    /**
     * Checks that a covariance of a wrong size is rejected by all methods.
     *
     * @param size value being tested.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(ints = {SMALL_WRONG_SIZE, LARGE_WRONG_SIZE})
    void getCenterAccuracy_whenWrongSize_throwsIllegalStateException(final int size) throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(new Matrix(size, size));

        assertThrows(IllegalStateException.class, () -> ec.getCenterAccuracy(CONFIDENCE));
        assertThrows(IllegalStateException.class, () -> ec.getCenterAccuracy(CONFIDENCE, SCALE_ERROR));
    }

    /**
     * Checks that a covariance that is not square is rejected.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getRotationStandardDeviations_whenNotSquare_throwsIllegalStateException() throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(new Matrix(POSE_SIZE, FULL_SIZE));

        assertThrows(IllegalStateException.class, ec::getRotationStandardDeviations);
    }

    /**
     * Checks the standard deviations of the rotation.
     *
     * @param size value being tested.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @ValueSource(ints = {POSE_SIZE, FULL_SIZE})
    void getRotationStandardDeviations_whenCovariance_returnsSquareRoots(final int size) throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(size));

        assertArrayEquals(ROTATION_DEVIATIONS, ec.getRotationStandardDeviations(), TOLERANCE);
    }

    /**
     * Checks that there are no rotation standard deviations without covariance.
     */
    @Test
    void getRotationStandardDeviations_whenNoCovariance_returnsNull() {
        final var ec = new EstimatedCamera();

        assertNull(ec.getRotationStandardDeviations());
    }

    /**
     * Checks that the zero pose block of the reference camera gives zero standard deviations.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getRotationStandardDeviations_whenZeroPoseBlock_returnsZeros() throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(new Matrix(FULL_SIZE, FULL_SIZE));

        assertArrayEquals(new double[ROTATION_VARIANCES.length], ec.getRotationStandardDeviations(), 0.0);
    }

    /**
     * Checks that a covariance of a wrong size is rejected.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getRotationStandardDeviations_whenWrongSize_throwsIllegalStateException() throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(new Matrix(FULL_SIZE + 1, FULL_SIZE + 1));

        assertThrows(IllegalStateException.class, ec::getRotationStandardDeviations);
    }

    /**
     * Checks the standard deviations of the intrinsic parameters, where a fixed skewness has zero.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getIntrinsicParametersStandardDeviations_whenFullCovariance_returnsSquareRoots() throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(FULL_SIZE));

        assertArrayEquals(INTRINSIC_DEVIATIONS, ec.getIntrinsicParametersStandardDeviations(), TOLERANCE);
    }

    /**
     * Checks that a covariance of the pose has no standard deviations of intrinsic parameters.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getIntrinsicParametersStandardDeviations_whenPoseCovariance_returnsNull() throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(covariance(POSE_SIZE));

        assertNull(ec.getIntrinsicParametersStandardDeviations());
    }

    /**
     * Checks that there are no intrinsic standard deviations without covariance.
     */
    @Test
    void getIntrinsicParametersStandardDeviations_whenNoCovariance_returnsNull() {
        final var ec = new EstimatedCamera();

        assertNull(ec.getIntrinsicParametersStandardDeviations());
    }

    /**
     * Checks that a covariance of a wrong size is rejected.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void getIntrinsicParametersStandardDeviations_whenWrongSize_throwsIllegalStateException()
            throws WrongSizeException {
        final var ec = new EstimatedCamera();
        ec.setCovariance(new Matrix(POSE_SIZE - 1, POSE_SIZE - 1));

        assertThrows(IllegalStateException.class, ec::getIntrinsicParametersStandardDeviations);
    }

    /**
     * Checks that instances are copyable.
     */
    @Test
    void constructor_whenNoArguments_createsCopyableInstance() {
        assertInstanceOf(Copyable.class, new EstimatedCamera());
    }

    /**
     * Checks that the copy constructor copies every value into another instance.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void constructor_whenCopy_copiesAllValues() throws WrongSizeException {
        final var ec = filledCamera();

        final var result = new EstimatedCamera(ec);

        assertNotSame(ec, result);
        assertSameState(ec, result);
    }

    /**
     * Checks that the copy constructor keeps null values.
     */
    @Test
    void constructor_whenCopyOfDefaultInstance_keepsNullValues() {
        final var result = new EstimatedCamera(new EstimatedCamera());

        assertDefaultState(result);
    }

    /**
     * Checks that the copy constructor rejects a null instance.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new EstimatedCamera(null));
    }

    /**
     * Checks that the copy constructor rejects an instance of a subclass.
     */
    @Test
    void constructor_whenCopyOfAnotherClass_throwsIllegalArgumentException() {
        final var other = mock(EstimatedCamera.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> new EstimatedCamera(other));
    }

    /**
     * Checks that a copy has the same class and values as the original instance.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenAllValuesSet_returnsEqualInstance() throws WrongSizeException {
        final var ec = filledCamera();

        final var result = ec.copy();

        assertNotSame(ec, result);
        assertSame(ec.getClass(), result.getClass());
        assertSameState(ec, result);
    }

    /**
     * Checks that a copy of a default instance keeps null values.
     */
    @Test
    void copy_whenDefaultInstance_keepsNullValues() {
        final var result = new EstimatedCamera().copy();

        assertDefaultState(result);
    }

    /**
     * Checks that changing the camera of a copy does not change the original one.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenCameraOfCopyChanged_keepsOriginalCamera() throws WrongSizeException {
        final var ec = filledCamera();
        final var expected = ec.getCamera().getInternalMatrix();

        final var result = ec.copy();
        result.getCamera().setInternalMatrix(new Matrix(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS));

        assertNotSame(ec.getCamera(), result.getCamera());
        assertEquals(expected, ec.getCamera().getInternalMatrix());
    }

    /**
     * Checks that changing the covariance of a copy does not change the original one.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copy_whenCovarianceOfCopyChanged_keepsOriginalCovariance() throws WrongSizeException {
        final var ec = filledCamera();

        final var result = ec.copy();
        result.getCovariance().setElementAt(0, 0, CHANGED_VALUE);

        assertNotSame(ec.getCovariance(), result.getCovariance());
        assertEquals(covariance(POSE_SIZE), ec.getCovariance());
    }

    /**
     * Checks that all values are replaced, without writing into the previous nested objects.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenAllValuesSet_replacesState() throws WrongSizeException {
        final var source = filledCamera();
        final var previousCamera = new PinholeCamera();
        final var previousCameraMatrix = previousCamera.getInternalMatrix();
        final var previousCovariance = covariance(FULL_SIZE);
        final var ec = new EstimatedCamera();
        ec.setCamera(previousCamera);
        ec.setCovariance(previousCovariance);

        ec.copyFrom(source);

        assertSameState(source, ec);
        assertNotSame(source.getCamera(), ec.getCamera());
        assertNotSame(source.getCovariance(), ec.getCovariance());
        assertNotSame(previousCamera, ec.getCamera());
        assertEquals(previousCameraMatrix, previousCamera.getInternalMatrix());
        assertEquals(covariance(FULL_SIZE), previousCovariance);
    }

    /**
     * Checks that copying from a default instance clears all values.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenDefaultInstance_clearsState() throws WrongSizeException {
        final var ec = filledCamera();

        ec.copyFrom(new EstimatedCamera());

        assertDefaultState(ec);
    }

    /**
     * Checks that a null instance is rejected.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var ec = new EstimatedCamera();

        assertThrows(NullPointerException.class, () -> ec.copyFrom(null));
    }

    /**
     * Checks that copying an instance into itself keeps its state.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() throws WrongSizeException {
        final var ec = filledCamera();
        final var camera = ec.getCamera();
        final var covariance = ec.getCovariance();

        ec.copyFrom(ec);

        assertEquals(COPIED_ID, ec.getId());
        assertEquals(COPIED_VIEW_ID, ec.getViewId());
        assertEquals(NEW_QUALITY_SCORE, ec.getQualityScore(), 0.0);
        assertSame(camera, ec.getCamera());
        assertSame(covariance, ec.getCovariance());
    }

    /**
     * Checks that an instance of another class is rejected, keeping the state.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyFrom_whenAnotherClass_throwsIllegalArgumentException() throws WrongSizeException {
        final var ec = filledCamera();
        final var other = mock(EstimatedCamera.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> ec.copyFrom(other));

        assertSameState(filledCamera(), ec);
    }

    /**
     * Checks that all values are copied into the provided instance.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void copyTo_whenAllValuesSet_copiesState() throws WrongSizeException {
        final var ec = filledCamera();
        final var result = new EstimatedCamera();

        ec.copyTo(result);

        assertSameState(ec, result);
        assertNotSame(ec.getCamera(), result.getCamera());
        assertNotSame(ec.getCovariance(), result.getCovariance());
    }

    /**
     * Checks that a null result is rejected.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var ec = new EstimatedCamera();

        assertThrows(NullPointerException.class, () -> ec.copyTo(null));
    }

    /**
     * Creates an estimated camera having all of its values set.
     *
     * @return the estimated camera.
     * @throws WrongSizeException never.
     */
    private static EstimatedCamera filledCamera() throws WrongSizeException {
        final var result = new EstimatedCamera();
        result.setId(COPIED_ID);
        result.setViewId(COPIED_VIEW_ID);
        result.setCamera(new PinholeCamera());
        result.setQualityScore(NEW_QUALITY_SCORE);
        result.setCovariance(covariance(POSE_SIZE));
        return result;
    }

    /**
     * Checks that two estimated cameras having a camera and a covariance have the same values.
     *
     * @param expected instance providing the expected values.
     * @param actual   instance to check.
     */
    private static void assertSameState(final EstimatedCamera expected, final EstimatedCamera actual) {
        assertEquals(expected.getId(), actual.getId());
        assertEquals(expected.getViewId(), actual.getViewId());
        assertEquals(expected.getCamera().getInternalMatrix(), actual.getCamera().getInternalMatrix());
        assertEquals(expected.getQualityScore(), actual.getQualityScore(), 0.0);
        assertEquals(expected.getCovariance(), actual.getCovariance());
    }

    /**
     * Checks that an estimated camera has default values.
     *
     * @param actual instance to check.
     */
    private static void assertDefaultState(final EstimatedCamera actual) {
        assertNull(actual.getId());
        assertEquals(0, actual.getViewId());
        assertNull(actual.getCamera());
        assertEquals(EstimatedCamera.DEFAULT_QUALITY_SCORE, actual.getQualityScore(), 0.0);
        assertNull(actual.getCovariance());
    }

    /**
     * Creates a covariance of a camera whose blocks all have different variances.
     *
     * @param size size of the covariance, either 6 or 11.
     * @return the covariance.
     * @throws WrongSizeException never.
     */
    private static Matrix covariance(final int size) throws WrongSizeException {
        final var result = new Matrix(size, size);
        for (var i = 0; i < ROTATION_VARIANCES.length; i++) {
            result.setElementAt(i, i, ROTATION_VARIANCES[i]);
            result.setElementAt(CENTRE_START + i, CENTRE_START + i, CENTRE_VARIANCES[i]);
        }
        for (var i = POSE_SIZE; i < size; i++) {
            result.setElementAt(i, i, INTRINSIC_VARIANCES[i - POSE_SIZE]);
        }
        return result;
    }

    /**
     * Gets the lengths of the semi-axes of an ellipsoid in ascending order.
     *
     * @param accuracy accuracy providing the ellipsoid.
     * @return sorted lengths.
     * @throws InvalidRotationMatrixException never.
     */
    private static double[] sortedSemiAxes(final Accuracy3D accuracy) throws InvalidRotationMatrixException {
        final var lengths = accuracy.toEllipsoid().getSemiAxesLengths().clone();
        Arrays.sort(lengths);
        return lengths;
    }
}
