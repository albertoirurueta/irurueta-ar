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
import com.irurueta.ar.epipolar.EssentialMatrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidEssentialMatrixException;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.mockito.MockMakers;

import java.io.IOException;
import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link EstimatedFundamentalMatrix}.
 */
class EstimatedFundamentalMatrixTest {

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

    /** Minimum random separation between camera centers. */
    private static final double MIN_CAMERA_SEPARATION = 5.0;
    /** Maximum random separation between camera centers. */
    private static final double MAX_CAMERA_SEPARATION = 10.0;

    /** Minimum random camera center coordinate. */
    private static final double MIN_RANDOM_VALUE = -100.0;
    /** Maximum random camera center coordinate. */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /** Identifier of the first view set on the instance under test. */
    private static final int NEW_VIEW_ID1 = 5;
    /** Identifier of the second view set on the instance under test. */
    private static final int NEW_VIEW_ID2 = 10;
    /** Quality score set on the instance under test. */
    private static final double NEW_QUALITY_SCORE = 5.0;
    /** Quality score of the serialized instance. */
    private static final double SERIALIZED_QUALITY_SCORE = 0.2;

    /** Identifier set on the filled instance. */
    private static final String FILLED_ID = "estimated";
    /** Identifier of the left sample of the filled instance. */
    private static final String LEFT_ID = "left";
    /** Identifier of the right sample of the filled instance. */
    private static final String RIGHT_ID = "right";
    /** Identifier set to modify a copy or a previous instance. */
    private static final String OTHER_ID = "other";
    /** Number of rows and columns of the covariance of a fundamental matrix. */
    private static final int COVARIANCE_SIZE = 9;
    /** Variance set to modify the covariance of a copy. */
    private static final double OTHER_VARIANCE = 4.0;
    /** Number of rows and columns of a fundamental matrix. */
    private static final int MATRIX_SIZE = 3;

    /**
     * Checks the values of a newly created instance.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var efm = new EstimatedFundamentalMatrix();

        // check default values
        assertNull(efm.getId());
        assertNull(efm.getFundamentalMatrix());
        assertEquals(EstimatedFundamentalMatrix.DEFAULT_QUALITY_SCORE, efm.getQualityScore(), 0.0);
        assertNull(efm.getCovariance());
        assertEquals(0, efm.getViewId1());
        assertEquals(0, efm.getViewId2());
        assertNull(efm.getInliers());
        assertNull(efm.getLeftSamples());
        assertNull(efm.getRightSamples());
    }

    /**
     * Checks the default identifier.
     */
    @Test
    void getId_whenDefault_returnsNull() {
        final var efm = new EstimatedFundamentalMatrix();

        assertNull(efm.getId());
    }

    /**
     * Checks that the identifier can be modified.
     */
    @Test
    void setId_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        efm.setId("id");

        assertEquals("id", efm.getId());
    }

    /**
     * Checks the default fundamental matrix.
     */
    @Test
    void getFundamentalMatrix_whenDefault_returnsNull() {
        final var efm = new EstimatedFundamentalMatrix();

        assertNull(efm.getFundamentalMatrix());
    }

    /**
     * Checks that the fundamental matrix can be modified.
     */
    @Test
    void setFundamentalMatrix_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        final var f = new FundamentalMatrix();
        efm.setFundamentalMatrix(f);

        assertSame(f, efm.getFundamentalMatrix());
    }

    /**
     * Checks the default quality score.
     */
    @Test
    void getQualityScore_whenDefault_returnsDefaultValue() {
        final var efm = new EstimatedFundamentalMatrix();

        assertEquals(EstimatedFundamentalMatrix.DEFAULT_QUALITY_SCORE, efm.getQualityScore(), 0.0);
    }

    /**
     * Checks that the quality score can be modified.
     */
    @Test
    void setQualityScore_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        efm.setQualityScore(NEW_QUALITY_SCORE);

        assertEquals(NEW_QUALITY_SCORE, efm.getQualityScore(), 0.0);
    }

    /**
     * Checks the default covariance.
     */
    @Test
    void getCovariance_whenDefault_returnsNull() {
        final var efm = new EstimatedFundamentalMatrix();

        assertNull(efm.getCovariance());
    }

    /**
     * Checks that the covariance can be modified.
     */
    @Test
    void setCovariance_whenValid_updatesValue() throws WrongSizeException {
        final var efm = new EstimatedFundamentalMatrix();

        final var cov = new Matrix(9, 9);
        efm.setCovariance(cov);

        assertSame(cov, efm.getCovariance());
    }

    /**
     * Checks the default first view identifier.
     */
    @Test
    void getViewId1_whenDefault_returnsZero() {
        final var efm = new EstimatedFundamentalMatrix();

        assertEquals(0, efm.getViewId1());
    }

    /**
     * Checks that the first view identifier can be modified.
     */
    @Test
    void setViewId1_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        efm.setViewId1(NEW_VIEW_ID1);

        assertEquals(NEW_VIEW_ID1, efm.getViewId1());
    }

    /**
     * Checks the default second view identifier.
     */
    @Test
    void getViewId2_whenDefault_returnsZero() {
        final var efm = new EstimatedFundamentalMatrix();

        assertEquals(0, efm.getViewId2());
    }

    /**
     * Checks that the second view identifier can be modified.
     */
    @Test
    void setViewId2_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        efm.setViewId2(NEW_VIEW_ID2);

        assertEquals(NEW_VIEW_ID2, efm.getViewId2());
    }

    /**
     * Checks the default inliers.
     */
    @Test
    void getInliers_whenDefault_returnsNull() {
        final var efm = new EstimatedFundamentalMatrix();

        assertNull(efm.getInliers());
    }

    /**
     * Checks that the inliers can be modified.
     */
    @Test
    void setInliers_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        final var inliers = new BitSet();
        efm.setInliers(inliers);

        assertSame(inliers, efm.getInliers());
    }

    /**
     * Checks the default left view samples.
     */
    @Test
    void getLeftSamples_whenDefault_returnsNull() {
        final var efm = new EstimatedFundamentalMatrix();

        assertNull(efm.getLeftSamples());
    }

    /**
     * Checks that the left view samples can be modified.
     */
    @Test
    void setLeftSamples_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        final var leftSamples = new ArrayList<Sample2D>();
        efm.setLeftSamples(leftSamples);

        assertSame(leftSamples, efm.getLeftSamples());
    }

    /**
     * Checks the default right view samples.
     */
    @Test
    void getRightSamples_whenDefault_returnsNull() {
        final var efm = new EstimatedFundamentalMatrix();

        assertNull(efm.getRightSamples());
    }

    /**
     * Checks that the right view samples can be modified.
     */
    @Test
    void setRightSamples_whenValid_updatesValue() {
        final var efm = new EstimatedFundamentalMatrix();

        final var rightSamples = new ArrayList<Sample2D>();
        efm.setRightSamples(rightSamples);

        assertSame(rightSamples, efm.getRightSamples());
    }

    /**
     * Checks that all values survive serialization and deserialization.
     */
    @Test
    void serialize_whenAllValuesSet_preservesValues() throws InvalidPairOfCamerasException, WrongSizeException,
            IOException, ClassNotFoundException, NotAvailableException {
        final var efm1 = new EstimatedFundamentalMatrix();

        // set new values
        final var randomizer = new UniformRandomizer();
        final var alphaEuler1 = 0.0;
        final var betaEuler1 = 0.0;
        final var gammaEuler1 = 0.0;
        final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

        final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

        final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

        final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var center2 = new InhomogeneousPoint3D(
                center1.getInhomX() + cameraSeparation,
                center1.getInhomY() + cameraSeparation,
                center1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

        final var fundMatrix = new FundamentalMatrix(camera1, camera2);

        efm1.setId("id");
        efm1.setFundamentalMatrix(fundMatrix);
        efm1.setQualityScore(SERIALIZED_QUALITY_SCORE);
        final var cov = new Matrix(9, 9);
        efm1.setCovariance(cov);
        efm1.setViewId1(1);
        efm1.setViewId2(2);
        final var inliers = new BitSet();
        efm1.setInliers(inliers);
        final var leftSamples = new ArrayList<Sample2D>();
        efm1.setLeftSamples(leftSamples);
        final var rightSamples = new ArrayList<Sample2D>();
        efm1.setRightSamples(rightSamples);

        // check
        assertEquals("id", efm1.getId());
        assertSame(fundMatrix, efm1.getFundamentalMatrix());
        assertEquals(SERIALIZED_QUALITY_SCORE, efm1.getQualityScore(), 0.0);
        assertSame(cov, efm1.getCovariance());
        assertEquals(1, efm1.getViewId1());
        assertEquals(2, efm1.getViewId2());
        assertSame(inliers, efm1.getInliers());
        assertSame(leftSamples, efm1.getLeftSamples());
        assertSame(rightSamples, efm1.getRightSamples());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(efm1);
        final var efm2 = SerializationHelper.<EstimatedFundamentalMatrix>deserialize(bytes);

        // check
        assertEquals(efm1.getId(), efm2.getId());
        assertEquals(efm1.getFundamentalMatrix().getInternalMatrix(), efm2.getFundamentalMatrix().getInternalMatrix());
        assertEquals(efm1.getQualityScore(), efm2.getQualityScore(), 0.0);
        assertEquals(efm1.getCovariance(), efm2.getCovariance());
        assertEquals(efm1.getViewId1(), efm2.getViewId1());
        assertEquals(efm1.getViewId2(), efm2.getViewId2());
        assertEquals(efm1.getInliers(), efm2.getInliers());
        assertNotSame(efm1.getInliers(), efm2.getInliers());
        assertEquals(efm1.getLeftSamples(), efm2.getLeftSamples());
        assertNotSame(efm1.getLeftSamples(), efm2.getLeftSamples());
        assertEquals(efm1.getRightSamples(), efm2.getRightSamples());
        assertNotSame(efm1.getRightSamples(), efm2.getRightSamples());
    }

    /**
     * Checks that the copy constructor copies every value.
     */
    @Test
    void constructor_whenCopy_copiesAllValues() throws Exception {
        final var efm = filledInstance();

        final var result = new EstimatedFundamentalMatrix(efm);

        assertNotSame(efm, result);
        assertSameState(efm, result);
    }

    /**
     * Checks that the copy constructor does not share nested objects with the original instance.
     */
    @Test
    void constructor_whenCopy_doesNotShareNestedObjects() throws Exception {
        final var efm = filledInstance();

        final var result = new EstimatedFundamentalMatrix(efm);

        assertDifferentNestedObjects(efm, result);
    }

    /**
     * Checks that modifying the nested objects of a copy does not change the original instance.
     */
    @Test
    void constructor_whenCopyModified_keepsOriginal() throws Exception {
        final var efm = filledInstance();

        final var result = new EstimatedFundamentalMatrix(efm);
        result.getCovariance().setElementAt(0, 0, OTHER_VARIANCE);
        result.getInliers().clear();
        result.getLeftSamples().getFirst().setId(OTHER_ID);
        result.getLeftSamples().getFirst().getReconstructedPoint().setId(OTHER_ID);
        result.getRightSamples().clear();

        assertEquals(0.0, efm.getCovariance().getElementAt(0, 0), 0.0);
        assertTrue(efm.getInliers().get(0));
        assertEquals(LEFT_ID, efm.getLeftSamples().getFirst().getId());
        assertNull(efm.getLeftSamples().getFirst().getReconstructedPoint().getId());
        assertEquals(1, efm.getRightSamples().size());
    }

    /**
     * Checks that a point shared by a left and a right sample is also shared in the copy.
     */
    @Test
    void constructor_whenLeftAndRightSamplesShareAPoint_sharesTheCopiedPoint() throws Exception {
        final var efm = filledInstance();

        final var result = new EstimatedFundamentalMatrix(efm);

        final var point = result.getLeftSamples().getFirst().getReconstructedPoint();
        assertNotSame(efm.getLeftSamples().getFirst().getReconstructedPoint(), point);
        assertSame(point, result.getRightSamples().getFirst().getReconstructedPoint());
    }

    /**
     * Checks that a sample present in both lists is copied only once.
     */
    @Test
    void constructor_whenSameSampleInBothLists_sharesTheCopiedSample() throws Exception {
        final var efm = filledInstance();
        efm.setRightSamples(efm.getLeftSamples());

        final var result = new EstimatedFundamentalMatrix(efm);

        assertNotSame(result.getLeftSamples(), result.getRightSamples());
        assertSame(result.getLeftSamples().getFirst(), result.getRightSamples().getFirst());
    }

    /**
     * Checks that null samples are kept in the copy.
     */
    @Test
    void constructor_whenNullSample_keepsNullElement() {
        final var efm = new EstimatedFundamentalMatrix();
        final var samples = new ArrayList<Sample2D>();
        samples.add(null);
        efm.setLeftSamples(samples);

        final var result = new EstimatedFundamentalMatrix(efm);

        assertEquals(1, result.getLeftSamples().size());
        assertNull(result.getLeftSamples().getFirst());
        assertNull(result.getRightSamples());
    }

    /**
     * Checks that an essential matrix is copied as an essential matrix.
     */
    @Test
    void constructor_whenEssentialMatrix_copiesEssentialMatrix()
            throws WrongSizeException, InvalidEssentialMatrixException {
        final var efm = new EstimatedFundamentalMatrix();
        efm.setFundamentalMatrix(new EssentialMatrix(rankTwoMatrix()));

        final var result = new EstimatedFundamentalMatrix(efm);

        assertEquals(EssentialMatrix.class, result.getFundamentalMatrix().getClass());
        assertNotSame(efm.getFundamentalMatrix(), result.getFundamentalMatrix());
    }

    /**
     * Checks that the copy constructor keeps null values.
     */
    @Test
    void constructor_whenCopyOfDefaultInstance_keepsNullValues() {
        final var result = new EstimatedFundamentalMatrix(new EstimatedFundamentalMatrix());

        assertDefaultState(result);
    }

    /**
     * Checks that the copy constructor rejects a null instance.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new EstimatedFundamentalMatrix(null));
    }

    /**
     * Checks that the copy constructor rejects an instance of a subclass.
     */
    @Test
    void constructor_whenCopyOfAnotherClass_throwsIllegalArgumentException() {
        final var other = mock(EstimatedFundamentalMatrix.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> new EstimatedFundamentalMatrix(other));
    }

    /**
     * Checks that a copy is a deep copy of the same class having the same values.
     */
    @Test
    void copy_whenAllValuesSet_returnsDeepCopy() throws Exception {
        final var efm = filledInstance();

        final var result = efm.copy();

        assertEquals(EstimatedFundamentalMatrix.class, result.getClass());
        assertNotSame(efm, result);
        assertSameState(efm, result);
        assertDifferentNestedObjects(efm, result);
    }

    /**
     * Checks that the whole state is replaced and nested objects are not written into.
     */
    @Test
    void copyFrom_whenAllValuesSet_replacesState() throws Exception {
        final var efm = filledInstance();
        final var result = filledInstance();
        final var previousCovariance = result.getCovariance();
        previousCovariance.setElementAt(0, 0, OTHER_VARIANCE);
        final var previousSample = result.getLeftSamples().getFirst();
        previousSample.setId(OTHER_ID);
        result.setId(OTHER_ID);

        result.copyFrom(efm);

        assertSameState(efm, result);
        assertDifferentNestedObjects(efm, result);
        assertNotSame(previousCovariance, result.getCovariance());
        assertNotSame(previousSample, result.getLeftSamples().getFirst());
        assertEquals(OTHER_VARIANCE, previousCovariance.getElementAt(0, 0), 0.0);
        assertEquals(OTHER_ID, previousSample.getId());
    }

    /**
     * Checks that copying a default instance clears every value.
     */
    @Test
    void copyFrom_whenDefaultInstance_clearsValues() throws Exception {
        final var result = filledInstance();

        result.copyFrom(new EstimatedFundamentalMatrix());

        assertDefaultState(result);
    }

    /**
     * Checks that a null instance cannot be copied.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var efm = new EstimatedFundamentalMatrix();

        assertThrows(NullPointerException.class, () -> efm.copyFrom(null));
    }

    /**
     * Checks that copying an instance into itself keeps its state.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() throws Exception {
        final var efm = filledInstance();
        final var samples = efm.getLeftSamples();
        final var covariance = efm.getCovariance();

        efm.copyFrom(efm);

        assertSame(samples, efm.getLeftSamples());
        assertSame(covariance, efm.getCovariance());
    }

    /**
     * Checks that an instance of a subclass cannot be copied and the state is kept.
     */
    @Test
    void copyFrom_whenAnotherClass_throwsIllegalArgumentExceptionAndKeepsState() throws Exception {
        final var efm = filledInstance();
        final var samples = efm.getLeftSamples();
        final var other = mock(EstimatedFundamentalMatrix.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> efm.copyFrom(other));

        assertSame(samples, efm.getLeftSamples());
        assertEquals(FILLED_ID, efm.getId());
    }

    /**
     * Checks that the state is kept when a nested object of the other instance cannot be copied.
     *
     * @throws Exception never.
     */
    @Test
    void copyFrom_whenNestedCopyFails_keepsState() throws Exception {
        final var efm = filledInstance();
        final var fundamentalMatrix = efm.getFundamentalMatrix();
        final var samples = efm.getLeftSamples();
        final var other = filledInstance();
        other.setId(null);
        final var colorData = mock(PointColorData.class);
        when(colorData.copy()).thenThrow(IllegalArgumentException.class);
        final var sample = new Sample2D();
        sample.setColorData(colorData);
        other.setRightSamples(List.of(sample));

        assertThrows(IllegalArgumentException.class, () -> efm.copyFrom(other));

        assertEquals(FILLED_ID, efm.getId());
        assertSame(fundamentalMatrix, efm.getFundamentalMatrix());
        assertSame(samples, efm.getLeftSamples());
    }

    /**
     * Checks that copying to another instance gives it a deep copy of the state.
     */
    @Test
    void copyTo_whenAllValuesSet_copiesState() throws Exception {
        final var efm = filledInstance();
        final var result = new EstimatedFundamentalMatrix();

        efm.copyTo(result);

        assertSameState(efm, result);
        assertDifferentNestedObjects(efm, result);
    }

    /**
     * Checks that a null destination is rejected.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var efm = new EstimatedFundamentalMatrix();

        assertThrows(NullPointerException.class, () -> efm.copyTo(null));
    }

    /**
     * Creates a 3 x 3 matrix of rank 2 having two equal singular values, which is valid as fundamental and essential
     * matrix.
     *
     * @return a new matrix.
     * @throws WrongSizeException never.
     */
    private static Matrix rankTwoMatrix() throws WrongSizeException {
        final var matrix = new Matrix(MATRIX_SIZE, MATRIX_SIZE);
        matrix.setElementAt(0, 0, 1.0);
        matrix.setElementAt(1, 1, 1.0);
        return matrix;
    }

    /**
     * Creates an instance having every value set, whose left and right samples share a reconstructed point.
     *
     * @return a new instance.
     * @throws WrongSizeException                never.
     * @throws InvalidFundamentalMatrixException never.
     */
    private static EstimatedFundamentalMatrix filledInstance()
            throws WrongSizeException, InvalidFundamentalMatrixException {
        final var efm = new EstimatedFundamentalMatrix();
        efm.setId(FILLED_ID);
        efm.setFundamentalMatrix(new FundamentalMatrix(rankTwoMatrix()));
        efm.setQualityScore(NEW_QUALITY_SCORE);
        efm.setCovariance(new Matrix(COVARIANCE_SIZE, COVARIANCE_SIZE));
        efm.setViewId1(NEW_VIEW_ID1);
        efm.setViewId2(NEW_VIEW_ID2);
        final var inliers = new BitSet();
        inliers.set(0);
        efm.setInliers(inliers);

        final var point = new ReconstructedPoint3D();
        final var left = new Sample2D();
        left.setId(LEFT_ID);
        left.setReconstructedPoint(point);
        final var right = new Sample2D();
        right.setId(RIGHT_ID);
        right.setReconstructedPoint(point);
        efm.setLeftSamples(new ArrayList<>(List.of(left)));
        efm.setRightSamples(new ArrayList<>(List.of(right)));
        return efm;
    }

    /**
     * Checks that two filled instances have the same values.
     *
     * @param expected instance having the expected values.
     * @param actual   instance to check.
     * @throws NotAvailableException never.
     */
    private static void assertSameState(final EstimatedFundamentalMatrix expected,
                                        final EstimatedFundamentalMatrix actual) throws NotAvailableException {
        assertEquals(expected.getId(), actual.getId());
        assertEquals(expected.getFundamentalMatrix().getInternalMatrix(),
                actual.getFundamentalMatrix().getInternalMatrix());
        assertEquals(expected.getQualityScore(), actual.getQualityScore(), 0.0);
        assertEquals(expected.getCovariance(), actual.getCovariance());
        assertEquals(expected.getViewId1(), actual.getViewId1());
        assertEquals(expected.getViewId2(), actual.getViewId2());
        assertEquals(expected.getInliers(), actual.getInliers());
        assertEquals(expected.getLeftSamples().size(), actual.getLeftSamples().size());
        assertEquals(expected.getLeftSamples().getFirst().getId(), actual.getLeftSamples().getFirst().getId());
        assertEquals(expected.getRightSamples().size(), actual.getRightSamples().size());
        assertEquals(expected.getRightSamples().getFirst().getId(), actual.getRightSamples().getFirst().getId());
    }

    /**
     * Checks that two filled instances do not share any nested object.
     *
     * @param first  first instance.
     * @param second second instance.
     */
    private static void assertDifferentNestedObjects(final EstimatedFundamentalMatrix first,
                                                     final EstimatedFundamentalMatrix second) {
        assertNotSame(first.getFundamentalMatrix(), second.getFundamentalMatrix());
        assertNotSame(first.getCovariance(), second.getCovariance());
        assertNotSame(first.getInliers(), second.getInliers());
        assertNotSame(first.getLeftSamples(), second.getLeftSamples());
        assertNotSame(first.getRightSamples(), second.getRightSamples());
        assertNotSame(first.getLeftSamples().getFirst(), second.getLeftSamples().getFirst());
        assertNotSame(first.getRightSamples().getFirst(), second.getRightSamples().getFirst());
        assertNotSame(first.getLeftSamples().getFirst().getReconstructedPoint(),
                second.getLeftSamples().getFirst().getReconstructedPoint());
    }

    /**
     * Checks that an instance has default values.
     *
     * @param efm instance to check.
     */
    private static void assertDefaultState(final EstimatedFundamentalMatrix efm) {
        assertNull(efm.getId());
        assertNull(efm.getFundamentalMatrix());
        assertEquals(EstimatedFundamentalMatrix.DEFAULT_QUALITY_SCORE, efm.getQualityScore(), 0.0);
        assertNull(efm.getCovariance());
        assertEquals(0, efm.getViewId1());
        assertEquals(0, efm.getViewId2());
        assertNull(efm.getInliers());
        assertNull(efm.getLeftSamples());
        assertNull(efm.getRightSamples());
    }
}
