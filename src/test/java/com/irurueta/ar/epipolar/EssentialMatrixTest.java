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
package com.irurueta.ar.epipolar;

import com.irurueta.algebra.DecomposerException;
import com.irurueta.algebra.LockedException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.NotReadyException;
import com.irurueta.algebra.RankDeficientMatrixException;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.SerializationHelper;
import com.irurueta.geometry.*;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;

/** Tests {@link EssentialMatrix}. */
class EssentialMatrixTest {

    /** Number of rows of an essential matrix. */
    private static final int ESSENTIAL_MATRIX_ROWS = 3;

    /** Number of columns of an essential matrix. */
    private static final int ESSENTIAL_MATRIX_COLS = 3;

    /** Tolerance used in comparisons. */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /** Minimum random value of matrix elements and coordinates. */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /** Maximum random value of matrix elements and coordinates. */
    private static final double MAX_RANDOM_VALUE = 100.0;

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

    /** Minimum random Euler angle in degrees. */
    private static final double MIN_ANGLE_DEGREES = -30.0;

    /** Maximum random Euler angle in degrees. */
    private static final double MAX_ANGLE_DEGREES = 30.0;

    /** Minimum random separation between camera centers. */
    private static final double MIN_CAMERA_SEPARATION = 5.0;

    /** Maximum random separation between camera centers. */
    private static final double MAX_CAMERA_SEPARATION = 10.0;

    /** Number of attempts of randomized tests. */
    private static final int TIMES = 100;

    /** Unit singular value. */
    private static final double UNIT_SINGULAR_VALUE = 1.0;

    /** Singular value equal to one and a half. */
    private static final double MIDDLE_SINGULAR_VALUE = 1.5;

    /** Singular value equal to two. */
    private static final double SECOND_SINGULAR_VALUE = 2.0;

    /** Singular value equal to three. */
    private static final double THIRD_SINGULAR_VALUE = 3.0;

    /** Threshold too small to accept different singular values. */
    private static final double SMALL_THRESHOLD = 0.2;

    /** Value written into copies to check that they are independent. */
    private static final double MODIFIED_VALUE = 7.0;

    /**
     * Checks that the copy constructor creates an equal instance with other nested objects.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void constructor_whenCopy_copiesState() throws Exception {
        final var source = createCompleteEssentialMatrix();

        final var result = new EssentialMatrix(source);

        assertNotSame(source, result);
        assertTrue(result.areEpipolesAvailable());
        assertTrue(result.arePossibleRotationsAndTranslationsAvailable());
        assertSameState(source, result);
        assertNotSame(source.getLeftEpipole(), result.getLeftEpipole());
        assertNotSame(source.getRightEpipole(), result.getRightEpipole());
        assertNotSame(source.getFirstPossibleRotation(), result.getFirstPossibleRotation());
        assertNotSame(source.getSecondPossibleRotation(), result.getSecondPossibleRotation());
        assertNotSame(source.getFirstPossibleTranslation(), result.getFirstPossibleTranslation());
        assertNotSame(source.getSecondPossibleTranslation(), result.getSecondPossibleTranslation());
    }

    /**
     * Checks that values not yet computed stay unavailable.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void constructor_whenCopyWithoutComputedValues_keepsThemUnavailable() throws Exception {
        final var source = new EssentialMatrix(createEssentialInternalMatrix());

        final var result = new EssentialMatrix(source);

        assertFalse(result.areEpipolesAvailable());
        assertFalse(result.arePossibleRotationsAndTranslationsAvailable());
        assertSameState(source, result);
    }

    /**
     * Checks that an empty instance can be copied.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void constructor_whenCopyOfEmptyInstance_keepsStateUnavailable() throws Exception {
        final var result = new EssentialMatrix(new EssentialMatrix());

        assertFalse(result.isInternalMatrixAvailable());
        assertFalse(result.areEpipolesAvailable());
        assertFalse(result.arePossibleRotationsAndTranslationsAvailable());
    }

    /**
     * Checks that changing a copy does not change the original instance.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void constructor_whenCopy_doesNotShareNestedObjects() throws Exception {
        final var source = createCompleteEssentialMatrix();
        final var expected = new EssentialMatrix(source);

        final var result = new EssentialMatrix(source);

        result.getFirstPossibleRotation().copyFrom(new MatrixRotation3D());
        result.getSecondPossibleRotation().copyFrom(new MatrixRotation3D());
        ((HomogeneousPoint2D) result.getFirstPossibleTranslation()).setCoordinates(MODIFIED_VALUE, MODIFIED_VALUE,
                MODIFIED_VALUE);
        ((HomogeneousPoint2D) result.getSecondPossibleTranslation()).setCoordinates(MODIFIED_VALUE,
                MODIFIED_VALUE, MODIFIED_VALUE);
        ((HomogeneousPoint2D) result.getLeftEpipole()).setCoordinates(MODIFIED_VALUE, MODIFIED_VALUE,
                MODIFIED_VALUE);

        assertSameState(expected, source);
    }

    /**
     * Checks that a null instance cannot be copied.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() throws Exception {
        assertThrows(NullPointerException.class, () -> new EssentialMatrix((EssentialMatrix) null));
    }

    /**
     * Checks that copy returns another equal instance of the same class.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copy_whenComplete_returnsEqualInstance() throws Exception {
        final var source = createCompleteEssentialMatrix();

        final var result = source.copy();

        assertNotSame(source, result);
        assertSameState(source, result);
        assertNotSame(source.getLeftEpipole(), result.getLeftEpipole());
        assertNotSame(source.getRightEpipole(), result.getRightEpipole());
        assertNotSame(source.getFirstPossibleRotation(), result.getFirstPossibleRotation());
        assertNotSame(source.getSecondPossibleRotation(), result.getSecondPossibleRotation());
        assertNotSame(source.getFirstPossibleTranslation(), result.getFirstPossibleTranslation());
        assertNotSame(source.getSecondPossibleTranslation(), result.getSecondPossibleTranslation());
    }

    /**
     * Checks that copyFrom replaces the whole state and the nested objects.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copyFrom_whenDestinationHasState_replacesStateWithoutModifyingPreviousObjects() throws Exception {
        final var source = createCompleteEssentialMatrix();
        final var result = createCompleteEssentialMatrix();
        final var previousRotation = result.getFirstPossibleRotation();
        final var expectedPreviousRotation = previousRotation.copy();
        final var previousTranslation = result.getFirstPossibleTranslation();
        final var expectedPreviousTranslation = previousTranslation.copy();

        result.copyFrom(source);

        assertSameState(source, result);
        assertNotSame(source.getLeftEpipole(), result.getLeftEpipole());
        assertNotSame(source.getRightEpipole(), result.getRightEpipole());
        assertNotSame(source.getFirstPossibleRotation(), result.getFirstPossibleRotation());
        assertNotSame(source.getSecondPossibleRotation(), result.getSecondPossibleRotation());
        assertNotSame(source.getFirstPossibleTranslation(), result.getFirstPossibleTranslation());
        assertNotSame(source.getSecondPossibleTranslation(), result.getSecondPossibleTranslation());
        assertSameRotation(expectedPreviousRotation, previousRotation);
        assertSamePoint(expectedPreviousTranslation, previousTranslation);
    }

    /**
     * Checks that copyTo replaces the whole state and the nested objects.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copyTo_whenDestinationHasState_replacesStateWithoutModifyingPreviousObjects() throws Exception {
        final var source = createCompleteEssentialMatrix();
        final var result = createCompleteEssentialMatrix();
        final var previousRotation = result.getFirstPossibleRotation();
        final var expectedPreviousRotation = previousRotation.copy();
        final var previousTranslation = result.getFirstPossibleTranslation();
        final var expectedPreviousTranslation = previousTranslation.copy();

        source.copyTo(result);

        assertSameState(source, result);
        assertNotSame(source.getLeftEpipole(), result.getLeftEpipole());
        assertNotSame(source.getRightEpipole(), result.getRightEpipole());
        assertNotSame(source.getFirstPossibleRotation(), result.getFirstPossibleRotation());
        assertNotSame(source.getSecondPossibleRotation(), result.getSecondPossibleRotation());
        assertNotSame(source.getFirstPossibleTranslation(), result.getFirstPossibleTranslation());
        assertNotSame(source.getSecondPossibleTranslation(), result.getSecondPossibleTranslation());
        assertSameRotation(expectedPreviousRotation, previousRotation);
        assertSamePoint(expectedPreviousTranslation, previousTranslation);
    }

    /**
     * Checks that copying an empty instance clears the destination.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copyFrom_whenSourceIsEmpty_clearsState() throws Exception {
        final var result = createCompleteEssentialMatrix();

        result.copyFrom(new EssentialMatrix());

        assertFalse(result.isInternalMatrixAvailable());
        assertFalse(result.areEpipolesAvailable());
        assertFalse(result.arePossibleRotationsAndTranslationsAvailable());
    }

    /**
     * Checks that copying an instance into itself has no effect.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() throws Exception {
        final var instance = createCompleteEssentialMatrix();
        final var rotation = instance.getFirstPossibleRotation();
        final var translation = instance.getFirstPossibleTranslation();
        final var epipole = instance.getLeftEpipole();

        instance.copyFrom(instance);

        assertSame(rotation, instance.getFirstPossibleRotation());
        assertSame(translation, instance.getFirstPossibleTranslation());
        assertSame(epipole, instance.getLeftEpipole());
    }

    /**
     * Checks that a null source is rejected.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() throws Exception {
        final var instance = new EssentialMatrix();

        assertThrows(NullPointerException.class, () -> instance.copyFrom(null));
    }

    /**
     * Checks that copyFrom rejects a fundamental matrix as source and keeps the state.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copyFrom_whenSourceIsFundamentalMatrix_throwsIllegalArgumentException() throws Exception {
        final var source = new FundamentalMatrix();
        final var result = createCompleteEssentialMatrix();
        final var expected = result.copy();

        assertThrows(IllegalArgumentException.class, () -> result.copyFrom(source));

        assertSameState(expected, result);
    }

    /**
     * Checks that copyTo rejects a fundamental matrix as source and keeps the state.
     *
     * @throws Exception if the instances cannot be created.
     */
    @Test
    void copyTo_whenSourceIsFundamentalMatrix_throwsIllegalArgumentException() throws Exception {
        final var source = new FundamentalMatrix();
        final var result = createCompleteEssentialMatrix();
        final var expected = result.copy();

        assertThrows(IllegalArgumentException.class, () -> source.copyTo(result));

        assertSameState(expected, result);
    }

    /**
     * Checks that an empty instance has no internal matrix.
     */
    @Test
    void constructor_whenEmpty_internalMatrixIsNotAvailable() {
        final var essentialMatrix = new EssentialMatrix();

        assertFalse(essentialMatrix.isInternalMatrixAvailable());
        assertThrows(NotAvailableException.class, essentialMatrix::getInternalMatrix);
    }

    /**
     * Checks that a rank 2 matrix with equal non-zero singular values is accepted.
     */
    @Test
    void constructor_whenValidInternalMatrix_setsInternalMatrix() throws WrongSizeException, NotReadyException,
            LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException,
            InvalidEssentialMatrixException, NotAvailableException {
        final var internalMatrix2 = createEssentialInternalMatrix();

        final var essentialMatrix = new EssentialMatrix(internalMatrix2);

        assertTrue(essentialMatrix.isInternalMatrixAvailable());
        assertEquals(essentialMatrix.getInternalMatrix(), internalMatrix2);
    }

    /**
     * Checks that a negative threshold is rejected when providing an internal matrix.
     */
    @Test
    void constructor_whenInternalMatrixAndNegativeThreshold_throwsIllegalArgumentException() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        final var internalMatrix2 = createEssentialInternalMatrix();

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrix(internalMatrix2, -1.0));
    }

    /**
     * Checks that a matrix with different singular values is rejected.
     */
    @Test
    void constructor_whenDifferentSingularValues_throwsInvalidEssentialMatrixException() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        // set non equal singular values
        final var internalMatrix4 = createMatrixWithSingularValues(UNIT_SINGULAR_VALUE, SECOND_SINGULAR_VALUE,
                THIRD_SINGULAR_VALUE);

        assertThrows(InvalidEssentialMatrixException.class, () -> new EssentialMatrix(internalMatrix4));
    }

    /**
     * Checks that the matrix built from two cameras equals, up to scale, the fundamental matrix of the cameras
     * normalized by their intrinsic parameters.
     */
    @Test
    void constructor_whenTwoCameras_matchesNormalizedFundamentalMatrix() throws InvalidPairOfCamerasException,
            WrongSizeException, RankDeficientMatrixException, DecomposerException,
            com.irurueta.geometry.estimators.NotReadyException, NotAvailableException {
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

        final var cameraCenter1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var cameraCenter2 = new InhomogeneousPoint3D(cameraCenter1.getInhomX() + cameraSeparation,
                cameraCenter1.getInhomY() + cameraSeparation, cameraCenter1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, cameraCenter1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, cameraCenter2);

        // estimate essential matrix using provided cameras
        final var essentialMatrix = new EssentialMatrix(camera1, camera2);

        // now normalize cameras by their intrinsic parameters and compute
        // their fundamental matrix
        final var cam1InternalMatrix = camera1.getInternalMatrix();
        final var cam1IntrinsicParameters = intrinsic1.getInternalMatrix();
        final var inverseCam1IntrinsicParameters = Utils.inverse(cam1IntrinsicParameters);
        final var newCam1InternalMatrix = inverseCam1IntrinsicParameters.multiplyAndReturnNew(cam1InternalMatrix);
        camera1.setInternalMatrix(newCam1InternalMatrix);

        final var cam2InternalMatrix = camera2.getInternalMatrix();
        final var cam2IntrinsicParameters = intrinsic2.getInternalMatrix();
        final var inverseCam2IntrinsicParameters = Utils.inverse(cam2IntrinsicParameters);
        final var newCam2InternalMatrix = inverseCam2IntrinsicParameters.multiplyAndReturnNew(cam2InternalMatrix);
        camera2.setInternalMatrix(newCam2InternalMatrix);

        // normalize cameras to increase accuracy
        camera1.normalize();
        camera2.normalize();

        final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

        // check equality up to scale
        fundamentalMatrix.normalize();
        essentialMatrix.normalize();

        final var fInternal = fundamentalMatrix.getInternalMatrix();
        final var eInternal = essentialMatrix.getInternalMatrix();
        var previousScale = fInternal.getElementAtIndex(0) / eInternal.getElementAtIndex(0);
        var currentScale = 0.0;
        for (var i = 1; i < ESSENTIAL_MATRIX_ROWS * ESSENTIAL_MATRIX_COLS; i++) {
            currentScale = fInternal.getElementAtIndex(i) / eInternal.getElementAtIndex(i);
            assertEquals(0.0, previousScale - currentScale, ABSOLUTE_ERROR);
            previousScale = currentScale;
        }
        assertEquals(0.0, previousScale - currentScale, ABSOLUTE_ERROR);
    }

    /**
     * Checks that a negative threshold is rejected when providing two cameras.
     */
    @Test
    void constructor_whenTwoCamerasAndNegativeThreshold_throwsIllegalArgumentException() {
        final var cameras = createRandomCameras();
        final var camera1 = cameras[0];
        final var camera2 = cameras[1];

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrix(camera1, camera2, -1.0));
    }

    /**
     * Checks the matrix built from a rotation and a translation.
     */
    @Test
    void constructor_whenRotationAndTranslation_setsEssentialMatrix() throws InvalidRotationAndTranslationException,
            NotAvailableException, NotReadyException, LockedException, DecomposerException,
            com.irurueta.algebra.NotAvailableException, WrongSizeException, InvalidRotationMatrixException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var translation = new HomogeneousPoint2D(cameraSeparation, cameraSeparation, cameraSeparation);

            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

            final var essentialMatrix = new EssentialMatrix(rotation, translation);

            final var internalEssentialMatrix = essentialMatrix.getInternalMatrix();

            final var singularValueDecomposer = new SingularValueDecomposer(internalEssentialMatrix);
            singularValueDecomposer.decompose();
            final var u = singularValueDecomposer.getU();

            final var scaleX = u.getElementAt(0, 2) / translation.getHomX();
            final var scaleY = u.getElementAt(1, 2) / translation.getHomY();
            final var scaleW = u.getElementAt(2, 2) / translation.getHomW();

            assertEquals(0.0, scaleX - scaleY, ABSOLUTE_ERROR);
            assertEquals(0.0, scaleY - scaleW, ABSOLUTE_ERROR);
            assertEquals(0.0, scaleW - scaleX, ABSOLUTE_ERROR);

            final var w = new Matrix(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS);
            w.setElementAt(0, 1, -1.0);
            w.setElementAt(1, 0, 1.0);
            w.setElementAt(2, 2, 1.0);

            final var transW = w.transposeAndReturnNew();
            final var v = singularValueDecomposer.getV();
            final var transV = v.transposeAndReturnNew();

            // First possible rotation
            final var rotation1Matrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));
            final var rotation1 = new MatrixRotation3D(rotation1Matrix);
            // second possible rotation
            final var rotation2Matrix = u.multiplyAndReturnNew(transW.multiplyAndReturnNew(transV));
            final var rotation2 = new MatrixRotation3D(rotation2Matrix);

            var valid = (Math.abs(Math.abs(rotation1.getAlphaEulerAngle())
                    - Math.abs(rotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation2.getAlphaEulerAngle())
                    - Math.abs(rotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation1.getBetaEulerAngle())
                    - Math.abs(rotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation2.getBetaEulerAngle())
                    - Math.abs(rotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation1.getGammaEulerAngle())
                    - Math.abs(rotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation2.getGammaEulerAngle())
                    - Math.abs(rotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR);

            if (valid) {
                numValid++;
            }
        }

        assertTrue(numValid > TIMES / 4);
    }

    /**
     * Checks that a negative threshold is rejected when providing a rotation and a translation.
     */
    @Test
    void constructor_whenRotationTranslationAndNegativeThreshold_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var rotation = createRandomRotation(randomizer);
        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);
        final var translation = new HomogeneousPoint2D(cameraSeparation, cameraSeparation, cameraSeparation);

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrix(rotation, translation, -1.0));
    }

    /**
     * Checks the matrix built from a rotation and a camera center.
     */
    @Test
    void constructor_whenRotationAndCameraCenter_setsEssentialMatrix() throws InvalidRotationAndTranslationException,
            InvalidEssentialMatrixException, NotAvailableException, WrongSizeException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);
            final var center = new InhomogeneousPoint3D(cameraSeparation, cameraSeparation, cameraSeparation);

            // build essential matrix using provided rotation and center
            final var essentialMatrix = new EssentialMatrix(rotation, center);

            // compute possible rotations and translations
            essentialMatrix.computePossibleRotationAndTranslations();

            // check correctness
            final var firstEstimatedTranslation = essentialMatrix.getFirstPossibleTranslation();
            final var secondEstimatedTranslation = essentialMatrix.getSecondPossibleTranslation();
            final var firstEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getFirstPossibleRotation();
            final var secondEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getSecondPossibleRotation();

            var valid = (Math.abs(Math.abs(rotation.getAlphaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getAlphaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation.getBetaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getBetaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation.getGammaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getGammaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR);

            if (valid) {
                numValid++;
            }

            // translation term is equal to t=-R*C, hence we can obtain camera
            // centers as: C = -inv(R)*t = -R'*t
            final var rotationMatrix1 = firstEstimatedCameraRotation.getInternalMatrix();
            final var rotationMatrix2 = secondEstimatedCameraRotation.getInternalMatrix();
            final var transRotationMatrix1 = rotationMatrix1.transposeAndReturnNew();
            final var transRotationMatrix2 = rotationMatrix2.transposeAndReturnNew();
            final var translationMatrix1 = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            translationMatrix1.setElementAt(0, 0, firstEstimatedTranslation.getHomX());
            translationMatrix1.setElementAt(1, 0, firstEstimatedTranslation.getHomY());
            translationMatrix1.setElementAt(2, 0, firstEstimatedTranslation.getHomW());
            final var translationMatrix2 = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            translationMatrix2.setElementAt(0, 0, secondEstimatedTranslation.getHomX());
            translationMatrix2.setElementAt(1, 0, secondEstimatedTranslation.getHomY());
            translationMatrix2.setElementAt(2, 0, secondEstimatedTranslation.getHomW());

            final var centerMatrix1 = transRotationMatrix1.multiplyAndReturnNew(
                    translationMatrix1).multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix2 = transRotationMatrix1.multiplyAndReturnNew(
                    translationMatrix2).multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix3 = transRotationMatrix2.multiplyAndReturnNew(
                    translationMatrix1).multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix4 = transRotationMatrix2.multiplyAndReturnNew(
                    translationMatrix2).multiplyByScalarAndReturnNew(-1.0);

            var scaleX = centerMatrix1.getElementAt(0, 0) / center.getInhomX();
            var scaleY = centerMatrix1.getElementAt(1, 0) / center.getInhomY();
            var scaleZ = centerMatrix1.getElementAt(2, 0) / center.getInhomZ();

            final var valid1 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix2.getElementAt(0, 0) / center.getInhomX();
            scaleY = centerMatrix2.getElementAt(1, 0) / center.getInhomY();
            scaleZ = centerMatrix2.getElementAt(2, 0) / center.getInhomZ();

            final var valid2 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix3.getElementAt(0, 0) / center.getInhomX();
            scaleY = centerMatrix3.getElementAt(1, 0) / center.getInhomY();
            scaleZ = centerMatrix3.getElementAt(2, 0) / center.getInhomZ();

            final var valid3 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix4.getElementAt(0, 0) / center.getInhomX();
            scaleY = centerMatrix4.getElementAt(1, 0) / center.getInhomY();
            scaleZ = centerMatrix4.getElementAt(2, 0) / center.getInhomZ();

            final var valid4 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            assertTrue(valid1 || valid2 || valid3 || valid4);
        }
        assertTrue(numValid > TIMES / 4);
    }

    /**
     * Checks that a negative threshold is rejected when providing a rotation and a camera center.
     */
    @Test
    void constructor_whenRotationCameraCenterAndNegativeThreshold_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var rotation = createRandomRotation(randomizer);
        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);
        final var center = new InhomogeneousPoint3D(cameraSeparation, cameraSeparation, cameraSeparation);

        assertThrows(IllegalArgumentException.class, () -> new EssentialMatrix(rotation, center, -1.0));
    }

    /**
     * Checks the matrix built from a fundamental matrix and the intrinsic parameters of both cameras.
     */
    @Test
    void constructor_whenFundamentalMatrixAndIntrinsics_setsEssentialMatrix() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException,
            InvalidFundamentalMatrixException, InvalidPairOfIntrinsicParametersException, NotAvailableException {
        final var a = Matrix.createWithUniformRandomValues(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS,
                MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();
        final var u = decomposer.getU();
        final var w = decomposer.getW();
        final var v = decomposer.getV();
        final var transV = v.transposeAndReturnNew();

        // Set last singular value to zero to enforce rank 2
        w.setElementAt(2, 2, 0.0);
        final var fundamentalInternalMatrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));

        // Creating the intrinsic parameters
        final var randomizer = new UniformRandomizer();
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

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var fundamentalMatrix = new FundamentalMatrix(fundamentalInternalMatrix);

        final var essentialMatrix = new EssentialMatrix(fundamentalMatrix, intrinsic1, intrinsic2);

        final var kLeftMatrix = intrinsic1.getInternalMatrix();
        final var normK1 = Utils.normF(kLeftMatrix);
        final var k1 = kLeftMatrix.multiplyByScalarAndReturnNew(1.0 / normK1);

        final var kRightMatrix = intrinsic2.getInternalMatrix();
        final var normK2 = Utils.normF(kRightMatrix);
        final var k2 = kRightMatrix.multiplyByScalarAndReturnNew(1.0 / normK2);
        final var transK2 = k2.transposeAndReturnNew();

        final var normFund = Utils.normF(fundamentalInternalMatrix);
        final var tempFundMatrix = fundamentalInternalMatrix.multiplyByScalarAndReturnNew(1.0 / normFund);

        final var estimatedEssentialMatrix = transK2.multiplyAndReturnNew(tempFundMatrix.multiplyAndReturnNew(k1));

        final var normEssential = Utils.normF(estimatedEssentialMatrix);
        estimatedEssentialMatrix.multiplyByScalarAndReturnNew(1.0 / normEssential);

        final var eInternal2 = essentialMatrix.getInternalMatrix();
        final var firstScale = eInternal2.getElementAtIndex(0) / estimatedEssentialMatrix.getElementAtIndex(0);
        var previousScale = firstScale;
        var currentScale = 0.0;
        for (var i = 1; i < ESSENTIAL_MATRIX_ROWS * ESSENTIAL_MATRIX_COLS; i++) {
            currentScale = eInternal2.getElementAtIndex(i) / estimatedEssentialMatrix.getElementAtIndex(i);
            assertEquals(0.0, previousScale - currentScale, ABSOLUTE_ERROR);
            previousScale = currentScale;
        }
        assertEquals(0.0, currentScale - firstScale, ABSOLUTE_ERROR);
    
    }

    /**
     * Checks that the internal matrix is not available by default.
     */
    @Test
    void getInternalMatrix_whenDefault_throwsNotAvailableException() {
        final var essentialMatrix1 = new EssentialMatrix();

        assertFalse(essentialMatrix1.isInternalMatrixAvailable());

        // Force NotAvailableException
        assertThrows(NotAvailableException.class, essentialMatrix1::getInternalMatrix);
    }

    /**
     * Checks that a valid internal matrix is set.
     */
    @Test
    void setInternalMatrix_whenValid_updatesValue() throws WrongSizeException, NotReadyException, LockedException,
            DecomposerException, com.irurueta.algebra.NotAvailableException, InvalidEssentialMatrixException,
            NotAvailableException {
        final var essentialMatrix1 = new EssentialMatrix();
        final var internalMatrix2 = createEssentialInternalMatrix();

        essentialMatrix1.setInternalMatrix(internalMatrix2);

        assertTrue(essentialMatrix1.isInternalMatrixAvailable());
        assertEquals(internalMatrix2, essentialMatrix1.getInternalMatrix());
    }

    /**
     * Checks that a negative threshold is rejected when setting an internal matrix.
     */
    @Test
    void setInternalMatrix_whenNegativeThreshold_throwsIllegalArgumentException() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        final var essentialMatrix1 = new EssentialMatrix();
        final var internalMatrix2 = createEssentialInternalMatrix();

        assertThrows(IllegalArgumentException.class,
                () -> essentialMatrix1.setInternalMatrix(internalMatrix2, -1.0));
    }

    /**
     * Checks that setting a matrix of rank 3 is rejected.
     */
    @Test
    void setInternalMatrix_whenWrongRank_throwsInvalidEssentialMatrixException() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        final var essentialMatrix2 = new EssentialMatrix();
        // Enforce wrong rank
        final var internalMatrix4 = createMatrixWithSingularValues(UNIT_SINGULAR_VALUE, SECOND_SINGULAR_VALUE,
                THIRD_SINGULAR_VALUE);

        assertThrows(InvalidEssentialMatrixException.class,
                () -> essentialMatrix2.setInternalMatrix(internalMatrix4));
    }

    /**
     * Checks that setting a rank 2 matrix with different non-zero singular values is rejected.
     */
    @Test
    void setInternalMatrix_whenDifferentSingularValues_throwsInvalidEssentialMatrixException() throws
            WrongSizeException, NotReadyException, LockedException, DecomposerException,
            com.irurueta.algebra.NotAvailableException {
        final var essentialMatrix3 = new EssentialMatrix();
        final var internalMatrix6 = createMatrixWithSingularValues(MIDDLE_SINGULAR_VALUE, UNIT_SINGULAR_VALUE, 0.0);

        assertThrows(InvalidEssentialMatrixException.class,
                () -> essentialMatrix3.setInternalMatrix(internalMatrix6));
    }

    /**
     * Checks the matrix set from two cameras.
     */
    @Test
    void setFromPairOfCameras_whenTwoCameras_matchesNormalizedFundamentalMatrix() throws InvalidPairOfCamerasException,
            WrongSizeException, RankDeficientMatrixException, DecomposerException,
            com.irurueta.geometry.estimators.NotReadyException, NotAvailableException {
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
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

        final var essentialMatrix = new EssentialMatrix();

        // set from a pair of cameras
        essentialMatrix.setFromPairOfCameras(camera1, camera2);

        // check correctness
        final var cam1InternalMatrix = camera1.getInternalMatrix();
        final var cam1IntrinsicParameters = intrinsic1.getInternalMatrix();
        final var inverseCam1IntrinsicParameters = Utils.inverse(cam1IntrinsicParameters);
        final var newCam1InternalMatrix = inverseCam1IntrinsicParameters.multiplyAndReturnNew(cam1InternalMatrix);

        camera1.setInternalMatrix(newCam1InternalMatrix);

        final var cam2InternalMatrix = camera2.getInternalMatrix();
        final var cam2IntrinsicParameters = intrinsic2.getInternalMatrix();
        final var inverseCam2IntrinsicParameters = Utils.inverse(cam2IntrinsicParameters);
        final var newCam2InternalMatrix = inverseCam2IntrinsicParameters.multiplyAndReturnNew(cam2InternalMatrix);

        camera2.setInternalMatrix(newCam2InternalMatrix);

        final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

        // check equality up to scale
        fundamentalMatrix.normalize();
        essentialMatrix.normalize();

        final var fInternal = fundamentalMatrix.getInternalMatrix();
        final var eInternal = essentialMatrix.getInternalMatrix();
        final var firstScale = fInternal.getElementAtIndex(0) / eInternal.getElementAtIndex(0);
        var previousScale = firstScale;
        var currentScale = 0.0;
        for (var i = 0; i < ESSENTIAL_MATRIX_ROWS * ESSENTIAL_MATRIX_COLS; i++) {
            currentScale = fInternal.getElementAtIndex(i) / eInternal.getElementAtIndex(i);
            assertEquals(0.0, previousScale - currentScale, ABSOLUTE_ERROR);
            previousScale = currentScale;
        }
        assertEquals(0.0, currentScale - firstScale, ABSOLUTE_ERROR);
    }

    /**
     * Checks the matrix set from two cameras created from their internal matrices only.
     */
    @Test
    void setFromPairOfCameras_whenIntrinsicsNotAvailable_matchesNormalizedFundamentalMatrix() throws
            InvalidPairOfCamerasException, WrongSizeException, RankDeficientMatrixException, DecomposerException,
            com.irurueta.geometry.estimators.NotReadyException, NotAvailableException {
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
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

        final var camera1b = new PinholeCamera(camera1.getInternalMatrix());
        final var camera2b = new PinholeCamera(camera2.getInternalMatrix());

        final var essentialMatrix = new EssentialMatrix();

        // set from a pair of cameras
        essentialMatrix.setFromPairOfCameras(camera1b, camera2b);

        // check correctness
        final var cam1InternalMatrix = camera1.getInternalMatrix();
        final var cam1IntrinsicParameters = intrinsic1.getInternalMatrix();
        final var inverseCam1IntrinsicParameters = Utils.inverse(cam1IntrinsicParameters);
        final var newCam1InternalMatrix = inverseCam1IntrinsicParameters.multiplyAndReturnNew(cam1InternalMatrix);

        camera1.setInternalMatrix(newCam1InternalMatrix);

        final var cam2InternalMatrix = camera2.getInternalMatrix();
        final var cam2IntrinsicParameters = intrinsic2.getInternalMatrix();
        final var inverseCam2IntrinsicParameters = Utils.inverse(cam2IntrinsicParameters);
        final var newCam2InternalMatrix = inverseCam2IntrinsicParameters.multiplyAndReturnNew(cam2InternalMatrix);

        camera2.setInternalMatrix(newCam2InternalMatrix);

        final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

        // check equality up to scale
        fundamentalMatrix.normalize();
        essentialMatrix.normalize();

        final var fInternal = fundamentalMatrix.getInternalMatrix();
        final var eInternal = essentialMatrix.getInternalMatrix();
        final var firstScale = fInternal.getElementAtIndex(0) / eInternal.getElementAtIndex(0);
        var previousScale = firstScale;
        var currentScale = 0.0;
        for (var i = 0; i < ESSENTIAL_MATRIX_ROWS * ESSENTIAL_MATRIX_COLS; i++) {
            currentScale = fInternal.getElementAtIndex(i) / eInternal.getElementAtIndex(i);
            assertEquals(0.0, previousScale - currentScale, ABSOLUTE_ERROR);
            previousScale = currentScale;
        }
        assertEquals(0.0, currentScale - firstScale, ABSOLUTE_ERROR);
    }

    /**
     * Checks the matrix set from two cameras whose sign has been fixed.
     */
    @Test
    void setFromPairOfCameras_whenCameraSignFixed_matchesNormalizedFundamentalMatrix() throws
            InvalidPairOfCamerasException, WrongSizeException, RankDeficientMatrixException, DecomposerException,
            com.irurueta.geometry.estimators.NotReadyException, NotAvailableException, CameraException {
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
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);
        camera1.fixCameraSign();
        camera2.fixCameraSign();

        final var essentialMatrix = new EssentialMatrix();

        // set from a pair of cameras
        essentialMatrix.setFromPairOfCameras(camera1, camera2);

        // check correctness
        final var cam1InternalMatrix = camera1.getInternalMatrix();
        final var cam1IntrinsicParameters = intrinsic1.getInternalMatrix();
        final var inverseCam1IntrinsicParameters = Utils.inverse(cam1IntrinsicParameters);
        final var newCam1InternalMatrix = inverseCam1IntrinsicParameters.multiplyAndReturnNew(cam1InternalMatrix);

        camera1.setInternalMatrix(newCam1InternalMatrix);

        final var cam2InternalMatrix = camera2.getInternalMatrix();
        final var cam2IntrinsicParameters = intrinsic2.getInternalMatrix();
        final var inverseCam2IntrinsicParameters = Utils.inverse(cam2IntrinsicParameters);
        final var newCam2InternalMatrix = inverseCam2IntrinsicParameters.multiplyAndReturnNew(cam2InternalMatrix);

        camera2.setInternalMatrix(newCam2InternalMatrix);

        final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

        // check equality up to scale
        fundamentalMatrix.normalize();
        essentialMatrix.normalize();

        final var fInternal = fundamentalMatrix.getInternalMatrix();
        final var eInternal = essentialMatrix.getInternalMatrix();
        final var firstScale = fInternal.getElementAtIndex(0) / eInternal.getElementAtIndex(0);
        var previousScale = firstScale;
        var currentScale = 0.0;
        for (var i = 0; i < ESSENTIAL_MATRIX_ROWS * ESSENTIAL_MATRIX_COLS; i++) {
            currentScale = fInternal.getElementAtIndex(i) / eInternal.getElementAtIndex(i);
            assertEquals(0.0, previousScale - currentScale, ABSOLUTE_ERROR);
            previousScale = currentScale;
        }
        assertEquals(0.0, currentScale - firstScale, ABSOLUTE_ERROR);
    }

    /**
     * Checks that a negative threshold is rejected, both for a new matrix and for matrices previously set from
     * cameras with and without intrinsic parameters or with fixed sign.
     */
    @Test
    void setFromPairOfCameras_whenNegativeThreshold_throwsIllegalArgumentException() throws
            InvalidPairOfCamerasException, com.irurueta.geometry.estimators.NotReadyException, CameraException,
            WrongSizeException {
        final var cameras = createRandomCameras();
        final var camera1 = cameras[0];
        final var camera2 = cameras[1];
        final var essentialMatrix = new EssentialMatrix();

        essentialMatrix.setFromPairOfCameras(camera1, camera2);
        assertThrows(IllegalArgumentException.class,
                () -> essentialMatrix.setFromPairOfCameras(camera1, camera2, -1.0));

        essentialMatrix.setFromPairOfCameras(new PinholeCamera(camera1.getInternalMatrix()),
                new PinholeCamera(camera2.getInternalMatrix()));
        assertThrows(IllegalArgumentException.class,
                () -> essentialMatrix.setFromPairOfCameras(camera1, camera2, -1.0));

        camera1.fixCameraSign();
        camera2.fixCameraSign();
        essentialMatrix.setFromPairOfCameras(camera1, camera2);
        assertThrows(IllegalArgumentException.class,
                () -> essentialMatrix.setFromPairOfCameras(camera1, camera2, -1.0));
    }

    /**
     * Checks that cameras with NaN elements are rejected.
     */
    @Test
    void setFromPairOfCameras_whenNumericallyUnstable_throwsInvalidPairOfCamerasException() throws WrongSizeException {
        final var matrix1 = new Matrix(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);
        final var matrix2 = new Matrix(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);
        Arrays.fill(matrix1.getBuffer(), Double.NaN);
        Arrays.fill(matrix2.getBuffer(), Double.NaN);

        final var camera1 = new PinholeCamera(matrix1);
        final var camera2 = new PinholeCamera(matrix2);

        final var essentialMatrix = new EssentialMatrix();

        // set from a pair of cameras
        assertThrows(InvalidPairOfCamerasException.class, () -> essentialMatrix.setFromPairOfCameras(camera1, camera2));
    
    }

    /**
     * Checks the matrix set from a rotation and a translation.
     */
    @Test
    void setFromRotationAndTranslation_whenValid_setsEssentialMatrix() throws InvalidRotationAndTranslationException,
            NotAvailableException, NotReadyException, LockedException, DecomposerException,
            com.irurueta.algebra.NotAvailableException, WrongSizeException, InvalidRotationMatrixException {
        var numValid = 0;
        for (var t = 0; t < 2 * TIMES; t++) {

            final var randomizer = new UniformRandomizer();

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var translation = new HomogeneousPoint2D(cameraSeparation, cameraSeparation, cameraSeparation);

            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

            final var essentialMatrix = new EssentialMatrix();

            // set from rotation and translation
            essentialMatrix.setFromRotationAndTranslation(rotation, translation);

            // check correctness
            final var internalEssentialMatrix = essentialMatrix.getInternalMatrix();

            final var singularValueDecomposer = new SingularValueDecomposer(internalEssentialMatrix);
            singularValueDecomposer.decompose();

            final var u = singularValueDecomposer.getU();

            final var scaleX = u.getElementAt(0, 2) / translation.getHomX();
            final var scaleY = u.getElementAt(1, 2) / translation.getHomY();
            final var scaleW = u.getElementAt(2, 2) / translation.getHomW();

            assertEquals(0.0, scaleX - scaleY, ABSOLUTE_ERROR);
            assertEquals(0.0, scaleY - scaleW, ABSOLUTE_ERROR);
            assertEquals(0.0, scaleW - scaleX, ABSOLUTE_ERROR);

            final var w = new Matrix(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS);
            w.setElementAt(0, 1, -1.0);
            w.setElementAt(1, 0, 1.0);
            w.setElementAt(2, 2, 1.0);
            final var transW = w.transposeAndReturnNew();
            final var v = singularValueDecomposer.getV();
            final var transV = v.transposeAndReturnNew();

            // First possible rotation
            final var rotation1Matrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));
            final var rotation1 = new MatrixRotation3D(rotation1Matrix);
            // second possible rotation
            final var rotation2Matrix = u.multiplyAndReturnNew(transW.multiplyAndReturnNew(transV));
            final var rotation2 = new MatrixRotation3D(rotation2Matrix);

            var valid = (Math.abs(Math.abs(rotation1.getAlphaEulerAngle())
                    - Math.abs(rotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation2.getAlphaEulerAngle())
                    - Math.abs(rotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation1.getBetaEulerAngle())
                    - Math.abs(rotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation2.getBetaEulerAngle())
                    - Math.abs(rotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation1.getGammaEulerAngle())
                    - Math.abs(rotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation2.getGammaEulerAngle())
                    - Math.abs(rotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR);

            if (valid) {
                numValid++;
            }

            if (numValid > 2 * TIMES / 4) {
                break;
            }
        }

        assertTrue(numValid > 2 * TIMES / 4);
    }

    /**
     * Checks that a negative threshold is rejected when setting a rotation and a translation.
     */
    @Test
    void setFromRotationAndTranslation_whenNegativeThreshold_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);
        final var rotation = createRandomRotation(randomizer);
        final var translation = new HomogeneousPoint2D(cameraSeparation, cameraSeparation, cameraSeparation);
        final var essentialMatrix = new EssentialMatrix();

        assertThrows(IllegalArgumentException.class,
                () -> essentialMatrix.setFromRotationAndTranslation(rotation, translation, -1.0));
    }

    /**
     * Checks that a translation with NaN coordinates is rejected.
     */
    @Test
    void setFromRotationAndTranslation_whenNotANumberTranslation_throwsInvalidRotationAndTranslationException() {
        final var randomizer = new UniformRandomizer();

        final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var translation = new InhomogeneousPoint2D(Double.NaN, Double.NaN);

        final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

        final var essentialMatrix = new EssentialMatrix();

        // set from rotation and translation
        assertThrows(InvalidRotationAndTranslationException.class,
                () -> essentialMatrix.setFromRotationAndTranslation(rotation, translation));
    
    }

    /**
     * Checks the matrix set from a fundamental matrix and the intrinsic parameters of both cameras.
     */
    @Test
    void setFromFundamentalMatrixAndIntrinsics_whenValid_setsEssentialMatrix() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException,
            InvalidFundamentalMatrixException, InvalidPairOfIntrinsicParametersException, NotAvailableException {
        final var a = Matrix.createWithUniformRandomValues(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS,
                MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();
        final var u = decomposer.getU();
        final var w = decomposer.getW();
        final var v = decomposer.getV();

        final var transV = v.transposeAndReturnNew();

        // set last singular value to zero to enforce rank 2
        w.setElementAt(2, 2, 0.0);
        final var fundamentalInternalMatrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));

        // create intrinsic parameters
        final var randomizer = new UniformRandomizer();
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

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var fundamentalMatrix = new FundamentalMatrix(fundamentalInternalMatrix);

        final var essentialMatrix = new EssentialMatrix();

        // set from fundamental matrix and intrinsics
        essentialMatrix.setFromFundamentalMatrixAndIntrinsics(fundamentalMatrix, intrinsic1, intrinsic2);

        final var kLeftMatrix = intrinsic1.getInternalMatrix();
        final var normK1 = Utils.normF(kLeftMatrix);
        final var k1 = kLeftMatrix.multiplyByScalarAndReturnNew(1.0 / normK1);

        final var kRightMatrix = intrinsic2.getInternalMatrix();
        final var normK2 = Utils.normF(kRightMatrix);
        final var k2 = kRightMatrix.multiplyByScalarAndReturnNew(1.0 / normK2);

        final var transK2 = k2.transposeAndReturnNew();

        final var normFund = Utils.normF(fundamentalInternalMatrix);
        final var tempFundMatrix = fundamentalInternalMatrix.multiplyByScalarAndReturnNew(1.0 / normFund);

        final var estimatedEssentialMatrix = transK2.multiplyAndReturnNew(tempFundMatrix.multiplyAndReturnNew(k1));

        final var normEssential = Utils.normF(estimatedEssentialMatrix);
        estimatedEssentialMatrix.multiplyByScalar(1.0 / normEssential);

        final var eInternal2 = essentialMatrix.getInternalMatrix();
        final var firstScale = eInternal2.getElementAtIndex(0) / estimatedEssentialMatrix.getElementAtIndex(0);
        var previousScale = firstScale;
        var currentScale = 0.0;
        for (var i = 1; i < ESSENTIAL_MATRIX_ROWS * ESSENTIAL_MATRIX_COLS; i++) {
            currentScale = eInternal2.getElementAtIndex(i) / estimatedEssentialMatrix.getElementAtIndex(i);
            assertEquals(0.0, previousScale - currentScale, ABSOLUTE_ERROR);
            previousScale = currentScale;
        }
        assertEquals(0.0, currentScale - firstScale, ABSOLUTE_ERROR);
    
    }

    /**
     * Checks that a fundamental matrix without internal matrix is rejected.
     */
    @Test
    void setFromFundamentalMatrixAndIntrinsics_whenNoInternalMatrix_throwsInvalidPairOfIntrinsicParametersException() {
        // create intrinsic parameters
        final var randomizer = new UniformRandomizer();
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

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var fundamentalMatrix = new FundamentalMatrix();

        final var essentialMatrix = new EssentialMatrix();

        // set from fundamental matrix and intrinsics
        assertThrows(InvalidPairOfIntrinsicParametersException.class,
                () -> essentialMatrix.setFromFundamentalMatrixAndIntrinsics(fundamentalMatrix, intrinsic1, intrinsic2));
    
    }

    /**
     * Checks that the fundamental matrix is recovered using the same intrinsic parameters.
     */
    @Test
    void toFundamentalMatrix_whenValid_returnsOriginalFundamentalMatrix() throws EpipolarException,
            com.irurueta.geometry.estimators.NotReadyException, NotAvailableException, WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var a = Matrix.createWithUniformRandomValues(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS,
                    MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var decomposer = new SingularValueDecomposer(a);
            decomposer.decompose();
            final var u = decomposer.getU();
            final var w = decomposer.getW();
            final var v = decomposer.getV();

            final var transV = v.transposeAndReturnNew();

            // set last singular value to zero to enforce rank 2
            w.setElementAt(2, 2, 0.0);
            final var fundamentalInternalMatrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));

            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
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

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var fundamentalMatrix1 = new FundamentalMatrix(fundamentalInternalMatrix);

            final var essential = new EssentialMatrix(fundamentalMatrix1, intrinsic1, intrinsic2);

            final var fundamentalMatrix2 = essential.toFundamentalMatrix(intrinsic1, intrinsic2);
            fundamentalMatrix2.normalize();

            final var condition = fundamentalMatrix1.getInternalMatrix().equals(fundamentalMatrix2.getInternalMatrix(),
                    ABSOLUTE_ERROR);
            if (!condition) {
                continue;
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    
    }

    /**
     * Checks that intrinsic parameters with NaN values are rejected.
     */
    @Test
    void toFundamentalMatrix_whenNotANumberIntrinsics_throwsEpipolarException() throws EpipolarException,
            WrongSizeException, NotReadyException, LockedException, DecomposerException,
            com.irurueta.algebra.NotAvailableException {
        final var a = Matrix.createWithUniformRandomValues(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS,
                MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();
        final var u = decomposer.getU();
        final var w = decomposer.getW();
        final var v = decomposer.getV();

        final var transV = v.transposeAndReturnNew();

        // set last singular value to zero to enforce rank 2
        w.setElementAt(2, 2, 0.0);
        final var fundamentalInternalMatrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                Double.NaN);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                Double.NaN);

        final var fundamentalMatrix1 = new FundamentalMatrix(fundamentalInternalMatrix);

        final var essential = new EssentialMatrix(fundamentalMatrix1, intrinsic1, intrinsic2);

        assertThrows(EpipolarException.class, () -> essential.toFundamentalMatrix(intrinsic1, intrinsic2));
    
    }

    /**
     * Checks the matrix set from a rotation and a camera center.
     */
    @Test
    void setFromRotationAndCameraCenter_whenValid_setsEssentialMatrix() throws InvalidRotationAndTranslationException,
            InvalidEssentialMatrixException, NotAvailableException, WrongSizeException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();
            final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);
            final var center = new InhomogeneousPoint3D(cameraSeparation, cameraSeparation, cameraSeparation);

            final var essentialMatrix = new EssentialMatrix();

            // set from rotation and camera center
            essentialMatrix.setFromRotationAndCameraCenter(rotation, center);

            // compute possible rotations and translations
            essentialMatrix.computePossibleRotationAndTranslations();

            // check correctness
            final var firstEstimatedTranslation = essentialMatrix.getFirstPossibleTranslation();
            final var secondEstimatedTranslation = essentialMatrix.getSecondPossibleTranslation();
            final var firstEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getFirstPossibleRotation();
            final var secondEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getSecondPossibleRotation();

            var valid = (Math.abs(Math.abs(rotation.getAlphaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getAlphaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation.getBetaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getBetaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation.getGammaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getGammaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR);

            if (valid) {
                numValid++;
            }

            // translation term is equal to t=-R*C, hence we can obtain camera
            // centers as: C = -inv(R)*t = -R'*t
            final var rotationMatrix1 = firstEstimatedCameraRotation.getInternalMatrix();
            final var rotationMatrix2 = secondEstimatedCameraRotation.getInternalMatrix();
            final var transRotationMatrix1 = rotationMatrix1.transposeAndReturnNew();
            final var transRotationMatrix2 = rotationMatrix2.transposeAndReturnNew();
            final var translationMatrix1 = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            translationMatrix1.setElementAt(0, 0, firstEstimatedTranslation.getHomX());
            translationMatrix1.setElementAt(1, 0, firstEstimatedTranslation.getHomY());
            translationMatrix1.setElementAt(2, 0, firstEstimatedTranslation.getHomW());
            final var translationMatrix2 = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            translationMatrix2.setElementAt(0, 0, secondEstimatedTranslation.getHomX());
            translationMatrix2.setElementAt(1, 0, secondEstimatedTranslation.getHomY());
            translationMatrix2.setElementAt(2, 0, secondEstimatedTranslation.getHomW());

            final var centerMatrix1 = transRotationMatrix1.multiplyAndReturnNew(translationMatrix1)
                    .multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix2 = transRotationMatrix1.multiplyAndReturnNew(translationMatrix2)
                    .multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix3 = transRotationMatrix2.multiplyAndReturnNew(translationMatrix1)
                    .multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix4 = transRotationMatrix2.multiplyAndReturnNew(translationMatrix2)
                    .multiplyByScalarAndReturnNew(-1.0);

            var scaleX = centerMatrix1.getElementAt(0, 0) / center.getInhomX();
            var scaleY = centerMatrix1.getElementAt(1, 0) / center.getInhomY();
            var scaleZ = centerMatrix1.getElementAt(2, 0) / center.getInhomZ();

            final var valid1 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix2.getElementAt(0, 0) / center.getInhomX();
            scaleY = centerMatrix2.getElementAt(1, 0) / center.getInhomY();
            scaleZ = centerMatrix2.getElementAt(2, 0) / center.getInhomZ();

            final var valid2 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix3.getElementAt(0, 0) / center.getInhomX();
            scaleY = centerMatrix3.getElementAt(1, 0) / center.getInhomY();
            scaleZ = centerMatrix3.getElementAt(2, 0) / center.getInhomZ();

            final var valid3 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix4.getElementAt(0, 0) / center.getInhomX();
            scaleY = centerMatrix4.getElementAt(1, 0) / center.getInhomY();
            scaleZ = centerMatrix4.getElementAt(2, 0) / center.getInhomZ();

            final var valid4 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            assertTrue(valid1 || valid2 || valid3 || valid4);
        }
        assertTrue(numValid > TIMES / 4);
    }

    /**
     * Checks that a negative threshold is rejected when setting a rotation and a camera center.
     */
    @Test
    void setFromRotationAndCameraCenter_whenNegativeThreshold_throwsIllegalArgumentException() {
        final var randomizer = new UniformRandomizer();
        final var rotation = createRandomRotation(randomizer);
        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);
        final var center = new InhomogeneousPoint3D(cameraSeparation, cameraSeparation, cameraSeparation);
        final var essentialMatrix = new EssentialMatrix();

        assertThrows(IllegalArgumentException.class,
                () -> essentialMatrix.setFromRotationAndCameraCenter(rotation, center, -1.0));
    }

    /**
     * Checks that a camera center with NaN coordinates is rejected.
     */
    @Test
    void setFromRotationAndCameraCenter_whenNotANumberCenter_throwsInvalidRotationAndTranslationException() {
        final var randomizer = new UniformRandomizer();
        final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);
        final var center = new InhomogeneousPoint3D(Double.NaN, Double.NaN, Double.NaN);

        final var essentialMatrix = new EssentialMatrix();

        // set from rotation and camera center
        assertThrows(InvalidRotationAndTranslationException.class,
                () -> essentialMatrix.setFromRotationAndCameraCenter(rotation, center));
    
    }

    /**
     * Checks the possible rotations and translations, both for a matrix built from a motion and for one built
     * from a pair of cameras.
     */
    @Test
    void computePossibleRotationAndTranslations_whenAvailableMatrix_computesRotationsAndTranslations() throws
            InvalidRotationAndTranslationException, InvalidEssentialMatrixException, NotAvailableException,
            InvalidPairOfIntrinsicParametersException, WrongSizeException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            // Create rotation and translation
            final var randomizer = new UniformRandomizer();
            final var alphaEuler = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);
            final var betaEuler = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);
            final var gammaEuler = randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES);
            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);
            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);
            final var translation = new HomogeneousPoint2D(cameraSeparation, cameraSeparation, cameraSeparation);

            var essentialMatrix = new EssentialMatrix(rotation, translation);

            // test NotAvailableExceptions
            assertFalse(essentialMatrix.arePossibleRotationsAndTranslationsAvailable());
            assertThrows(NotAvailableException.class, essentialMatrix::getFirstPossibleRotation);
            assertThrows(NotAvailableException.class, essentialMatrix::getSecondPossibleRotation);
            assertThrows(NotAvailableException.class, essentialMatrix::getFirstPossibleTranslation);
            assertThrows(NotAvailableException.class, essentialMatrix::getSecondPossibleTranslation);

            // compute possible rotations and translations
            essentialMatrix.computePossibleRotationAndTranslations();

            // check correctness
            var firstEstimatedTranslation = essentialMatrix.getFirstPossibleTranslation();
            var secondEstimatedTranslation = essentialMatrix.getSecondPossibleTranslation();
            var firstEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getFirstPossibleRotation();
            var secondEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getSecondPossibleRotation();

            assertTrue(translation.equals(firstEstimatedTranslation)
                    && translation.equals(secondEstimatedTranslation));

            var valid = (Math.abs(Math.abs(rotation.getAlphaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getAlphaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getAlphaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation.getBetaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getBetaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getBetaEulerAngle())) <= ABSOLUTE_ERROR);
            valid &= (Math.abs(Math.abs(rotation.getGammaEulerAngle())
                    - Math.abs(firstEstimatedCameraRotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR
                    || Math.abs(Math.abs(rotation.getGammaEulerAngle())
                    - Math.abs(secondEstimatedCameraRotation.getGammaEulerAngle())) <= ABSOLUTE_ERROR);

            if (valid) {
                numValid++;
            }

            // testing again from a pair of cameras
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

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var cameraCenter1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var cameraCenter2 = new InhomogeneousPoint3D(cameraSeparation, cameraSeparation, cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, cameraCenter1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, cameraCenter2);

            // compute their respective fundamental matrix
            final FundamentalMatrix fundamentalMatrix;
            try {
                fundamentalMatrix = new FundamentalMatrix(camera1, camera2);
            } catch (final InvalidPairOfCamerasException e) {
                continue;
            }

            // obtain essential matrix from fundamental matrix and intrinsic
            // parameters of both cameras
            essentialMatrix = new EssentialMatrix(fundamentalMatrix, intrinsic1, intrinsic2);

            // compute rotation and translation
            essentialMatrix.computePossibleRotationAndTranslations();

            // check that rotation is correct
            firstEstimatedTranslation = essentialMatrix.getFirstPossibleTranslation();
            secondEstimatedTranslation = essentialMatrix.getSecondPossibleTranslation();
            firstEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getFirstPossibleRotation();
            secondEstimatedCameraRotation = (MatrixRotation3D) essentialMatrix.getSecondPossibleRotation();

            // compute 4 possible camera centers for second camera and check that
            // the translation term is equal to -R*C where R is rotation and C is
            // camera center using inhomogeneous coordinates
            final var rotationMatrix1 = firstEstimatedCameraRotation.getInternalMatrix();
            final var rotationMatrix2 = secondEstimatedCameraRotation.getInternalMatrix();
            final var transRotationMatrix1 = rotationMatrix1.transposeAndReturnNew();
            final var transRotationMatrix2 = rotationMatrix2.transposeAndReturnNew();
            final var translationMatrix1 = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            translationMatrix1.setElementAt(0, 0, firstEstimatedTranslation.getHomX());
            translationMatrix1.setElementAt(1, 0, firstEstimatedTranslation.getHomY());
            translationMatrix1.setElementAt(2, 0, firstEstimatedTranslation.getHomW());
            final var translationMatrix2 = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            translationMatrix2.setElementAt(0, 0, secondEstimatedTranslation.getHomX());
            translationMatrix2.setElementAt(1, 0, secondEstimatedTranslation.getHomY());
            translationMatrix2.setElementAt(2, 0, secondEstimatedTranslation.getHomW());

            final var centerMatrix1 = transRotationMatrix1.multiplyAndReturnNew(translationMatrix1)
                    .multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix2 = transRotationMatrix1.multiplyAndReturnNew(translationMatrix2)
                    .multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix3 = transRotationMatrix2.multiplyAndReturnNew(translationMatrix1)
                    .multiplyByScalarAndReturnNew(-1.0);
            final var centerMatrix4 = transRotationMatrix2.multiplyAndReturnNew(translationMatrix2)
                    .multiplyByScalarAndReturnNew(-1.0);

            var scaleX = centerMatrix1.getElementAt(0, 0) / cameraCenter2.getInhomX();
            var scaleY = centerMatrix1.getElementAt(1, 0) / cameraCenter2.getInhomY();
            var scaleZ = centerMatrix1.getElementAt(2, 0) / cameraCenter2.getInhomZ();

            final var valid1 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix2.getElementAt(0, 0) / cameraCenter2.getInhomX();
            scaleY = centerMatrix2.getElementAt(1, 0) / cameraCenter2.getInhomY();
            scaleZ = centerMatrix2.getElementAt(2, 0) / cameraCenter2.getInhomZ();

            final var valid2 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix3.getElementAt(0, 0) / cameraCenter2.getInhomX();
            scaleY = centerMatrix3.getElementAt(1, 0) / cameraCenter2.getInhomY();
            scaleZ = centerMatrix3.getElementAt(2, 0) / cameraCenter2.getInhomZ();

            final var valid3 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            scaleX = centerMatrix4.getElementAt(0, 0) / cameraCenter2.getInhomX();
            scaleY = centerMatrix4.getElementAt(1, 0) / cameraCenter2.getInhomY();
            scaleZ = centerMatrix4.getElementAt(2, 0) / cameraCenter2.getInhomZ();

            final var valid4 = (Math.abs(scaleX - scaleY) < ABSOLUTE_ERROR)
                    && (Math.abs(scaleY - scaleZ) < ABSOLUTE_ERROR) && (Math.abs(scaleZ - scaleX) < ABSOLUTE_ERROR);

            assertTrue(valid1 || valid2 || valid3 || valid4);
        }
        assertTrue(numValid > TIMES / 4);
    }

    /**
     * Checks that possible solutions cannot be computed without an internal matrix.
     */
    @Test
    void computePossibleRotationAndTranslations_whenNoInternalMatrix_throwsInvalidEssentialMatrixException() {
        final var essentialMatrix = new EssentialMatrix();

        assertThrows(InvalidEssentialMatrixException.class, essentialMatrix::computePossibleRotationAndTranslations);
    }

    /**
     * Checks that a matrix of rank 3 is not valid.
     */
    @Test
    void isValidInternalMatrix_whenRankThree_returnsFalse() throws WrongSizeException, NotReadyException,
            LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        // set all singular values to non-zero to enforce rank 3
        final var internalMatrix2 = createMatrixWithSingularValues(UNIT_SINGULAR_VALUE, UNIT_SINGULAR_VALUE,
                THIRD_SINGULAR_VALUE);

        assertFalse(EssentialMatrix.isValidInternalMatrix(internalMatrix2));
    }

    /**
     * Checks that a matrix with 4 rows is not valid.
     */
    @Test
    void isValidInternalMatrix_whenTooManyRows_returnsFalse() throws WrongSizeException {
        final var internalMatrix3 = Matrix.createWithUniformRandomValues(ESSENTIAL_MATRIX_ROWS + 1,
                ESSENTIAL_MATRIX_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        assertFalse(EssentialMatrix.isValidInternalMatrix(internalMatrix3));
    }

    /**
     * Checks that a matrix with 4 columns is not valid.
     */
    @Test
    void isValidInternalMatrix_whenTooManyColumns_returnsFalse() throws WrongSizeException {
        final var internalMatrix4 = Matrix.createWithUniformRandomValues(ESSENTIAL_MATRIX_ROWS,
                ESSENTIAL_MATRIX_COLS + 1, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

        assertFalse(EssentialMatrix.isValidInternalMatrix(internalMatrix4));
    }

    /**
     * Checks that different non-zero singular values are not accepted with the default or a small threshold.
     */
    @Test
    void isValidInternalMatrix_whenDifferentSingularValues_returnsFalse() throws WrongSizeException, NotReadyException,
            LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        // set last singular value to zero to enforce rank 2, but set
        // different non-zero singular values
        final var internalMatrix6 = createMatrixWithSingularValues(UNIT_SINGULAR_VALUE, MIDDLE_SINGULAR_VALUE, 0.0);

        assertFalse(EssentialMatrix.isValidInternalMatrix(internalMatrix6));
        assertFalse(EssentialMatrix.isValidInternalMatrix(internalMatrix6, SMALL_THRESHOLD));
    }

    /**
     * Checks that a large enough threshold accepts different singular values.
     */
    @Test
    void isValidInternalMatrix_whenDifferentSingularValuesAndLargeThreshold_returnsTrue() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        final var internalMatrix6 = createMatrixWithSingularValues(UNIT_SINGULAR_VALUE, MIDDLE_SINGULAR_VALUE,
                0.0);

        // setting a large enough threshold makes it valid
        assertTrue(EssentialMatrix.isValidInternalMatrix(internalMatrix6, 0.5 + ABSOLUTE_ERROR));
    }

    /**
     * Checks that a rank 2 matrix with equal singular values is valid.
     */
    @Test
    void isValidInternalMatrix_whenRankTwoAndEqualSingularValues_returnsTrue() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        final var internalMatrix8 = createEssentialInternalMatrix();

        assertTrue(EssentialMatrix.isValidInternalMatrix(internalMatrix8));
    }

    /**
     * Checks that a negative threshold is rejected.
     */
    @Test
    void isValidInternalMatrix_whenNegativeThreshold_throwsIllegalArgumentException() throws WrongSizeException,
            NotReadyException, LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        final var internalMatrix8 = createEssentialInternalMatrix();

        assertThrows(IllegalArgumentException.class,
                () -> EssentialMatrix.isValidInternalMatrix(internalMatrix8, -1.0));
    }

    /**
     * Checks that a numerically unstable matrix is not valid.
     */
    @Test
    void isValidInternalMatrix_whenNotANumberElements_returnsFalse() throws WrongSizeException {
        final var internalMatrix9 = new Matrix(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS);
        Arrays.fill(internalMatrix9.getBuffer(), Double.NaN);

        assertFalse(EssentialMatrix.isValidInternalMatrix(internalMatrix9));
    }

    /**
     * Checks that serialization preserves the matrix and its possible rotations and translations.
     */
    @Test
    void serialize_whenDeserialized_preservesEssentialMatrix() throws InvalidPairOfCamerasException, IOException,
            ClassNotFoundException, InvalidEssentialMatrixException, NotAvailableException {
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

        final var cameraCenter1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var cameraCenter2 = new InhomogeneousPoint3D(cameraCenter1.getInhomX() + cameraSeparation,
                cameraCenter1.getInhomY() + cameraSeparation, cameraCenter1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, cameraCenter1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, cameraCenter2);

        // estimate essential matrix using provided cameras
        final var essentialMatrix1 = new EssentialMatrix(camera1, camera2);
        essentialMatrix1.computePossibleRotationAndTranslations();

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(essentialMatrix1);
        final var essentialMatrix2 = SerializationHelper.<EssentialMatrix>deserialize(bytes);

        // check
        assertEquals(essentialMatrix1.getInternalMatrix(), essentialMatrix2.getInternalMatrix());
        assertEquals(essentialMatrix1.getFirstPossibleRotation(), essentialMatrix2.getFirstPossibleRotation());
        assertEquals(essentialMatrix1.getSecondPossibleRotation(), essentialMatrix2.getSecondPossibleRotation());
        assertEquals(essentialMatrix1.getFirstPossibleTranslation(), essentialMatrix2.getFirstPossibleTranslation());
        assertEquals(essentialMatrix1.getSecondPossibleTranslation(), essentialMatrix2.getSecondPossibleTranslation());
        assertEquals(essentialMatrix1.arePossibleRotationsAndTranslationsAvailable(),
                essentialMatrix2.arePossibleRotationsAndTranslationsAvailable());
    
    }

    /**
     * Creates a random rank 2 matrix whose two non-zero singular values are equal, which is a valid essential
     * internal matrix.
     *
     * @return a valid essential internal matrix.
     * @throws WrongSizeException                          never happens.
     * @throws NotReadyException                           never happens.
     * @throws LockedException                             never happens.
     * @throws DecomposerException                         if decomposition fails.
     * @throws com.irurueta.algebra.NotAvailableException never happens.
     */
    private static Matrix createEssentialInternalMatrix() throws WrongSizeException, NotReadyException,
            LockedException, DecomposerException, com.irurueta.algebra.NotAvailableException {
        return createMatrixWithSingularValues(UNIT_SINGULAR_VALUE, UNIT_SINGULAR_VALUE, 0.0);
    }

    /**
     * Creates a random 3x3 matrix having the provided singular values.
     *
     * @param first  first singular value.
     * @param second second singular value.
     * @param third  third singular value.
     * @return a matrix with the provided singular values.
     * @throws WrongSizeException                          never happens.
     * @throws NotReadyException                           never happens.
     * @throws LockedException                             never happens.
     * @throws DecomposerException                         if decomposition fails.
     * @throws com.irurueta.algebra.NotAvailableException never happens.
     */
    private static Matrix createMatrixWithSingularValues(final double first, final double second,
            final double third) throws WrongSizeException, NotReadyException, LockedException, DecomposerException,
            com.irurueta.algebra.NotAvailableException {
        final var a = Matrix.createWithUniformRandomValues(ESSENTIAL_MATRIX_ROWS, ESSENTIAL_MATRIX_COLS,
                MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();

        final var u = decomposer.getU();
        final var w = decomposer.getW();
        final var v = decomposer.getV();
        final var transV = v.transposeAndReturnNew();

        w.setElementAt(0, 0, first);
        w.setElementAt(1, 1, second);
        w.setElementAt(2, 2, third);

        return u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));
    }

    /**
     * Creates a random rotation.
     *
     * @param randomizer generator of the Euler angles.
     * @return a random rotation.
     */
    private static MatrixRotation3D createRandomRotation(final UniformRandomizer randomizer) {
        final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        return new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);
    }

    /**
     * Creates two random pinhole cameras separated from each other.
     *
     * @return an array containing both cameras.
     */
    private static PinholeCamera[] createRandomCameras() {
        final var randomizer = new UniformRandomizer();
        final var rotation1 = new MatrixRotation3D(0.0, 0.0, 0.0);
        final var rotation2 = createRandomRotation(randomizer);

        final var intrinsic1 = createRandomIntrinsicParameters(randomizer);
        final var intrinsic2 = createRandomIntrinsicParameters(randomizer);

        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

        final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

        return new PinholeCamera[]{new PinholeCamera(intrinsic1, rotation1, center1),
                new PinholeCamera(intrinsic2, rotation2, center2)};
    }

    /**
     * Creates random intrinsic parameters.
     *
     * @param randomizer generator of the parameters.
     * @return random intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters createRandomIntrinsicParameters(
            final UniformRandomizer randomizer) {
        final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        return new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                horizontalPrincipalPoint, verticalPrincipalPoint, skewness);
    }

    /**
     * Creates a normalized essential matrix with computed epipoles, rotations and translations.
     *
     * @return an essential matrix with all of its state set.
     * @throws Exception if the matrix cannot be created.
     */
    private static EssentialMatrix createCompleteEssentialMatrix() throws Exception {
        final var result = new EssentialMatrix(createEssentialInternalMatrix());
        result.computeEpipoles();
        result.computePossibleRotationAndTranslations();
        return result;
    }

    /**
     * Checks that both instances have exactly the same essential matrix state.
     *
     * @param expected expected state.
     * @param actual   actual state.
     * @throws Exception if the state cannot be retrieved.
     */
    private static void assertSameState(final EssentialMatrix expected, final EssentialMatrix actual)
            throws Exception {
        assertEquals(expected.getClass(), actual.getClass());
        assertEquals(expected.isInternalMatrixAvailable(), actual.isInternalMatrixAvailable());
        if (expected.isInternalMatrixAvailable()) {
            assertEquals(expected.getInternalMatrix(), actual.getInternalMatrix());
        }
        assertEquals(expected.isNormalized(), actual.isNormalized());
        assertEquals(expected.areEpipolesAvailable(), actual.areEpipolesAvailable());
        if (expected.areEpipolesAvailable()) {
            assertSamePoint(expected.getLeftEpipole(), actual.getLeftEpipole());
            assertSamePoint(expected.getRightEpipole(), actual.getRightEpipole());
        }
        assertEquals(expected.arePossibleRotationsAndTranslationsAvailable(),
                actual.arePossibleRotationsAndTranslationsAvailable());
        if (expected.arePossibleRotationsAndTranslationsAvailable()) {
            assertSameRotation(expected.getFirstPossibleRotation(), actual.getFirstPossibleRotation());
            assertSameRotation(expected.getSecondPossibleRotation(), actual.getSecondPossibleRotation());
            assertSamePoint(expected.getFirstPossibleTranslation(), actual.getFirstPossibleTranslation());
            assertSamePoint(expected.getSecondPossibleTranslation(), actual.getSecondPossibleTranslation());
        }
    }

    /**
     * Checks that both rotations have exactly the same class and values.
     *
     * @param expected expected rotation.
     * @param actual   actual rotation.
     */
    private static void assertSameRotation(final Rotation3D expected, final Rotation3D actual) {
        assertEquals(expected.getClass(), actual.getClass());
        assertEquals(expected.asInhomogeneousMatrix(), actual.asInhomogeneousMatrix());
    }

    /**
     * Checks that both points are either null or have exactly the same class and coordinates.
     *
     * @param expected expected point.
     * @param actual   actual point.
     */
    private static void assertSamePoint(final Point2D expected, final Point2D actual) {
        if (expected == null) {
            assertNull(actual);
            return;
        }

        assertEquals(expected.getClass(), actual.getClass());
        assertArrayEquals(expected.asArray(), actual.asArray());
    }
}
