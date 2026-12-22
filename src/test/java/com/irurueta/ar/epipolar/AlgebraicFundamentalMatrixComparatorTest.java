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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.lenient;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;

/**
 * Tests for {@link AlgebraicFundamentalMatrixComparator}.
 */
@ExtendWith(MockitoExtension.class)
class AlgebraicFundamentalMatrixComparatorTest {

    /**
     * Minimum random value of matrices and camera centers.
     */
    private static final double MIN_RANDOM_VALUE = 100.0;

    /**
     * Maximum random value of matrices and camera centers.
     */
    private static final double MAX_RANDOM_VALUE = 500.0;

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 110.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 130.0;

    /**
     * Minimum random skewness.
     */
    private static final double MIN_SKEWNESS = -0.001;

    /**
     * Maximum random skewness.
     */
    private static final double MAX_SKEWNESS = 0.001;

    /**
     * Minimum random principal point coordinate.
     */
    private static final double MIN_PRINCIPAL_POINT = 90.0;

    /**
     * Maximum random principal point coordinate.
     */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /**
     * Minimum random rotation angle expressed in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = 10.0;

    /**
     * Maximum random rotation angle expressed in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 15.0;

    /**
     * Tolerance used to check computed errors.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Listener notified by the comparators under test.
     */
    @Mock
    private FundamentalMatrixComparatorListener listener;

    /**
     * Checks the state of a comparator created with no arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var comparator = new AlgebraicFundamentalMatrixComparator();

        // check default values
        assertNull(comparator.getGroundTruthFundamentalMatrix());
        assertNull(comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with two undefined fundamental matrices.
     */
    @Test
    void constructor_whenEmptyMatrices_setsExpectedValues() {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(
                emptyFundamentalMatrix1, emptyFundamentalMatrix2);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with only the ground truth fundamental matrix defined.
     */
    @Test
    void constructor_whenOnlyGroundTruthDefined_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(fundamentalMatrix1, emptyFundamentalMatrix2);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with only the other fundamental matrix defined.
     */
    @Test
    void constructor_whenOnlyOtherDefined_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(emptyFundamentalMatrix1, fundamentalMatrix2);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with two defined fundamental matrices.
     */
    @Test
    void constructor_whenBothMatricesDefined_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(fundamentalMatrix1, fundamentalMatrix2);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        assertTrue(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with a listener.
     */
    @Test
    void constructor_whenListener_setsExpectedValues() {
        final var comparator = new AlgebraicFundamentalMatrixComparator(listener);

        // check default values
        assertNull(comparator.getGroundTruthFundamentalMatrix());
        assertNull(comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with two undefined fundamental matrices and a listener.
     */
    @Test
    void constructor_whenEmptyMatricesAndListener_setsExpectedValues() {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(
                emptyFundamentalMatrix1, emptyFundamentalMatrix2,
                listener);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with only the ground truth fundamental matrix defined and a listener.
     */
    @Test
    void constructor_whenOnlyGroundTruthDefinedAndListener_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(fundamentalMatrix1, emptyFundamentalMatrix2,
                listener);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with only the other fundamental matrix defined and a listener.
     */
    @Test
    void constructor_whenOnlyOtherDefinedAndListener_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(emptyFundamentalMatrix1, fundamentalMatrix2,
                listener);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks the state of a comparator created with two defined fundamental matrices and a listener.
     */
    @Test
    void constructor_whenBothMatricesDefinedAndListener_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new AlgebraicFundamentalMatrixComparator(
                fundamentalMatrix1, fundamentalMatrix2, listener);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        assertTrue(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.ALGEBRAIC_COMPARATOR, comparator.getType());
    }

    /**
     * Checks that there is no ground truth fundamental matrix by default.
     */
    @Test
    void getGroundTruthFundamentalMatrix_whenDefault_returnsNull() {
        final var comparator = new AlgebraicFundamentalMatrixComparator();

        assertNull(comparator.getGroundTruthFundamentalMatrix());
    }

    /**
     * Checks that the ground truth fundamental matrix can be set.
     */
    @Test
    void setGroundTruthFundamentalMatrix_whenValid_updatesValue() throws LockedException {
        final var comparator = new AlgebraicFundamentalMatrixComparator();

        final var fundamentalMatrix = new FundamentalMatrix();
        comparator.setGroundTruthFundamentalMatrix(fundamentalMatrix);

        assertSame(fundamentalMatrix, comparator.getGroundTruthFundamentalMatrix());
    }

    /**
     * Checks that there is no other fundamental matrix by default.
     */
    @Test
    void getOtherFundamentalMatrix_whenDefault_returnsNull() {
        final var comparator = new AlgebraicFundamentalMatrixComparator();

        assertNull(comparator.getOtherFundamentalMatrix());
    }

    /**
     * Checks that the other fundamental matrix can be set.
     */
    @Test
    void setOtherFundamentalMatrix_whenValid_updatesValue() throws LockedException {
        final var comparator = new AlgebraicFundamentalMatrixComparator();

        final var fundamentalMatrix = new FundamentalMatrix();
        comparator.setOtherFundamentalMatrix(fundamentalMatrix);

        assertSame(fundamentalMatrix, comparator.getOtherFundamentalMatrix());
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var comparator = new AlgebraicFundamentalMatrixComparator();

        assertNull(comparator.getListener());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var comparator = new AlgebraicFundamentalMatrixComparator();

        comparator.setListener(listener);

        assertSame(listener, comparator.getListener());
    }

    /**
     * Checks that two matrices of the same cameras have no error and that the listener is notified while locked.
     */
    @Test
    void compare_whenSameCameras_returnsZeroAndNotifiesListener()
            throws InvalidPairOfCamerasException, NotReadyException, LockedException,
            FundamentalMatrixComparatorException {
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

        final var cameraCenter1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var cameraCenter2 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, cameraCenter1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, cameraCenter2);

        final var fundamentalMatrix1 = new FundamentalMatrix(camera1, camera2);
        final var fundamentalMatrix2 = new FundamentalMatrix(camera1, camera2);

        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCompareStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCompareEnd(any());
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCompareProgressChange(any(), anyFloat());

        final var comparator = new AlgebraicFundamentalMatrixComparator(fundamentalMatrix1, fundamentalMatrix2,
                listener);

        // check status
        assertFalse(comparator.isLocked());
        assertTrue(comparator.isReady());
        verify(listener, never()).onCompareStart(any());
        verify(listener, never()).onCompareEnd(any());

        // compare
        assertEquals(0.0, comparator.compare(), ABSOLUTE_ERROR);

        // check correctness
        assertTrue(comparator.isReady());
        assertFalse(comparator.isLocked());
        verify(listener).onCompareStart(comparator);
        verify(listener).onCompareEnd(comparator);
    }

    /**
     * Checks that a comparator is locked and cannot be modified nor started again.
     *
     * @param comparator comparator to be checked.
     */
    private static void assertLocked(final AlgebraicFundamentalMatrixComparator comparator) {
        assertTrue(comparator.isLocked());
        assertThrows(LockedException.class, () -> comparator.setGroundTruthFundamentalMatrix(null));
        assertThrows(LockedException.class, () -> comparator.setOtherFundamentalMatrix(null));
        assertThrows(LockedException.class, () -> comparator.setListener(null));
        assertThrows(LockedException.class, comparator::compare);
    }

    /**
     * Creates a random fundamental matrix of rank 2.
     *
     * @return a random fundamental matrix.
     * @throws AlgebraException                  if the singular value decomposition fails.
     * @throws InvalidFundamentalMatrixException if the matrix is not a valid fundamental matrix.
     */
    private FundamentalMatrix createRandomFundamentalMatrix() throws AlgebraException,
            InvalidFundamentalMatrixException {
        FundamentalMatrix fundamentalMatrix;
        int rank;
        do {
            var internalMatrix = Matrix.createWithUniformRandomValues(FundamentalMatrix.FUNDAMENTAL_MATRIX_ROWS,
                    FundamentalMatrix.FUNDAMENTAL_MATRIX_COLS, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);

            // ensure that internal matrix has rank 2
            final var decomposer = new SingularValueDecomposer(internalMatrix);
            decomposer.decompose();

            // if rank is less than 2 we need to
            // pick another random matrix
            rank = decomposer.getRank();

            final var u = decomposer.getU();
            final var w = decomposer.getW();
            final var v = decomposer.getV();
            final var transV = v.transposeAndReturnNew();

            // set last element to 0 to force rank 2
            w.setElementAt(2, 2, 0.0);

            internalMatrix = u.multiplyAndReturnNew(w.multiplyAndReturnNew(transV));

            fundamentalMatrix = new FundamentalMatrix(internalMatrix);
        } while (rank < 2);

        return fundamentalMatrix;
    }
}
