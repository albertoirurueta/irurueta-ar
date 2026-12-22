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
import static org.mockito.ArgumentMatchers.eq;
import static org.mockito.Mockito.atLeastOnce;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;

/**
 * Tests for {@link EpipolarDistanceFundamentalMatrixComparator}.
 */
@ExtendWith(MockitoExtension.class)
class EpipolarDistanceFundamentalMatrixComparatorTest {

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
     * Minimum coordinate value set in tests.
     */
    private static final double MIN_COORDINATE = 5.0;

    /**
     * Maximum coordinate value set in tests.
     */
    private static final double MAX_COORDINATE = 10.0;

    /**
     * Maximum coordinate value used on a locked comparator.
     */
    private static final double LOCKED_MAX_COORDINATE = 100.0;

    /**
     * Minimum disparity factor set in tests.
     */
    private static final double MIN_FACTOR = -0.2;

    /**
     * Maximum disparity factor set in tests.
     */
    private static final double MAX_FACTOR = 0.2;

    /**
     * Invalid maximum iterations factor.
     */
    private static final double TOO_SMALL_ITERATIONS_FACTOR = 0.5;

    /**
     * Maximum iterations factor used on a locked comparator.
     */
    private static final double LOCKED_ITERATIONS_FACTOR = 2.0;

    /**
     * Progress delta set in tests.
     */
    private static final float PROGRESS_DELTA = 0.5f;

    /**
     * Invalid progress delta.
     */
    private static final float TOO_LARGE_PROGRESS_DELTA = 2.0f;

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
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        // check default values
        assertNull(comparator.getGroundTruthFundamentalMatrix());
        assertNull(comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with two undefined fundamental matrices.
     */
    @Test
    void constructor_whenEmptyMatrices_setsExpectedValues() {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(
                emptyFundamentalMatrix1, emptyFundamentalMatrix2);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with only the ground truth fundamental matrix defined.
     */
    @Test
    void constructor_whenOnlyGroundTruthDefined_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(
                fundamentalMatrix1, emptyFundamentalMatrix2);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with only the other fundamental matrix defined.
     */
    @Test
    void constructor_whenOnlyOtherDefined_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(
                emptyFundamentalMatrix1, fundamentalMatrix2);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        assertFalse(comparator.isReady()); //fundamental matrices are not defined
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with two defined fundamental matrices.
     */
    @Test
    void constructor_whenBothMatricesDefined_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(fundamentalMatrix1, fundamentalMatrix2);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        assertTrue(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with a listener.
     */
    @Test
    void constructor_whenListener_setsExpectedValues() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(listener);

        // check default values
        assertNull(comparator.getGroundTruthFundamentalMatrix());
        assertNull(comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with two undefined fundamental matrices and a listener.
     */
    @Test
    void constructor_whenEmptyMatricesAndListener_setsExpectedValues() {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(
                emptyFundamentalMatrix1, emptyFundamentalMatrix2,
                listener);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with only the ground truth fundamental matrix defined and a listener.
     */
    @Test
    void constructor_whenOnlyGroundTruthDefinedAndListener_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix2 = new FundamentalMatrix();
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(
                fundamentalMatrix1, emptyFundamentalMatrix2,
                listener);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(emptyFundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with only the other fundamental matrix defined and a listener.
     */
    @Test
    void constructor_whenOnlyOtherDefinedAndListener_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var emptyFundamentalMatrix1 = new FundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(
                emptyFundamentalMatrix1, fundamentalMatrix2,
                listener);

        // check default values
        assertSame(emptyFundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        // fundamental matrices are not defined
        assertFalse(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the state of a comparator created with two defined fundamental matrices and a listener.
     */
    @Test
    void constructor_whenBothMatricesDefinedAndListener_setsExpectedValues()
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var fundamentalMatrix1 = createRandomFundamentalMatrix();
        final var fundamentalMatrix2 = createRandomFundamentalMatrix();

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(fundamentalMatrix1, fundamentalMatrix2,
                listener);

        // check default values
        assertSame(fundamentalMatrix1, comparator.getGroundTruthFundamentalMatrix());
        assertSame(fundamentalMatrix2, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
        assertFalse(comparator.isLocked());
        assertTrue(comparator.isReady());
        assertEquals(FundamentalMatrixComparatorType.EPIPOLAR_DISTANCE_COMPARATOR, comparator.getType());
        assertDefaultParameters(comparator);
    }

    /**
     * Checks the default limits of the X coordinate.
     */
    @Test
    void getMinMaxX_whenDefault_returnsDefaultValues() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_X, comparator.getMinX(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_X, comparator.getMaxX(), 0.0);
    }

    /**
     * Checks that the limits of the X coordinate can be set.
     */
    @Test
    void setMinMaxX_whenValid_updatesValues() throws LockedException {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        comparator.setMinMaxX(MIN_COORDINATE, MAX_COORDINATE);

        assertEquals(MIN_COORDINATE, comparator.getMinX(), 0.0);
        assertEquals(MAX_COORDINATE, comparator.getMaxX(), 0.0);
    }

    /**
     * Checks that an empty range of the X coordinate is rejected.
     */
    @Test
    void setMinMaxX_whenMinimumEqualsMaximum_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () -> comparator.setMinMaxX(MIN_COORDINATE, MIN_COORDINATE));
    }

    /**
     * Checks the default limits of the Y coordinate.
     */
    @Test
    void getMinMaxY_whenDefault_returnsDefaultValues() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_Y, comparator.getMinY(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_Y, comparator.getMaxY(), 0.0);
    }

    /**
     * Checks that the limits of the Y coordinate can be set.
     */
    @Test
    void setMinMaxY_whenValid_updatesValues() throws LockedException {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        comparator.setMinMaxY(MIN_COORDINATE, MAX_COORDINATE);

        assertEquals(MIN_COORDINATE, comparator.getMinY(), 0.0);
        assertEquals(MAX_COORDINATE, comparator.getMaxY(), 0.0);
    }

    /**
     * Checks that an empty range of the Y coordinate is rejected.
     */
    @Test
    void setMinMaxY_whenMinimumEqualsMaximum_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () -> comparator.setMinMaxY(MIN_COORDINATE, MIN_COORDINATE));
    }

    /**
     * Checks the default number of samples.
     */
    @Test
    void getNSamples_whenDefault_returnsDefaultValue() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_N_SAMPLES, comparator.getNSamples());
    }

    /**
     * Checks that the number of samples can be set.
     */
    @Test
    void setNSamples_whenValid_updatesValue() throws LockedException {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        comparator.setNSamples(1);

        assertEquals(1, comparator.getNSamples());
    }

    /**
     * Checks that a non positive number of samples is rejected.
     */
    @Test
    void setNSamples_whenNotPositive_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () -> comparator.setNSamples(0));
    }

    /**
     * Checks the default horizontal disparity factors.
     */
    @Test
    void getMinMaxHorizontalDisparityFactor_whenDefault_returnsDefaultValues() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_DISPARITY_FACTOR,
                comparator.getMinHorizontalDisparityFactor(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_DISPARITY_FACTOR,
                comparator.getMaxHorizontalDisparityFactor(), 0.0);
    }

    /**
     * Checks that the horizontal disparity factors can be set.
     */
    @Test
    void setMinMaxHorizontalDisparityFactor_whenValid_updatesValues() throws LockedException {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        comparator.setMinMaxHorizontalDisparityFactor(MIN_FACTOR, MAX_FACTOR);

        assertEquals(MIN_FACTOR, comparator.getMinHorizontalDisparityFactor(), 0.0);
        assertEquals(MAX_FACTOR, comparator.getMaxHorizontalDisparityFactor(), 0.0);
    }

    /**
     * Checks that reversed horizontal disparity factors is rejected.
     */
    @Test
    void setMinMaxHorizontalDisparityFactor_whenMinimumGreaterThanMaximum_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () ->
                comparator.setMinMaxHorizontalDisparityFactor(MAX_FACTOR, MIN_FACTOR));
    }

    /**
     * Checks the default vertical disparity factors.
     */
    @Test
    void getMinMaxVerticalDisparityFactor_whenDefault_returnsDefaultValues() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_DISPARITY_FACTOR,
                comparator.getMinVerticalDisparityFactor(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_DISPARITY_FACTOR,
                comparator.getMaxVerticalDisparityFactor(), 0.0);
    }

    /**
     * Checks that the vertical disparity factors can be set.
     */
    @Test
    void setMinMaxVerticalDisparityFactor_whenValid_updatesValues() throws LockedException {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        comparator.setMinMaxVerticalDisparityFactor(MIN_FACTOR, MAX_FACTOR);

        assertEquals(MIN_FACTOR, comparator.getMinVerticalDisparityFactor(), 0.0);
        assertEquals(MAX_FACTOR, comparator.getMaxVerticalDisparityFactor(), 0.0);
    }

    /**
     * Checks that reversed vertical disparity factors is rejected.
     */
    @Test
    void setMinMaxVerticalDisparityFactor_whenMinimumGreaterThanMaximum_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () ->
                comparator.setMinMaxVerticalDisparityFactor(MAX_FACTOR, MIN_FACTOR));
    }

    /**
     * Checks the default maximum iterations factor.
     */
    @Test
    void getMaxIterationsFactor_whenDefault_returnsDefaultValue() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_ITERATIONS_FACTOR,
                comparator.getMaxIterationsFactor(), 0.0);
    }

    /**
     * Checks that the maximum iterations factor can be set.
     */
    @Test
    void setMaxIterationsFactor_whenValid_updatesValue() throws LockedException {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        comparator.setMaxIterationsFactor(1.0);

        assertEquals(1.0, comparator.getMaxIterationsFactor(), 0.0);
    }

    /**
     * Checks that a maximum iterations factor lower than one is rejected.
     */
    @Test
    void setMaxIterationsFactor_whenLowerThanOne_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () ->
                comparator.setMaxIterationsFactor(TOO_SMALL_ITERATIONS_FACTOR));
    }

    /**
     * Checks the default progress delta.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_PROGRESS_DELTA, comparator.getProgressDelta(),
                0.0);
    }

    /**
     * Checks that the progress delta can be set.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        comparator.setProgressDelta(PROGRESS_DELTA);

        assertEquals(PROGRESS_DELTA, comparator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that a negative progress delta is rejected.
     */
    @Test
    void setProgressDelta_whenNegative_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () -> comparator.setProgressDelta(-1.0f));
    }

    /**
     * Checks that a progress delta greater than one is rejected.
     */
    @Test
    void setProgressDelta_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var comparator = new EpipolarDistanceFundamentalMatrixComparator();

        assertThrows(IllegalArgumentException.class, () -> comparator.setProgressDelta(TOO_LARGE_PROGRESS_DELTA));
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
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onCompareProgressChange(any(), anyFloat());

        final var comparator = new EpipolarDistanceFundamentalMatrixComparator(fundamentalMatrix1, fundamentalMatrix2,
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
        verify(listener, atLeastOnce()).onCompareProgressChange(eq(comparator), anyFloat());
    }

    /**
     * Checks that all the parameters of a comparator have their default values.
     *
     * @param comparator comparator to be checked.
     */
    private static void assertDefaultParameters(final EpipolarDistanceFundamentalMatrixComparator comparator) {
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_X, comparator.getMinX(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_X, comparator.getMaxX(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_Y, comparator.getMinY(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_Y, comparator.getMaxY(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_N_SAMPLES, comparator.getNSamples(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_DISPARITY_FACTOR,
                comparator.getMinHorizontalDisparityFactor(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_DISPARITY_FACTOR,
                comparator.getMaxHorizontalDisparityFactor(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MIN_DISPARITY_FACTOR,
                comparator.getMinVerticalDisparityFactor(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_DISPARITY_FACTOR,
                comparator.getMaxVerticalDisparityFactor(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_MAX_ITERATIONS_FACTOR,
                comparator.getMaxIterationsFactor(), 0.0);
        assertEquals(EpipolarDistanceFundamentalMatrixComparator.DEFAULT_PROGRESS_DELTA, comparator.getProgressDelta(),
                0.0);
    }

    /**
     * Checks that a comparator is locked and cannot be modified nor started again.
     *
     * @param comparator comparator to be checked.
     */
    private static void assertLocked(final EpipolarDistanceFundamentalMatrixComparator comparator) {
        assertTrue(comparator.isLocked());
        assertThrows(LockedException.class, () -> comparator.setGroundTruthFundamentalMatrix(null));
        assertThrows(LockedException.class, () -> comparator.setOtherFundamentalMatrix(null));
        assertThrows(LockedException.class, () -> comparator.setListener(null));
        assertThrows(LockedException.class, comparator::compare);
        assertThrows(LockedException.class, () -> comparator.setMinMaxX(0.0, LOCKED_MAX_COORDINATE));
        assertThrows(LockedException.class, () -> comparator.setMinMaxY(0.0, LOCKED_MAX_COORDINATE));
        assertThrows(LockedException.class, () -> comparator.setNSamples(1));
        assertThrows(LockedException.class, () ->
                comparator.setMinMaxHorizontalDisparityFactor(MIN_FACTOR, MAX_FACTOR));
        assertThrows(LockedException.class, () -> comparator.setMinMaxVerticalDisparityFactor(MIN_FACTOR, MAX_FACTOR));
        assertThrows(LockedException.class, () -> comparator.setMaxIterationsFactor(LOCKED_ITERATIONS_FACTOR));
        assertThrows(LockedException.class, () -> comparator.setProgressDelta(PROGRESS_DELTA));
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
