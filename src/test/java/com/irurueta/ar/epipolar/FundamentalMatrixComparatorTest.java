/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.estimators.LockedException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests for the concrete behaviour of {@link FundamentalMatrixComparator}.
 */
@ExtendWith(MockitoExtension.class)
class FundamentalMatrixComparatorTest {

    /**
     * Listener set into the comparators under test.
     */
    @Mock
    private FundamentalMatrixComparatorListener listener;

    /**
     * Checks the state of a comparator created with no arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var comparator = createComparator();

        assertNull(comparator.getGroundTruthFundamentalMatrix());
        assertNull(comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
        assertFalse(comparator.isLocked());
        assertFalse(comparator.isReady());
    }

    /**
     * Checks the values set by the constructor receiving both matrices.
     */
    @Test
    void constructor_whenMatrices_setsProvidedValues() {
        final var groundTruth = new FundamentalMatrix();
        final var other = new FundamentalMatrix();

        final var comparator = createComparator(groundTruth, other);

        assertSame(groundTruth, comparator.getGroundTruthFundamentalMatrix());
        assertSame(other, comparator.getOtherFundamentalMatrix());
        assertNull(comparator.getListener());
    }

    /**
     * Checks the values set by the constructor receiving a listener.
     */
    @Test
    void constructor_whenListener_setsProvidedValues() {
        final var comparator = createComparator(listener);

        assertNull(comparator.getGroundTruthFundamentalMatrix());
        assertNull(comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
    }

    /**
     * Checks the values set by the constructor receiving both matrices and a listener.
     */
    @Test
    void constructor_whenMatricesAndListener_setsProvidedValues() {
        final var groundTruth = new FundamentalMatrix();
        final var other = new FundamentalMatrix();

        final var comparator = createComparator(groundTruth, other, listener);

        assertSame(groundTruth, comparator.getGroundTruthFundamentalMatrix());
        assertSame(other, comparator.getOtherFundamentalMatrix());
        assertSame(listener, comparator.getListener());
    }

    /**
     * Checks that the ground truth matrix can be set.
     */
    @Test
    void setGroundTruthFundamentalMatrix_whenValid_updatesValue() throws LockedException {
        final var comparator = createComparator();
        final var groundTruth = new FundamentalMatrix();

        comparator.setGroundTruthFundamentalMatrix(groundTruth);

        assertSame(groundTruth, comparator.getGroundTruthFundamentalMatrix());
    }

    /**
     * Checks that the ground truth matrix cannot be set while locked.
     */
    @Test
    void setGroundTruthFundamentalMatrix_whenLocked_throwsLockedException() {
        final var comparator = createComparator();
        comparator.locked = true;
        final var groundTruth = new FundamentalMatrix();

        assertThrows(LockedException.class, () -> comparator.setGroundTruthFundamentalMatrix(groundTruth));
        assertNull(comparator.getGroundTruthFundamentalMatrix());
    }

    /**
     * Checks that the other matrix can be set.
     */
    @Test
    void setOtherFundamentalMatrix_whenValid_updatesValue() throws LockedException {
        final var comparator = createComparator();
        final var other = new FundamentalMatrix();

        comparator.setOtherFundamentalMatrix(other);

        assertSame(other, comparator.getOtherFundamentalMatrix());
    }

    /**
     * Checks that the other matrix cannot be set while locked.
     */
    @Test
    void setOtherFundamentalMatrix_whenLocked_throwsLockedException() {
        final var comparator = createComparator();
        comparator.locked = true;
        final var other = new FundamentalMatrix();

        assertThrows(LockedException.class, () -> comparator.setOtherFundamentalMatrix(other));
        assertNull(comparator.getOtherFundamentalMatrix());
    }

    /**
     * Checks that the listener can be set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var comparator = createComparator();

        comparator.setListener(listener);

        assertSame(listener, comparator.getListener());
    }

    /**
     * Checks that the listener cannot be set while locked.
     */
    @Test
    void setListener_whenLocked_throwsLockedException() {
        final var comparator = createComparator();
        comparator.locked = true;

        assertThrows(LockedException.class, () -> comparator.setListener(listener));
        assertNull(comparator.getListener());
    }

    /**
     * Checks that the locked state is reported.
     */
    @Test
    void isLocked_whenLocked_returnsTrue() {
        final var comparator = createComparator();
        comparator.locked = true;

        assertTrue(comparator.isLocked());
    }

    /**
     * Checks readiness when both matrices are defined.
     */
    @Test
    void isReady_whenBothMatricesDefined_returnsTrue()
            throws InvalidFundamentalMatrixException {
        final var comparator = createComparator(createDefinedMatrix(), createDefinedMatrix());

        assertTrue(comparator.isReady());
    }

    /**
     * Checks readiness when the ground truth matrix is missing.
     */
    @Test
    void isReady_whenNoGroundTruth_returnsFalse()
            throws InvalidFundamentalMatrixException, LockedException {
        final var comparator = createComparator();
        comparator.setOtherFundamentalMatrix(createDefinedMatrix());

        assertFalse(comparator.isReady());
    }

    /**
     * Checks readiness when the ground truth matrix has no internal matrix.
     */
    @Test
    void isReady_whenUndefinedGroundTruth_returnsFalse()
            throws InvalidFundamentalMatrixException {
        final var comparator = createComparator(new FundamentalMatrix(), createDefinedMatrix());

        assertFalse(comparator.isReady());
    }

    /**
     * Checks readiness when the other matrix is missing.
     */
    @Test
    void isReady_whenNoOtherMatrix_returnsFalse()
            throws InvalidFundamentalMatrixException, LockedException {
        final var comparator = createComparator();
        comparator.setGroundTruthFundamentalMatrix(createDefinedMatrix());

        assertFalse(comparator.isReady());
    }

    /**
     * Checks readiness when the other matrix has no internal matrix.
     */
    @Test
    void isReady_whenUndefinedOtherMatrix_returnsFalse()
            throws InvalidFundamentalMatrixException {
        final var comparator = createComparator(createDefinedMatrix(), new FundamentalMatrix());

        assertFalse(comparator.isReady());
    }

    /**
     * Creates a partial mock of the abstract comparator running its real code.
     *
     * @param constructorArguments arguments of the constructor to be called.
     * @return a comparator.
     */
    private static FundamentalMatrixComparator createComparator(final Object... constructorArguments) {
        return mock(FundamentalMatrixComparator.class,
                withSettings().useConstructor(constructorArguments).defaultAnswer(CALLS_REAL_METHODS));
    }

    /**
     * Creates a fundamental matrix having its internal matrix defined.
     *
     * @return a fundamental matrix.
     * @throws InvalidFundamentalMatrixException if the matrix cannot be created.
     */
    private static FundamentalMatrix createDefinedMatrix() throws InvalidFundamentalMatrixException {
        final var fundamentalMatrix = new FundamentalMatrix();
        fundamentalMatrix.setFromHomography(new ProjectiveTransformation2D(),
                new HomogeneousPoint2D(1.0, 0.0, 0.0));
        return fundamentalMatrix;
    }
}
