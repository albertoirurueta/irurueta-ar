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

import com.irurueta.ar.epipolar.FundamentalMatrix;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests the factory methods of {@link InitialCamerasEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class InitialCamerasEstimatorTest {

    /**
     * Listener given to the created estimators.
     */
    @Mock
    private InitialCamerasEstimatorListener listener;

    /**
     * Creating with a method, for the ESSENTIAL_MATRIX method, returns the matching estimator.
     */
    @Test
    void create_whenEssentialMatrixMethodGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertInstanceOf(EssentialMatrixInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a method, for the DUAL_IMAGE_OF_ABSOLUTE_CONIC method, returns the matching estimator.
     */
    @Test
    void create_whenDualImageOfAbsoluteConicMethodGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

        assertEquals(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC, estimator.getMethod());
        assertInstanceOf(DualImageOfAbsoluteConicInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a method, for the DUAL_ABSOLUTE_QUADRIC method, returns the matching estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricMethodGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a method, for the DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX method, returns the matching
     * estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricAndEssentialMatrixMethodGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix and a method, for the ESSENTIAL_MATRIX method, returns the matching estimator.
     */
    @Test
    void create_whenEssentialMatrixMethodAndFundamentalMatrixGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix,
                InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertInstanceOf(EssentialMatrixInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix and a method, for the DUAL_IMAGE_OF_ABSOLUTE_CONIC method, returns the
     * matching estimator.
     */
    @Test
    void create_whenDualImageOfAbsoluteConicMethodAndFundamentalMatrixGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix,
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC, estimator.getMethod());
        assertInstanceOf(DualImageOfAbsoluteConicInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix and a method, for the DUAL_ABSOLUTE_QUADRIC method, returns the
     * matching estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricMethodAndFundamentalMatrixGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix,
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix and a method, for the DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX
     * method, returns the matching estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricAndEssentialMatrixMethodAndFundamentalMatrixGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix,
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a listener and a method, for the ESSENTIAL_MATRIX method, returns the matching estimator.
     */
    @Test
    void create_whenEssentialMatrixMethodAndListenerGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(listener, InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertInstanceOf(EssentialMatrixInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a listener and a method, for the DUAL_IMAGE_OF_ABSOLUTE_CONIC method, returns the matching
     * estimator.
     */
    @Test
    void create_whenDualImageOfAbsoluteConicMethodAndListenerGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(listener,
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC, estimator.getMethod());
        assertInstanceOf(DualImageOfAbsoluteConicInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a listener and a method, for the DUAL_ABSOLUTE_QUADRIC method, returns the matching estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricMethodAndListenerGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(listener,
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a listener and a method, for the DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX method, returns
     * the matching estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricAndEssentialMatrixMethodAndListenerGiven_returnsExpectedEstimator() {
        final var estimator = InitialCamerasEstimator.create(listener,
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix, a listener and a method, for the ESSENTIAL_MATRIX method, returns the
     * matching estimator.
     */
    @Test
    void create_whenEssentialMatrixMethodAndAllArgumentsGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix, listener,
                InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX, estimator.getMethod());
        assertInstanceOf(EssentialMatrixInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix, a listener and a method, for the DUAL_IMAGE_OF_ABSOLUTE_CONIC method,
     * returns the matching estimator.
     */
    @Test
    void create_whenDualImageOfAbsoluteConicMethodAndAllArgumentsGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix, listener,
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC, estimator.getMethod());
        assertInstanceOf(DualImageOfAbsoluteConicInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix, a listener and a method, for the DUAL_ABSOLUTE_QUADRIC method, returns
     * the matching estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricMethodAndAllArgumentsGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix, listener,
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix, a listener and a method, for the
     * DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX method, returns the matching estimator.
     */
    @Test
    void create_whenDualAbsoluteQuadricAndEssentialMatrixMethodAndAllArgumentsGiven_returnsExpectedEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix, listener,
                InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating without arguments returns the estimator of the default method.
     */
    @Test
    void create_whenNoArguments_returnsDefaultEstimator() {
        final var estimator = InitialCamerasEstimator.create();

        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix returns the estimator of the default method.
     */
    @Test
    void create_whenFundamentalMatrixIsGiven_returnsDefaultEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a listener returns the estimator of the default method.
     */
    @Test
    void create_whenListenerIsGiven_returnsDefaultEstimator() {
        final var estimator = InitialCamerasEstimator.create(listener);

        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }

    /**
     * Creating with a fundamental matrix and a listener returns the estimator of the default method.
     */
    @Test
    void create_whenFundamentalMatrixAndListenerAreGiven_returnsDefaultEstimator() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var estimator = InitialCamerasEstimator.create(fundamentalMatrix, listener);

        assertSame(fundamentalMatrix, estimator.getFundamentalMatrix());
        assertSame(listener, estimator.getListener());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, estimator.getMethod());
        assertInstanceOf(DualAbsoluteQuadricInitialCamerasEstimator.class, estimator);
    }
}
