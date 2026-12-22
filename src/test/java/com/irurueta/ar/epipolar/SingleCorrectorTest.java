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

import com.irurueta.geometry.Point2D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Tests for the factory methods of {@link SingleCorrector}. */
class SingleCorrectorTest {

    /**
     * Checks the corrector created with gold standard type.
     */
    @Test
    void create_whenGoldStandardType_returnsGoldStandardCorrector() {
        final var corrector = SingleCorrector.create(CorrectorType.GOLD_STANDARD);

        // check correctness
        assertNull(corrector.getLeftPoint());
        assertNull(corrector.getRightPoint());
        assertNull(corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with Sampson type.
     */
    @Test
    void create_whenSampsonType_returnsSampsonCorrector() {
        final var corrector = SingleCorrector.create(CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertNull(corrector.getLeftPoint());
        assertNull(corrector.getRightPoint());
        assertNull(corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with fundamental matrix and gold standard type.
     */
    @Test
    void create_whenFundamentalMatrixAndGoldStandardType_returnsGoldStandardCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = SingleCorrector.create(fundamentalMatrix, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertNull(corrector.getLeftPoint());
        assertNull(corrector.getRightPoint());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with fundamental matrix and Sampson type.
     */
    @Test
    void create_whenFundamentalMatrixAndSampsonType_returnsSampsonCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = SingleCorrector.create(fundamentalMatrix, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertNull(corrector.getLeftPoint());
        assertNull(corrector.getRightPoint());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points and gold standard type.
     */
    @Test
    void create_whenPointsAndGoldStandardType_returnsGoldStandardCorrector() {
        final var leftPoint = Point2D.create();
        final var rightPoint = Point2D.create();

        final var corrector = SingleCorrector.create(leftPoint, rightPoint, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertSame(leftPoint, corrector.getLeftPoint());
        assertSame(rightPoint, corrector.getRightPoint());
        assertNull(corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points and Sampson type.
     */
    @Test
    void create_whenPointsAndSampsonType_returnsSampsonCorrector() {
        final var leftPoint = Point2D.create();
        final var rightPoint = Point2D.create();

        final var corrector = SingleCorrector.create(leftPoint, rightPoint, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertSame(leftPoint, corrector.getLeftPoint());
        assertSame(rightPoint, corrector.getRightPoint());
        assertNull(corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points fundamental matrix and gold standard type.
     */
    @Test
    void create_whenPointsFundamentalMatrixAndGoldStandardType_returnsGoldStandardCorrector() {
        final var leftPoint = Point2D.create();
        final var rightPoint = Point2D.create();
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = SingleCorrector.create(leftPoint, rightPoint, fundamentalMatrix,
                CorrectorType.GOLD_STANDARD);

        // check correctness
        assertSame(leftPoint, corrector.getLeftPoint());
        assertSame(rightPoint, corrector.getRightPoint());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        // fundamental matrix is not defined
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points fundamental matrix and Sampson type.
     */
    @Test
    void create_whenPointsFundamentalMatrixAndSampsonType_returnsSampsonCorrector() {
        final var leftPoint = Point2D.create();
        final var rightPoint = Point2D.create();
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = SingleCorrector.create(leftPoint, rightPoint, fundamentalMatrix,
                CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertSame(leftPoint, corrector.getLeftPoint());
        assertSame(rightPoint, corrector.getRightPoint());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        // fundamental matrix is not defined
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonSingleCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with no arguments.
     */
    @Test
    void create_whenNoArguments_returnsDefaultCorrector() {
        final var corrector = SingleCorrector.create();

        // check corrector
        assertNull(corrector.getLeftPoint());
        assertNull(corrector.getRightPoint());
        assertNull(corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(SingleCorrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with fundamental matrix.
     */
    @Test
    void create_whenFundamentalMatrix_returnsDefaultCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = SingleCorrector.create(fundamentalMatrix);

        // check correctness
        assertNull(corrector.getLeftPoint());
        assertNull(corrector.getRightPoint());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(SingleCorrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with points.
     */
    @Test
    void create_whenPoints_returnsDefaultCorrector() {
        final var leftPoint = Point2D.create();
        final var rightPoint = Point2D.create();

        final var corrector = SingleCorrector.create(leftPoint, rightPoint);

        // check correctness
        assertSame(leftPoint, corrector.getLeftPoint());
        assertSame(rightPoint, corrector.getRightPoint());
        assertNull(corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(SingleCorrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with points and fundamental matrix.
     */
    @Test
    void create_whenPointsAndFundamentalMatrix_returnsDefaultCorrector() {
        final var leftPoint = Point2D.create();
        final var rightPoint = Point2D.create();
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = SingleCorrector.create(leftPoint, rightPoint, fundamentalMatrix);

        // check correctness
        assertSame(leftPoint, corrector.getLeftPoint());
        assertSame(rightPoint, corrector.getRightPoint());
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertFalse(corrector.isReady());
        assertNull(corrector.getLeftCorrectedPoint());
        assertNull(corrector.getRightCorrectedPoint());
        assertEquals(SingleCorrector.DEFAULT_TYPE, corrector.getType());
    }
}
