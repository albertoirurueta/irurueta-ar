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
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for the factory methods of {@link Corrector}.
 */
@ExtendWith(MockitoExtension.class)
class CorrectorTest {

    /**
     * Listener given to the created correctors.
     */
    @Mock
    private CorrectorListener listener;

    /**
     * Checks the corrector created with the Sampson type.
     */
    @Test
    void create_whenSampsonType_createsSampsonCorrector() {
        final var corrector = Corrector.create(CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with the gold standard type.
     */
    @Test
    void create_whenGoldStandardType_createsGoldStandardCorrector() {
        final var corrector = Corrector.create(CorrectorType.GOLD_STANDARD);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with a fundamental matrix and the Sampson type.
     */
    @Test
    void create_whenFundamentalMatrixAndSampsonType_createsSampsonCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = Corrector.create(fundamentalMatrix, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with a fundamental matrix and the gold standard type.
     */
    @Test
    void create_whenFundamentalMatrixAndGoldStandardType_createsGoldStandardCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = Corrector.create(fundamentalMatrix, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertSame(corrector.getFundamentalMatrix(), fundamentalMatrix);
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points and the Sampson type.
     */
    @Test
    void create_whenPointsAndSampsonType_createsSampsonCorrector() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points and the gold standard type.
     */
    @Test
    void create_whenPointsAndGoldStandardType_createsGoldStandardCorrector() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points, a fundamental matrix and the Sampson type.
     */
    @Test
    void create_whenPointsAndFundamentalMatrixAndSampsonType_createsSampsonCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(
                leftPoints, rightPoints, fundamentalMatrix, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points, a fundamental matrix and the gold standard type.
     */
    @Test
    void create_whenPointsAndFundamentalMatrixAndGoldStandardType_createsGoldStandardCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, fundamentalMatrix, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with a listener and the Sampson type.
     */
    @Test
    void create_whenListenerAndSampsonType_createsSampsonCorrector() {
        final var corrector = Corrector.create(listener, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with a listener and the gold standard type.
     */
    @Test
    void create_whenListenerAndGoldStandardType_createsGoldStandardCorrector() {
        final var corrector = Corrector.create(listener, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with a fundamental matrix, a listener and the Sampson type.
     */
    @Test
    void create_whenFundamentalMatrixAndListenerAndSampsonType_createsSampsonCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = Corrector.create(fundamentalMatrix, listener, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with a fundamental matrix, a listener and the gold standard type.
     */
    @Test
    void create_whenFundamentalMatrixAndListenerAndGoldStandardType_createsGoldStandardCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = Corrector.create(fundamentalMatrix, listener, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points, a listener and the Sampson type.
     */
    @Test
    void create_whenPointsAndListenerAndSampsonType_createsSampsonCorrector() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, listener, CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points, a listener and the gold standard type.
     */
    @Test
    void create_whenPointsAndListenerAndGoldStandardType_createsGoldStandardCorrector() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, listener, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points, a fundamental matrix, a listener and the Sampson type.
     */
    @Test
    void create_whenPointsAndFundamentalMatrixAndListenerAndSampsonType_createsSampsonCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, fundamentalMatrix, listener,
                CorrectorType.SAMPSON_CORRECTOR);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.SAMPSON_CORRECTOR, corrector.getType());
        assertInstanceOf(SampsonCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with points, a fundamental matrix, a listener and the gold standard type.
     */
    @Test
    void create_whenPointsAndFundamentalMatrixAndListenerAndGoldStandardType_createsGoldStandardCorrector() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(
                leftPoints, rightPoints, fundamentalMatrix, listener, CorrectorType.GOLD_STANDARD);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(CorrectorType.GOLD_STANDARD, corrector.getType());
        assertInstanceOf(GoldStandardCorrector.class, corrector);
    }

    /**
     * Checks the corrector created with no arguments.
     */
    @Test
    void create_whenNoArguments_createsCorrectorOfDefaultType() {
        final var corrector = Corrector.create();

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with a fundamental matrix.
     */
    @Test
    void create_whenFundamentalMatrix_createsCorrectorOfDefaultType() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = Corrector.create(fundamentalMatrix);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with points.
     */
    @Test
    void create_whenPoints_createsCorrectorOfDefaultType() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with points and a fundamental matrix.
     */
    @Test
    void create_whenPointsAndFundamentalMatrix_createsCorrectorOfDefaultType() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, fundamentalMatrix);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertNull(corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with a listener.
     */
    @Test
    void create_whenListener_createsCorrectorOfDefaultType() {
        final var corrector = Corrector.create(listener);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with a fundamental matrix and a listener.
     */
    @Test
    void create_whenFundamentalMatrixAndListener_createsCorrectorOfDefaultType() {
        final var fundamentalMatrix = new FundamentalMatrix();

        final var corrector = Corrector.create(fundamentalMatrix, listener);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertNull(corrector.getLeftPoints());
        assertNull(corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with points and a listener.
     */
    @Test
    void create_whenPointsAndListener_createsCorrectorOfDefaultType() {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, listener);

        // check correctness
        assertNull(corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }

    /**
     * Checks the corrector created with points, a fundamental matrix and a listener.
     */
    @Test
    void create_whenPointsAndFundamentalMatrixAndListener_createsCorrectorOfDefaultType() {
        final var fundamentalMatrix = new FundamentalMatrix();
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();

        final var corrector = Corrector.create(leftPoints, rightPoints, fundamentalMatrix, listener);

        // check correctness
        assertSame(fundamentalMatrix, corrector.getFundamentalMatrix());
        assertSame(leftPoints, corrector.getLeftPoints());
        assertSame(rightPoints, corrector.getRightPoints());
        assertNull(corrector.getLeftCorrectedPoints());
        assertNull(corrector.getRightCorrectedPoints());
        assertFalse(corrector.isLocked());
        assertEquals(Corrector.DEFAULT_PROGRESS_DELTA, corrector.getProgressDelta(), 0.0);
        assertSame(listener, corrector.getListener());
        assertFalse(corrector.isReady());
        assertEquals(Corrector.DEFAULT_TYPE, corrector.getType());
    }
}
