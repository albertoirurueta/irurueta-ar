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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.geometry.Point2D;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;

    /**
     * Unit tests for the factory methods of {@link FundamentalMatrixEstimator}.
     */
class FundamentalMatrixEstimatorTest {

    /**
     * Number of points provided to the factory methods.
     */
    private static final int NUM_POINTS = 8;

    /**
     * Checks the estimator created for the seven points method.
     */
    @Test
    void create_whenSevenPointsMethod_returnsSevenPointsEstimator() {
        final var estimator = FundamentalMatrixEstimator.create(
                FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM);

        assertInstanceOf(SevenPointsFundamentalMatrixEstimator.class, estimator);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM, estimator.getMethod());
    }

    /**
     * Checks the estimator created for the eight points method.
     */
    @Test
    void create_whenEightPointsMethod_returnsEightPointsEstimator() {
        final var estimator = FundamentalMatrixEstimator.create(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        assertInstanceOf(EightPointsFundamentalMatrixEstimator.class, estimator);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM, estimator.getMethod());
    }

    /**
     * Checks the estimator created for the affine method.
     */
    @Test
    void create_whenAffineMethod_returnsAffineEstimator() {
        final var estimator = FundamentalMatrixEstimator.create(FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM);

        assertInstanceOf(AffineFundamentalMatrixEstimator.class, estimator);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM, estimator.getMethod());
    }

    /**
     * Checks the estimator created for points and the seven points method.
     */
    @Test
    void create_whenPointsAndSevenPointsMethod_returnsSevenPointsEstimator() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = FundamentalMatrixEstimator.create(leftPoints, rightPoints,
                FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM);

        assertInstanceOf(SevenPointsFundamentalMatrixEstimator.class, estimator);
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM, estimator.getMethod());
    }

    /**
     * Checks the estimator created for points and the eight points method.
     */
    @Test
    void create_whenPointsAndEightPointsMethod_returnsEightPointsEstimator() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = FundamentalMatrixEstimator.create(leftPoints, rightPoints,
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        assertInstanceOf(EightPointsFundamentalMatrixEstimator.class, estimator);
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM, estimator.getMethod());
    }

    /**
     * Checks the estimator created for points and the affine method.
     */
    @Test
    void create_whenPointsAndAffineMethod_returnsAffineEstimator() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = FundamentalMatrixEstimator.create(leftPoints, rightPoints,
                FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM);

        assertInstanceOf(AffineFundamentalMatrixEstimator.class, estimator);
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM, estimator.getMethod());
    }

    /**
     * Checks the estimator created by default.
     */
    @Test
    void create_whenNoArguments_returnsSevenPointsEstimator() {
        final var estimator = FundamentalMatrixEstimator.create();

        assertInstanceOf(SevenPointsFundamentalMatrixEstimator.class, estimator);
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertFalse(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM, estimator.getMethod());
    }

    /**
     * Checks the estimator created by default for points.
     */
    @Test
    void create_whenPointsWithoutMethod_returnsSevenPointsEstimator() {
        final var leftPoints = createPoints();
        final var rightPoints = createPoints();

        final var estimator = FundamentalMatrixEstimator.create(leftPoints, rightPoints);

        assertInstanceOf(SevenPointsFundamentalMatrixEstimator.class, estimator);
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM, estimator.getMethod());
    }

    /**
     * Creates a list of default points.
     * 
     * @return a new list of points.
     */
    private static ArrayList<Point2D> createPoints() {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_POINTS; i++) {
            points.add(Point2D.create());
        }
        return points;
    }
}
