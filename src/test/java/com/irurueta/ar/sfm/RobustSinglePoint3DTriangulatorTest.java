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
package com.irurueta.ar.sfm;

import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;

/** Unit tests of {@link RobustSinglePoint3DTriangulator}. */
class RobustSinglePoint3DTriangulatorTest {

    /** Factory method with method RANSAC creates a {@link RANSACRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenRansacMethod_returnsRANSACTriangulator() {
        final var triangulator = RobustSinglePoint3DTriangulator.create(RobustEstimatorMethod.RANSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.RANSAC, triangulator.getMethod());
        assertInstanceOf(RANSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with method LMEDS creates a {@link LMedSRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenLMedSMethod_returnsLMedSTriangulator() {
        final var triangulator = RobustSinglePoint3DTriangulator.create(RobustEstimatorMethod.LMEDS);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.LMEDS, triangulator.getMethod());
        assertInstanceOf(LMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with method MSAC creates a {@link MSACRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenMsacMethod_returnsMSACTriangulator() {
        final var triangulator = RobustSinglePoint3DTriangulator.create(RobustEstimatorMethod.MSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.MSAC, triangulator.getMethod());
        assertInstanceOf(MSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with method PROSAC creates a {@link PROSACRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenProsacMethod_returnsPROSACTriangulator() {
        final var triangulator = RobustSinglePoint3DTriangulator.create(RobustEstimatorMethod.PROSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.PROSAC, triangulator.getMethod());
        assertInstanceOf(PROSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with method PROMEDS creates a {@link PROMedSRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenPROMedSMethod_returnsPROMedSTriangulator() {
        final var triangulator = RobustSinglePoint3DTriangulator.create(RobustEstimatorMethod.PROMEDS);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertInstanceOf(PROMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points and cameras, method RANSAC creates a {@link RANSACRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsAndCamerasAndRansacMethod_returnsRANSACTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, RobustEstimatorMethod.RANSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.RANSAC, triangulator.getMethod());
        assertInstanceOf(RANSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with points and cameras, method LMEDS creates a {@link LMedSRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenPointsAndCamerasAndLMedSMethod_returnsLMedSTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, RobustEstimatorMethod.LMEDS);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.LMEDS, triangulator.getMethod());
        assertInstanceOf(LMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with points and cameras, method MSAC creates a {@link MSACRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenPointsAndCamerasAndMsacMethod_returnsMSACTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, RobustEstimatorMethod.MSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.MSAC, triangulator.getMethod());
        assertInstanceOf(MSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points and cameras, method PROSAC creates a {@link PROSACRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsAndCamerasAndProsacMethod_returnsPROSACTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, RobustEstimatorMethod.PROSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.PROSAC, triangulator.getMethod());
        assertInstanceOf(PROSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points and cameras, method PROMEDS creates a {@link
     * PROMedSRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsAndCamerasAndPROMedSMethod_returnsPROMedSTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, RobustEstimatorMethod.PROMEDS);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertInstanceOf(PROMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and quality scores, method RANSAC creates a {@link
     * RANSACRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndQualityScoresAndRansacMethod_returnsRANSACTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, qualityScores,
                RobustEstimatorMethod.RANSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.RANSAC, triangulator.getMethod());
        assertInstanceOf(RANSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and quality scores, method LMEDS creates a {@link
     * LMedSRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndQualityScoresAndLMedSMethod_returnsLMedSTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, qualityScores,
                RobustEstimatorMethod.LMEDS);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.LMEDS, triangulator.getMethod());
        assertInstanceOf(LMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and quality scores, method MSAC creates a {@link
     * MSACRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndQualityScoresAndMsacMethod_returnsMSACTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, qualityScores,
                RobustEstimatorMethod.MSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.MSAC, triangulator.getMethod());
        assertInstanceOf(MSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and quality scores, method PROSAC creates a {@link
     * PROSACRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndQualityScoresAndProsacMethod_returnsPROSACTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, qualityScores,
                RobustEstimatorMethod.PROSAC);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertSame(qualityScores, triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.PROSAC, triangulator.getMethod());
        assertInstanceOf(PROSACRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and quality scores, method PROMEDS creates a {@link
     * PROMedSRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndQualityScoresAndPROMedSMethod_returnsPROMedSTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, qualityScores,
                RobustEstimatorMethod.PROMEDS);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertSame(qualityScores, triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertInstanceOf(PROMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with no arguments creates a {@link PROMedSRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenNoArguments_returnsPROMedSTriangulator() {
        final var triangulator = RobustSinglePoint3DTriangulator.create();

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_ROBUST_METHOD, triangulator.getMethod());
        assertInstanceOf(PROMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with points and cameras creates a {@link PROMedSRobustSinglePoint3DTriangulator}. */
    @Test
    void create_whenPointsAndCamerasProvided_returnsPROMedSTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_ROBUST_METHOD, triangulator.getMethod());
        assertInstanceOf(PROMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and quality scores creates a {@link
     * PROMedSRobustSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndQualityScoresProvided_returnsPROMedSTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = RobustSinglePoint3DTriangulator.create(points, cameras, qualityScores);

        // check correctness
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(), 0.0);
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertSame(qualityScores, triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
        assertEquals(RobustSinglePoint3DTriangulator.DEFAULT_ROBUST_METHOD, triangulator.getMethod());
        assertInstanceOf(PROMedSRobustSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Creates a list of two points.
     *
     * @return list of points.
     */
    private static ArrayList<Point2D> createPoints() {
        final var points = new ArrayList<Point2D>();
        points.add(Point2D.create());
        points.add(Point2D.create());
        return points;
    }

    /**
     * Creates a list of two cameras.
     *
     * @return list of cameras.
     */
    private static ArrayList<PinholeCamera> createCameras() {
        final var cameras = new ArrayList<PinholeCamera>();
        cameras.add(new PinholeCamera());
        cameras.add(new PinholeCamera());
        return cameras;
    }
}
