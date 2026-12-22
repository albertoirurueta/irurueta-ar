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
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;

/** Unit tests of {@link SinglePoint3DTriangulator}. */
@ExtendWith(MockitoExtension.class)
class SinglePoint3DTriangulatorTest {

    /** Listener notified by the triangulators under test. */
    @Mock
    private SinglePoint3DTriangulatorListener listener;

    /**
     * Factory method with type WEIGHTED_INHOMOGENEOUS creates a {@link
     * WeightedInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenWeightedInhomogeneousType_returnsWeightedInhomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(
                Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with type WEIGHTED_HOMOGENEOUS creates a {@link WeightedHomogeneousSinglePoint3DTriangulator}. */
    @Test
    void create_whenWeightedHomogeneousType_returnsWeightedHomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(
                Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with type LMSE_INHOMOGENEOUS creates a {@link LMSEInhomogeneousSinglePoint3DTriangulator}. */
    @Test
    void create_whenLmseInhomogeneousType_returnsLMSEInhomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(
                Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with type LMSE_HOMOGENEOUS creates a {@link LMSEHomogeneousSinglePoint3DTriangulator}. */
    @Test
    void create_whenLmseHomogeneousType_returnsLMSEHomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(
                Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points and cameras, type WEIGHTED_INHOMOGENEOUS creates a {@link
     * WeightedInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsAndCamerasAndWeightedInhomogeneousType_returnsWeightedInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras,
                Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points and cameras, type WEIGHTED_HOMOGENEOUS creates a {@link
     * WeightedHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsAndCamerasAndWeightedHomogeneousType_returnsWeightedHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras,
                Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points and cameras, type LMSE_INHOMOGENEOUS creates a {@link
     * LMSEInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsAndCamerasAndLmseInhomogeneousType_returnsLMSEInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras,
                Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points and cameras, type LMSE_HOMOGENEOUS creates a {@link
     * LMSEHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsAndCamerasAndLmseHomogeneousType_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras,
                Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and weights, type WEIGHTED_INHOMOGENEOUS creates a {@link
     * WeightedInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndWeightsAndWeightedInhomogeneousType_returnsWeightedInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights,
                Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and weights, type WEIGHTED_HOMOGENEOUS creates a {@link
     * WeightedHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndWeightsAndWeightedHomogeneousType_returnsWeightedHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights,
                Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and weights, type LMSE_INHOMOGENEOUS creates a {@link
     * LMSEInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndWeightsAndLmseInhomogeneousType_returnsLMSEInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights,
                Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and weights, type LMSE_HOMOGENEOUS creates a {@link
     * LMSEHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndWeightsAndLmseHomogeneousType_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights,
                Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with a listener, type WEIGHTED_INHOMOGENEOUS creates a {@link
     * WeightedInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenListenerAndWeightedInhomogeneousType_returnsWeightedInhomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(listener,
                Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with a listener, type WEIGHTED_HOMOGENEOUS creates a {@link
     * WeightedHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenListenerAndWeightedHomogeneousType_returnsWeightedHomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(listener,
                Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with a listener, type LMSE_INHOMOGENEOUS creates a {@link
     * LMSEInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenListenerAndLmseInhomogeneousType_returnsLMSEInhomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(listener,
                Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with a listener, type LMSE_HOMOGENEOUS creates a {@link
     * LMSEHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenListenerAndLmseHomogeneousType_returnsLMSEHomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(listener,
                Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and a listener, type WEIGHTED_INHOMOGENEOUS creates a {@link
     * WeightedInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndListenerAndWeightedInhomogeneousType_returnsWeightedInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, listener,
                Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and a listener, type WEIGHTED_HOMOGENEOUS creates a {@link
     * WeightedHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndListenerAndWeightedHomogeneousType_returnsWeightedHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, listener,
                Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and a listener, type LMSE_INHOMOGENEOUS creates a {@link
     * LMSEInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndListenerAndLmseInhomogeneousType_returnsLMSEInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, listener,
                Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and a listener, type LMSE_HOMOGENEOUS creates a {@link
     * LMSEHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndListenerAndLmseHomogeneousType_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, listener,
                Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras, weights and a listener, type WEIGHTED_INHOMOGENEOUS creates a {@link
     * WeightedInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenAllArgumentsAndWeightedInhomogeneousType_returnsWeightedInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights, listener,
                Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras, weights and a listener, type WEIGHTED_HOMOGENEOUS creates a {@link
     * WeightedHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenAllArgumentsAndWeightedHomogeneousType_returnsWeightedHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights, listener,
                Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(WeightedHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras, weights and a listener, type LMSE_INHOMOGENEOUS creates a {@link
     * LMSEInhomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenAllArgumentsAndLmseInhomogeneousType_returnsLMSEInhomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights, listener,
                Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEInhomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras, weights and a listener, type LMSE_HOMOGENEOUS creates a {@link
     * LMSEHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenAllArgumentsAndLmseHomogeneousType_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights, listener,
                Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with no arguments creates a {@link LMSEHomogeneousSinglePoint3DTriangulator}. */
    @Test
    void create_whenNoArguments_returnsLMSEHomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create();

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with points and cameras creates a {@link LMSEHomogeneousSinglePoint3DTriangulator}. */
    @Test
    void create_whenPointsAndCamerasProvided_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with points, cameras and weights creates a {@link LMSEHomogeneousSinglePoint3DTriangulator}. */
    @Test
    void create_whenPointsCamerasAndWeightsProvided_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /** Factory method with a listener creates a {@link LMSEHomogeneousSinglePoint3DTriangulator}. */
    @Test
    void create_whenListenerProvided_returnsLMSEHomogeneousTriangulator() {
        final var triangulator = SinglePoint3DTriangulator.create(listener);

        // check correctness
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras and a listener creates a {@link LMSEHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasAndListenerProvided_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, listener);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
    }

    /**
     * Factory method with points, cameras, weights and a listener creates a {@link
     * LMSEHomogeneousSinglePoint3DTriangulator}.
     */
    @Test
    void create_whenPointsCamerasWeightsAndListenerProvided_returnsLMSEHomogeneousTriangulator() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = SinglePoint3DTriangulator.create(points, cameras, weights, listener);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
        assertEquals(Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertInstanceOf(LMSEHomogeneousSinglePoint3DTriangulator.class, triangulator);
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
