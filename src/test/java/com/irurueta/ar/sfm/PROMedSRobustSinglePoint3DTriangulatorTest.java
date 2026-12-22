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

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;
import org.mockito.stubbing.Answer;

import java.util.ArrayList;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/** Unit tests of {@link PROMedSRobustSinglePoint3DTriangulator}. */
@ExtendWith(MockitoExtension.class)
class PROMedSRobustSinglePoint3DTriangulatorTest {

    /** Minimum number of simulated views. */
    private static final int MIN_VIEWS = 100;

    /** Maximum number of simulated views. */
    private static final int MAX_VIEWS = 500;

    /** Minimum inhomogeneous coordinate of the simulated 3D point. */
    private static final double MIN_RANDOM_VALUE = 100.0;

    /** Maximum inhomogeneous coordinate of the simulated 3D point. */
    private static final double MAX_RANDOM_VALUE = 500.0;

    /** Tolerance of the triangulated point. */
    private static final double ABSOLUTE_ERROR = 5e-4;

    /** Minimum focal length of the simulated cameras. */
    private static final double MIN_FOCAL_LENGTH = 1.0;

    /** Maximum focal length of the simulated cameras. */
    private static final double MAX_FOCAL_LENGTH = 10.0;

    /** Minimum skewness of the simulated cameras. */
    private static final double MIN_SKEWNESS = -0.001;

    /** Maximum skewness of the simulated cameras. */
    private static final double MAX_SKEWNESS = 0.001;

    /** Minimum principal point coordinate of the simulated cameras. */
    private static final double MIN_PRINCIPAL_POINT = 0.0;

    /** Maximum principal point coordinate of the simulated cameras. */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /** Minimum Euler angle of the simulated cameras, in degrees. */
    private static final double MIN_ANGLE_DEGREES = -10.0;

    /** Maximum Euler angle of the simulated cameras, in degrees. */
    private static final double MAX_ANGLE_DEGREES = 10.0;

    /** Minimum separation between consecutive camera centers on each axis. */
    private static final double MIN_CAMERA_SEPARATION = 5.0;

    /** Maximum separation between consecutive camera centers on each axis. */
    private static final double MAX_CAMERA_SEPARATION = 10.0;

    /** Percentage of views whose projected point is an outlier. */
    private static final double PERCENTAGE_OUTLIERS = 20;

    /** Standard deviation of the error added to outliers. */
    private static final double STD_ERROR = 10.0;

    /** Threshold of the robust estimator. */
    private static final double THRESHOLD = 1e-8;

    /** Maximum number of repetitions of the triangulation. */
    private static final int TIMES = 10;

    /** Seeds of the robust estimator used to check reproducibility. */
    private static final long[] SEEDS = {1234L, 5L, 987654321L, 42L, 777L};

    /** Seed of the random generator of the simulated data. */
    private static final long SEED_DATA = 5678L;

    /** Threshold set on the triangulator. */
    private static final double NEW_THRESHOLD = 0.5;

    /** Progress delta set on the triangulator. */
    private static final float NEW_PROGRESS_DELTA = 0.5f;

    /** Confidence set on the triangulator. */
    private static final double NEW_CONFIDENCE = 0.5;

    /** Seed set on the triangulator. */
    private static final long SEED = 1234L;

    /** Upper bound of a random percentage. */
    private static final int PERCENTAGE_SCALE = 100;

    /** Listener notified by the triangulators under test. */
    @Mock
    private RobustSinglePoint3DTriangulatorListener listener;

    /** Constructor without arguments sets default values. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
    }

    /** Constructor with a listener stores the provided values. */
    @Test
    void constructor_whenListenerProvided_setsListener() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(listener);

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertSame(listener, triangulator.getListener());
        assertTrue(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
    }

    /** Constructor with points and cameras stores the provided values. */
    @Test
    void constructor_whenPointsAndCamerasProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(points, cameras);

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
    }

    /** Constructor with points, cameras and a listener stores the provided values. */
    @Test
    void constructor_whenPointsCamerasAndListenerProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(points, cameras, listener);

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertSame(listener, triangulator.getListener());
        assertTrue(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertNull(triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
    }

    /** Constructor with quality scores stores the provided values. */
    @Test
    void constructor_whenQualityScoresProvided_setsValues() {
        final var qualityScores = new double[2];

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(qualityScores);

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertSame(qualityScores, triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
    }

    /** Constructor with quality scores and a listener stores the provided values. */
    @Test
    void constructor_whenQualityScoresAndListenerProvided_setsValues() {
        final var qualityScores = new double[2];

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(qualityScores, listener);

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertSame(listener, triangulator.getListener());
        assertTrue(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertSame(qualityScores, triangulator.getQualityScores());
        assertFalse(triangulator.isReady());
    }

    /** Constructor with points, cameras and quality scores stores the provided values. */
    @Test
    void constructor_whenPointsCamerasAndQualityScoresProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(points, cameras, qualityScores);

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertSame(qualityScores, triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
    }

    /** Constructor with points, cameras, quality scores and a listener stores the provided values. */
    @Test
    void constructor_whenPointsCamerasQualityScoresAndListenerProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(points, cameras, qualityScores, listener);

        // check correctness
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.PROMEDS, triangulator.getMethod());
        assertSame(listener, triangulator.getListener());
        assertTrue(triangulator.isListenerAvailable());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
        assertFalse(triangulator.isLocked());
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS,
                triangulator.getMaxIterations());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertSame(qualityScores, triangulator.getQualityScores());
        assertTrue(triangulator.isReady());
    }

    /** Constructor with points and cameras rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithPointsAndCameras_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints, cameras));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(points, emptyCameras));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints, emptyCameras));
    }

    /** Constructor with points, cameras and a listener rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithPointsCamerasAndListener_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints, cameras, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(points, emptyCameras, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints, emptyCameras, listener));
    }

    /** Constructor with quality scores rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithQualityScores_throwsIllegalArgumentException() {
        final var shortScores = new double[1];

        assertThrows(IllegalArgumentException.class, () -> new PROMedSRobustSinglePoint3DTriangulator(shortScores));
    }

    /** Constructor with quality scores and a listener rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithQualityScoresAndListener_throwsIllegalArgumentException() {
        final var shortScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(shortScores, listener));
    }

    /** Constructor with points, cameras and quality scores rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithPointsCamerasAndQualityScores_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();
        final var qualityScores = new double[2];
        final var shortScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints, cameras, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(points, emptyCameras, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints, emptyCameras, qualityScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints, emptyCameras, shortScores));
        assertThrows(IllegalArgumentException.class,
                () -> new PROMedSRobustSinglePoint3DTriangulator(points, cameras, shortScores));
    }

    /** Constructor with points, cameras, quality scores and a listener rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithPointsCamerasQualityScoresAndListener_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();
        final var qualityScores = new double[2];
        final var shortScores = new double[1];

        assertThrows(IllegalArgumentException.class, () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints,
                cameras, qualityScores, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSRobustSinglePoint3DTriangulator(points,
                emptyCameras, qualityScores, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints,
                emptyCameras, qualityScores, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSRobustSinglePoint3DTriangulator(emptyPoints,
                emptyCameras, shortScores, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROMedSRobustSinglePoint3DTriangulator(points, cameras,
                shortScores, listener));
    }

    /** Checks the default stop threshold. */
    @Test
    void getStopThreshold_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_STOP_THRESHOLD, triangulator.getStopThreshold(),
                0.0);
    }

    /** A valid stop threshold is stored. */
    @Test
    void setStopThreshold_whenValid_updatesValue() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setStopThreshold(NEW_THRESHOLD);

        // check correctness
        assertEquals(NEW_THRESHOLD, triangulator.getStopThreshold(), 0.0);
    }

    /** An invalid stop threshold is rejected. */
    @Test
    void setStopThreshold_whenZero_throwsIllegalArgumentException() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setStopThreshold(0.0));
    }

    /** Checks the default listener. */
    @Test
    void getListener_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertNull(triangulator.getListener());
        assertFalse(triangulator.isListenerAvailable());
    }

    /** A valid listener is stored. */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setListener(listener);

        // check correctness
        assertSame(listener, triangulator.getListener());
        assertTrue(triangulator.isListenerAvailable());
    }

    /** Checks the default homogeneous solution flag. */
    @Test
    void isUseHomogeneousSolution_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
    }

    /** A valid homogeneous solution flag is stored. */
    @Test
    void setUseHomogeneousSolution_whenValid_updatesValue() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setUseHomogeneousSolution(
                !PROMedSRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION);

        // check correctness
        assertEquals(!PROSACRobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION,
                triangulator.isUseHomogeneousSolution());
    }

    /** Checks the default progress delta. */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_PROGRESS_DELTA, triangulator.getProgressDelta(),
                0.0);
    }

    /** A valid progress delta is stored. */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setProgressDelta(NEW_PROGRESS_DELTA);

        // check correctness
        assertEquals(NEW_PROGRESS_DELTA, triangulator.getProgressDelta(), 0.0);
    }

    /** A negative progress delta is rejected. */
    @Test
    void setProgressDelta_whenNegative_throwsIllegalArgumentException() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setProgressDelta(-1.0f));
    }

    /** A progress delta greater than one is rejected. */
    @Test
    void setProgressDelta_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setProgressDelta(2.0f));
    }

    /** Checks the default confidence. */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE, triangulator.getConfidence(),
                0.0);
    }

    /** A valid confidence is stored. */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setConfidence(NEW_CONFIDENCE);

        // check correctness
        assertEquals(NEW_CONFIDENCE, triangulator.getConfidence(), 0.0);
    }

    /** A negative confidence is rejected. */
    @Test
    void setConfidence_whenNegative_throwsIllegalArgumentException() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setConfidence(-1.0));
    }

    /** A confidence greater than one is rejected. */
    @Test
    void setConfidence_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setConfidence(2.0));
    }

    /** Checks the default maximum number of iterations. */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertEquals(PROMedSRobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS, triangulator.getMaxIterations());
    }

    /** A valid maximum number of iterations is stored. */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setMaxIterations(1);

        // check correctness
        assertEquals(1, triangulator.getMaxIterations());
    }

    /** An invalid maximum number of iterations is rejected. */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setMaxIterations(0));
    }

    /** Checks the default pair of points and cameras. */
    @Test
    void getPointsAndCameras_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isReady());
    }

    /** A valid pair of points and cameras is stored. */
    @Test
    void setPointsAndCameras_whenValid_updatesValue() throws LockedException {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setPointsAndCameras(points, cameras);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isReady());
    }

    /** Setting quality scores after points and cameras makes the triangulator ready. */
    @Test
    void setQualityScores_whenPointsAndCamerasSet_becomesReady() throws LockedException {
        final var points = createPoints();
        final var cameras = createCameras();
        final var qualityScores = new double[2];

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setPointsAndCameras(points, cameras);
        triangulator.setQualityScores(qualityScores);

        assertTrue(triangulator.isReady());
    }

    /** An invalid pair of points and cameras is rejected. */
    @Test
    void setPointsAndCameras_whenInvalid_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsAndCameras(emptyPoints, cameras));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsAndCameras(points, emptyCameras));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsAndCameras(emptyPoints, emptyCameras));
    }

    /** Checks the default quality scores array. */
    @Test
    void getQualityScores_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertNull(triangulator.getQualityScores());
    }

    /** A valid quality scores array is stored. */
    @Test
    void setQualityScores_whenValid_updatesValue() throws LockedException {
        final var qualityScores = new double[2];

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setQualityScores(qualityScores);

        // check correctness
        assertSame(qualityScores, triangulator.getQualityScores());
    }

    /** An invalid quality scores array is rejected. */
    @Test
    void setQualityScores_whenEmpty_throwsIllegalArgumentException() {
        final var emptyScores = new double[0];

        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setQualityScores(emptyScores));
    }

    /** Checks the default seed. */
    @Test
    void getSeed_whenDefault_returnsDefaultValue() {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        assertNull(triangulator.getSeed());
    }

    /** A provided seed is stored. */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setSeed(SEED);

        // check correctness
        assertEquals(SEED, triangulator.getSeed());
    }

    /** A null seed removes the previous one. */
    @Test
    void setSeed_whenNull_removesSeed() throws LockedException {
        final var triangulator = new PROMedSRobustSinglePoint3DTriangulator();

        triangulator.setSeed(SEED);
        triangulator.setSeed(null);

        // check correctness
        assertNull(triangulator.getSeed());
    }

    /** Two triangulations using the same seed return exactly the same result. */
    @Test
    void triangulate_whenSameSeed_returnsSameResult()
            throws LockedException, NotReadyException, RobustEstimatorException {
        stubLockedAssertions();

        // data is generated using a fixed random generator so that the only source of
        // non-determinism in the triangulator is the seed of its inner robust estimator
        final var random = new Random(SEED_DATA);
        final var randomizer = new UniformRandomizer(random);
        final var errorRandomizer = new GaussianRandomizer(random, 0.0, STD_ERROR);

        final var numViews = MAX_VIEWS;
        final var point3D = new InhomogeneousPoint3D(
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

        final var points2D = new ArrayList<Point2D>();
        final var cameras = new ArrayList<PinholeCamera>();
        final var qualityScores = new double[numViews];
        final var previousCameraCenter = new InhomogeneousPoint3D();
        for (var i = 0; i < numViews; i++) {
            final var intrinsic = new PinholeCameraIntrinsicParameters(
                    randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH),
                    randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH),
                    randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT),
                    randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT),
                    randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS));

            final var rotation = new MatrixRotation3D(
                    Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES)),
                    Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES)),
                    Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES)));

            final var cameraCenter = new InhomogeneousPoint3D(
                    previousCameraCenter.getInhomX() + randomizer.nextDouble(MIN_CAMERA_SEPARATION,
                            MAX_CAMERA_SEPARATION),
                    previousCameraCenter.getInhomY() + randomizer.nextDouble(MIN_CAMERA_SEPARATION,
                            MAX_CAMERA_SEPARATION),
                    previousCameraCenter.getInhomZ() + randomizer.nextDouble(MIN_CAMERA_SEPARATION,
                            MAX_CAMERA_SEPARATION));

            final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
            final var point2D = camera.project(point3D);

            if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
                // outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                point2D.setInhomogeneousCoordinates(point2D.getInhomX() + errorX, point2D.getInhomY() + errorY);
            }

            // quality scores are uninformative so that sampling remains random
            qualityScores[i] = randomizer.nextDouble(0.0, 1.0);

            cameras.add(camera);
            points2D.add(point2D);
        }

        // triangulate twice using the same seed, for several different seeds
        for (final var seed : SEEDS) {
            final var triangulator1 = new PROMedSRobustSinglePoint3DTriangulator(points2D, cameras, qualityScores,
                    listener);
            triangulator1.setStopThreshold(THRESHOLD);
            triangulator1.setSeed(seed);
            final var triangulated1 = triangulator1.triangulate();
            final var iterations1 = countIterations();
            clearInvocations(listener);

            final var triangulator2 = new PROMedSRobustSinglePoint3DTriangulator(points2D, cameras, qualityScores,
                    listener);
            triangulator2.setStopThreshold(THRESHOLD);
            triangulator2.setSeed(seed);
            final var triangulated2 = triangulator2.triangulate();
            final var iterations2 = countIterations();
            clearInvocations(listener);

            // results must be exactly equal
            assertEquals(seed, triangulator1.getSeed());
            assertEquals(seed, triangulator2.getSeed());
            assertTrue(iterations1 > 0);
            assertEquals(iterations1, iterations2);
            assertEquals(triangulated1.getInhomX(), triangulated2.getInhomX(), 0.0);
            assertEquals(triangulated1.getInhomY(), triangulated2.getInhomY(), 0.0);
            assertEquals(triangulated1.getInhomZ(), triangulated2.getInhomZ(), 0.0);
        }
    }

    /** The triangulated point matches the simulated one and the listener is notified. */
    @Test
    void triangulate_whenViewsContainOutliers_returnsExpectedPoint()
            throws LockedException, NotReadyException, RobustEstimatorException {
        stubLockedAssertions();

        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // obtain number of views
            final var numViews = randomizer.nextInt(MIN_VIEWS, MAX_VIEWS);

            // create a random 3D point
            final var point3D = new InhomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var points2D = new ArrayList<Point2D>();
            final var cameras = new ArrayList<PinholeCamera>();
            final var qualityScores = new double[numViews];
            final var previousCameraCenter = new InhomogeneousPoint3D();
            for (var i = 0; i < numViews; i++) {
                // create a random camera
                final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
                final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
                final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
                final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
                final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var cameraSeparationX = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);
                final var cameraSeparationY = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);
                final var cameraSeparationZ = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

                final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                        horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                final var cameraCenter = new InhomogeneousPoint3D(
                        previousCameraCenter.getInhomX() + cameraSeparationX,
                        previousCameraCenter.getInhomY() + cameraSeparationY,
                        previousCameraCenter.getInhomZ() + cameraSeparationZ);

                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);

                // project 3D point using camera
                final var point2D = camera.project(point3D);

                if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    final var inhomX = point2D.getInhomX();
                    final var inhomY = point2D.getInhomY();

                    point2D.setInhomogeneousCoordinates(inhomX + errorX, inhomY + errorY);

                    qualityScores[i] = 1.0 / (1.0 + error);
                } else {
                    // inlier
                    qualityScores[i] = 1.0;
                }

                cameras.add(camera);
                points2D.add(point2D);
            }

            // create triangulator
            final var triangulator = new PROMedSRobustSinglePoint3DTriangulator(points2D, cameras, qualityScores,
                    listener);
            triangulator.setStopThreshold(THRESHOLD);

            // check default values
            assertTrue(triangulator.isReady());
            assertFalse(triangulator.isLocked());
            verifyNoInteractions(listener);

            final var triangulated = triangulator.triangulate();

            // check correctness
            assertTrue(triangulator.isReady());
            assertFalse(triangulator.isLocked());
            verify(listener).onTriangulateStart(triangulator);
            verify(listener).onTriangulateEnd(triangulator);
            verify(listener, atLeastOnce()).onTriangulateNextIteration(eq(triangulator), anyInt());
            verify(listener, atLeast(0)).onTriangulateProgressChange(eq(triangulator), anyFloat());
            clearInvocations(listener);

            assertEquals(0.0, point3D.distanceTo(triangulated), ABSOLUTE_ERROR);
        }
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

    /** Makes every listener notification check that the triangulator is locked. */
    private void stubLockedAssertions() {
        final Answer<Void> answer = invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        };
        doAnswer(answer).when(listener).onTriangulateStart(any());
        doAnswer(answer).when(listener).onTriangulateEnd(any());
        doAnswer(answer).when(listener).onTriangulateNextIteration(any(), anyInt());
        // progress might not be notified, depending on the number of iterations
        lenient().doAnswer(answer).when(listener).onTriangulateProgressChange(any(), anyFloat());
    }

    /**
     * Counts the iterations notified to the listener since its invocations were last cleared.
     *
     * @return number of notified iterations.
     */
    private long countIterations() {
        return mockingDetails(listener).getInvocations().stream()
                .filter(invocation -> "onTriangulateNextIteration".equals(invocation.getMethod().getName()))
                .count();
    }

    /**
     * Checks that a running triangulator cannot be modified nor run again.
     *
     * @param triangulator triangulator notifying the listener.
     */
    private void assertLocked(final PROMedSRobustSinglePoint3DTriangulator triangulator) {
        assertThrows(LockedException.class, () -> triangulator.setStopThreshold(NEW_THRESHOLD));
        assertThrows(LockedException.class, () -> triangulator.setListener(listener));
        assertThrows(LockedException.class, () -> triangulator.setProgressDelta(NEW_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> triangulator.setConfidence(NEW_CONFIDENCE));
        assertThrows(LockedException.class, () -> triangulator.setMaxIterations(1));
        assertThrows(LockedException.class, () -> triangulator.setSeed(1L));
        assertThrows(LockedException.class, () -> triangulator.setPointsAndCameras(null, null));
        assertThrows(LockedException.class, triangulator::triangulate);
        assertTrue(triangulator.isLocked());
    }
}
