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
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;
import org.mockito.stubbing.Answer;

import java.util.ArrayList;
import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;

/** Unit tests of {@link WeightedHomogeneousSinglePoint3DTriangulator}. */
@ExtendWith(MockitoExtension.class)
class WeightedHomogeneousSinglePoint3DTriangulatorTest {

    /** Minimum number of simulated views. */
    private static final int MIN_VIEWS = 2;

    /** Maximum number of simulated views. */
    private static final int MAX_VIEWS = 20;

    /** Minimum inhomogeneous coordinate of the simulated 3D point. */
    private static final double MIN_RANDOM_VALUE = 100.0;

    /** Maximum inhomogeneous coordinate of the simulated 3D point. */
    private static final double MAX_RANDOM_VALUE = 500.0;

    /** Tolerance of the triangulated point. */
    private static final double ABSOLUTE_ERROR = 5e-6;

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

    /** Minimum weight of a view. */
    private static final double MIN_WEIGHT = 0.5;

    /** Maximum weight of a view. */
    private static final double MAX_WEIGHT = 1.0;

    /** Maximum number of repetitions of the triangulation. */
    private static final int TIMES = 10;

    /** Maximum number of correspondences set on the triangulator. */
    private static final int NEW_MAX_CORRESPONDENCES = 10;

    /** Listener notified by the triangulators under test. */
    @Mock
    private SinglePoint3DTriangulatorListener listener;

    /** Constructor without arguments sets default values. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        // check correctness
        assertNull(triangulator.getWeights());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_MAX_CORRESPONDENCES,
                triangulator.getMaxCorrespondences());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
    }

    /** Constructor with points and cameras stores the provided values. */
    @Test
    void constructor_whenPointsAndCamerasProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator(points, cameras);

        // check correctness
        assertNull(triangulator.getWeights());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_MAX_CORRESPONDENCES,
                triangulator.getMaxCorrespondences());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertNull(triangulator.getListener());
    }

    /** Constructor with points, cameras and weights stores the provided values. */
    @Test
    void constructor_whenPointsCamerasAndWeightsProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator(points, cameras, weights);

        // check correctness
        assertSame(weights, triangulator.getWeights());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_MAX_CORRESPONDENCES,
                triangulator.getMaxCorrespondences());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertNull(triangulator.getListener());
    }

    /** Constructor with a listener stores the provided values. */
    @Test
    void constructor_whenListenerProvided_setsListener() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator(listener);

        // check correctness
        assertNull(triangulator.getWeights());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_MAX_CORRESPONDENCES,
                triangulator.getMaxCorrespondences());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
    }

    /** Constructor with points, cameras and a listener stores the provided values. */
    @Test
    void constructor_whenPointsCamerasAndListenerProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator(points, cameras, listener);

        // check correctness
        assertNull(triangulator.getWeights());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_MAX_CORRESPONDENCES,
                triangulator.getMaxCorrespondences());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertFalse(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
    }

    /** Constructor with points, cameras, weights and a listener stores the provided values. */
    @Test
    void constructor_whenPointsCamerasWeightsAndListenerProvided_setsValues() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator(points, cameras, weights, listener);

        // check correctness
        assertSame(triangulator.getWeights(), weights);
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_MAX_CORRESPONDENCES,
                triangulator.getMaxCorrespondences());
        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
        assertEquals(Point3DTriangulatorType.WEIGHTED_HOMOGENEOUS_TRIANGULATOR, triangulator.getType());
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertFalse(triangulator.isLocked());
        assertTrue(triangulator.isReady());
        assertSame(listener, triangulator.getListener());
    }

    /** Constructor with points and cameras rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithPointsAndCameras_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();

        assertThrows(IllegalArgumentException.class, () -> new WeightedHomogeneousSinglePoint3DTriangulator(emptyPoints,
                cameras));
        assertThrows(IllegalArgumentException.class, () -> new WeightedHomogeneousSinglePoint3DTriangulator(points,
                emptyCameras));
        assertThrows(IllegalArgumentException.class, () -> new WeightedHomogeneousSinglePoint3DTriangulator(emptyPoints,
                emptyCameras));
    }

    /** Constructor with points, cameras and weights rejects invalid arguments. */
    @Test
    void constructor_whenInvalidArgumentsWithPointsCamerasAndWeights_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();
        final var weights = new double[2];
        final var emptyWeights = new double[0];

        assertThrows(IllegalArgumentException.class, () -> new WeightedHomogeneousSinglePoint3DTriangulator(emptyPoints,
                cameras, weights));
        assertThrows(IllegalArgumentException.class, () -> new WeightedHomogeneousSinglePoint3DTriangulator(points,
                emptyCameras, weights));
        assertThrows(IllegalArgumentException.class, () -> new WeightedHomogeneousSinglePoint3DTriangulator(emptyPoints,
                emptyCameras, weights));
        assertThrows(IllegalArgumentException.class, () -> new WeightedHomogeneousSinglePoint3DTriangulator(points,
                cameras, emptyWeights));
    }

    /** Checks the default pair of points and cameras. */
    @Test
    void getPointsAndCameras_whenDefault_returnsDefaultValue() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
    }

    /** A valid pair of points and cameras is stored. */
    @Test
    void setPointsAndCameras_whenValid_updatesValue() throws LockedException {
        final var points = createPoints();
        final var cameras = createCameras();

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        triangulator.setPointsAndCameras(points, cameras);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
    }

    /** An invalid pair of points and cameras is rejected. */
    @Test
    void setPointsAndCameras_whenInvalid_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsAndCameras(emptyPoints, cameras));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsAndCameras(points, emptyCameras));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsAndCameras(emptyPoints, emptyCameras));
    }

    /** Checks the default set of points, cameras and weights. */
    @Test
    void getPointsCamerasAndWeights_whenDefault_returnsDefaultValue() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertNull(triangulator.getPoints2D());
        assertNull(triangulator.getCameras());
        assertNull(triangulator.getWeights());
    }

    /** A valid set of points, cameras and weights is stored. */
    @Test
    void setPointsCamerasAndWeights_whenValid_updatesValue() throws LockedException {
        final var points = createPoints();
        final var cameras = createCameras();
        final var weights = new double[2];

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        triangulator.setPointsCamerasAndWeights(points, cameras, weights);

        // check correctness
        assertSame(points, triangulator.getPoints2D());
        assertSame(cameras, triangulator.getCameras());
        assertSame(weights, triangulator.getWeights());
    }

    /** An invalid set of points, cameras and weights is rejected. */
    @Test
    void setPointsCamerasAndWeights_whenInvalid_throwsIllegalArgumentException() {
        final var points = createPoints();
        final var cameras = createCameras();
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyCameras = new ArrayList<PinholeCamera>();
        final var weights = new double[2];
        final var emptyWeights = new double[0];

        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsCamerasAndWeights(emptyPoints, cameras,
                weights));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsCamerasAndWeights(points, emptyCameras,
                weights));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsCamerasAndWeights(emptyPoints,
                emptyCameras, weights));
        assertThrows(IllegalArgumentException.class, () -> triangulator.setPointsCamerasAndWeights(points, cameras,
                emptyWeights));
    }

    /** Checks the default listener. */
    @Test
    void getListener_whenDefault_returnsDefaultValue() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertNull(triangulator.getListener());
    }

    /** A valid listener is stored. */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        triangulator.setListener(listener);

        // check correctness
        assertSame(listener, triangulator.getListener());
    }

    /** Checks the default maximum number of correspondences. */
    @Test
    void getMaxCorrespondences_whenDefault_returnsDefaultValue() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_MAX_CORRESPONDENCES,
                triangulator.getMaxCorrespondences());
    }

    /** A valid maximum number of correspondences is stored. */
    @Test
    void setMaxCorrespondences_whenValid_updatesValue() throws LockedException {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        triangulator.setMaxCorrespondences(NEW_MAX_CORRESPONDENCES);

        // check correctness
        assertEquals(NEW_MAX_CORRESPONDENCES, triangulator.getMaxCorrespondences());
    }

    /** An invalid maximum number of correspondences is rejected. */
    @Test
    void setMaxCorrespondences_whenTooSmall_throwsIllegalArgumentException() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertThrows(IllegalArgumentException.class, () -> triangulator.setMaxCorrespondences(1));
    }

    /** Checks the default weight sorting flag. */
    @Test
    void isSortWeightsEnabled_whenDefault_returnsDefaultValue() {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        assertEquals(WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
    }

    /** A valid weight sorting flag is stored. */
    @Test
    void setSortWeightsEnabled_whenValid_updatesValue() throws LockedException {
        final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator();

        triangulator.setSortWeightsEnabled(!WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS);

        // check correctness
        assertEquals(!WeightedHomogeneousSinglePoint3DTriangulator.DEFAULT_SORT_WEIGHTS,
                triangulator.isSortWeightsEnabled());
    }

    /** The triangulated point matches the simulated one and the listener is notified. */
    @Test
    void triangulate_whenViewsAreExact_returnsExpectedPoint()
            throws LockedException, NotReadyException, Point3DTriangulationException {
        stubLockedAssertions();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var randomizer = new UniformRandomizer();

            // obtain number of views
            final var numViews = randomizer.nextInt(MIN_VIEWS, MAX_VIEWS);

            // create a random 3D point
            final var point3D = new InhomogeneousPoint3D(
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));

            final var points2D = new ArrayList<Point2D>();
            final var cameras = new ArrayList<PinholeCamera>();
            final var previousCameraCenter = new InhomogeneousPoint3D();
            final var weights = new double[numViews];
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

                weights[i] = randomizer.nextDouble(MIN_WEIGHT, MAX_WEIGHT);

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

                cameras.add(camera);
                points2D.add(point2D);
            }

            // create triangulator
            final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator(points2D, cameras, weights,
                    listener);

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
            clearInvocations(listener);

            if (point3D.distanceTo(triangulated) > ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, point3D.distanceTo(triangulated), ABSOLUTE_ERROR);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Displacing the vertical coordinate of the sample of any view moves the triangulated point, so no view loses
     * its second equation.
     *
     * @throws LockedException               if the triangulator is locked.
     * @throws NotReadyException             if the triangulator is not ready.
     * @throws Point3DTriangulationException if the point cannot be triangulated.
     */
    @Test
    void triangulate_whenVerticalCoordinateOfAnyViewIsDisplaced_movesPoint()
            throws LockedException, NotReadyException, Point3DTriangulationException {
        final var exactTriangulator = new WeightedHomogeneousSinglePoint3DTriangulator(
                TriangulationScene.exactSamples(), TriangulationScene.cameras(), unitWeights());
        final var exact = exactTriangulator.triangulate();
        assertEquals(0.0, exact.distanceTo(TriangulationScene.truePoint()), TriangulationScene.EXACT_ERROR);

        for (var view = 0; view < TriangulationScene.VIEWS; view++) {
            final var samples = TriangulationScene.exactSamples();
            TriangulationScene.displace(samples, view, TriangulationScene.DISPLACEMENT);
            final var triangulator = new WeightedHomogeneousSinglePoint3DTriangulator(
                    samples, TriangulationScene.cameras(), unitWeights());

            final var point = triangulator.triangulate();

            assertTrue(point.distanceTo(exact) > TriangulationScene.MINIMUM_CHANGE, "view " + view);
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
    }

    /**
     * Checks that a running triangulator cannot be modified nor run again.
     *
     * @param triangulator triangulator notifying the listener.
     */
    private void assertLocked(final WeightedHomogeneousSinglePoint3DTriangulator triangulator) {
        assertThrows(LockedException.class, () -> triangulator.setListener(listener));
        assertThrows(LockedException.class, () -> triangulator.setPointsAndCameras(null, null));
        assertThrows(LockedException.class,
                () -> triangulator.setPointsCamerasAndWeights(null, null, null));
        assertThrows(LockedException.class, () -> triangulator.setMaxCorrespondences(NEW_MAX_CORRESPONDENCES));
        assertThrows(LockedException.class, () -> triangulator.setSortWeightsEnabled(true));
        assertThrows(LockedException.class, triangulator::triangulate);
        assertTrue(triangulator.isLocked());
    }

    /**
     * Gets the same weight for every view of the triangulation scene.
     *
     * @return new array of weights.
     */
    private static double[] unitWeights() {
        final var weights = new double[TriangulationScene.VIEWS];
        Arrays.fill(weights, 1.0);
        return weights;
    }
}
