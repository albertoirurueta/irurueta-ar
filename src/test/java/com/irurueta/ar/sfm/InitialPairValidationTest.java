/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests {@link InitialPairValidation}.
 */
class InitialPairValidationTest {

    /**
     * Distance of the points to the line joining the camera centres.
     */
    private static final double DEPTH = 5.0;

    /**
     * Distance of a point that has almost no parallax.
     */
    private static final double FAR_DEPTH = 1e6;

    /**
     * Number of points of a scene.
     */
    private static final int NUM_POINTS = 11;

    /**
     * Separation in radians between consecutive points of a scene, as seen from the line joining the camera centres.
     */
    private static final double POINT_STEP = 0.05;

    /**
     * Error allowed in angles, in radians.
     */
    private static final double ANGLE_ERROR = 1e-9;

    /**
     * A clearly measurable triangulation angle, in degrees.
     */
    private static final double WIDE_ANGLE = 5.0;

    /**
     * A small triangulation angle, in degrees.
     */
    private static final double NARROW_ANGLE = 0.1;

    /**
     * Triangulation angle in degrees equal to the typical minimum set in the configuration.
     */
    private static final double ONE_DEGREE = 1.0;

    /**
     * Triangulation angle in degrees below the smallest one that is ever accepted.
     */
    private static final double BELOW_FLOOR_ANGLE = 0.5e-4;

    /**
     * Triangulation angle in degrees above the smallest one that is ever accepted.
     */
    private static final double ABOVE_FLOOR_ANGLE = 2e-4;

    /**
     * Number of rows of a camera matrix.
     */
    private static final int CAMERA_ROWS = 3;

    /**
     * Number of columns of a camera matrix.
     */
    private static final int CAMERA_COLUMNS = 4;

    /**
     * Checks that a pair whose median angle reaches the minimum is accepted, giving that angle.
     *
     * @param angle   triangulation angle of the points, in degrees.
     * @param minimum minimum angle, in degrees.
     * @throws AlgebraException if a camera cannot be created.
     */
    @ParameterizedTest
    @CsvSource({"0.1, 0.0", "1.0, 0.0", "5.0, 0.0", "5.0, 1.0"})
    void validate_whenAngleReachesMinimum_returnsMedianAngle(final double angle, final double minimum)
            throws AlgebraException {
        final var outcome = InitialPairValidation.validate(estimation(angle), points(), Math.toRadians(minimum));

        assertFalse(outcome.isFailure());
        assertEquals(Math.toRadians(angle), outcome.value(), ANGLE_ERROR);
    }

    /**
     * Checks that a pair whose median angle is below the minimum, or below the floor, is rejected.
     *
     * @param angle   triangulation angle of the points, in degrees.
     * @param minimum minimum angle, in degrees.
     * @throws AlgebraException if a camera cannot be created.
     */
    @ParameterizedTest
    @CsvSource({"0.0, 0.0", "0.0, 1.0", "0.1, 1.0"})
    void validate_whenAngleBelowMinimum_failsWithLowParallax(final double angle, final double minimum)
            throws AlgebraException {
        final var outcome = InitialPairValidation.validate(estimation(angle), points(), Math.toRadians(minimum));

        assertEquals(ReconstructionFailureReason.PARALLAX_TOO_LOW, outcome.reason());
        assertNull(outcome.value());
        assertNull(outcome.cause());
    }

    /**
     * Checks that a minimum equal to the median angle accepts the pair, and that a slightly larger one rejects it.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenMinimumIsAtMedianAngle_acceptsOnlyUpToIt() throws AlgebraException {
        final var estimation = estimation(ONE_DEGREE);
        final var median = InitialPairValidation.validate(estimation, points(), 0.0).value();

        assertFalse(InitialPairValidation.validate(estimation, points(), median).isFailure());
        assertEquals(ReconstructionFailureReason.PARALLAX_TOO_LOW,
                InitialPairValidation.validate(estimation, points(), Math.nextUp(median)).reason());
    }

    /**
     * Checks that an angle smaller than the floor is rejected even if no minimum is set.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenAngleBelowFloor_failsWithLowParallax() throws AlgebraException {
        final var outcome = InitialPairValidation.validate(estimation(BELOW_FLOOR_ANGLE), points(), 0.0);

        assertEquals(ReconstructionFailureReason.PARALLAX_TOO_LOW, outcome.reason());
    }

    /**
     * Checks that an angle slightly larger than the floor is accepted if no minimum is set.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenAngleAboveFloor_returnsMedianAngle() throws AlgebraException {
        final var outcome = InitialPairValidation.validate(estimation(ABOVE_FLOOR_ANGLE), points(), 0.0);

        assertFalse(outcome.isFailure());
        assertEquals(Math.toRadians(ABOVE_FLOOR_ANGLE), outcome.value(), ANGLE_ERROR);
    }

    /**
     * Checks that the median, and not the smallest or largest angle, is the one compared and returned.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenAnglesDiffer_returnsMedianOne() throws AlgebraException {
        final var halfBaseline = halfBaseline(WIDE_ANGLE);
        final var points = List.<Point3D>of(
                // very far point, having almost no parallax
                new InhomogeneousPoint3D(0.0, 0.0, FAR_DEPTH),
                new InhomogeneousPoint3D(0.0, 0.0, DEPTH),
                // very close point, having a huge parallax
                new InhomogeneousPoint3D(0.0, 0.0, halfBaseline));

        final var outcome = InitialPairValidation.validate(estimation(WIDE_ANGLE), points, Math.toRadians(ONE_DEGREE));

        assertEquals(Math.toRadians(WIDE_ANGLE), outcome.value(), ANGLE_ERROR);
    }

    /**
     * Checks that points that are not finite, such as those at infinity, are ignored.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenSomePointsAreNotFinite_ignoresThem() throws AlgebraException {
        final var points = points();
        // more invalid points than valid ones, so that they would change the median if they were used
        for (var i = 0; i < NUM_POINTS; i++) {
            points.add(new HomogeneousPoint3D(0.0, 0.0, 1.0, 0.0));
            points.add(new InhomogeneousPoint3D(Double.NaN, 0.0, DEPTH));
        }

        final var outcome = InitialPairValidation.validate(estimation(WIDE_ANGLE), points, 0.0);

        assertEquals(Math.toRadians(WIDE_ANGLE), outcome.value(), ANGLE_ERROR);
    }

    /**
     * Checks that the pair is rejected if no point is finite.
     *
     * @param coordinate value of a coordinate of every point.
     * @throws AlgebraException if a camera cannot be created.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
    void validate_whenNoPointIsFinite_failsWithEstimationFailed(final double coordinate) throws AlgebraException {
        final var points = List.<Point3D>of(new InhomogeneousPoint3D(coordinate, 0.0, DEPTH),
                new InhomogeneousPoint3D(0.0, coordinate, DEPTH),
                new InhomogeneousPoint3D(0.0, 0.0, coordinate),
                new HomogeneousPoint3D(1.0, 1.0, 1.0, 0.0));

        final var outcome = InitialPairValidation.validate(estimation(WIDE_ANGLE), points, 0.0);

        assertEquals(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, outcome.reason());
    }

    /**
     * Checks that the pair is rejected if there are no points.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenThereAreNoPoints_failsWithEstimationFailed() throws AlgebraException {
        final var outcome = InitialPairValidation.validate(estimation(WIDE_ANGLE), List.of(), 0.0);

        assertEquals(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, outcome.reason());
    }

    /**
     * Checks that the pair is rejected if the matrix of a camera has values that are not finite.
     *
     * @param value value set in the matrix of the camera.
     * @throws AlgebraException if a camera cannot be created.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY})
    void validate_whenPreviousCameraIsNotFinite_failsWithEstimationFailed(final double value)
            throws AlgebraException {
        final var matrix = camera(0.0).getInternalMatrix();
        matrix.setElementAt(0, 0, value);

        final var outcome = InitialPairValidation.validate(
                estimation(new PinholeCamera(matrix), camera(1.0)), points(), 0.0);

        assertEquals(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, outcome.reason());
    }

    /**
     * Checks that the pair is rejected if the centre of the current camera is at infinity.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenCurrentCameraHasNoFiniteCenter_failsWithEstimationFailed() throws AlgebraException {
        // affine camera, whose centre is at infinity
        final var matrix = new Matrix(CAMERA_ROWS, CAMERA_COLUMNS);
        matrix.setElementAt(0, 0, 1.0);
        matrix.setElementAt(1, 1, 1.0);
        matrix.setElementAt(CAMERA_ROWS - 1, CAMERA_COLUMNS - 1, 1.0);

        final var outcome = InitialPairValidation.validate(
                estimation(camera(0.0), new PinholeCamera(matrix)), points(), 0.0);

        assertEquals(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, outcome.reason());
    }

    /**
     * Checks that the provided cameras are not decomposed nor normalized.
     *
     * @throws AlgebraException if a camera cannot be created.
     */
    @Test
    void validate_whenPairIsValid_doesNotModifyCameras() throws AlgebraException {
        final var matrix1 = camera(-halfBaseline(WIDE_ANGLE)).getInternalMatrix();
        final var matrix2 = camera(halfBaseline(WIDE_ANGLE)).getInternalMatrix();
        final var camera1 = new PinholeCamera(new Matrix(matrix1));
        final var camera2 = new PinholeCamera(new Matrix(matrix2));

        assertFalse(InitialPairValidation.validate(estimation(camera1, camera2), points(), 0.0).isFailure());

        assertEquals(matrix1, camera1.getInternalMatrix());
        assertEquals(matrix2, camera2.getInternalMatrix());
        assertFalse(camera1.isCameraCenterAvailable());
        assertFalse(camera2.isCameraCenterAvailable());
        assertFalse(camera1.isNormalized());
        assertFalse(camera2.isNormalized());
    }

    /**
     * Computes the distance of both camera centres to the origin so that points have the given triangulation angle.
     *
     * @param angle triangulation angle, in degrees.
     * @return half of the distance between both centres.
     */
    private static double halfBaseline(final double angle) {
        return DEPTH * Math.tan(Math.toRadians(angle) / 2.0);
    }

    /**
     * Creates points at the same distance of the horizontal axis, on the plane bisecting the camera centres, so that
     * all of them have the same triangulation angle.
     *
     * @return a modifiable list of points.
     */
    private static List<Point3D> points() {
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < NUM_POINTS; i++) {
            final var direction = (i - NUM_POINTS / 2) * POINT_STEP;
            points.add(new InhomogeneousPoint3D(0.0, DEPTH * Math.sin(direction), DEPTH * Math.cos(direction)));
        }
        return points;
    }

    /**
     * Creates a camera whose centre is on the horizontal axis.
     *
     * @param x horizontal coordinate of the centre.
     * @return a new camera.
     * @throws AlgebraException if the camera matrix cannot be created.
     */
    private static PinholeCamera camera(final double x) throws AlgebraException {
        final var matrix = new Matrix(CAMERA_ROWS, CAMERA_COLUMNS);
        for (var i = 0; i < CAMERA_ROWS; i++) {
            matrix.setElementAt(i, i, 1.0);
        }
        matrix.setElementAt(0, CAMERA_COLUMNS - 1, -x);
        return new PinholeCamera(matrix);
    }

    /**
     * Creates an estimated pair of cameras whose points have the given triangulation angle.
     *
     * @param angle triangulation angle, in degrees.
     * @return a new estimation.
     * @throws AlgebraException if a camera cannot be created.
     */
    private static InitialCamerasEstimation.Result estimation(final double angle) throws AlgebraException {
        return estimation(camera(-halfBaseline(angle)), camera(halfBaseline(angle)));
    }

    /**
     * Creates an estimated pair of cameras.
     *
     * @param camera1 previous camera.
     * @param camera2 current camera.
     * @return a new estimation.
     */
    private static InitialCamerasEstimation.Result estimation(final PinholeCamera camera1,
                                                              final PinholeCamera camera2) {
        final var previousCamera = new EstimatedCamera();
        previousCamera.setCamera(camera1);
        final var currentCamera = new EstimatedCamera();
        currentCamera.setCamera(camera2);
        return new InitialCamerasEstimation.Result(previousCamera, currentCamera, List.of());
    }
}
