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
package com.irurueta.ar.sfm;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.AxisRotation3D;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.JacobianEstimator;
import com.irurueta.numerical.MultiVariateFunctionEvaluatorListener;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.Arrays;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link AdjustedView}.
 */
class AdjustedViewTest {

    /**
     * ID of the camera.
     */
    private static final String ID = "camera";

    /**
     * View id of the camera.
     */
    private static final int VIEW_ID = 7;

    /**
     * Quality score of the camera.
     */
    private static final double QUALITY_SCORE = 0.5;

    /**
     * Intrinsic parameters of the camera, with skewness.
     */
    private static final double[] INTRINSICS = {800.0, 820.0, 320.0, 240.0, 2.0};

    /**
     * Intrinsic parameters in normalized image units, so that rounding errors of numerical derivatives stay well below
     * the tolerance.
     */
    private static final double[] NORMALIZED_INTRINSICS = {1.2, 1.3, 0.1, 0.2, 0.05};

    /**
     * Centre of the camera.
     */
    private static final double[] CENTER = {0.5, -0.3, -4.0};

    /**
     * Centre of the sphere.
     */
    private static final double[] SPHERE_CENTER = {-0.7, 0.2, -3.5};

    /**
     * Euler angles of the camera.
     */
    private static final double[] ANGLES = {0.1, -0.2, 0.3};

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int SIZE = 3;

    /**
     * Number of intrinsic parameters.
     */
    private static final int NUM_INTRINSICS = 5;

    /**
     * Number of rows of a camera matrix.
     */
    private static final int CAMERA_ROWS = 3;

    /**
     * Number of columns of a camera matrix.
     */
    private static final int CAMERA_COLUMNS = 4;

    /**
     * Size of the covariance of a pose.
     */
    private static final int POSE_SIZE = 6;

    /**
     * Position of the pose parameters within the common parameters.
     */
    private static final int POSE_POSITION = 7;

    /**
     * Position of the intrinsic parameters within the common parameters.
     */
    private static final int INTRINSICS_POSITION = 1;

    /**
     * Length of the array of all common parameters.
     */
    private static final int COMMON_LENGTH = 15;

    /**
     * Seed of the random generator.
     */
    private static final long SEED = 73L;

    /**
     * Number of random points checked.
     */
    private static final int TIMES = 50;

    /**
     * Maximum absolute value of the coordinates of random points.
     */
    private static final double MAX_COORDINATE = 1.0;

    /**
     * Maximum absolute value of random increments.
     */
    private static final double MAX_INCREMENT = 0.1;

    /**
     * Maximum absolute value of random changes of intrinsic parameters.
     */
    private static final double MAX_INTRINSICS_CHANGE = 0.05;

    /**
     * Relative tolerance of derivatives.
     */
    private static final double RELATIVE_ERROR = 1e-6;

    /**
     * Step of the numerical derivatives.
     */
    private static final double STEP = 1e-8;

    /**
     * Tolerance of comparisons in pixels.
     */
    private static final double PIXEL_ERROR = 1e-8;

    /**
     * Tolerance of comparisons of exact values.
     */
    private static final double ABSOLUTE_ERROR = 1e-10;

    /**
     * Tolerance of comparisons of covariances obtained with numerical derivatives.
     */
    private static final double COVARIANCE_ERROR = 1e-4;

    /**
     * Rotation increment, in radians, below the angle that the quaternion conversion of a rotation vector ignores.
     */
    private static final double SMALL_INCREMENT = 5e-8;

    /**
     * Residual variance.
     */
    private static final double VARIANCE = 2.5;

    /**
     * Random generator.
     */
    private final UniformRandomizer randomizer = new UniformRandomizer(new Random(SEED));

    /**
     * A null camera, or a camera without pinhole camera, is rejected.
     */
    @Test
    void constructor_whenCameraIsNull_throwsIllegalArgumentException() {
        final var empty = new EstimatedCamera();

        assertThrows(IllegalArgumentException.class, () -> new AdjustedView(null));
        assertThrows(IllegalArgumentException.class, () -> new AdjustedView(empty));
    }

    /**
     * A camera with non-finite values is rejected.
     *
     * @param value non-finite value.
     * @throws AlgebraException if the matrix cannot be created.
     */
    @ParameterizedTest
    @ValueSource(doubles = {Double.NaN, Double.POSITIVE_INFINITY})
    void constructor_whenCameraIsNotFinite_throwsIllegalArgumentException(final double value)
            throws AlgebraException {
        final var matrix = createCamera().getCamera().getInternalMatrix();
        matrix.setElementAt(0, 0, value);
        final var camera = new EstimatedCamera();
        camera.setCamera(new PinholeCamera(matrix));

        assertThrows(IllegalArgumentException.class, () -> new AdjustedView(camera));
    }

    /**
     * A degenerate camera (all zeros, affine, or with a singular left block) is rejected.
     *
     * @param elements elements of the camera matrix by rows.
     * @throws AlgebraException if the matrix cannot be created.
     */
    @ParameterizedTest
    @ValueSource(strings = {
            "0 0 0 0 0 0 0 0 0 0 0 0",
            "1 0 0 0 0 1 0 0 0 0 0 1",
            "0 0 0 1 0 1 0 0 0 0 1 0",
            "0 0 0 0 0 1 0 0 0 0 1 0",
            "1 0 0 0 0 0 0 0 0 0 1 1",
            "1 0 0 1e308 0 1 0 1e308 0 0 1e-10 0"
    })
    void constructor_whenCameraIsDegenerate_throwsIllegalArgumentException(final String elements)
            throws AlgebraException {
        final var values = Arrays.stream(elements.split(" ")).mapToDouble(Double::parseDouble).toArray();
        final var matrix = new Matrix(CAMERA_ROWS, CAMERA_COLUMNS);
        for (var i = 0; i < values.length; i++) {
            matrix.setElementAt(i / CAMERA_COLUMNS, i % CAMERA_COLUMNS, values[i]);
        }
        final var camera = new EstimatedCamera();
        camera.setCamera(new PinholeCamera(matrix));

        assertThrows(IllegalArgumentException.class, () -> new AdjustedView(camera));
    }

    /**
     * The state of the camera is obtained, the pose is held and nothing is refined.
     */
    @Test
    void constructor_whenValidCamera_keepsState() {
        final var view = new AdjustedView(createCamera());

        final var center = centre(view);
        final var intrinsics = intrinsics(view);

        assertEquals(VIEW_ID, view.getViewId());
        assertEquals(AdjustedView.PoseKind.HELD, view.getPoseKind());
        assertEquals(0, view.getCommonParameterPositions().length);
        assertArrayEquals(CENTER, center, ABSOLUTE_ERROR);
        assertArrayEquals(INTRINSICS, intrinsics, PIXEL_ERROR);
    }

    /**
     * The input camera is not modified by construction, projection, or acceptance.
     *
     * @throws NotAvailableException if the camera has no parameters.
     * @throws CameraException       if the camera cannot be decomposed.
     */
    @Test
    void constructor_whenUsed_doesNotModifyInput() throws CameraException, NotAvailableException {
        final var camera = createCamera();
        final var matrix = camera.getCamera().getInternalMatrix();

        final var view = createView(camera, AdjustedView.PoseKind.FREE, NUM_INTRINSICS);
        project(view, randomPoint(), new double[2]);
        view.accept(randomParameters(view));
        view.toCamera();

        assertEquals(matrix, camera.getCamera().getInternalMatrix());
        assertFalse(camera.getCamera().isNormalized());
        camera.getCamera().decompose();
        assertNotNull(camera.getCamera().getIntrinsicParameters());
    }

    /**
     * Positions of local parameters are intrinsic parameters followed by pose parameters.
     *
     * @param kind  kind of pose.
     * @param count number of refined intrinsic parameters.
     * @param size  expected number of local parameters.
     */
    @ParameterizedTest
    @CsvSource({"HELD,0,0", "HELD,4,4", "FREE,0,6", "FREE,5,11", "ON_SPHERE,4,9"})
    void getCommonParameterPositions_whenConfigured_returnsIntrinsicsAndPose(
            final AdjustedView.PoseKind kind, final int count, final int size) {
        final var view = createView(createCamera(), kind, count);

        final var positions = view.getCommonParameterPositions();

        assertEquals(kind, view.getPoseKind());
        assertEquals(size, positions.length);
        for (var i = 0; i < size; i++) {
            final var expected = i < count ? INTRINSICS_POSITION + i : POSE_POSITION + i - count;
            assertEquals(expected, positions[i]);
        }
    }

    /**
     * Holding a free view removes its pose parameters.
     */
    @Test
    void setHeld_whenFree_removesPoseParameters() {
        final var view = createView(createCamera(), AdjustedView.PoseKind.FREE, 0);

        view.setHeld();

        assertEquals(AdjustedView.PoseKind.HELD, view.getPoseKind());
        assertEquals(0, view.getCommonParameterPositions().length);
    }

    /**
     * A sphere of null or non-finite radius is rejected.
     */
    @Test
    void setOnSphere_whenNoRadius_throwsIllegalArgumentException() {
        final var view = new AdjustedView(createCamera());
        final var center = view.getCenter();
        final var infinite = new InhomogeneousPoint3D(Double.POSITIVE_INFINITY, 0.0, 0.0);

        assertThrows(IllegalArgumentException.class, () -> view.setOnSphere(0, center));
        assertThrows(IllegalArgumentException.class, () -> view.setOnSphere(0, infinite));
    }

    /**
     * Only 0, 4 or 5 intrinsic parameters can be refined.
     */
    @Test
    void setIntrinsicsParameters_whenInvalidCount_throwsIllegalArgumentException() {
        final var view = new AdjustedView(createCamera());

        assertThrows(IllegalArgumentException.class, () -> view.setIntrinsicsParameters(0, SIZE));
    }

    /**
     * Set intrinsic parameters are used by projections and the output camera.
     *
     * @throws NotAvailableException if the camera has no parameters.
     * @throws CameraException       if the camera cannot be decomposed.
     */
    @Test
    void setIntrinsics_whenChanged_updatesCamera() throws CameraException, NotAvailableException {
        final var view = createView(createCamera(), AdjustedView.PoseKind.HELD, NUM_INTRINSICS);
        final var values = new double[]{700.0, 710.0, 300.0, 200.0, 1.0};
        view.setIntrinsics(intrinsics(values));

        final var camera = view.toCamera().getCamera();
        camera.decompose();

        assertArrayEquals(values, intrinsics(view), 0.0);
        assertEquals(values[0], camera.getIntrinsicParameters().getHorizontalFocalLength(), PIXEL_ERROR);
        assertEquals(values[4], camera.getIntrinsicParameters().getSkewness(), PIXEL_ERROR);
    }

    /**
     * Initial parameters hold the intrinsic parameters, a null increment and the centre or null sphere coordinates.
     *
     * @param kind kind of pose.
     */
    @ParameterizedTest
    @ValueSource(strings = {"HELD", "FREE", "ON_SPHERE"})
    void initialParameters_whenCalled_writesState(final AdjustedView.PoseKind kind) {
        final var view = createView(createCamera(), kind, NUM_INTRINSICS);
        final var parameters = new double[COMMON_LENGTH + NUM_INTRINSICS];
        Arrays.fill(parameters, Double.NaN);

        view.initialParameters(parameters);

        final var expected = new double[parameters.length];
        Arrays.fill(expected, Double.NaN);
        System.arraycopy(intrinsics(view), 0, expected, INTRINSICS_POSITION, NUM_INTRINSICS);
        final var center = centre(view);
        if (kind == AdjustedView.PoseKind.FREE) {
            Arrays.fill(expected, POSE_POSITION, POSE_POSITION + SIZE, 0.0);
            System.arraycopy(center, 0, expected, POSE_POSITION + SIZE, SIZE);
        } else if (kind == AdjustedView.PoseKind.ON_SPHERE) {
            Arrays.fill(expected, POSE_POSITION, POSE_POSITION + AdjustedView.NUM_SPHERE_POSE_PARAMETERS, 0.0);
        }
        assertArrayEquals(expected, parameters, 0.0);
    }

    /**
     * Projection with the current state matches the projection of the pinhole camera, including skewness, both for
     * the current and the initial state and for the initial parameters.
     */
    @Test
    void project_whenInitialState_equalsPinholeCamera() {
        final var camera = createCamera();
        final var view = createView(camera, AdjustedView.PoseKind.FREE, NUM_INTRINSICS);
        final var parameters = new double[COMMON_LENGTH];
        view.initialParameters(parameters);
        final var local = gather(view, parameters);
        final var result = new double[2];
        final var initial = new double[2];
        final var adjusted = new double[2];
        final var pinhole = camera.getCamera().copy();

        for (var t = 0; t < TIMES; t++) {
            final var point = randomPoint();
            final var expected = Point2D.create();
            pinhole.project(new InhomogeneousPoint3D(point[0], point[1], point[2]), expected);

            assertTrue(project(view, point, result));
            assertTrue(projectInitial(view, point, initial));
            assertTrue(view.project(local, point, adjusted, new double[2 * local.length], new double[2 * SIZE]));

            assertEquals(expected.getInhomX(), result[0], PIXEL_ERROR);
            assertEquals(expected.getInhomY(), result[1], PIXEL_ERROR);
            assertArrayEquals(result, initial, 0.0);
            assertArrayEquals(result, adjusted, PIXEL_ERROR);
        }
    }

    /**
     * A point on the principal plane has no finite projection.
     *
     * @throws AlgebraException if the camera matrix cannot be created.
     */
    @Test
    void project_whenPointOnPrincipalPlane_returnsFalse() throws AlgebraException {
        final var camera = new EstimatedCamera();
        camera.setCamera(new PinholeCamera(Matrix.identity(CAMERA_ROWS, CAMERA_COLUMNS)));
        final var view = new AdjustedView(camera);
        final var point = centre(view);
        point[0] += 1.0;
        final var result = new double[2];

        assertFalse(project(view, point, result));
        assertFalse(projectInitial(view, point, result));
        assertFalse(view.project(new double[0], point, result, new double[0], new double[2 * SIZE]));
    }

    /**
     * Analytic derivatives match numerical ones for every kind of pose and number of intrinsic parameters.
     *
     * @param kind  kind of pose.
     * @param count number of refined intrinsic parameters.
     * @throws EvaluationException if the function cannot be evaluated.
     */
    @ParameterizedTest
    @CsvSource({"HELD,0", "HELD,4", "HELD,5", "FREE,0", "FREE,4", "FREE,5", "ON_SPHERE,0", "ON_SPHERE,4",
            "ON_SPHERE,5"})
    void project_whenDerivativesRequested_equalsNumericalDerivatives(
            final AdjustedView.PoseKind kind, final int count) throws EvaluationException {
        final var view = createView(createCamera(NORMALIZED_INTRINSICS), kind, count);
        final var numParameters = view.getCommonParameterPositions().length;

        for (var t = 0; t < TIMES; t++) {
            final var local = gather(view, randomParameters(view));
            final var point = randomPoint();
            final var result = new double[2];
            final var commonJacobian = new double[2 * numParameters];
            final var pointJacobian = new double[2 * SIZE];
            assertTrue(view.project(local, point, result, commonJacobian, pointJacobian));

            final var variables = Arrays.copyOf(local, numParameters + SIZE);
            System.arraycopy(point, 0, variables, numParameters, SIZE);
            final var numerical = new JacobianEstimator(createFunction(view), STEP, STEP).jacobian(variables);

            for (var row = 0; row < 2; row++) {
                for (var column = 0; column < variables.length; column++) {
                    final var analytic = column < numParameters
                            ? commonJacobian[numParameters * row + column]
                            : pointJacobian[SIZE * row + column - numParameters];
                    final var expected = numerical.getElementAt(row, column);
                    assertEquals(expected, analytic, RELATIVE_ERROR * Math.max(1.0, Math.abs(expected)));
                }
            }
        }
    }

    /**
     * A rotation increment below the angle that {@code Quaternion.rotationVectorToMatrixRotation} ignores is applied.
     *
     * @throws AlgebraException if the rotations cannot be multiplied.
     */
    @Test
    void accept_whenIncrementBelowQuaternionThreshold_rotatesCamera() throws AlgebraException {
        final var view = createView(createCamera(), AdjustedView.PoseKind.FREE, 0);
        final var point = new double[]{0.5, 0.5, 0.5};
        final var before = new double[2];
        assertTrue(project(view, point, before));
        final var parameters = new double[COMMON_LENGTH];
        view.initialParameters(parameters);
        parameters[POSE_POSITION] = SMALL_INCREMENT;

        view.accept(parameters);

        final var rotation = new AxisRotation3D(1.0, 0.0, 0.0, SMALL_INCREMENT).asInhomogeneousMatrix()
                .multiplyAndReturnNew(new MatrixRotation3D(ANGLES[0], ANGLES[1], ANGLES[2]).asInhomogeneousMatrix());
        final var expected = Point2D.create();
        new PinholeCamera(intrinsics(INTRINSICS), rotationOf(rotation), new InhomogeneousPoint3D(CENTER))
                .project(new InhomogeneousPoint3D(point), expected);
        final var result = new double[2];
        assertTrue(project(view, point, result));
        assertEquals(expected.getInhomX(), result[0], PIXEL_ERROR);
        assertEquals(expected.getInhomY(), result[1], PIXEL_ERROR);
        assertNotEquals(before[1], result[1], PIXEL_ERROR);
    }

    /**
     * The camera centre has no projection, neither with the current state nor with the initial one.
     */
    @Test
    void project_whenPointAtCentre_returnsFalse() {
        final var view = new AdjustedView(createCamera());
        final var result = Point2D.create();

        assertFalse(view.project(view.getCenter(), result));
        assertFalse(view.projectInitial(view.getInitialCenter(), result));
    }

    /**
     * The returned centres and intrinsic parameters are copies, so changing them does not change the view.
     */
    @Test
    void getCenter_whenResultModified_keepsState() {
        final var view = new AdjustedView(createCamera());
        final var center = centre(view);
        final var intrinsics = intrinsics(view);

        view.getCenter().setInhomogeneousCoordinate(0, 0.0);
        view.getInitialCenter().setInhomogeneousCoordinate(0, 0.0);
        view.getIntrinsics().setSkewness(0.0);
        view.getInitialIntrinsics().setSkewness(0.0);

        assertArrayEquals(center, centre(view), 0.0);
        assertArrayEquals(intrinsics, intrinsics(view), 0.0);
        assertArrayEquals(center, coordinates(view.getInitialCenter()), 0.0);
        assertArrayEquals(intrinsics, values(view.getInitialIntrinsics()), 0.0);
    }

    /**
     * The centre stored in a given point is the one returned as a copy.
     */
    @Test
    void getCenter_whenResultGiven_storesCentre() {
        final var view = new AdjustedView(createCamera());
        final var result = new InhomogeneousPoint3D();

        view.getCenter(result);

        assertArrayEquals(centre(view), coordinates(result), 0.0);
    }

    /**
     * A camera on a sphere keeps its distance to the centre of the sphere, also after successive acceptances.
     */
    @Test
    void accept_whenOnSphere_keepsDistance() {
        final var view = createView(createCamera(), AdjustedView.PoseKind.ON_SPHERE, 0);
        var center = centre(view);
        final var radius = distance(center, SPHERE_CENTER);

        for (var t = 0; t < TIMES; t++) {
            final var previous = center;
            view.accept(randomParameters(view));
            center = centre(view);

            assertNotEquals(previous[0], center[0]);
            assertEquals(radius, distance(center, SPHERE_CENTER), RELATIVE_ERROR * radius);
        }
    }

    /**
     * Accepted parameters become the new state, so null increments give the accepted projection.
     *
     * @param kind kind of pose.
     */
    @ParameterizedTest
    @ValueSource(strings = {"HELD", "FREE", "ON_SPHERE"})
    void accept_whenCalled_updatesState(final AdjustedView.PoseKind kind) {
        final var view = createView(createCamera(), kind, NUM_INTRINSICS);
        final var parameters = randomParameters(view);
        final var point = randomPoint();
        final var local = gather(view, parameters);
        final var expected = new double[2];
        view.project(local, point, expected, new double[2 * local.length], new double[2 * SIZE]);

        view.accept(parameters);

        final var result = new double[2];
        project(view, point, result);
        assertArrayEquals(expected, result, PIXEL_ERROR);

        final var next = new double[COMMON_LENGTH];
        view.initialParameters(next);
        final var nextLocal = gather(view, next);
        view.project(nextLocal, point, result, new double[2 * nextLocal.length], new double[2 * SIZE]);
        assertArrayEquals(expected, result, PIXEL_ERROR);
    }

    /**
     * Resetting restores the initial state.
     *
     * @param kind kind of pose.
     */
    @ParameterizedTest
    @ValueSource(strings = {"HELD", "FREE", "ON_SPHERE"})
    void reset_whenAdjusted_restoresInitialState(final AdjustedView.PoseKind kind) {
        final var camera = createCamera();
        final var view = createView(camera, kind, NUM_INTRINSICS);
        final var point = randomPoint();
        final var initial = new double[2];
        project(view, point, initial);
        view.accept(randomParameters(view));

        view.reset();

        final var result = new double[2];
        project(view, point, result);
        assertArrayEquals(initial, result, 0.0);
        assertEquals(camera.getCamera().getInternalMatrix(), view.toCamera().getCamera().getInternalMatrix());
    }

    /**
     * An unchanged camera is an exact copy of the input one, with its data but without covariance.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void toCamera_whenUnchanged_returnsExactCopy() throws AlgebraException {
        final var camera = createCamera();
        camera.setCovariance(Matrix.identity(POSE_POSITION, POSE_POSITION));
        final var view = createView(camera, AdjustedView.PoseKind.ON_SPHERE, NUM_INTRINSICS);
        final var parameters = new double[COMMON_LENGTH];
        view.initialParameters(parameters);
        view.accept(parameters);

        final var result = view.toCamera();

        assertNotSame(camera, result);
        assertNotSame(camera.getCamera(), result.getCamera());
        assertEquals(ID, result.getId());
        assertEquals(VIEW_ID, result.getViewId());
        assertEquals(QUALITY_SCORE, result.getQualityScore(), 0.0);
        assertNull(result.getCovariance());
        assertEquals(camera.getCamera().getInternalMatrix(), result.getCamera().getInternalMatrix());
    }

    /**
     * The state of an adjusted camera is kept in the output camera.
     *
     * @param kind  kind of pose.
     * @param count number of refined intrinsic parameters.
     */
    @ParameterizedTest
    @CsvSource({"HELD,4", "FREE,0", "ON_SPHERE,5"})
    void toCamera_whenAdjusted_keepsState(final AdjustedView.PoseKind kind, final int count) {
        final var view = createView(createCamera(), kind, count);
        view.accept(randomParameters(view));

        final var other = new AdjustedView(view.toCamera());

        assertArrayEquals(centre(view), centre(other), PIXEL_ERROR);
        assertArrayEquals(intrinsics(view), intrinsics(other), PIXEL_ERROR);
        for (var t = 0; t < TIMES; t++) {
            final var point = randomPoint();
            final var expected = new double[2];
            project(view, point, expected);
            final var result = new double[2];
            project(other, point, result);
            assertArrayEquals(expected, result, PIXEL_ERROR);
        }
    }

    /**
     * A view without parameters has no covariance.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void covariance_whenNoParameters_returnsNull() throws AlgebraException {
        final var view = new AdjustedView(createCamera());

        assertNull(view.covariance(Matrix.identity(COMMON_LENGTH, COMMON_LENGTH), VARIANCE));
    }

    /**
     * The covariance of a free camera has the rotation, the centre and the intrinsic parameters in this order, with
     * zeros for the skewness if it is not refined.
     *
     * @param count number of refined intrinsic parameters.
     * @throws AlgebraException if the covariance cannot be created.
     */
    @ParameterizedTest
    @ValueSource(ints = {0, AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS, AdjustedView.NUM_INTRINSICS})
    void covariance_whenFree_returnsPoseAndIntrinsics(final int count) throws AlgebraException {
        final var view = createView(createCamera(), AdjustedView.PoseKind.FREE, count);
        final var commonCovar = randomCovariance();

        final var result = view.covariance(commonCovar, VARIANCE);

        final var size = count == 0 ? POSE_SIZE : POSE_SIZE + NUM_INTRINSICS;
        assertEquals(size, result.getRows());
        assertEquals(size, result.getColumns());
        for (var row = 0; row < size; row++) {
            for (var column = 0; column < size; column++) {
                final var i = commonPosition(row, count);
                final var j = commonPosition(column, count);
                final var expected = i < 0 || j < 0 ? 0.0 : VARIANCE * commonCovar.getElementAt(i, j);
                assertEquals(expected, result.getElementAt(row, column), ABSOLUTE_ERROR);
                assertEquals(result.getElementAt(row, column), result.getElementAt(column, row), 0.0);
            }
        }
    }

    /**
     * A held camera with refined intrinsic parameters has zeros in its pose.
     *
     * @throws AlgebraException if the covariance cannot be created.
     */
    @Test
    void covariance_whenHeldWithIntrinsics_returnsZeroPose() throws AlgebraException {
        final var view = createView(createCamera(), AdjustedView.PoseKind.HELD, NUM_INTRINSICS);
        final var commonCovar = randomCovariance();

        final var result = view.covariance(commonCovar, VARIANCE);

        for (var row = 0; row < result.getRows(); row++) {
            for (var column = 0; column < result.getColumns(); column++) {
                final var expected = row < POSE_SIZE || column < POSE_SIZE ? 0.0 : VARIANCE * commonCovar.getElementAt(
                        INTRINSICS_POSITION + row - POSE_SIZE, INTRINSICS_POSITION + column - POSE_SIZE);
                assertEquals(expected, result.getElementAt(row, column), ABSOLUTE_ERROR);
            }
        }
    }

    /**
     * The covariance of a camera on a sphere is propagated with the derivatives of its centre, both before accepting
     * the parameters of an adjustment and after it.
     *
     * @param accepted true to accept parameters before computing the covariance.
     * @throws AlgebraException if the covariance cannot be created.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void covariance_whenOnSphere_appliesCenterDerivatives(final boolean accepted) throws AlgebraException {
        final var view = createView(createCamera(), AdjustedView.PoseKind.ON_SPHERE, 0);
        final var parameters = new double[COMMON_LENGTH];
        if (accepted) {
            parameters[POSE_POSITION + SIZE] = MAX_INCREMENT;
            parameters[POSE_POSITION + SIZE + 1] = -MAX_INCREMENT;
        }
        final var derivatives = new Matrix(POSE_SIZE, AdjustedView.NUM_SPHERE_POSE_PARAMETERS);
        for (var i = 0; i < SIZE; i++) {
            derivatives.setElementAt(i, i, 1.0);
        }
        for (var t = 0; t < 2; t++) {
            final var minus = centerAt(parameters, SIZE + t, -STEP);
            final var plus = centerAt(parameters, SIZE + t, STEP);
            for (var i = 0; i < SIZE; i++) {
                derivatives.setElementAt(SIZE + i, SIZE + t, (plus[i] - minus[i]) / (2.0 * STEP));
            }
        }
        if (accepted) {
            view.accept(parameters);
        }
        final var commonCovar = randomCovariance();
        final var local = commonCovar.getSubmatrix(POSE_POSITION, POSE_POSITION,
                POSE_POSITION + AdjustedView.NUM_SPHERE_POSE_PARAMETERS - 1,
                POSE_POSITION + AdjustedView.NUM_SPHERE_POSE_PARAMETERS - 1);

        final var result = view.covariance(commonCovar, VARIANCE);

        final var expected = derivatives.multiplyAndReturnNew(local)
                .multiplyAndReturnNew(derivatives.transposeAndReturnNew());
        expected.multiplyByScalar(VARIANCE);
        assertTrue(expected.equals(result, COVARIANCE_ERROR));
        assertTrue(result.equals(result.transposeAndReturnNew()));
    }

    /**
     * Computes the centre of a new camera on a sphere after accepting modified parameters.
     *
     * @param parameters common parameters.
     * @param index      pose parameter to be modified.
     * @param change     value added to the parameter.
     * @return centre of the camera.
     */
    private double[] centerAt(final double[] parameters, final int index, final double change) {
        final var view = createView(createCamera(), AdjustedView.PoseKind.ON_SPHERE, 0);
        final var modified = parameters.clone();
        modified[POSE_POSITION + index] += change;
        view.accept(modified);
        return centre(view);
    }

    /**
     * Creates the common parameters of a view, randomly moved from its current state.
     *
     * @param view view.
     * @return all common parameters.
     */
    private double[] randomParameters(final AdjustedView view) {
        final var result = new double[COMMON_LENGTH];
        view.initialParameters(result);
        final var positions = view.getCommonParameterPositions();
        for (final var position : positions) {
            final var max = position < POSE_POSITION ? MAX_INTRINSICS_CHANGE : MAX_INCREMENT;
            result[position] += randomizer.nextDouble(-max, max);
        }
        return result;
    }

    /**
     * Creates a random point in front of the camera.
     *
     * @return coordinates of the point.
     */
    private double[] randomPoint() {
        final var result = new double[SIZE];
        for (var i = 0; i < SIZE; i++) {
            result[i] = randomizer.nextDouble(-MAX_COORDINATE, MAX_COORDINATE);
        }
        return result;
    }

    /**
     * Creates a random symmetric positive definite covariance of all common parameters.
     *
     * @return covariance.
     * @throws AlgebraException if the matrix cannot be created.
     */
    private Matrix randomCovariance() throws AlgebraException {
        final var matrix = new Matrix(COMMON_LENGTH, COMMON_LENGTH);
        for (var i = 0; i < COMMON_LENGTH * COMMON_LENGTH; i++) {
            matrix.setElementAtIndex(i, randomizer.nextDouble(-MAX_COORDINATE, MAX_COORDINATE));
        }
        return matrix.multiplyAndReturnNew(matrix.transposeAndReturnNew());
    }

    /**
     * Gets the position among common parameters of a row of the camera covariance of a free camera.
     *
     * @param row   row of the camera covariance.
     * @param count number of refined intrinsic parameters.
     * @return position among common parameters, or -1 if the row has no parameter.
     */
    private static int commonPosition(final int row, final int count) {
        if (row < AdjustedView.NUM_FREE_POSE_PARAMETERS) {
            return POSE_POSITION + row;
        }
        final var index = row - AdjustedView.NUM_FREE_POSE_PARAMETERS;
        return index < count ? INTRINSICS_POSITION + index : -1;
    }

    /**
     * Creates the function projecting a point with some local parameters, for numerical differentiation.
     *
     * @param view view.
     * @return function of local parameters followed by point coordinates.
     * @throws EvaluationException never.
     */
    private static MultiVariateFunctionEvaluatorListener createFunction(final AdjustedView view)
            throws EvaluationException {
        final var numParameters = view.getCommonParameterPositions().length;
        final var function = mock(MultiVariateFunctionEvaluatorListener.class);
        when(function.getNumberOfVariables()).thenReturn(2);
        doAnswer(invocation -> {
            final var variables = invocation.<double[]>getArgument(0);
            final var result = invocation.<double[]>getArgument(1);
            view.project(Arrays.copyOf(variables, numParameters),
                    Arrays.copyOfRange(variables, numParameters, numParameters + SIZE), result,
                    new double[2 * numParameters], new double[2 * SIZE]);
            return null;
        }).when(function).evaluate(any(), any());
        return function;
    }

    /**
     * Gets the local parameters of a view.
     *
     * @param view       view.
     * @param parameters all common parameters.
     * @return local parameters.
     */
    private static double[] gather(final AdjustedView view, final double[] parameters) {
        return Arrays.stream(view.getCommonParameterPositions()).mapToDouble(position -> parameters[position])
                .toArray();
    }

    /**
     * Creates a view with a given configuration.
     *
     * @param camera camera.
     * @param kind   kind of pose.
     * @param count  number of refined intrinsic parameters.
     * @return view.
     */
    private static AdjustedView createView(
            final EstimatedCamera camera, final AdjustedView.PoseKind kind, final int count) {
        final var view = new AdjustedView(camera);
        view.setIntrinsicsParameters(INTRINSICS_POSITION, count);
        switch (kind) {
            case FREE -> view.setFree(POSE_POSITION);
            case ON_SPHERE -> view.setOnSphere(POSE_POSITION, new InhomogeneousPoint3D(SPHERE_CENTER));
            default -> view.setHeld();
        }
        return view;
    }

    /**
     * Creates the camera used by the tests.
     *
     * @return camera.
     */
    private static EstimatedCamera createCamera() {
        return createCamera(INTRINSICS);
    }

    /**
     * Creates a camera with the pose used by the tests.
     *
     * @param intrinsics intrinsic parameters.
     * @return camera.
     */
    private static EstimatedCamera createCamera(final double[] intrinsics) {
        final var result = new EstimatedCamera();
        result.setId(ID);
        result.setViewId(VIEW_ID);
        result.setQualityScore(QUALITY_SCORE);
        result.setCamera(new PinholeCamera(
                new PinholeCameraIntrinsicParameters(intrinsics[0], intrinsics[1], intrinsics[2], intrinsics[3],
                        intrinsics[4]),
                new MatrixRotation3D(ANGLES[0], ANGLES[1], ANGLES[2]),
                new InhomogeneousPoint3D(CENTER[0], CENTER[1], CENTER[2])));
        return result;
    }

    /**
     * Gets the coordinates of a point.
     *
     * @param point a point.
     * @return its coordinates.
     */
    private static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * Gets the coordinates of the current centre of a view.
     *
     * @param view view.
     * @return coordinates of the centre.
     */
    private static double[] centre(final AdjustedView view) {
        return coordinates(view.getCenter());
    }

    /**
     * Gets the values of intrinsic parameters.
     *
     * @param intrinsics intrinsic parameters.
     * @return focal lengths, principal point and skewness.
     */
    private static double[] values(final PinholeCameraIntrinsicParameters intrinsics) {
        return new double[]{intrinsics.getHorizontalFocalLength(), intrinsics.getVerticalFocalLength(),
                intrinsics.getHorizontalPrincipalPoint(), intrinsics.getVerticalPrincipalPoint(),
                intrinsics.getSkewness()};
    }

    /**
     * Gets the current intrinsic parameters of a view.
     *
     * @param view view.
     * @return values of the intrinsic parameters.
     */
    private static double[] intrinsics(final AdjustedView view) {
        return values(view.getIntrinsics());
    }

    /**
     * Creates intrinsic parameters.
     *
     * @param values focal lengths, principal point and skewness.
     * @return intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters intrinsics(final double[] values) {
        return new PinholeCameraIntrinsicParameters(values[0], values[1], values[2], values[3], values[4]);
    }

    /**
     * Creates a rotation from its matrix.
     *
     * @param matrix 3x3 rotation matrix.
     * @return rotation.
     */
    private static MatrixRotation3D rotationOf(final Matrix matrix) {
        return assertDoesNotThrow(() -> new MatrixRotation3D(matrix));
    }

    /**
     * Projects a point with the current state of a view.
     *
     * @param view   view.
     * @param point  coordinates of the point.
     * @param result array where the image coordinates are stored.
     * @return true if the projection is finite.
     */
    private static boolean project(final AdjustedView view, final double[] point, final double[] result) {
        final var projection = Point2D.create();
        final var finite = view.project(new InhomogeneousPoint3D(point), projection);
        result[0] = projection.getInhomX();
        result[1] = projection.getInhomY();
        return finite;
    }

    /**
     * Projects a point with the initial state of a view.
     *
     * @param view   view.
     * @param point  coordinates of the point.
     * @param result array where the image coordinates are stored.
     * @return true if the projection is finite.
     */
    private static boolean projectInitial(final AdjustedView view, final double[] point, final double[] result) {
        final var projection = Point2D.create();
        final var finite = view.projectInitial(new InhomogeneousPoint3D(point), projection);
        result[0] = projection.getInhomX();
        result[1] = projection.getInhomY();
        return finite;
    }

    /**
     * Computes the distance between two points.
     *
     * @param first  first point.
     * @param second second point.
     * @return distance.
     */
    private static double distance(final double[] first, final double[] second) {
        var sum = 0.0;
        for (var i = 0; i < SIZE; i++) {
            sum += (first[i] - second[i]) * (first[i] - second[i]);
        }
        return Math.sqrt(sum);
    }
}
