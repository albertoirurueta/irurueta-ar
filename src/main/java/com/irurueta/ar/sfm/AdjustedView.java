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
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.AxisRotation3D;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.util.Arrays;

/**
 * State, parameters and projection of the camera of one view during a bundle adjustment.
 * <p>
 * The state of a camera is its rotation {@code R}, its centre {@code C} and its intrinsic parameters, kept in the order
 * horizontal focal length, vertical focal length, horizontal principal point, vertical principal point and skewness.
 * <p>
 * The <i>common parameters</i> of the solver that this view uses, called <i>local parameters</i> here, are its refined
 * intrinsic parameters (none, the first 4, or all 5) followed by its pose parameters: none if the pose is held, 3
 * rotation increments {@code d} and the 3 coordinates of the centre if it is free, or the 3 rotation increments and 2
 * coordinates {@code (t1, t2)} if the centre moves on a sphere. Their positions within the common parameters of the
 * solver are given by {@link #getCommonParameterPositions()}.
 * <p>
 * The rotation of a set of parameters is {@code exp([d]x) R}, and the centre of a camera on a sphere of radius
 * {@code r} around {@code A} is {@code A + r m / |m|}, with {@code m = n0 + t1 e1 + t2 e2}, where {@code n0} is the
 * direction of the current centre and {@code e1} and {@code e2} are orthonormal to it. Increments and sphere
 * coordinates are always relative to the current state, so their initial values are zero.
 * <p>
 * The state is kept in the classes of {@code irurueta-geometry}, and the parameters of the solver in arrays. The
 * projection with derivatives, which the solver calls for every sample, allocates no memory. The projections without
 * derivatives use a {@link PinholeCamera}, built once for each state, which does allocate.
 * <p>
 * Instances are not thread safe.
 */
final class AdjustedView {

    /**
     * Number of intrinsic parameters of a camera.
     */
    static final int NUM_INTRINSICS = 5;

    /**
     * Number of intrinsic parameters refined when skewness is not refined.
     */
    static final int NUM_INTRINSICS_WITHOUT_SKEWNESS = 4;

    /**
     * Number of pose parameters of a free camera.
     */
    static final int NUM_FREE_POSE_PARAMETERS = 6;

    /**
     * Number of pose parameters of a camera on a sphere.
     */
    static final int NUM_SPHERE_POSE_PARAMETERS = 5;

    /**
     * Message of the exception thrown when a camera has non-finite values.
     */
    private static final String NOT_FINITE_MESSAGE = "camera has non-finite values";

    /**
     * Number of coordinates of a 3D point or vector.
     */
    private static final int SIZE = 3;

    /**
     * Number of elements of the derivatives of the centre respect to the sphere coordinates (3 x 2 matrix).
     */
    private static final int CENTER_JACOBIAN_LENGTH = 6;

    /**
     * Number of coordinates of a camera on a sphere.
     */
    private static final int SPHERE_COORDINATES = 2;

    /**
     * Maximum number of local parameters.
     */
    private static final int MAX_LOCAL_PARAMETERS = NUM_INTRINSICS + NUM_FREE_POSE_PARAMETERS;

    /**
     * Size of a covariance that only contains the pose.
     */
    private static final int POSE_COVARIANCE_SIZE = 6;

    /**
     * Size of a covariance that contains the pose and the intrinsic parameters.
     */
    private static final int FULL_COVARIANCE_SIZE = POSE_COVARIANCE_SIZE + NUM_INTRINSICS;

    /**
     * Half.
     */
    private static final double HALF = 0.5;

    /**
     * Position of the horizontal focal length within intrinsic parameters.
     */
    private static final int FX = 0;

    /**
     * Position of the vertical focal length within intrinsic parameters.
     */
    private static final int FY = 1;

    /**
     * Position of the horizontal principal point within intrinsic parameters.
     */
    private static final int PX = 2;

    /**
     * Position of the vertical principal point within intrinsic parameters.
     */
    private static final int PY = 3;

    /**
     * Position of the skewness within intrinsic parameters.
     */
    private static final int SKEW = 4;

    /**
     * ID of the input camera.
     */
    private final String id;

    /**
     * View id of the input camera.
     */
    private final int viewId;

    /**
     * Quality score of the input camera.
     */
    private final double qualityScore;

    /**
     * Untouched copy of the input camera.
     */
    private final PinholeCamera inputCamera;

    /**
     * Initial rotation.
     */
    private final MatrixRotation3D initialRotation = new MatrixRotation3D();

    /**
     * Initial camera centre.
     */
    private final InhomogeneousPoint3D initialCenter = new InhomogeneousPoint3D();

    /**
     * Initial intrinsic parameters.
     */
    private final PinholeCameraIntrinsicParameters initialIntrinsics = new PinholeCameraIntrinsicParameters();

    /**
     * Current rotation.
     */
    private final MatrixRotation3D rotation = new MatrixRotation3D();

    /**
     * Current camera centre.
     */
    private final InhomogeneousPoint3D center = new InhomogeneousPoint3D();

    /**
     * Current intrinsic parameters.
     */
    private final PinholeCameraIntrinsicParameters intrinsics = new PinholeCameraIntrinsicParameters();

    /**
     * Centre of the sphere where the camera centre moves.
     */
    private final InhomogeneousPoint3D sphereCenter = new InhomogeneousPoint3D();

    /**
     * Direction from the centre of the sphere to the current camera centre.
     */
    private final double[] direction = new double[SIZE];

    /**
     * First unit vector orthogonal to the direction.
     */
    private final double[] tangent1 = new double[SIZE];

    /**
     * Second unit vector orthogonal to the direction and to the first one.
     */
    private final double[] tangent2 = new double[SIZE];

    /**
     * Derivatives of the centre respect to the sphere coordinates (3 x 2, by rows) of the last accepted adjustment,
     * used to propagate its covariance.
     */
    private final double[] covarianceCenterJacobian = new double[CENTER_JACOBIAN_LENGTH];

    /**
     * Local parameters for which the cached values were computed.
     */
    private final double[] cachedParameters = new double[MAX_LOCAL_PARAMETERS];

    /**
     * Rotation of the cached parameters.
     */
    private final Matrix cachedRotation = newMatrix();

    /**
     * Left Jacobian of the exponential map at the increment of the cached parameters.
     */
    private final Matrix cachedLeftJacobian = newMatrix();

    /**
     * Camera centre of the cached parameters.
     */
    private final InhomogeneousPoint3D cachedCenter = new InhomogeneousPoint3D();

    /**
     * Intrinsic parameters of the cached parameters.
     */
    private final PinholeCameraIntrinsicParameters cachedIntrinsics = new PinholeCameraIntrinsicParameters();

    /**
     * Derivatives of the centre respect to the sphere coordinates (3 x 2, by rows) at the cached parameters.
     */
    private final double[] cachedCenterJacobian = new double[CENTER_JACOBIAN_LENGTH];

    /**
     * Work array for a rotation increment.
     */
    private final double[] increment = new double[SIZE];

    /**
     * Rotation of an increment.
     */
    private final AxisRotation3D incrementRotation = new AxisRotation3D();

    /**
     * Work matrix for the rotation of an increment.
     */
    private final Matrix incrementMatrix = newMatrix();

    /**
     * Work matrix for the current rotation.
     */
    private final Matrix currentRotationMatrix = newMatrix();

    /**
     * Work point in camera coordinates.
     */
    private final InhomogeneousPoint3D cameraPoint = new InhomogeneousPoint3D();

    /**
     * Work array for the derivatives of both image coordinates respect to the point in camera coordinates (2 x 3).
     */
    private final double[] projectionJacobian = new double[2 * SIZE];

    /**
     * Work array where local parameters are gathered from all common parameters.
     */
    private final double[] localParameters = new double[MAX_LOCAL_PARAMETERS];

    /**
     * How the pose is treated.
     */
    private PoseKind poseKind = PoseKind.HELD;

    /**
     * Position of the first pose parameter within the common parameters.
     */
    private int posePosition;

    /**
     * Position of the first intrinsic parameter within the common parameters.
     */
    private int intrinsicsPosition;

    /**
     * Number of refined intrinsic parameters.
     */
    private int numIntrinsicsParameters;

    /**
     * Positions of the local parameters within the common parameters.
     */
    private int[] commonParameterPositions = new int[0];

    /**
     * Radius of the sphere where the camera centre moves.
     */
    private double radius;

    /**
     * True if cached values correspond to the cached parameters.
     */
    private boolean cacheValid;

    /**
     * Camera with the current state, or null if it has not been built since the state last changed.
     */
    private PinholeCamera currentCamera;

    /**
     * Camera with the initial state, or null if it has not been built yet.
     */
    private PinholeCamera initialCamera;

    /**
     * Constructor. The pose is held and the intrinsic parameters are fixed. The provided camera is not modified.
     *
     * @param camera input camera.
     * @throws IllegalArgumentException if the camera is null, has no pinhole camera, cannot be decomposed or has
     *                                  non-finite values.
     */
    AdjustedView(final EstimatedCamera camera) {
        if (camera == null || camera.getCamera() == null) {
            throw new IllegalArgumentException("a camera is required");
        }

        id = camera.getId();
        viewId = camera.getViewId();
        qualityScore = camera.getQualityScore();
        inputCamera = camera.getCamera().copy();
        decompose(inputCamera.copy());
        restoreInitialState();
    }

    /**
     * Gets the view id of the camera.
     *
     * @return view id.
     */
    int getViewId() {
        return viewId;
    }

    /**
     * Gets how the pose is treated.
     *
     * @return kind of pose.
     */
    PoseKind getPoseKind() {
        return poseKind;
    }

    /**
     * Keeps the pose as it is, so that it has no parameters.
     */
    void setHeld() {
        poseKind = PoseKind.HELD;
        updatePositions();
    }

    /**
     * Refines the rotation and the centre of the camera, with 6 parameters.
     *
     * @param position position of the first pose parameter within the common parameters.
     */
    void setFree(final int position) {
        poseKind = PoseKind.FREE;
        posePosition = position;
        updatePositions();
    }

    /**
     * Refines the rotation and the centre of the camera, which keeps its distance to the centre of a sphere, with 5
     * parameters.
     *
     * @param position position of the first pose parameter within the common parameters.
     * @param around   centre of the sphere. It is copied.
     * @throws IllegalArgumentException if the camera centre is the centre of the sphere, or their distance is not
     *                                  finite.
     */
    void setOnSphere(final int position, final Point3D around) {
        final var distance = center.distanceTo(around);
        if (!Double.isFinite(distance) || distance <= 0.0) {
            throw new IllegalArgumentException("the camera centre must be away from the centre of the sphere");
        }

        poseKind = PoseKind.ON_SPHERE;
        posePosition = position;
        sphereCenter.setInhomogeneousCoordinates(around.getInhomX(), around.getInhomY(), around.getInhomZ());
        radius = distance;
        prepareSphere();
        updatePositions();
    }

    /**
     * Sets which intrinsic parameters are refined, and where they are within the common parameters. Several views can
     * share the same positions.
     *
     * @param position position of the first intrinsic parameter within the common parameters.
     * @param count    number of refined intrinsic parameters: 0 if they are fixed, 4 without skewness or 5 with it.
     * @throws IllegalArgumentException if count is not 0, 4 or 5.
     */
    void setIntrinsicsParameters(final int position, final int count) {
        if (count != 0 && count != NUM_INTRINSICS_WITHOUT_SKEWNESS && count != NUM_INTRINSICS) {
            throw new IllegalArgumentException("the number of intrinsic parameters must be 0, 4 or 5");
        }

        intrinsicsPosition = position;
        numIntrinsicsParameters = count;
        updatePositions();
    }

    /**
     * Gets the positions of the local parameters within the common parameters. The same array is returned until the
     * pose or the intrinsic parameters are configured again, and it must not be modified.
     *
     * @return positions of the local parameters, empty if this view has none.
     */
    int[] getCommonParameterPositions() {
        return commonParameterPositions;
    }

    /**
     * Writes the initial values of the local parameters of the current state: current intrinsic parameters, null
     * rotation increment and current centre, or null sphere coordinates.
     *
     * @param commonParams all common parameters, where only the positions of this view are written.
     */
    void initialParameters(final double[] commonParams) {
        writeIntrinsics(intrinsics, commonParams, intrinsicsPosition, numIntrinsicsParameters);
        if (poseKind != PoseKind.HELD) {
            Arrays.fill(commonParams, posePosition, posePosition + numPoseParameters(), 0.0);
        }
        if (poseKind == PoseKind.FREE) {
            for (var i = 0; i < SIZE; i++) {
                commonParams[posePosition + SIZE + i] = center.getInhomogeneousCoordinate(i);
            }
        }
    }

    /**
     * Gets the current camera centre.
     *
     * @return a copy of the centre.
     */
    Point3D getCenter() {
        return new InhomogeneousPoint3D(center);
    }

    /**
     * Gets the current camera centre without creating any object.
     *
     * @param result point where the centre is stored.
     */
    void getCenter(final Point3D result) {
        result.setInhomogeneousCoordinates(center.getInhomX(), center.getInhomY(), center.getInhomZ());
    }

    /**
     * Gets the initial camera centre, the one of the input camera.
     *
     * @return a copy of the initial centre.
     */
    Point3D getInitialCenter() {
        return new InhomogeneousPoint3D(initialCenter);
    }

    /**
     * Moves the current camera centre along the line that joins it with a fixed position, multiplying its distance to
     * that position by a factor. The rotation is not changed, so that scaling all centres and points around the same
     * position by the same factor keeps every projection.
     *
     * @param around fixed position. It is not modified.
     * @param factor factor applied to the distance.
     */
    void scaleCenter(final Point3D around, final double factor) {
        for (var i = 0; i < SIZE; i++) {
            final var origin = around.getInhomogeneousCoordinate(i);
            center.setInhomogeneousCoordinate(i, origin + factor * (center.getInhomogeneousCoordinate(i) - origin));
        }
        invalidate();
    }

    /**
     * Gets the current intrinsic parameters.
     *
     * @return a copy of the intrinsic parameters.
     */
    PinholeCameraIntrinsicParameters getIntrinsics() {
        return new PinholeCameraIntrinsicParameters(intrinsics);
    }

    /**
     * Gets the initial intrinsic parameters, the ones of the input camera.
     *
     * @return a copy of the initial intrinsic parameters.
     */
    PinholeCameraIntrinsicParameters getInitialIntrinsics() {
        return new PinholeCameraIntrinsicParameters(initialIntrinsics);
    }

    /**
     * Sets the current intrinsic parameters, as needed to start from intrinsic parameters shared by several views.
     *
     * @param values intrinsic parameters. They are copied.
     */
    void setIntrinsics(final PinholeCameraIntrinsicParameters values) {
        copyIntrinsics(values, intrinsics);
        invalidate();
    }

    /**
     * Projects a point with the given local parameters, and computes the derivatives of the projection.
     *
     * @param commonParams   values of the local parameters, in the order of {@link #getCommonParameterPositions()}.
     * @param point          inhomogeneous coordinates of the point, of length 3.
     * @param result         array of length 2 where the image coordinates are stored.
     * @param commonJacobian array where the derivatives respect to the local parameters are stored by rows: first
     *                       those of the horizontal image coordinate, then those of the vertical one. Its length must
     *                       be at least twice the number of local parameters.
     * @param pointJacobian  array of length 6 where the derivatives respect to the point are stored by rows.
     * @return true if the projection is finite, false otherwise.
     */
    boolean project(
            final double[] commonParams, final double[] point, final double[] result, final double[] commonJacobian,
            final double[] pointJacobian) {
        update(commonParams);
        final var finite = projectPoint(point, result);
        derivatives(commonJacobian, pointJacobian);
        return finite;
    }

    /**
     * Projects a point with the current state.
     *
     * @param point  point to be projected. It is not modified.
     * @param result point where the image coordinates are stored.
     * @return true if the projection is finite, false otherwise, as happens with a point at the camera centre.
     */
    boolean project(final Point3D point, final Point2D result) {
        if (currentCamera == null) {
            currentCamera = createCamera(intrinsics, rotation, center);
        }
        return projectWith(currentCamera, center, point, result);
    }

    /**
     * Projects a point with the initial state, the one of the input camera.
     *
     * @param point  point to be projected. It is not modified.
     * @param result point where the image coordinates are stored.
     * @return true if the projection is finite, false otherwise, as happens with a point at the camera centre.
     */
    boolean projectInitial(final Point3D point, final Point2D result) {
        if (initialCamera == null) {
            initialCamera = createCamera(initialIntrinsics, initialRotation, initialCenter);
        }
        return projectWith(initialCamera, initialCenter, point, result);
    }

    /**
     * Makes the adjusted parameters the current state. Afterwards rotation increments and sphere coordinates are
     * relative to the new state, so the same parameters must not be accepted again.
     *
     * @param commonParams all common parameters, or a longer array starting with them.
     */
    void accept(final double[] commonParams) {
        final var positions = commonParameterPositions;
        for (var i = 0; i < positions.length; i++) {
            localParameters[i] = commonParams[positions[i]];
        }
        update(localParameters);

        copyIntrinsics(cachedIntrinsics, intrinsics);
        if (poseKind != PoseKind.HELD) {
            final var offset = numIntrinsicsParameters;
            // a null increment keeps the values exactly, without rounding errors
            if (!isZero(localParameters, offset, SIZE)) {
                // the rotation keeps a reference to the matrix it is given
                setRotation(rotation, new Matrix(cachedRotation));
            }
            if (poseKind == PoseKind.FREE) {
                copyCoordinates(cachedCenter, center);
            } else {
                if (!isZero(localParameters, offset + SIZE, SPHERE_COORDINATES)) {
                    copyCoordinates(cachedCenter, center);
                }
                prepareSphere();
                // the covariance of the adjustment refers to the basis that has just been replaced
                System.arraycopy(cachedCenterJacobian, 0, covarianceCenterJacobian, 0, CENTER_JACOBIAN_LENGTH);
            }
        }
        invalidate();
    }

    /**
     * Restores the initial state, keeping the configuration of parameters.
     */
    void reset() {
        restoreInitialState();
        if (poseKind == PoseKind.ON_SPHERE) {
            prepareSphere();
        }
        invalidate();
    }

    /**
     * Creates a camera with the current state, and the id, view id and quality score of the input one. If neither the
     * pose nor the intrinsic parameters have changed, its pinhole camera is an exact copy of the input one. It has no
     * covariance.
     *
     * @return a new camera.
     */
    EstimatedCamera toCamera() {
        final var result = new EstimatedCamera();
        result.setId(id);
        result.setViewId(viewId);
        result.setQualityScore(qualityScore);

        if (rotation.getInternalMatrix().equals(initialRotation.getInternalMatrix())
                && center.equals(initialCenter, 0.0)
                && Arrays.equals(intrinsicsArray(intrinsics), intrinsicsArray(initialIntrinsics))) {
            result.setCamera(inputCamera.copy());
        } else {
            result.setCamera(createCamera(intrinsics, rotation, center));
        }
        return result;
    }

    /**
     * Computes the covariance of the camera from the covariance of the common parameters of the last accepted
     * adjustment. Rows and columns are 3 rotation increments, 3 centre coordinates and, only if intrinsic parameters
     * are refined, the 5 intrinsic parameters. Those of a held pose, and of a skewness that is not refined, are zero.
     *
     * @param commonCovar covariance of all common parameters.
     * @param variance    residual variance by which the covariance is multiplied.
     * @return an exactly symmetric 6 x 6 or 11 x 11 matrix, or null if this view has no parameters.
     */
    Matrix covariance(final Matrix commonCovar, final double variance) {
        final var positions = commonParameterPositions;
        final var numParameters = positions.length;
        if (numParameters == 0) {
            return null;
        }

        try {
            final var local = new Matrix(numParameters, numParameters);
            for (var row = 0; row < numParameters; row++) {
                for (var column = 0; column < numParameters; column++) {
                    local.setElementAt(row, column, commonCovar.getElementAt(positions[row], positions[column]));
                }
            }

            final var transformation = createCovarianceTransformation();
            final var product = transformation.multiplyAndReturnNew(local)
                    .multiplyAndReturnNew(transformation.transposeAndReturnNew());
            final var result = product.addAndReturnNew(product.transposeAndReturnNew());
            result.multiplyByScalar(HALF * variance);
            return result;
        } catch (final AlgebraException e) {
            // never happens, because sizes are consistent
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates the derivatives of the values of the camera covariance respect to the local parameters.
     *
     * @return matrix with as many rows as the camera covariance and as many columns as local parameters.
     * @throws AlgebraException never, because there is at least one local parameter.
     */
    private Matrix createCovarianceTransformation() throws AlgebraException {
        final var size = numIntrinsicsParameters > 0 ? FULL_COVARIANCE_SIZE : POSE_COVARIANCE_SIZE;
        final var result = new Matrix(size, commonParameterPositions.length);

        for (var i = 0; i < numIntrinsicsParameters; i++) {
            result.setElementAt(POSE_COVARIANCE_SIZE + i, i, 1.0);
        }

        final var offset = numIntrinsicsParameters;
        if (poseKind != PoseKind.HELD) {
            for (var i = 0; i < SIZE; i++) {
                result.setElementAt(i, offset + i, 1.0);
            }
        }
        if (poseKind == PoseKind.FREE) {
            for (var i = SIZE; i < NUM_FREE_POSE_PARAMETERS; i++) {
                result.setElementAt(i, offset + i, 1.0);
            }
        } else if (poseKind == PoseKind.ON_SPHERE) {
            for (var row = 0; row < SIZE; row++) {
                for (var column = 0; column < SPHERE_COORDINATES; column++) {
                    result.setElementAt(SIZE + row, offset + SIZE + column,
                            covarianceCenterJacobian[SPHERE_COORDINATES * row + column]);
                }
            }
        }
        return result;
    }

    /**
     * Decomposes a camera to obtain the initial state.
     *
     * @param camera camera to be decomposed, which is modified.
     * @throws IllegalArgumentException if the camera cannot be decomposed or has non-finite values.
     */
    private void decompose(final PinholeCamera camera) {
        final var matrix = camera.getInternalMatrix();
        if (!isFinite(matrix.getBuffer())) {
            throw new IllegalArgumentException(NOT_FINITE_MESSAGE);
        }

        try {
            camera.decompose();

            final var rotationMatrix = camera.getCameraRotation().asInhomogeneousMatrix();
            if (!isFinite(rotationMatrix.getBuffer())) {
                throw new IllegalArgumentException(NOT_FINITE_MESSAGE);
            }
            setRotation(initialRotation, rotationMatrix);

            // decompose obtains the centre with a singular value decomposition, which is only accurate to about 1e-8.
            // Solving it from the 3x3 block of the matrix is accurate enough to tell whether two centres are the same
            final var cameraCenter = camera.computeCameraCenterFiniteCamera();
            initialCenter.setInhomogeneousCoordinates(
                    cameraCenter.getInhomX(), cameraCenter.getInhomY(), cameraCenter.getInhomZ());

            copyIntrinsics(camera.getIntrinsicParameters(), initialIntrinsics);
        } catch (final CameraException | NotAvailableException e) {
            throw new IllegalArgumentException("camera cannot be decomposed", e);
        }

        if (initialCenter.isAtInfinity() || !isFinite(intrinsicsArray(initialIntrinsics))) {
            throw new IllegalArgumentException(NOT_FINITE_MESSAGE);
        }
        if (initialIntrinsics.getHorizontalFocalLength() == 0.0 || initialIntrinsics.getVerticalFocalLength() == 0.0) {
            throw new IllegalArgumentException("camera cannot be decomposed: null focal length");
        }
    }

    /**
     * Copies the initial state into the current one.
     */
    private void restoreInitialState() {
        rotation.fromRotation(initialRotation);
        copyCoordinates(initialCenter, center);
        copyIntrinsics(initialIntrinsics, intrinsics);
    }

    /**
     * Discards everything that was computed from the current state.
     */
    private void invalidate() {
        cacheValid = false;
        currentCamera = null;
    }

    /**
     * Gets the number of pose parameters.
     *
     * @return number of pose parameters.
     */
    private int numPoseParameters() {
        return switch (poseKind) {
            case HELD -> 0;
            case FREE -> NUM_FREE_POSE_PARAMETERS;
            case ON_SPHERE -> NUM_SPHERE_POSE_PARAMETERS;
        };
    }

    /**
     * Updates the positions of the local parameters after a change of configuration.
     */
    private void updatePositions() {
        final var numPose = numPoseParameters();
        commonParameterPositions = new int[numIntrinsicsParameters + numPose];
        for (var i = 0; i < numIntrinsicsParameters; i++) {
            commonParameterPositions[i] = intrinsicsPosition + i;
        }
        for (var i = 0; i < numPose; i++) {
            commonParameterPositions[numIntrinsicsParameters + i] = posePosition + i;
        }
        cacheValid = false;
    }

    /**
     * Computes the direction of the current centre from the centre of the sphere and two unit vectors orthogonal to
     * it, and the derivatives of the centre at null sphere coordinates.
     */
    private void prepareSphere() {
        final var length = center.distanceTo(sphereCenter);
        for (var i = 0; i < SIZE; i++) {
            direction[i] = (center.getInhomogeneousCoordinate(i) - sphereCenter.getInhomogeneousCoordinate(i))
                    / length;
        }

        // the axis most orthogonal to the direction gives a well conditioned cross product
        var axis = 0;
        for (var i = 1; i < SIZE; i++) {
            if (Math.abs(direction[i]) < Math.abs(direction[axis])) {
                axis = i;
            }
        }
        final var next = (axis + 1) % SIZE;
        final var last = (axis + 2) % SIZE;
        tangent1[axis] = 0.0;
        tangent1[next] = direction[last];
        tangent1[last] = -direction[next];
        final var norm = Math.hypot(direction[next], direction[last]);
        for (var i = 0; i < SIZE; i++) {
            tangent1[i] /= norm;
        }

        try {
            Utils.crossProduct(direction, tangent1, tangent2);
        } catch (final WrongSizeException e) {
            // never happens, because all of them have length 3
            throw new IllegalStateException(e);
        }

        for (var i = 0; i < SIZE; i++) {
            covarianceCenterJacobian[SPHERE_COORDINATES * i] = radius * tangent1[i];
            covarianceCenterJacobian[SPHERE_COORDINATES * i + 1] = radius * tangent2[i];
        }
    }

    /**
     * Computes the cached values of some local parameters, unless they are already cached.
     *
     * @param parameters values of the local parameters. Only as many as this view has are read.
     */
    private void update(final double[] parameters) {
        final var numParameters = commonParameterPositions.length;
        if (cacheValid && Arrays.equals(cachedParameters, 0, numParameters, parameters, 0, numParameters)) {
            return;
        }

        System.arraycopy(parameters, 0, cachedParameters, 0, numParameters);
        copyIntrinsics(intrinsics, cachedIntrinsics);
        readIntrinsics(parameters, 0, numIntrinsicsParameters, cachedIntrinsics);

        if (poseKind == PoseKind.HELD) {
            rotation.asInhomogeneousMatrix(cachedRotation);
            copyCoordinates(center, cachedCenter);
        } else {
            System.arraycopy(parameters, numIntrinsicsParameters, increment, 0, SIZE);
            updateRotation();
            RotationIncrement.leftJacobian(increment, cachedLeftJacobian);

            final var offset = numIntrinsicsParameters + SIZE;
            if (poseKind == PoseKind.FREE) {
                cachedCenter.setInhomogeneousCoordinates(
                        parameters[offset], parameters[offset + 1], parameters[offset + 2]);
            } else {
                updateSphereCenter(parameters[offset], parameters[offset + 1]);
            }
        }
        cacheValid = true;
    }

    /**
     * Computes the cached rotation, the one of the increment applied to the current rotation.
     */
    private void updateRotation() {
        // Quaternion.rotationVectorToMatrixRotation is not used because it ignores angles up to 1e-7
        incrementRotation.setAxisAndRotation(increment[0], increment[1], increment[2], Utils.normF(increment));
        incrementRotation.asInhomogeneousMatrix(incrementMatrix);
        rotation.asInhomogeneousMatrix(currentRotationMatrix);
        try {
            incrementMatrix.multiply(currentRotationMatrix, cachedRotation);
        } catch (final WrongSizeException e) {
            // never happens, because all of them are 3x3
            throw new IllegalStateException(e);
        }
    }

    /**
     * Computes the cached centre, and its derivatives, of a camera on a sphere.
     *
     * @param t1 first sphere coordinate.
     * @param t2 second sphere coordinate.
     */
    private void updateSphereCenter(final double t1, final double t2) {
        // direction and tangents are orthonormal, so this is the norm of direction + t1 tangent1 + t2 tangent2
        final var norm = Math.sqrt(1.0 + t1 * t1 + t2 * t2);
        final var scale = radius / norm;
        for (var i = 0; i < SIZE; i++) {
            final var n = (direction[i] + t1 * tangent1[i] + t2 * tangent2[i]) / norm;
            cachedCenter.setInhomogeneousCoordinate(i, sphereCenter.getInhomogeneousCoordinate(i) + radius * n);
            // n' tangent_k = t_k / norm
            cachedCenterJacobian[SPHERE_COORDINATES * i] = scale * (tangent1[i] - n * t1 / norm);
            cachedCenterJacobian[SPHERE_COORDINATES * i + 1] = scale * (tangent2[i] - n * t2 / norm);
        }
    }

    /**
     * Projects a point with the cached values, keeping the point in camera coordinates in {@link #cameraPoint}.
     *
     * @param point  inhomogeneous coordinates of the point, of length 3.
     * @param result array where the image coordinates are stored.
     * @return true if the projection is finite, false otherwise.
     */
    private boolean projectPoint(final double[] point, final double[] result) {
        final var x = point[0] - cachedCenter.getInhomX();
        final var y = point[1] - cachedCenter.getInhomY();
        final var z = point[2] - cachedCenter.getInhomZ();
        for (var row = 0; row < SIZE; row++) {
            cameraPoint.setInhomogeneousCoordinate(row, cachedRotation.getElementAt(row, 0) * x
                    + cachedRotation.getElementAt(row, 1) * y + cachedRotation.getElementAt(row, 2) * z);
        }

        final var a = cameraPoint.getInhomX() / cameraPoint.getInhomZ();
        final var b = cameraPoint.getInhomY() / cameraPoint.getInhomZ();
        result[0] = cachedIntrinsics.getHorizontalFocalLength() * a + cachedIntrinsics.getSkewness() * b
                + cachedIntrinsics.getHorizontalPrincipalPoint();
        result[1] = cachedIntrinsics.getVerticalFocalLength() * b + cachedIntrinsics.getVerticalPrincipalPoint();
        return Double.isFinite(result[0]) && Double.isFinite(result[1]);
    }

    /**
     * Computes the derivatives of the last projection done with the cached values.
     *
     * @param commonJacobian derivatives respect to the local parameters, 2 rows.
     * @param pointJacobian  derivatives respect to the point, 2 x 3.
     */
    private void derivatives(final double[] commonJacobian, final double[] pointJacobian) {
        final var q1 = cameraPoint.getInhomX();
        final var q2 = cameraPoint.getInhomY();
        final var q3 = cameraPoint.getInhomZ();
        final var a = q1 / q3;
        final var b = q2 / q3;
        final var fx = cachedIntrinsics.getHorizontalFocalLength();
        final var fy = cachedIntrinsics.getVerticalFocalLength();
        final var skew = cachedIntrinsics.getSkewness();

        projectionJacobian[0] = fx / q3;
        projectionJacobian[1] = skew / q3;
        projectionJacobian[2] = -(fx * a + skew * b) / q3;
        projectionJacobian[SIZE] = 0.0;
        projectionJacobian[SIZE + 1] = fy / q3;
        projectionJacobian[SIZE + 2] = -fy * b / q3;

        final var numParameters = commonParameterPositions.length;
        for (var row = 0; row < 2; row++) {
            final var g0 = projectionJacobian[SIZE * row];
            final var g1 = projectionJacobian[SIZE * row + 1];
            final var g2 = projectionJacobian[SIZE * row + 2];

            // derivatives respect to the point: J_q R
            for (var column = 0; column < SIZE; column++) {
                pointJacobian[SIZE * row + column] = g0 * cachedRotation.getElementAt(0, column)
                        + g1 * cachedRotation.getElementAt(1, column) + g2 * cachedRotation.getElementAt(2, column);
            }

            final var rowOffset = numParameters * row;
            intrinsicsDerivatives(row, a, b, commonJacobian, rowOffset);
            if (poseKind != PoseKind.HELD) {
                poseDerivatives(g2 * q2 - g1 * q3, g0 * q3 - g2 * q1, g1 * q1 - g0 * q2,
                        pointJacobian, SIZE * row, commonJacobian, rowOffset + numIntrinsicsParameters);
            }
        }
    }

    /**
     * Writes the derivatives of one image coordinate respect to the refined intrinsic parameters.
     *
     * @param row            0 for the horizontal coordinate, 1 for the vertical one.
     * @param a              first normalized coordinate of the point.
     * @param b              second normalized coordinate of the point.
     * @param commonJacobian array where derivatives are stored.
     * @param offset         position of the first intrinsic parameter within the array.
     */
    private void intrinsicsDerivatives(
            final int row, final double a, final double b, final double[] commonJacobian, final int offset) {
        if (numIntrinsicsParameters == 0) {
            return;
        }

        final var horizontal = row == 0;
        commonJacobian[offset + FX] = horizontal ? a : 0.0;
        commonJacobian[offset + FY] = horizontal ? 0.0 : b;
        commonJacobian[offset + PX] = horizontal ? 1.0 : 0.0;
        commonJacobian[offset + PY] = horizontal ? 0.0 : 1.0;
        if (numIntrinsicsParameters == NUM_INTRINSICS) {
            commonJacobian[offset + SKEW] = horizontal ? b : 0.0;
        }
    }

    /**
     * Writes the derivatives of one image coordinate respect to the pose parameters.
     *
     * @param m0             first element of {@code -J_q [q]x}.
     * @param m1             second element of {@code -J_q [q]x}.
     * @param m2             third element of {@code -J_q [q]x}.
     * @param pointJacobian  derivatives respect to the point, which are the opposite of those respect to the centre.
     * @param pointOffset    position of the row of the coordinate within the point derivatives.
     * @param commonJacobian array where derivatives are stored.
     * @param offset         position of the first pose parameter within the array.
     */
    private void poseDerivatives(
            final double m0, final double m1, final double m2, final double[] pointJacobian, final int pointOffset,
            final double[] commonJacobian, final int offset) {
        for (var column = 0; column < SIZE; column++) {
            commonJacobian[offset + column] = m0 * cachedLeftJacobian.getElementAt(0, column)
                    + m1 * cachedLeftJacobian.getElementAt(1, column)
                    + m2 * cachedLeftJacobian.getElementAt(2, column);
        }

        if (poseKind == PoseKind.FREE) {
            for (var column = 0; column < SIZE; column++) {
                commonJacobian[offset + SIZE + column] = -pointJacobian[pointOffset + column];
            }
        } else {
            for (var column = 0; column < SPHERE_COORDINATES; column++) {
                var value = 0.0;
                for (var i = 0; i < SIZE; i++) {
                    value -= pointJacobian[pointOffset + i] * cachedCenterJacobian[SPHERE_COORDINATES * i + column];
                }
                commonJacobian[offset + SIZE + column] = value;
            }
        }
    }

    /**
     * Creates a 3x3 matrix.
     *
     * @return a new matrix filled with zeros.
     */
    private static Matrix newMatrix() {
        try {
            return new Matrix(SIZE, SIZE);
        } catch (final WrongSizeException e) {
            // never happens, because the size is positive
            throw new IllegalStateException(e);
        }
    }

    /**
     * Sets the matrix of a rotation, without checking how orthonormal it is.
     *
     * @param rotation rotation to be set.
     * @param matrix   finite 3x3 rotation matrix, which the rotation keeps.
     */
    private static void setRotation(final MatrixRotation3D rotation, final Matrix matrix) {
        try {
            rotation.fromInhomogeneousMatrix(matrix, Double.POSITIVE_INFINITY);
        } catch (final InvalidRotationMatrixException e) {
            // never happens, because the matrix is 3x3 and finite
            throw new IllegalStateException(e);
        }
    }

    /**
     * Creates a camera that does not share any object with the given ones.
     *
     * @param intrinsics intrinsic parameters.
     * @param rotation   rotation.
     * @param center     camera centre.
     * @return a new camera.
     */
    private static PinholeCamera createCamera(
            final PinholeCameraIntrinsicParameters intrinsics, final MatrixRotation3D rotation,
            final InhomogeneousPoint3D center) {
        return new PinholeCamera(new PinholeCameraIntrinsicParameters(intrinsics), new MatrixRotation3D(rotation),
                new InhomogeneousPoint3D(center));
    }

    /**
     * Projects a point with a camera.
     *
     * @param camera camera.
     * @param center centre of the camera.
     * @param point  point to be projected.
     * @param result point where the image coordinates are stored.
     * @return true if the projection is finite, false otherwise.
     */
    private static boolean projectWith(
            final PinholeCamera camera, final Point3D center, final Point3D point, final Point2D result) {
        // rounding errors of the camera matrix could give a finite projection to the centre, which has none
        if (point.equals(center, 0.0)) {
            return false;
        }
        camera.project(point, result);
        return Double.isFinite(result.getInhomX()) && Double.isFinite(result.getInhomY());
    }

    /**
     * Copies the coordinates of a point.
     *
     * @param source point to be copied.
     * @param result point where the coordinates are stored.
     */
    private static void copyCoordinates(final InhomogeneousPoint3D source, final InhomogeneousPoint3D result) {
        result.setInhomogeneousCoordinates(source.getInhomX(), source.getInhomY(), source.getInhomZ());
    }

    /**
     * Copies intrinsic parameters.
     *
     * @param source parameters to be copied.
     * @param result parameters where they are stored.
     */
    private static void copyIntrinsics(
            final PinholeCameraIntrinsicParameters source, final PinholeCameraIntrinsicParameters result) {
        result.setHorizontalFocalLength(source.getHorizontalFocalLength());
        result.setVerticalFocalLength(source.getVerticalFocalLength());
        result.setHorizontalPrincipalPoint(source.getHorizontalPrincipalPoint());
        result.setVerticalPrincipalPoint(source.getVerticalPrincipalPoint());
        result.setSkewness(source.getSkewness());
    }

    /**
     * Writes intrinsic parameters into their positions within the parameters of the solver.
     *
     * @param source     intrinsic parameters.
     * @param parameters parameters of the solver.
     * @param offset     position of the first intrinsic parameter.
     * @param count      number of intrinsic parameters to write, starting with the horizontal focal length.
     */
    private static void writeIntrinsics(
            final PinholeCameraIntrinsicParameters source, final double[] parameters, final int offset,
            final int count) {
        for (var i = 0; i < count; i++) {
            parameters[offset + i] = switch (i) {
                case FX -> source.getHorizontalFocalLength();
                case FY -> source.getVerticalFocalLength();
                case PX -> source.getHorizontalPrincipalPoint();
                case PY -> source.getVerticalPrincipalPoint();
                default -> source.getSkewness();
            };
        }
    }

    /**
     * Reads intrinsic parameters from their positions within the parameters of the solver.
     *
     * @param parameters parameters of the solver.
     * @param offset     position of the first intrinsic parameter.
     * @param count      number of intrinsic parameters to read, starting with the horizontal focal length. The
     *                   remaining ones are not modified.
     * @param result     intrinsic parameters.
     */
    private static void readIntrinsics(
            final double[] parameters, final int offset, final int count,
            final PinholeCameraIntrinsicParameters result) {
        for (var i = 0; i < count; i++) {
            final var value = parameters[offset + i];
            switch (i) {
                case FX -> result.setHorizontalFocalLength(value);
                case FY -> result.setVerticalFocalLength(value);
                case PX -> result.setHorizontalPrincipalPoint(value);
                case PY -> result.setVerticalPrincipalPoint(value);
                default -> result.setSkewness(value);
            }
        }
    }

    /**
     * Gets intrinsic parameters in the order of the parameters of the solver.
     *
     * @param intrinsics intrinsic parameters.
     * @return a new array of length 5.
     */
    private static double[] intrinsicsArray(final PinholeCameraIntrinsicParameters intrinsics) {
        final var result = new double[NUM_INTRINSICS];
        writeIntrinsics(intrinsics, result, 0, NUM_INTRINSICS);
        return result;
    }

    /**
     * Indicates whether all values are finite.
     *
     * @param values values to be checked.
     * @return true if all of them are finite, false otherwise.
     */
    private static boolean isFinite(final double[] values) {
        return Arrays.stream(values).allMatch(Double::isFinite);
    }

    /**
     * Indicates whether a range of values is zero.
     *
     * @param values values to be checked.
     * @param from   first position of the range.
     * @param length length of the range.
     * @return true if all values of the range are zero, false otherwise.
     */
    private static boolean isZero(final double[] values, final int from, final int length) {
        return Arrays.stream(values, from, from + length).allMatch(value -> value == 0.0);
    }

    /**
     * How the pose of a camera is treated.
     */
    enum PoseKind {
        /**
         * The pose is kept as it is.
         */
        HELD,

        /**
         * Rotation and centre are refined.
         */
        FREE,

        /**
         * Rotation and centre are refined, keeping the distance of the centre to the centre of a sphere.
         */
        ON_SPHERE
    }
}
