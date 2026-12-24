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
package com.irurueta.ar.epipolar.rectification;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.EssentialMatrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidEssentialMatrixException;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.List;

/**
 * Base class to compute the rectification of a pair of images from their epipolar geometry, so that corresponding points
 * of both images lie on the same row.
 * <p>
 * The epipolar geometry is given as a fundamental matrix, as an essential matrix with the intrinsic parameters of both
 * views, or as a pair of cameras. Each of these inputs replaces the previously provided one. The sizes of both images are
 * also required. Matched points are optional.
 * <p>
 * Provided matrices, parameters and cameras are copied, hence they are never modified, and later changes on them have no
 * effect. Instances are not thread safe.
 */
public abstract class Rectifier {

    /**
     * Two camera centers are considered to be equal when their distance is not larger than this fraction of the largest
     * of 1 and the distance of the left center to the origin.
     */
    private static final double COINCIDENT_CENTERS_THRESHOLD = 1e-12;

    /**
     * A camera center is considered to be at infinity when the absolute value of any of its coordinates is not smaller
     * than this value.
     */
    private static final double MAX_CENTER_COORDINATE = 1e12;

    /**
     * Last row of a camera matrix, which is also the last column of its left 3x3 block.
     */
    private static final int LAST_ROW = 2;

    /**
     * Last column of a camera matrix.
     */
    private static final int LAST_COLUMN = 3;

    /**
     * Fundamental matrix of the pair of views, or null if no epipolar geometry has been provided.
     */
    private FundamentalMatrix epipolarGeometry;

    /**
     * Copy of the provided essential matrix, or null.
     */
    private EssentialMatrix essentialGeometry;

    /**
     * Copy of the intrinsic parameters of the left view provided with an essential matrix, or null.
     */
    private PinholeCameraIntrinsicParameters leftIntrinsics;

    /**
     * Copy of the intrinsic parameters of the right view provided with an essential matrix, or null.
     */
    private PinholeCameraIntrinsicParameters rightIntrinsics;

    /**
     * Copy of the provided left camera, or null.
     */
    private PinholeCamera leftViewCamera;

    /**
     * Copy of the provided right camera, or null.
     */
    private PinholeCamera rightViewCamera;

    /**
     * Width of the left image, or 0 if not provided yet.
     */
    private int leftWidth;

    /**
     * Height of the left image, or 0 if not provided yet.
     */
    private int leftHeight;

    /**
     * Width of the right image, or 0 if not provided yet.
     */
    private int rightWidth;

    /**
     * Height of the right image, or 0 if not provided yet.
     */
    private int rightHeight;

    /**
     * Matched points of the left image, or null.
     */
    private List<Point2D> leftMatches;

    /**
     * Matched points of the right image, or null.
     */
    private List<Point2D> rightMatches;

    /**
     * Constructor.
     */
    protected Rectifier() {
    }

    /**
     * Creates a rectifier using the default method, which is {@link RectifierMethod#AUTOMATIC}.
     *
     * @return a new rectifier.
     */
    public static Rectifier create() {
        return create(RectifierMethod.AUTOMATIC);
    }

    /**
     * Creates a rectifier using the provided method.
     *
     * @param method method to rectify a pair of images.
     * @return a new rectifier.
     * @throws NullPointerException if the method is null.
     */
    public static Rectifier create(final RectifierMethod method) {
        return switch (method) {
            case HARTLEY -> new HartleyRectifier();
            case CALIBRATED -> new CalibratedRectifier();
            case POLAR -> new PolarRectifier();
            case AUTOMATIC -> new AutomaticRectifier();
        };
    }

    /**
     * Gets the fundamental matrix of the pair of views, whatever the kind of provided epipolar geometry is.
     *
     * @return a new fundamental matrix, or null if no epipolar geometry has been provided.
     * @throws InvalidFundamentalMatrixException never thrown, because the matrix was already validated.
     */
    public FundamentalMatrix getFundamentalMatrix() throws InvalidFundamentalMatrixException {
        return epipolarGeometry != null ? copy(epipolarGeometry) : null;
    }

    /**
     * Sets the epipolar geometry as a fundamental matrix, replacing any previously provided epipolar geometry.
     *
     * @param fundamentalMatrix a fundamental matrix, such that x'^T F x = 0, where x belongs to the left image and x' to
     *                          the right one. It is copied.
     * @throws InvalidFundamentalMatrixException if the matrix is missing or does not have rank 2.
     */
    public void setFundamentalMatrix(final FundamentalMatrix fundamentalMatrix)
            throws InvalidFundamentalMatrixException {
        final var matrix = copy(fundamentalMatrix);

        clearEpipolarGeometry();
        epipolarGeometry = matrix;
    }

    /**
     * Gets the essential matrix, if the epipolar geometry was provided as one.
     *
     * @return a new essential matrix, or null.
     * @throws InvalidEssentialMatrixException never thrown, because the matrix was already validated.
     */
    public EssentialMatrix getEssentialMatrix() throws InvalidEssentialMatrixException {
        return essentialGeometry != null ? copy(essentialGeometry) : null;
    }

    /**
     * Sets the epipolar geometry as an essential matrix with the intrinsic parameters of both views, replacing any
     * previously provided epipolar geometry.
     *
     * @param essentialMatrix          an essential matrix. It is copied.
     * @param leftIntrinsicParameters  intrinsic parameters of the left view. They are copied.
     * @param rightIntrinsicParameters intrinsic parameters of the right view. They are copied.
     * @throws InvalidFundamentalMatrixException if the matrix is missing or does not have rank 2, or no fundamental
     *                                           matrix can be computed with the intrinsic parameters.
     * @throws NullPointerException              if any of the intrinsic parameters is null.
     */
    public void setEssentialMatrix(final EssentialMatrix essentialMatrix,
                                   final PinholeCameraIntrinsicParameters leftIntrinsicParameters,
                                   final PinholeCameraIntrinsicParameters rightIntrinsicParameters)
            throws InvalidFundamentalMatrixException {
        final var matrix = copy(essentialMatrix);
        final var leftCopy = new PinholeCameraIntrinsicParameters(leftIntrinsicParameters);
        final var rightCopy = new PinholeCameraIntrinsicParameters(rightIntrinsicParameters);

        final FundamentalMatrix fundamental;
        try {
            // the conversion normalizes the essential matrix, hence a copy is converted
            fundamental = copy(matrix).toFundamentalMatrix(leftCopy, rightCopy);
        } catch (final EpipolarException e) {
            throw new InvalidFundamentalMatrixException(e);
        }

        clearEpipolarGeometry();
        epipolarGeometry = fundamental;
        essentialGeometry = matrix;
        leftIntrinsics = leftCopy;
        rightIntrinsics = rightCopy;
    }

    /**
     * Gets the intrinsic parameters of the left view, if the epipolar geometry was provided as an essential matrix.
     *
     * @return a new copy of the intrinsic parameters, or null.
     */
    public PinholeCameraIntrinsicParameters getLeftIntrinsicParameters() {
        return leftIntrinsics != null
                ? new PinholeCameraIntrinsicParameters(leftIntrinsics) : null;
    }

    /**
     * Gets the intrinsic parameters of the right view, if the epipolar geometry was provided as an essential matrix.
     *
     * @return a new copy of the intrinsic parameters, or null.
     */
    public PinholeCameraIntrinsicParameters getRightIntrinsicParameters() {
        return rightIntrinsics != null
                ? new PinholeCameraIntrinsicParameters(rightIntrinsics) : null;
    }

    /**
     * Gets the left camera, if the epipolar geometry was provided as a pair of cameras.
     *
     * @return a new copy of the left camera, or null.
     */
    public PinholeCamera getLeftCamera() {
        return leftViewCamera != null ? new PinholeCamera(leftViewCamera) : null;
    }

    /**
     * Gets the right camera, if the epipolar geometry was provided as a pair of cameras.
     *
     * @return a new copy of the right camera, or null.
     */
    public PinholeCamera getRightCamera() {
        return rightViewCamera != null ? new PinholeCamera(rightViewCamera) : null;
    }

    /**
     * Sets the epipolar geometry as a pair of cameras, replacing any previously provided epipolar geometry.
     *
     * @param leftCamera  camera of the left view. It is copied.
     * @param rightCamera camera of the right view. It is copied.
     * @throws InvalidPairOfCamerasException if any camera center cannot be computed or is at infinity, if both centers
     *                                       coincide, or if the cameras do not define an epipolar geometry.
     * @throws NullPointerException          if any of the cameras is null.
     */
    public void setCameras(final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws InvalidPairOfCamerasException {
        final var leftCopy = new PinholeCamera(leftCamera);
        final var rightCopy = new PinholeCamera(rightCamera);
        validateCenters(leftCopy, rightCopy);

        // computing the fundamental matrix modifies the cameras, hence other copies are used for that
        final var fundamental = new FundamentalMatrix(new PinholeCamera(leftCamera), new PinholeCamera(rightCamera));

        clearEpipolarGeometry();
        epipolarGeometry = fundamental;
        leftViewCamera = leftCopy;
        rightViewCamera = rightCopy;
    }

    /**
     * Gets the width of the left image.
     *
     * @return the width in pixels, or 0 if not provided yet.
     */
    public int getLeftWidth() {
        return leftWidth;
    }

    /**
     * Gets the height of the left image.
     *
     * @return the height in pixels, or 0 if not provided yet.
     */
    public int getLeftHeight() {
        return leftHeight;
    }

    /**
     * Sets the size of the left image.
     *
     * @param width  width in pixels.
     * @param height height in pixels.
     * @throws IllegalArgumentException if any value is not positive.
     */
    public void setLeftImageSize(final int width, final int height) {
        validateSize(width, height);
        leftWidth = width;
        leftHeight = height;
    }

    /**
     * Gets the width of the right image.
     *
     * @return the width in pixels, or 0 if not provided yet.
     */
    public int getRightWidth() {
        return rightWidth;
    }

    /**
     * Gets the height of the right image.
     *
     * @return the height in pixels, or 0 if not provided yet.
     */
    public int getRightHeight() {
        return rightHeight;
    }

    /**
     * Sets the size of the right image.
     *
     * @param width  width in pixels.
     * @param height height in pixels.
     * @throws IllegalArgumentException if any value is not positive.
     */
    public void setRightImageSize(final int width, final int height) {
        validateSize(width, height);
        rightWidth = width;
        rightHeight = height;
    }

    /**
     * Gets the matched points of the left image.
     *
     * @return an unmodifiable list of points, or null if not provided.
     */
    public List<Point2D> getLeftPoints() {
        return leftMatches;
    }

    /**
     * Gets the matched points of the right image.
     *
     * @return an unmodifiable list of points, or null if not provided.
     */
    public List<Point2D> getRightPoints() {
        return rightMatches;
    }

    /**
     * Sets matched points of both images, which are optional. The point at each position of one list corresponds to the
     * point at the same position of the other list. Passing null in both arguments removes previously set points.
     *
     * @param leftPoints  points of the left image.
     * @param rightPoints points of the right image.
     * @throws IllegalArgumentException if only one list is null, or both lists have different sizes.
     * @throws NullPointerException     if any list contains a null point.
     */
    public void setMatchedPoints(final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        if (leftPoints == null && rightPoints == null) {
            leftMatches = null;
            rightMatches = null;
            return;
        }
        if (leftPoints == null || rightPoints == null || leftPoints.size() != rightPoints.size()) {
            throw new IllegalArgumentException("Both lists of matched points must have the same size");
        }

        final var leftCopy = List.copyOf(leftPoints);
        final var rightCopy = List.copyOf(rightPoints);
        leftMatches = leftCopy;
        rightMatches = rightCopy;
    }

    /**
     * Indicates whether enough data has been provided to compute a rectification, which requires an epipolar geometry and
     * the sizes of both images.
     *
     * @return true if ready, false otherwise.
     */
    public boolean isReady() {
        return epipolarGeometry != null && leftWidth > 0 && rightWidth > 0;
    }

    /**
     * Gets the method of this rectifier.
     *
     * @return the method of this rectifier.
     */
    public abstract RectifierMethod getMethod();

    /**
     * Computes the rectification of the pair of images.
     *
     * @return the rectification.
     * @throws NotReadyException if not enough data has been provided.
     * @throws EpipolarException if the rectification cannot be computed.
     */
    public abstract Rectification rectify() throws NotReadyException, EpipolarException;

    /**
     * Creates the pencils of epipolar lines of the current data.
     *
     * @return the pencils of epipolar lines.
     * @throws NotReadyException      if not enough data has been provided.
     * @throws RectificationException if the computation fails for numerical reasons.
     */
    EpipolarPencil createPencil() throws NotReadyException, RectificationException {
        if (!isReady()) {
            throw new NotReadyException();
        }
        return new EpipolarPencil(epipolarGeometry, leftWidth, leftHeight, rightWidth, rightHeight);
    }

    /**
     * Computes the center of a camera and checks that it is not at infinity.
     * <p>
     * The center is computed as -M^-1 p4, where M is the left 3x3 block of the camera matrix and p4 its last column. The
     * center obtained by decomposing a camera is not used, because it loses precision when it is far from the origin, so
     * that the baseline between two of them can be completely wrong.
     *
     * @param camera a camera, which is not modified.
     * @return the camera center.
     * @throws InvalidPairOfCamerasException if the center cannot be computed or is at infinity.
     */
    static Point3D cameraCenter(final PinholeCamera camera) throws InvalidPairOfCamerasException {
        final var matrix = camera.getInternalMatrix();
        final double[] center;
        try {
            center = Utils.inverse(matrix.getSubmatrix(0, 0, LAST_ROW, LAST_ROW))
                    .multiplyAndReturnNew(matrix.getSubmatrix(0, LAST_COLUMN, LAST_ROW, LAST_COLUMN)).toArray();
        } catch (final AlgebraException e) {
            throw new InvalidPairOfCamerasException(e);
        }

        for (final var coordinate : center) {
            // also rejects values which are not a number
            if (!(Math.abs(coordinate) < MAX_CENTER_COORDINATE)) {
                throw new InvalidPairOfCamerasException("Camera center is at infinity");
            }
        }
        return new InhomogeneousPoint3D(-center[0], -center[1], -center[2]);
    }

    /**
     * Removes any previously provided epipolar geometry.
     */
    private void clearEpipolarGeometry() {
        epipolarGeometry = null;
        essentialGeometry = null;
        leftIntrinsics = null;
        rightIntrinsics = null;
        leftViewCamera = null;
        rightViewCamera = null;
    }

    /**
     * Copies a fundamental matrix, checking that it is available and has rank 2.
     *
     * @param matrix matrix to be copied.
     * @return a new fundamental matrix.
     * @throws InvalidFundamentalMatrixException if the matrix is missing or does not have rank 2.
     */
    private static FundamentalMatrix copy(final FundamentalMatrix matrix) throws InvalidFundamentalMatrixException {
        if (matrix == null) {
            throw new InvalidFundamentalMatrixException();
        }

        try {
            return new FundamentalMatrix(matrix.getInternalMatrix());
        } catch (final NotAvailableException e) {
            throw new InvalidFundamentalMatrixException(e);
        }
    }

    /**
     * Copies an essential matrix, checking that it is available and has rank 2. Its singular values are not required to
     * be equal, because estimated matrices only fulfill that approximately.
     *
     * @param matrix matrix to be copied.
     * @return a new essential matrix.
     * @throws InvalidEssentialMatrixException if the matrix is missing or does not have rank 2.
     */
    private static EssentialMatrix copy(final EssentialMatrix matrix) throws InvalidEssentialMatrixException {
        if (matrix == null) {
            throw new InvalidEssentialMatrixException();
        }

        try {
            return new EssentialMatrix(matrix.getInternalMatrix(), Double.MAX_VALUE);
        } catch (final NotAvailableException e) {
            throw new InvalidEssentialMatrixException(e);
        }
    }

    /**
     * Checks that the size of an image is valid.
     *
     * @param width  width in pixels.
     * @param height height in pixels.
     * @throws IllegalArgumentException if any value is not positive.
     */
    private static void validateSize(final int width, final int height) {
        if (width <= 0 || height <= 0) {
            throw new IllegalArgumentException("Image size must be positive");
        }
    }

    /**
     * Checks that both camera centers are finite and different.
     *
     * @param leftCamera  left camera, which is not modified.
     * @param rightCamera right camera, which is not modified.
     * @throws InvalidPairOfCamerasException if the check fails.
     */
    private static void validateCenters(final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws InvalidPairOfCamerasException {
        final var left = cameraCenter(leftCamera);
        final var right = cameraCenter(rightCamera);

        final var distance = Math.hypot(Math.hypot(right.getInhomX() - left.getInhomX(),
                right.getInhomY() - left.getInhomY()), right.getInhomZ() - left.getInhomZ());
        final var norm = Math.hypot(Math.hypot(left.getInhomX(), left.getInhomY()), left.getInhomZ());

        if (distance <= COINCIDENT_CENTERS_THRESHOLD * Math.max(1.0, norm)) {
            throw new InvalidPairOfCamerasException("Camera centers coincide");
        }
    }
}
