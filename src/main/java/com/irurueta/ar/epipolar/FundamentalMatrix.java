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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.DecomposerException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CoordinatesType;
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.Line2D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.estimators.NotReadyException;

import java.io.Serial;
import java.io.Serializable;

/**
 * The fundamental matrix describes the epipolar geometry for a pair of cameras.
 * Epipoles are the projections of the opposite camera against the other.
 * By means of point correspondences it is possible to estimate the fundamental
 * matrix, which can later be used to estimate the associated pair of cameras.
 * <p>
 * Instances can be deeply copied. A subclass adding state must provide its own copy constructor and override both
 * {@link #copy()} and {@link #copyFrom(FundamentalMatrix)}, which must call {@code super.copyFrom(other)}.
 */
@SuppressWarnings("DuplicatedCode")
public class FundamentalMatrix implements Serializable, Copyable<FundamentalMatrix> {
    /**
     * Number of rows of fundamental matrix.
     */
    public static final int FUNDAMENTAL_MATRIX_ROWS = 3;

    /**
     * Number of columns of fundamental matrix.
     */
    public static final int FUNDAMENTAL_MATRIX_COLS = 3;

    /**
     * Rank of fundamental matrix.
     */
    public static final int FUNDAMENTAL_MATRIX_RANK = 2;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = -8122485870924516759L;

    /**
     * Column of a camera matrix containing its translation.
     */
    private static final int CAMERA_TRANSLATION_COLUMN = PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS - 1;

    /**
     * Contains the internal representation of the fundamental matrix, which is
     * a 3x3 matrix having rank 2 defined up to scale.
     */
    protected Matrix internalMatrix;

    /**
     * Indicates whether fundamental matrix has been normalized. Normalization
     * can be used to increase the accuracy of estimations, since fundamental
     * matrix is defined up to scale.
     */
    protected boolean normalized;

    /**
     * Epipole for left view. Corresponds to the projection of the center of the
     * right camera on the left view.
     */
    protected Point2D leftEpipole;

    /**
     * Epipole for right view. Corresponds to the projection of the center of
     * the left camera on the right view.
     */
    protected Point2D rightEpipole;

    /**
     * Constructor.
     */
    public FundamentalMatrix() {
    }

    /**
     * Constructor.
     *
     * @param internalMatrix matrix to be set internally.
     * @throws InvalidFundamentalMatrixException if provided matrix is not 3x3
     *                                           or does not have rank 2.
     */
    public FundamentalMatrix(final Matrix internalMatrix) throws InvalidFundamentalMatrixException {
        internalSetInternalMatrix(internalMatrix);
    }

    /**
     * Constructor from a pair of cameras.
     *
     * @param leftCamera  camera corresponding to left view.
     * @param rightCamera camera corresponding to right view.
     * @throws InvalidPairOfCamerasException if provided cameras do not span a
     *                                       valid epipolar geometry (i.e. they are planed in a degenerate
     *                                       configuration).
     */
    public FundamentalMatrix(final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws InvalidPairOfCamerasException {
        internalSetFromPairOfCameras(leftCamera, rightCamera);
    }

    /**
     * Constructor from an homography and right epipole.
     *
     * @param homography   2D homography.
     * @param rightEpipole right epipole.
     * @throws InvalidFundamentalMatrixException if resulting fundamental matrix
     *                                           is invalid, typically because of numerical instabilities.
     */
    public FundamentalMatrix(final Transformation2D homography, final Point2D rightEpipole)
            throws InvalidFundamentalMatrixException {
        internalSetFromHomography(homography, rightEpipole);
    }

    /**
     * Copy constructor. Creates a deep copy of provided instance. Nothing is normalized or recomputed.
     *
     * @param other instance to be copied.
     * @throws NullPointerException     if provided instance is null.
     * @throws IllegalArgumentException if provided instance is not of the same class as the instance being created.
     */
    public FundamentalMatrix(final FundamentalMatrix other) {
        copyState(other);
    }

    /**
     * Returns a copy of the internal matrix assigned to this instance.
     *
     * @return copy of the internal matrix.
     * @throws NotAvailableException if internal matrix has not yet been
     *                               provided.
     */
    public Matrix getInternalMatrix() throws NotAvailableException {
        if (!isInternalMatrixAvailable()) {
            throw new NotAvailableException();
        }
        return new Matrix(internalMatrix);
    }

    /**
     * Sets internal matrix associated to this instance.
     * This method makes a copy of provided matrix.
     *
     * @param internalMatrix matrix to be assigned to this instance.
     * @throws InvalidFundamentalMatrixException if provided matrix is not 3x3
     *                                           or does not have rank 2.
     */
    public void setInternalMatrix(final Matrix internalMatrix) throws InvalidFundamentalMatrixException {
        internalSetInternalMatrix(internalMatrix);
    }

    /**
     * Returns a boolean indicating whether provided matrix is a valid
     * fundamental matrix (i.e. has size 3x3 and rank 2).
     *
     * @param internalMatrix matrix to be checked.
     * @return true if provided matrix is a valid fundamental matrix, false
     * otherwise.
     */
    public static boolean isValidInternalMatrix(final Matrix internalMatrix) {
        if (internalMatrix == null) {
            return false;
        }

        if (internalMatrix.getColumns() != FUNDAMENTAL_MATRIX_COLS
                || internalMatrix.getRows() != FUNDAMENTAL_MATRIX_ROWS) {
            return false;
        }

        try {
            if (Utils.rank(internalMatrix) != FUNDAMENTAL_MATRIX_RANK) {
                return false;
            }
        } catch (final DecomposerException e) {
            // an exception might be raised if matrix is not numerically
            // valid (i.e. contains infinity or nan values)
            return false;
        }

        return true;
    }

    /**
     * Sets fundamental matrix from provided pair of cameras.
     *
     * @param leftCamera  camera corresponding to left view.
     * @param rightCamera camera corresponding to right view.
     * @throws InvalidPairOfCamerasException if provided cameras do not span a
     *                                       valid epipolar geometry (i.e. they are planed in a degenerate
     *                                       configuration).
     */
    public void setFromPairOfCameras(final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws InvalidPairOfCamerasException {
        internalSetFromPairOfCameras(leftCamera, rightCamera);
    }

    /**
     * Sets fundamental matrix from provided 2D homography and right epipole.
     *
     * @param homography   2D homography.
     * @param newRightEpipole right epipole.
     * @throws InvalidFundamentalMatrixException if resulting fundamental matrix
     *                                           is invalid, typically because of numerical instabilities.
     */
    public void setFromHomography(final Transformation2D homography, final Point2D newRightEpipole)
            throws InvalidFundamentalMatrixException {
        internalSetFromHomography(homography, newRightEpipole);
    }

    /**
     * Indicates whether this instance has its internal matrix set.
     *
     * @return true if internal matrix has been set, false otherwise.
     */
    public boolean isInternalMatrixAvailable() {
        return internalMatrix != null;
    }

    /**
     * Returns epipolar line on left view corresponding to point on right view.
     *
     * @param rightPoint a point on the right view.
     * @return epipolar line on left view.
     * @throws NotReadyException if internal matrix has not yet been set.
     */
    public Line2D getLeftEpipolarLine(final Point2D rightPoint) throws NotReadyException {
        final var line = new Line2D();
        leftEpipolarLine(rightPoint, line);
        return line;
    }

    /**
     * Computes epipolar line on left view corresponding to point on right view.
     *
     * @param rightPoint a point on the right view.
     * @param result     line instance where result will be stored.
     * @throws NotReadyException if internal matrix has not yet been set.
     */
    public void leftEpipolarLine(final Point2D rightPoint, final Line2D result) throws NotReadyException {

        if (!isInternalMatrixAvailable()) {
            throw new NotReadyException();
        }

        //make sure that point is homogeneous
        final var homogeneousPoint = rightPoint.getType() != CoordinatesType.HOMOGENEOUS_COORDINATES
                ? new HomogeneousPoint2D(rightPoint) : rightPoint;

        // normalize to increase accuracy
        homogeneousPoint.normalize();
        normalize();

        // compute transposed fundamental matrix
        final var transFundMatrix = internalMatrix.transposeAndReturnNew();

        // compute left epipolar line as the product of transposed fundamental
        // matrix with homogeneous right 2D point
        final var rightPointArray = homogeneousPoint.asArray();
        final var rightPointMatrix = Matrix.newFromArray(rightPointArray, true);

        try {
            final var leftEpipolarLineMatrix = transFundMatrix.multiplyAndReturnNew(rightPointMatrix);

            result.setParameters(leftEpipolarLineMatrix.getBuffer());
        } catch (final WrongSizeException ignored) {
            // this exception will never occur
        }

        // normalize line to increase accuracy
        result.normalize();
    }

    /**
     * Returns epipolar line on right view corresponding to point on left view.
     *
     * @param leftPoint a point on the left view.
     * @return epipolar line on right view.
     * @throws NotReadyException if internal matrix has not yet been set.
     */
    public Line2D getRightEpipolarLine(final Point2D leftPoint) throws NotReadyException {
        final var line = new Line2D();
        rightEpipolarLine(leftPoint, line);
        return line;
    }

    /**
     * Computes epipolar line on right view corresponding to point on left view.
     *
     * @param leftPoint a point on the left view.
     * @param result    line instance where result will be stored.
     * @throws NotReadyException if internal matrix has not yet been set.
     */
    public void rightEpipolarLine(final Point2D leftPoint, final Line2D result) throws NotReadyException {

        if (!isInternalMatrixAvailable()) {
            throw new NotReadyException();
        }

        // make sure that point is homogeneous
        final var homogeneousPoint = leftPoint.getType() != CoordinatesType.HOMOGENEOUS_COORDINATES
                ? new HomogeneousPoint2D(leftPoint) : leftPoint;

        // normalize to increase accuracy
        homogeneousPoint.normalize();
        normalize();

        // compute right epipolar line as the product of fundamental matrix with
        // homogeneous left 2D point
        final var leftPointArray = homogeneousPoint.asArray();
        final var leftPointMatrix = Matrix.newFromArray(leftPointArray, true);
        try {
            final var rightEpipolarPointMatrix = internalMatrix.multiplyAndReturnNew(leftPointMatrix);

            result.setParameters(rightEpipolarPointMatrix.getBuffer());
        } catch (final WrongSizeException ignored) {
            // this exception will never occur
        }

        // normalize line to increase accuracy
        result.normalize();
    }

    /**
     * Returns left epipole, which corresponds to the center of right camera
     * projected on left view.
     *
     * @return left epipole.
     * @throws NotAvailableException if epipoles haven't been computed.
     */
    public Point2D getLeftEpipole() throws NotAvailableException {
        if (!areEpipolesAvailable()) {
            throw new NotAvailableException();
        }

        return leftEpipole;
    }

    /**
     * Returns right epipole, which corresponds to the center of left camera
     * projected on right view.
     *
     * @return right epipole.
     * @throws NotAvailableException if epipoles haven't been computed.
     */
    public Point2D getRightEpipole() throws NotAvailableException {
        if (!areEpipolesAvailable()) {
            throw new NotAvailableException();
        }

        return rightEpipole;
    }

    /**
     * Normalizes the internal representation of this instance.
     * Normalization is done to increase accuracy of computations with this
     * instance.
     *
     * @throws NotReadyException if internal matrix has not already been set.
     */
    public void normalize() throws NotReadyException {
        if (!normalized) {
            if (!isInternalMatrixAvailable()) {
                throw new NotReadyException();
            }

            final var norm = Utils.normF(internalMatrix);

            internalMatrix.multiplyByScalar(1.0 / norm);

            normalized = true;
        }
    }

    /**
     * Indicates whether this instance is currently normalized or not.
     *
     * @return true if this instance is normalized, false otherwise.
     */
    public boolean isNormalized() {
        return normalized;
    }

    /**
     * Computes the left and right epipoles of this instance.
     *
     * @throws NotReadyException                 if an internal matrix has not yet been
     *                                           provided.
     * @throws InvalidFundamentalMatrixException if internal matrix is
     *                                           numerically unstable and epipoles couldn't be computed.
     */
    public void computeEpipoles() throws NotReadyException, InvalidFundamentalMatrixException {
        if (!isInternalMatrixAvailable()) {
            throw new NotReadyException();
        }

        // to increase accuracy
        normalize();

        // compute SVD of internal fundamental matrix with singular values
        // ordered from largest to smallest. Since fundamental matrix has rank 2,
        // last singular value is zero

        // F = U*S*V'
        final var decomposer = new SingularValueDecomposer(internalMatrix);

        try {
            decomposer.decompose();

            final var u = decomposer.getU();
            final var v = decomposer.getV();
            final var array = new double[Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH];

            // left epipole is the last column of V (right null-space)
            v.getSubmatrixAsArray(0, 2, 2, 2, array);
            leftEpipole = new HomogeneousPoint2D(array);

            // right epipole is the last column of U (left null-space)
            u.getSubmatrixAsArray(0, 2, 2, 2, array);
            rightEpipole = new HomogeneousPoint2D(array);
        } catch (final AlgebraException e) {
            throw new InvalidFundamentalMatrixException(e);
        }
    }

    /**
     * Indicates whether epipoles have been computed and are available for
     * retrieval.
     *
     * @return true if epipoles are available, false otherwise.
     */
    @SuppressWarnings("BooleanMethodIsAlwaysInverted")
    public boolean areEpipolesAvailable() {
        return leftEpipole != null && rightEpipole != null;
    }

    /**
     * Generates a pair of cameras in any arbitrary projective space which
     * produce this fundamental matrix.
     * This method can be used to obtain a pair of cameras related by this
     * fundamental matrix in order to initialize geometry and get an initial set
     * of cameras.
     * However, because cameras are in any arbitrary projective space, they need
     * to be transformed into a metric space using a Dual Absolute Quadric
     * estimator.
     *
     * @param leftCamera                    instance where left camera will be stored.
     * @param rightCamera                   instance where right camera will be stored.
     * @param referencePlaneDirectorVectorX x coordinate of reference plane
     *                                      director vector. This can be any arbitrary value, however
     *                                      typically the reference plane is assumed to be the plane at
     *                                      infinity, hence the value typically is zero.
     * @param referencePlaneDirectorVectorY y coordinate of reference plane
     *                                      director vector. This can be any arbitrary value, however
     *                                      typically the reference plane is assumed to be the plane at
     *                                      infinity, hence the value typically is zero.
     * @param referencePlaneDirectorVectorZ z coordinate of reference plane
     *                                      director vector. This can be any arbitrary value, however
     *                                      typically the reference plane is assumed to be the plane at
     *                                      infinity, hence the value typically is zero.
     * @param scaleFactor                   scale factor defining the length of the baseline in
     *                                      a metric stratum. This can be any value, since cameras are
     *                                      obtained in an arbitrary projective stratum. However, even if
     *                                      the stratum was metric, cameras can only be defined up to scale.
     *                                      A typical value is a scale factor of one.
     * @throws InvalidFundamentalMatrixException if internal matrix is numerically unstable and epipoles
     *                                           couldn't be computed.
     * @throws NotReadyException                 if an internal matrix has not yet been
     *                                           provided.
     */
    public void generateCamerasInArbitraryProjectiveSpace(
            final PinholeCamera leftCamera, final PinholeCamera rightCamera,
            final double referencePlaneDirectorVectorX, final double referencePlaneDirectorVectorY,
            final double referencePlaneDirectorVectorZ, final double scaleFactor)
            throws InvalidFundamentalMatrixException, NotReadyException {

        normalize();

        try {
            if (!areEpipolesAvailable()) {
                computeEpipoles();
            }
            final var rEpipole = getRightEpipole();
            rEpipole.normalize();

            final var e2 = new Matrix(Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH, 1);
            e2.setElementAtIndex(0, rEpipole.getHomX());
            e2.setElementAtIndex(1, rEpipole.getHomY());
            e2.setElementAtIndex(2, rEpipole.getHomW());

            final var tmp = Utils.skewMatrix(e2);
            tmp.multiply(internalMatrix);

            if (referencePlaneDirectorVectorX != 0.0 || referencePlaneDirectorVectorY != 0.0
                    || referencePlaneDirectorVectorZ != 0.0) {
                final var tmp2 = new Matrix(1, Point2D.POINT2D_HOMOGENEOUS_COORDINATES_LENGTH);
                tmp2.setElementAtIndex(0, referencePlaneDirectorVectorX);
                tmp2.setElementAtIndex(1, referencePlaneDirectorVectorY);
                tmp2.setElementAtIndex(2, referencePlaneDirectorVectorZ);
                final var tmp3 = e2.multiplyAndReturnNew(tmp2);

                tmp.add(tmp3);
            }

            e2.multiplyByScalar(scaleFactor);

            final var leftCameraMatrix = Matrix.identity(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                    PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);

            final var rightCameraMatrix = new Matrix(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                    PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);
            rightCameraMatrix.setSubmatrix(0, 0, 2, 2, tmp);
            rightCameraMatrix.setSubmatrix(0, CAMERA_TRANSLATION_COLUMN, 2, CAMERA_TRANSLATION_COLUMN, e2);

            leftCamera.setInternalMatrix(leftCameraMatrix);
            rightCamera.setInternalMatrix(rightCameraMatrix);

        } catch (final NotAvailableException | WrongSizeException ignored) {
            // never happens
        }
    }

    /**
     * Generates a pair of cameras in any arbitrary projective space which
     * produce this fundamental matrix.
     * This method can be used to obtain a pair of cameras related by this
     * fundamental matrix in order to initialize geometry and get an initial set
     * of cameras.
     * However, because cameras are in any arbitrary projective space, they need
     * to be transformed into a metric space using a Dual Absolute Quadric
     * estimator.
     * This method assumes that the reference plane is the plane at infinity and
     * that scale factor is one.
     *
     * @param leftCamera  instance where left camera will be stored.
     * @param rightCamera instance where right camera will be stored.
     * @throws InvalidFundamentalMatrixException if internal matrix is
     *                                           numerically unstable and epipoles couldn't be computed.
     * @throws NotReadyException                 if an internal matrix has not yet been
     *                                           provided.
     */
    public void generateCamerasInArbitraryProjectiveSpace(
            final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws InvalidFundamentalMatrixException, NotReadyException {
        generateCamerasInArbitraryProjectiveSpace(leftCamera, rightCamera, 0.0,
                0.0, 0.0, 1.0);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance of the same class with the same state.
     */
    @Override
    public FundamentalMatrix copy() {
        return new FundamentalMatrix(this);
    }

    /**
     * Replaces the whole state of this instance with a deep copy of the state of provided instance.
     *
     * @param other instance to be copied.
     * @throws NullPointerException     if provided instance is null.
     * @throws IllegalArgumentException if provided instance is not of the same class as this instance (this
     *                                  instance is left unmodified).
     */
    @Override
    public void copyFrom(final FundamentalMatrix other) {
        copyState(other);
    }

    /**
     * Copies the state of this instance into provided instance. It is equivalent to {@code result.copyFrom(this)}.
     *
     * @param result instance where the copy is stored.
     * @throws NullPointerException     if provided instance is null.
     * @throws IllegalArgumentException if provided instance is not of the same class as this instance (the
     *                                  provided instance is left unmodified).
     */
    @Override
    public void copyTo(final FundamentalMatrix result) {
        result.copyFrom(this);
    }

    /**
     * Copies the state defined in this class from provided instance.
     *
     * @param other instance to be copied.
     * @throws NullPointerException     if provided instance is null.
     * @throws IllegalArgumentException if provided instance is not of the same class as this instance.
     */
    private void copyState(final FundamentalMatrix other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }

        // every nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var internalMatrixCopy = other.internalMatrix != null ? new Matrix(other.internalMatrix) : null;
        final var leftEpipoleCopy = other.leftEpipole != null ? other.leftEpipole.copy() : null;
        final var rightEpipoleCopy = other.rightEpipole != null ? other.rightEpipole.copy() : null;

        internalMatrix = internalMatrixCopy;
        normalized = other.normalized;
        leftEpipole = leftEpipoleCopy;
        rightEpipole = rightEpipoleCopy;
    }

    /**
     * Method used internally to set the internal matrix associated to this
     * instance.
     * This method makes a copy of provided matrix.
     *
     * @param newInternalMatrix matrix to be assigned to this instance.
     * @throws InvalidFundamentalMatrixException if provided matrix is not 3x3
     *                                           or does not have rank 2.
     */
    private void internalSetInternalMatrix(final Matrix newInternalMatrix) throws InvalidFundamentalMatrixException {
        if (!isValidInternalMatrix(newInternalMatrix)) {
            throw new InvalidFundamentalMatrixException();
        }

        // because provided matrix is valid, we proceed to setting it

        this.internalMatrix = new Matrix(newInternalMatrix);
        normalized = false;
        leftEpipole = rightEpipole = null;
    }

    /**
     * Internal method to set fundamental matrix from provided a pair of cameras.
     *
     * @param leftCamera  camera corresponding to left view.
     * @param rightCamera camera corresponding to right view.
     * @throws InvalidPairOfCamerasException if provided cameras do not span a
     *                                       valid epipolar geometry (i.e. they are planed in a degenerate
     *                                       configuration).
     */
    private void internalSetFromPairOfCameras(final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws InvalidPairOfCamerasException {
        try {
            // normalize cameras to increase accuracy of results and fix their
            // signs if needed
            leftCamera.normalize();
            rightCamera.normalize();

            if (!leftCamera.isCameraSignFixed()) {
                leftCamera.fixCameraSign();
            }
            if (!rightCamera.isCameraSignFixed()) {
                rightCamera.fixCameraSign();
            }

            // left epipole consists on the projection of right camera center
            // (C') using left camera P
            if (!rightCamera.isCameraCenterAvailable()) {
                // if camera center is not available, we need to decompose such
                // camera
                rightCamera.decompose(false, true);
            }

            final var rightCameraCenter = rightCamera.getCameraCenter();
            final var lEpipole = leftCamera.project(rightCameraCenter);
            // normalize to increase accuracy
            lEpipole.normalize();

            // compute skew matrix of left epipole
            final var skewLeftEpipoleMatrix = Utils.skewMatrix(lEpipole.asArray());
            // transSkewLeftEpipoleMatrix = skewLeftEpipoleMatrix
            skewLeftEpipoleMatrix.transpose();

            // compute transposed of internal left pinhole camera
            final var transLeftCameraMatrix = leftCamera.getInternalMatrix().transposeAndReturnNew();

            // compute transposed of internal right pinhole camera
            final var transRightCameraMatrix = rightCamera.getInternalMatrix().transposeAndReturnNew();

            // compute pseudo-inverse of transposed right pinhole camera
            final var pseudoTransRightCameraMatrix = Utils.pseudoInverse(transRightCameraMatrix);

            // compute pseudoTransRightCameraMatrix * transLeftCameraMatrix *
            // transSkewLeftEpipoleMatrix
            transLeftCameraMatrix.multiply(skewLeftEpipoleMatrix);
            // fundamentalMatrix = pseudoTransRightCameraMatrix
            pseudoTransRightCameraMatrix.multiply(transLeftCameraMatrix);

            // test that resulting matrix is 3x3 and rank 2, otherwise provided
            // cameras span a degenerate epipolar geometry and are not valid
            if (!isValidInternalMatrix(pseudoTransRightCameraMatrix)) {
                throw new InvalidPairOfCamerasException();
            }

            internalMatrix = pseudoTransRightCameraMatrix;
            normalized = false;
            leftEpipole = rightEpipole = null;
        } catch (final InvalidPairOfCamerasException e) {
            throw e;
        } catch (final AlgebraException | GeometryException e) {
            throw new InvalidPairOfCamerasException(e);
        }
    }

    /**
     * Internal method to sets fundamental matrix from provided 2D homography
     * and right epipole.
     *
     * @param homography   2D homography.
     * @param newRightEpipole right epipole.
     * @throws InvalidFundamentalMatrixException if resulting fundamental matrix
     *                                           is invalid, typically because of numerical instabilities.
     */
    private void internalSetFromHomography(
            final Transformation2D homography, final Point2D newRightEpipole) throws InvalidFundamentalMatrixException {

        newRightEpipole.normalize();

        Matrix f = null;
        try {
            f = Utils.skewMatrix(new double[]{
                    newRightEpipole.getHomX(),
                    newRightEpipole.getHomY(),
                    newRightEpipole.getHomW()
            });

            f.multiply(homography.asMatrix());
        } catch (final WrongSizeException ignored) {
            // never happens
        }


        // test that resulting matrix is 3x3 and rank 2, otherwise provided
        // matrix is numerically unstable and not valid
        if (!isValidInternalMatrix(f)) {
            throw new InvalidFundamentalMatrixException();
        }

        internalMatrix = f;
    }
}
