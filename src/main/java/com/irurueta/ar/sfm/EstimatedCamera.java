/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.Accuracy3D;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;

import java.io.Serializable;

/**
 * Contains data of estimated camera.
 * <p>
 * Instances can be copied. Copies are deep, so that they do not share the camera nor the covariance with the original
 * instance. A subclass having its own state must override {@link #copy()} and {@link #copyFrom(EstimatedCamera)},
 * calling {@code super.copyFrom(other)} in the latter.
 */
public class EstimatedCamera implements Serializable, Copyable<EstimatedCamera> {

    /**
     * Default quality score value.
     */
    public static final double DEFAULT_QUALITY_SCORE = 1.0;

    /**
     * Version of the serialized form. It is the default value of the class before methods to obtain accuracies were
     * added, so that cameras serialized by those earlier builds can still be read.
     */
    private static final long serialVersionUID = 6549034665573546450L;

    /**
     * Size of the covariance of the pose of a camera: 3 rotation increments and 3 coordinates of its centre.
     */
    private static final int POSE_SIZE = 6;

    /**
     * Size of the covariance of the pose and the intrinsic parameters of a camera.
     */
    private static final int FULL_SIZE = 11;

    /**
     * Position of the first coordinate of the centre in the covariance of a camera.
     */
    private static final int CENTRE_START = 3;

    /**
     * Position of the last coordinate of the centre in the covariance of a camera.
     */
    private static final int CENTRE_END = 5;

    /**
     * Number of rotation increments, which are the first parameters of the covariance of a camera.
     */
    private static final int ROTATION_PARAMETERS = 3;

    /**
     * Number of intrinsic parameters in the covariance of a camera.
     */
    private static final int INTRINSIC_PARAMETERS = FULL_SIZE - POSE_SIZE;

    /**
     * ID to identify this instance. This is useful in case that this data is
     * stored in some sort of database and must be set externally.
     */
    private String id;

    /**
     * ID of view for which camera has been estimated.
     */
    private int viewId;

    /**
     * Estimated camera.
     */
    private PinholeCamera camera;

    /**
     * Quality score of estimated camera. The larger the value, the better the
     * quality. This is used for robust estimators such as PROSAC or PROMedS.
     * This value is typically obtained during camera estimation.
     */
    private double qualityScore = DEFAULT_QUALITY_SCORE;

    /**
     * Covariance of estimated camera. This can be computed during camera
     * estimation.
     */
    private Matrix covariance;

    /**
     * Creates an instance having default values.
     */
    public EstimatedCamera() {
    }

    /**
     * Creates a deep copy of the provided instance.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as the instance being created.
     */
    public EstimatedCamera(final EstimatedCamera other) {
        copyState(other);
    }

    /**
     * Gets id to identify this instance. This is useful in case that this data
     * is stored in some sort of database and must be set externally.
     *
     * @return id to identify this instance.
     */
    public String getId() {
        return id;
    }

    /**
     * Sets id to identify this instance. This is useful in case that this data
     * is stored in some sort of database and must be set externally.
     *
     * @param id id to identify this instance.
     */
    public void setId(final String id) {
        this.id = id;
    }

    /**
     * Gets id of view for which camera has been estimated.
     *
     * @return id of view for which camera has been estimated.
     */
    public int getViewId() {
        return viewId;
    }

    /**
     * Sets id of view for which camera has been estimated.
     *
     * @param viewId id of view for which camera has been estimated.
     */
    public void setViewId(final int viewId) {
        this.viewId = viewId;
    }

    /**
     * Gets estimated camera.
     *
     * @return estimated camera.
     */
    public PinholeCamera getCamera() {
        return camera;
    }

    /**
     * Sets estimated camera.
     *
     * @param camera estimated camera.
     */
    public void setCamera(final PinholeCamera camera) {
        this.camera = camera;
    }

    /**
     * Gets quality score of estimated camera. The larger the value, the better
     * the quality. This is used for robust estimators such as PROSAC or
     * PROMedS.
     * This value is typically obtained from algorithms determining point
     * correspondences.
     *
     * @return quality score of estimated camera.
     */
    public double getQualityScore() {
        return qualityScore;
    }

    /**
     * Sets quality score of estimated camera. The larger the value, the better
     * the quality. This is used for robust estimators such as PROSAC or
     * PROMedS.
     * This value is typically obtained from algorithms determining point
     * correspondences.
     *
     * @param qualityScore quality score of estimated camera.
     */
    public void setQualityScore(final double qualityScore) {
        this.qualityScore = qualityScore;
    }

    /**
     * Gets covariance of estimated camera. This can be computed during camera
     * estimation.
     *
     * @return covariance of estimated camera.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Sets covariance of estimated camera. This can be computed during camera
     * estimation.
     *
     * @param covariance covariance of estimated camera.
     */
    public void setCovariance(final Matrix covariance) {
        this.covariance = covariance;
    }

    /**
     * Gets the accuracy of the centre of the camera, whose error ellipsoid contains the true centre with the provided
     * confidence, ignoring any error of the scale of the reconstruction. This is the same as
     * {@link #getCenterAccuracy(double, double)} with a relative scale error of zero.
     *
     * @param confidence confidence of the accuracy, greater than 0 and up to 1.
     * @return accuracy of the centre, or null if there is no covariance, if the covariance of the centre has elements
     * that are not finite or if it cannot be decomposed.
     * @throws IllegalArgumentException if the confidence is not greater than 0 and up to 1 or is NaN.
     * @throws IllegalStateException    if the covariance is neither 6 x 6 nor 11 x 11.
     * @see BundleAdjusterResult
     */
    public Accuracy3D getCenterAccuracy(final double confidence) {
        return getCenterAccuracy(confidence, 0.0);
    }

    /**
     * Gets the accuracy of the centre of the camera, whose error ellipsoid contains the true centre with the provided
     * confidence.
     * <p>
     * It is computed from rows and columns 3 to 5 of the covariance, in the order described in
     * {@link BundleAdjusterResult}. A relative error {@code e} of the scale of the reconstruction, such as the one
     * returned by {@link KnownBaselineSparseReconstructor#getRelativeScaleError()}, adds {@code e^2 X X'} to that
     * covariance, where {@code X} are the inhomogeneous coordinates of the centre. The camera is not modified.
     * <p>
     * A semi-axis along which there is no uncertainty has length zero, as happens with all of them in the reference
     * camera of a reconstruction, whose covariance of the pose is zero. A confidence of 1 gives an ellipsoid of
     * infinite size only when the covariance of the centre has full rank: the semi-axes that have length zero at lower
     * confidences are NaN, and so are all of them for a zero covariance.
     *
     * @param confidence         confidence of the accuracy, greater than 0 and up to 1.
     * @param relativeScaleError relative error of the scale of the reconstruction, or 0 to ignore it.
     * @return accuracy of the centre, or null if there is no covariance, if the covariance of the centre has elements
     * that are not finite, if a non-zero scale error is given and there is no camera or its centre cannot be computed
     * or is not finite, or if the covariance cannot be decomposed.
     * @throws IllegalArgumentException if the confidence is not greater than 0 and up to 1 or is NaN, or if the scale
     *                                  error is negative, NaN or infinite.
     * @throws IllegalStateException    if the covariance is neither 6 x 6 nor 11 x 11.
     */
    public Accuracy3D getCenterAccuracy(final double confidence, final double relativeScaleError) {
        // without a covariance only the arguments are checked, which is done before checking the state of this camera
        CovarianceAccuracy.accuracy(null, confidence, relativeScaleError, null);
        checkCovarianceSize();
        final var centreCovariance = covariance == null ? null
                : covariance.getSubmatrix(CENTRE_START, CENTRE_START, CENTRE_END, CENTRE_END);
        final var centre = relativeScaleError > 0.0 ? computeCentre() : null;
        return CovarianceAccuracy.accuracy(centreCovariance, confidence, relativeScaleError, centre);
    }

    /**
     * Gets the standard deviations of the rotation increments of the camera, in radians. These are rotations around
     * the x, y and z axes of the camera frame, as described in {@link BundleAdjusterResult}. A value of 0 means that
     * the parameter was fixed.
     *
     * @return the 3 standard deviations, or null if there is no covariance or if the variances of the rotation are not
     * finite.
     * @throws IllegalStateException if the covariance is neither 6 x 6 nor 11 x 11.
     */
    public double[] getRotationStandardDeviations() {
        checkCovarianceSize();
        return covariance == null ? null
                : CovarianceAccuracy.standardDeviations(covariance, 0, ROTATION_PARAMETERS);
    }

    /**
     * Gets the standard deviations of the intrinsic parameters of the camera, in this order: horizontal focal length,
     * vertical focal length, horizontal principal point, vertical principal point and skewness, as described in
     * {@link BundleAdjusterResult}. A value of 0 means that the parameter was fixed.
     *
     * @return the 5 standard deviations, or null if there is no covariance, if the covariance only contains the pose of
     * the camera (6 x 6) or if the variances of the intrinsic parameters are not finite.
     * @throws IllegalStateException if the covariance is neither 6 x 6 nor 11 x 11.
     */
    public double[] getIntrinsicParametersStandardDeviations() {
        checkCovarianceSize();
        return covariance == null || covariance.getRows() == POSE_SIZE ? null
                : CovarianceAccuracy.standardDeviations(covariance, POSE_SIZE, INTRINSIC_PARAMETERS);
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance having the same state.
     * @throws IllegalArgumentException if this instance belongs to a subclass that does not override this method.
     */
    @Override
    public EstimatedCamera copy() {
        return new EstimatedCamera(this);
    }

    /**
     * Replaces the state of this instance with a deep copy of the state of the provided instance.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance.
     */
    @Override
    public void copyFrom(final EstimatedCamera other) {
        copyState(other);
    }

    /**
     * Replaces the state of the provided instance with a deep copy of the state of this instance.
     *
     * @param result instance to copy to.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same class as this instance.
     */
    @Override
    public void copyTo(final EstimatedCamera result) {
        result.copyFrom(this);
    }

    /**
     * Checks that the covariance, if there is one, has the size of the covariance of a camera.
     *
     * @throws IllegalStateException if the covariance is neither 6 x 6 nor 11 x 11.
     */
    private void checkCovarianceSize() {
        if (covariance == null) {
            return;
        }

        final var rows = covariance.getRows();
        if (rows != covariance.getColumns() || (rows != POSE_SIZE && rows != FULL_SIZE)) {
            throw new IllegalStateException("covariance must be 6 x 6 or 11 x 11");
        }
    }

    /**
     * Computes the centre of the camera without modifying it.
     *
     * @return centre of the camera, or null if there is no camera or its centre cannot be computed.
     */
    private Point3D computeCentre() {
        if (camera == null) {
            return null;
        }

        try {
            // computing the centre normalizes the camera matrix, hence a copy is used
            return camera.isCameraCenterAvailable() ? camera.getCameraCenter()
                    : new PinholeCamera(camera).computeCameraCenterSVD();
        } catch (final NotAvailableException | CameraException e) {
            return null;
        }
    }

    /**
     * Replaces the state defined by this class with a deep copy of the state of the provided instance. It is private so
     * that the copy constructor does not call any overridable method.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance.
     */
    private void copyState(final EstimatedCamera other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }

        // every nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var cameraCopy = other.camera == null ? null : other.camera.copy();
        final var covarianceCopy = other.covariance == null ? null : new Matrix(other.covariance);

        id = other.id;
        viewId = other.viewId;
        camera = cameraCopy;
        qualityScore = other.qualityScore;
        covariance = covarianceCopy;
    }
}
