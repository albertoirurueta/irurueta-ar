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
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.Point3D;

import java.io.Serializable;

/**
 * Contains data of a reconstructed 3D point.
 * <p>
 * Instances can be copied. Copies are deep, so that they do not share the point, the covariance nor the color data with
 * the original instance. A subclass having its own state must override {@link #copy()} and
 * {@link #copyFrom(ReconstructedPoint3D)}, calling {@code super.copyFrom(other)} in the latter.
 */
public class ReconstructedPoint3D implements Serializable, Copyable<ReconstructedPoint3D> {

    /**
     * Default quality score value.
     */
    public static final double DEFAULT_QUALITY_SCORE = 1.0;

    /**
     * Version of the serialized form. It is the default value of the class before methods to obtain accuracies were
     * added, so that points serialized by those earlier builds can still be read.
     */
    private static final long serialVersionUID = 5404745238151066786L;

    /**
     * Number of rows and columns of the covariance of a point, one for each inhomogeneous coordinate.
     */
    private static final int COVARIANCE_SIZE = 3;

    /**
     * ID to identify this instance. This is useful in case that this data is
     * stored in some sort of database and must be set externally.
     */
    private String id;

    /**
     * Coordinates of reconstructed 3D point.
     */
    private Point3D point;

    /**
     * Indicates whether reconstructed point is an inlier or not.
     */
    private boolean inlier;

    /**
     * Quality score of sampled point. The larger the value, the better the
     * quality. This is used for robust estimators such as PROSAC or PROMedS.
     * This value is typically obtained from algorithms determining point
     * correspondences.
     */
    private double qualityScore = DEFAULT_QUALITY_SCORE;

    /**
     * Covariance of reconstructed point. This can be computed during point
     * triangularization.
     */
    private Matrix covariance;

    /**
     * Color data of reconstructed point (i.e. RGB or YUV values), if available.
     */
    private PointColorData colorData;

    /**
     * Creates an instance having default values.
     */
    public ReconstructedPoint3D() {
    }

    /**
     * Creates a deep copy of the provided instance.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as the instance being created.
     */
    public ReconstructedPoint3D(final ReconstructedPoint3D other) {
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
     * Gets coordinates of reconstructed 3D point.
     *
     * @return coordinates of reconstructed 3D point.
     */
    public Point3D getPoint() {
        return point;
    }

    /**
     * Sets coordinates of reconstructed 3D point.
     *
     * @param point coordinates of reconstructed 3D point.
     */
    public void setPoint(final Point3D point) {
        this.point = point;
    }

    /**
     * Indicates whether reconstructed point is an inlier or not.
     *
     * @return true if reconstructed point is an inlier, false otherwise.
     */
    public boolean isInlier() {
        return inlier;
    }

    /**
     * Specifies whether reconstructed point is an inlier or not.
     *
     * @param inlier true if reconstructed point is an inlier, false otherwise.
     */
    public void setInlier(final boolean inlier) {
        this.inlier = inlier;
    }

    /**
     * Gets quality score of sampled point. The larger the value, the better the
     * quality. This is used for robust estimators such as PROSAC or PROMedS.
     * This value is typically obtained from algorithms determining point
     * correspondences.
     *
     * @return quality score of sampled point.
     */
    public double getQualityScore() {
        return qualityScore;
    }

    /**
     * Sets quality score of sampled point. The larger the value, the better the
     * quality. This is used for robust estimators such as PROSAC or PROMedS.
     * This value is typically obtained from algorithms determining point
     * correspondences.
     *
     * @param qualityScore quality score of sampled point.
     */
    public void setQualityScore(final double qualityScore) {
        this.qualityScore = qualityScore;
    }

    /**
     * Gets covariance of reconstructed point. This is obtained from the
     * algorithms determining points of interest or point correspondences.
     * This might be null if covariance cannot be determined.
     *
     * @return covariance of reconstructed point.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Sets covariance of reconstructed point. This is obtained from the
     * algorithms determining points of interest or point correspondences.
     *
     * @param covariance covariance of reconstructed point.
     */
    public void setCovariance(final Matrix covariance) {
        this.covariance = covariance;
    }

    /**
     * Gets the accuracy of this point from its covariance, ignoring any error of the scale of the reconstruction.
     * <p>
     * This is the same as calling {@link #getAccuracy(double, double)} with a relative scale error of 0.
     *
     * @param confidence probability of the ellipsoid of the accuracy to contain the true position of the point, greater
     *                   than 0 and up to 1.
     * @return accuracy of this point, or null if there is no covariance, if it has elements that are not finite or if it
     * cannot be decomposed.
     * @throws IllegalArgumentException if the confidence is not greater than 0 and up to 1 or is NaN.
     * @throws IllegalStateException    if the covariance is not 3 x 3.
     */
    public Accuracy3D getAccuracy(final double confidence) {
        return getAccuracy(confidence, 0.0);
    }

    /**
     * Gets the accuracy of this point from its covariance and the relative error of the scale of the reconstruction.
     * <p>
     * The ellipsoid of the accuracy, once moved to this point, contains the true position of the point with a probability
     * equal to the confidence, assuming that the error of the point is Gaussian. {@link Accuracy3D#toEllipsoid()} gives
     * it centered at the origin of coordinates. A confidence of 1 gives an ellipsoid
     * with infinite semi-axes when the covariance has full rank. When it does not, the semi-axes of the directions
     * without uncertainty are NaN at that confidence, and all of them are NaN when the covariance is zero.
     * <p>
     * The covariance does not include the error of the scale of the reconstruction, which
     * {@link KnownBaselineSparseReconstructor#getRelativeScaleError()} provides. A relative error {@code e} of the
     * scale moves the point along the line that joins it with the origin of the reconstruction, so {@code e^2 X X'} is
     * added to the covariance, where {@code X} are the inhomogeneous coordinates of the point.
     * <p>
     * A new result is computed on each call, and the covariance of this point is not modified.
     *
     * @param confidence         probability of the ellipsoid of the accuracy to contain the true position of the point,
     *                           greater than 0 and up to 1.
     * @param relativeScaleError relative error of the scale of the reconstruction, or 0 to ignore it.
     * @return accuracy of this point, or null if there is no covariance, if it has elements that are not finite, if a
     * non-zero scale error is given and the coordinates of this point are missing or not finite, or if the covariance
     * cannot be decomposed.
     * @throws IllegalArgumentException if the confidence is not greater than 0 and up to 1 or is NaN, or if the scale
     *                                  error is negative, NaN or infinite.
     * @throws IllegalStateException    if the covariance is not 3 x 3.
     */
    public Accuracy3D getAccuracy(final double confidence, final double relativeScaleError) {
        // without a covariance only the arguments are checked, which is done before checking the state of this point
        CovarianceAccuracy.accuracy(null, confidence, relativeScaleError, null);
        if (covariance != null
                && (covariance.getRows() != COVARIANCE_SIZE || covariance.getColumns() != COVARIANCE_SIZE)) {
            throw new IllegalStateException("covariance must be 3 x 3");
        }
        return CovarianceAccuracy.accuracy(covariance, confidence, relativeScaleError, point);
    }

    /**
     * Gets color data of reconstructed point (i.e. RGB or YUV values), if
     * available.
     *
     * @return color data of reconstructed point or null.
     */
    public PointColorData getColorData() {
        return colorData;
    }

    /**
     * Sets color data of reconstructed point (i.e. RGB or YUV values), if
     * available.
     *
     * @param colorData color data of reconstructed point or null.
     */
    public void setColorData(final PointColorData colorData) {
        this.colorData = colorData;
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance having the same state.
     * @throws IllegalArgumentException if this instance belongs to a subclass that does not override this method.
     */
    @Override
    public ReconstructedPoint3D copy() {
        return new ReconstructedPoint3D(this);
    }

    /**
     * Replaces the state of this instance with a deep copy of the state of the provided instance.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance.
     */
    @Override
    public void copyFrom(final ReconstructedPoint3D other) {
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
    public void copyTo(final ReconstructedPoint3D result) {
        result.copyFrom(this);
    }

    /**
     * Replaces the state defined by this class with a deep copy of the state of the provided instance. It is private so
     * that the copy constructor does not call any overridable method.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance.
     */
    private void copyState(final ReconstructedPoint3D other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }

        // every nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var pointCopy = other.point == null ? null : other.point.copy();
        final var covarianceCopy = other.covariance == null ? null : new Matrix(other.covariance);
        final var colorDataCopy = other.colorData == null ? null : other.colorData.copy();

        id = other.id;
        point = pointCopy;
        inlier = other.inlier;
        qualityScore = other.qualityScore;
        covariance = covarianceCopy;
        colorData = colorDataCopy;
    }
}
