/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.Point2D;

import java.io.Serial;
import java.io.Serializable;

/**
 * Contains data of a 2D point sample on a given view.
 * <p>
 * Instances can be copied. Copies are deep, so that they do not share the point, the reconstructed point, the covariance
 * nor the color data with the original instance. A subclass having its own state must override {@link #copy()} and
 * {@link #copyFrom(Sample2D)}, calling {@code super.copyFrom(other)} in the latter.
 */
public class Sample2D implements Serializable, Copyable<Sample2D> {

    /**
     * Default quality score value.
     */
    public static final double DEFAULT_QUALITY_SCORE = 1.0;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = 2404714206163262870L;

    /**
     * ID to identify this instance. This is useful in case that this data is
     * stored in some sort of database and must be set externally.
     */
    private String id;

    /**
     * ID of view where 2D point has been sampled.
     */
    private int viewId;

    /**
     * 2D sampled point coordinates.
     */
    private Point2D point;

    /**
     * 3D reconstructed point.
     */
    private ReconstructedPoint3D reconstructedPoint;

    /**
     * Quality score of sampled point. The larger the value, the
     * better the quality. This is used for robust estimators such
     * as PROSAC or PROMedS.
     * This value is typically obtained from algorithms determining quality of
     * points of interest.
     */
    private double qualityScore = DEFAULT_QUALITY_SCORE;

    /**
     * Covariance of sampled points. This is obtained from the algorithms
     * determining points of interest or point correspondences.
     * If covariance cannot be determined, a typical value might be to
     * consider 1 pixel accuracy.
     * This might be null if covariance cannot be determined.
     */
    private Matrix covariance;

    /**
     * Color data of sampled point (i.e. RGB or YUV values), if available.
     */
    private PointColorData colorData;

    /**
     * Id of the reconstructed point this sample belongs to, or null if it belongs to no point. It is set by the
     * reconstructor.
     */
    private String pointId;

    /**
     * Indicates whether this sample is an inlier. It is false when its reprojection error exceeds the triangulation
     * threshold.
     */
    private boolean inlier = true;

    /**
     * Creates a sample with default values.
     */
    public Sample2D() {
        // fields keep their default values
    }

    /**
     * Creates a deep copy of the provided instance.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as the instance being created, or if
     *                                  any of its nested objects cannot be copied.
     */
    public Sample2D(final Sample2D other) {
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
     * Gets id of view where 2D point has been sampled.
     *
     * @return id of view where 2D point has been sampled.
     */
    public int getViewId() {
        return viewId;
    }

    /**
     * Sets id of view where 2D point has been sampled.
     *
     * @param viewId id of view where 2D point has been sampled.
     */
    public void setViewId(final int viewId) {
        this.viewId = viewId;
    }

    /**
     * Gets 2D sampled point coordinates.
     *
     * @return 2D sampled point coordinates.
     */
    public Point2D getPoint() {
        return point;
    }

    /**
     * Sets 2D sampled point coordinates.
     *
     * @param point 2D sampled point coordinates.
     */
    public void setPoint(final Point2D point) {
        this.point = point;
    }

    /**
     * Gets 3D reconstructed point.
     *
     * @return 3D reconstructed point.
     */
    public ReconstructedPoint3D getReconstructedPoint() {
        return reconstructedPoint;
    }

    /**
     * Sets 3D reconstructed point.
     *
     * @param reconstructedPoint 3D reconstructed point.
     */
    public void setReconstructedPoint(final ReconstructedPoint3D reconstructedPoint) {
        this.reconstructedPoint = reconstructedPoint;
    }

    /**
     * Gets quality score of sampled point. The larger the value, the
     * better the quality. This is used for robust estimators such as
     * PROSAC or PROMEdS.
     * This value is typically obtained from algorithms determining quality of
     * points of interest.
     *
     * @return quality score of sampled point.
     */
    public double getQualityScore() {
        return qualityScore;
    }

    /**
     * Sets quality score of sampled point. The larger the value, the better
     * the quality. This is used for robust estimators such as PROSAC or
     * PROMedS.
     * This value is typically obtained from algorithms determining quality of
     * points of interest.
     *
     * @param qualityScore quality score of sampled point.
     */
    public void setQualityScore(final double qualityScore) {
        this.qualityScore = qualityScore;
    }

    /**
     * Gets covariance of sampled points. This is obtained from the algorithms
     * determining points of interest or point correspondences.
     * If covariance cannot be determined, a typical value might be to
     * consider 1 pixel accuracy.
     * This might be null if covariance cannot be determined.
     *
     * @return covariance of sampled points or null.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Sets covariance of sampled points. This is obtained from the algorithms
     * determining points of interest or point correspondences.
     * If covariance cannot be determined, a typical value might be to
     * consider 1 pixel accuracy.
     * This might be null if covariance cannot be determined.
     *
     * @param covariance covariance of sampled points.
     */
    public void setCovariance(final Matrix covariance) {
        this.covariance = covariance;
    }

    /**
     * Gets color data of sampled point (i.e. RGB or YUV values), if available.
     *
     * @return color data of sampled point or null.
     */
    public PointColorData getColorData() {
        return colorData;
    }

    /**
     * Sets color data of sampled point (i.e. RGB or YUV values), if available.
     *
     * @param colorData color data of sampled point or null.
     */
    public void setColorData(final PointColorData colorData) {
        this.colorData = colorData;
    }

    /**
     * Gets id of the reconstructed point this sample belongs to.
     *
     * @return id of the reconstructed point this sample belongs to, or null if it belongs to no point.
     */
    public String getPointId() {
        return pointId;
    }

    /**
     * Sets id of the reconstructed point this sample belongs to. It is set by the reconstructor.
     *
     * @param pointId id of the reconstructed point this sample belongs to, or null if it belongs to no point.
     */
    public void setPointId(final String pointId) {
        this.pointId = pointId;
    }

    /**
     * Indicates whether this sample is an inlier. It is false when its reprojection error exceeds the triangulation
     * threshold.
     *
     * @return true if this sample is an inlier, false otherwise.
     */
    public boolean isInlier() {
        return inlier;
    }

    /**
     * Sets whether this sample is an inlier. It is false when its reprojection error exceeds the triangulation
     * threshold.
     *
     * @param inlier true if this sample is an inlier, false otherwise.
     */
    public void setInlier(final boolean inlier) {
        this.inlier = inlier;
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance having the same state.
     * @throws IllegalArgumentException if this instance belongs to a subclass that does not override this method, or if
     *                                  any of its nested objects cannot be copied.
     */
    @Override
    public Sample2D copy() {
        return new Sample2D(this);
    }

    /**
     * Replaces the state of this instance with a deep copy of the state of the provided instance.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance, or if any of its
     *                                  nested objects cannot be copied.
     */
    @Override
    public void copyFrom(final Sample2D other) {
        copyState(other);
    }

    /**
     * Replaces the state of the provided instance with a deep copy of the state of this instance.
     *
     * @param result instance to copy to.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same class as this instance, or if any of the
     *                                  nested objects of this instance cannot be copied.
     */
    @Override
    public void copyTo(final Sample2D result) {
        result.copyFrom(this);
    }

    /**
     * Creates a copy of another sample. Every field is copied except the reconstructed point, which is null in the
     * copy. The copy is shallow: the point, covariance and color data instances are shared with the other sample.
     *
     * @param other sample to copy from.
     * @return a new sample having the values of the other one, without reconstructed point.
     * @throws NullPointerException if {@code other} is {@code null}.
     */
    static Sample2D shallowCopyWithoutPoint(final Sample2D other) {
        final var result = new Sample2D();
        result.id = other.id;
        result.viewId = other.viewId;
        result.point = other.point;
        result.qualityScore = other.qualityScore;
        result.covariance = other.covariance;
        result.colorData = other.colorData;
        result.pointId = other.pointId;
        result.inlier = other.inlier;
        return result;
    }

    /**
     * Replaces the state defined by this class with a deep copy of the state of the provided instance. It is private so
     * that the copy constructor does not call any overridable method.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance, or if any of its
     *                                  nested objects cannot be copied.
     */
    private void copyState(final Sample2D other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }

        // every nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var pointCopy = other.point == null ? null : other.point.copy();
        final var reconstructedPointCopy = other.reconstructedPoint == null ? null : other.reconstructedPoint.copy();
        final var covarianceCopy = other.covariance == null ? null : new Matrix(other.covariance);
        final var colorDataCopy = other.colorData == null ? null : other.colorData.copy();

        id = other.id;
        viewId = other.viewId;
        point = pointCopy;
        reconstructedPoint = reconstructedPointCopy;
        qualityScore = other.qualityScore;
        covariance = covarianceCopy;
        colorData = colorDataCopy;
        pointId = other.pointId;
        inlier = other.inlier;
    }
}
