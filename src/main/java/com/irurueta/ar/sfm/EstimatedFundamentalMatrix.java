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
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.Copyable;

import java.io.Serial;
import java.io.Serializable;
import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;
import java.util.stream.Collectors;

/**
 * Contains data of estimated fundamental matrix.
 * <p>
 * Instances can be copied. Copies are deep, so that they do not share the fundamental matrix, the covariance, the inliers
 * nor the samples with the original instance. Samples and reconstructed points that are shared within the original
 * instance, even by a left and a right sample, are copied only once, so that they are also shared within the copy. A
 * subclass having its own state must override {@link #copy()} and {@link #copyFrom(EstimatedFundamentalMatrix)}, calling
 * {@code super.copyFrom(other)} in the latter.
 */
public class EstimatedFundamentalMatrix implements Serializable, Copyable<EstimatedFundamentalMatrix> {

    /**
     * Default quality score value.
     */
    public static final double DEFAULT_QUALITY_SCORE = 1.0;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = 3638803471151720071L;

    /**
     * ID to identify this instance. This is useful in case that this data is
     * stored in some sort of database and must be set externally.
     */
    private String id;

    /**
     * Estimated fundamental matrix.
     */
    private FundamentalMatrix fundamentalMatrix;

    /**
     * Quality score of estimated fundamental matrix. The larger the value,
     * the better the quality.
     */
    private double qualityScore = DEFAULT_QUALITY_SCORE;

    /**
     * Covariance of estimated fundamental matrix. This can be computed during
     * estimation.
     */
    private Matrix covariance;

    /**
     * ID of first view related by fundamental matrix.
     */
    private int viewId1;

    /**
     * ID of second view related by fundamental matrix.
     */
    private int viewId2;

    /**
     * Indicates which samples used for fundamental matrix estimation where
     * considered inliers.
     */
    private BitSet inliers;

    /**
     * Left samples used for fundamental matrix estimation.
     */
    private List<Sample2D> leftSamples;

    /**
     * Right samples used for fundamental matrix estimation.
     */
    private List<Sample2D> rightSamples;

    /**
     * Creates an instance having default values.
     */
    public EstimatedFundamentalMatrix() {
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
    public EstimatedFundamentalMatrix(final EstimatedFundamentalMatrix other) {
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
     * Gets estimated fundamental matrix.
     *
     * @return estimated fundamental matrix.
     */
    public FundamentalMatrix getFundamentalMatrix() {
        return fundamentalMatrix;
    }

    /**
     * Sets estimated fundamental matrix.
     *
     * @param fundamentalMatrix estimated fundamental matrix.
     */
    public void setFundamentalMatrix(final FundamentalMatrix fundamentalMatrix) {
        this.fundamentalMatrix = fundamentalMatrix;
    }

    /**
     * Gets quality score of estimated fundamental matrix. The larger the value,
     * the better the quality.
     *
     * @return quality score of estimated fundamental matrix.
     */
    public double getQualityScore() {
        return qualityScore;
    }

    /**
     * Sets quality score of estimated fundamental matrix. The larger the value,
     * the better the quality.
     *
     * @param qualityScore quality score of estimated fundamental matrix.
     */
    public void setQualityScore(final double qualityScore) {
        this.qualityScore = qualityScore;
    }

    /**
     * Gets covariance of estimated fundamental matrix. This can be computed
     * during estimation.
     *
     * @return covariance of estimated fundamental matrix.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Sets covariance of estimated fundamental matrix. This can be computed
     * during estimation.
     *
     * @param covariance covariance of estimated fundamental matrix.
     */
    public void setCovariance(final Matrix covariance) {
        this.covariance = covariance;
    }

    /**
     * Gets id of first view related by fundamental matrix.
     *
     * @return id of first view related by fundamental matrix.
     */
    public int getViewId1() {
        return viewId1;
    }

    /**
     * Sets id of first view related by fundamental matrix.
     *
     * @param viewId1 id of first view related by fundamental matrix.
     */
    public void setViewId1(final int viewId1) {
        this.viewId1 = viewId1;
    }

    /**
     * Gets id of second view related by fundamental matrix.
     *
     * @return id of second view related by fundamental matrix.
     */
    public int getViewId2() {
        return viewId2;
    }

    /**
     * Sets id of second view related by fundamental matrix.
     *
     * @param viewId2 id of second view related by fundamental matrix.
     */
    public void setViewId2(final int viewId2) {
        this.viewId2 = viewId2;
    }

    /**
     * Indicates which samples used for fundamental matrix estimation where
     * considered inliers.
     *
     * @return which samples used for fundamental matrix estimation where
     * considered inliers.
     */
    public BitSet getInliers() {
        return inliers;
    }

    /**
     * Specifies which samples used for fundamental matrix estimation where
     * considered inliers.
     *
     * @param inliers which samples used for fundamental matrix estimation where
     *                considered inliers.
     */
    public void setInliers(final BitSet inliers) {
        this.inliers = inliers;
    }

    /**
     * Gets left samples used for fundamental matrix estimation.
     *
     * @return left samples used for fundamental matrix estimation.
     */
    public List<Sample2D> getLeftSamples() {
        return leftSamples;
    }

    /**
     * Sets left samples used for fundamental matrix estimation.
     *
     * @param leftSamples left samples used for fundamental matrix estimation.
     */
    public void setLeftSamples(final List<Sample2D> leftSamples) {
        this.leftSamples = leftSamples;
    }

    /**
     * Gets right samples used for fundamental matrix estimation.
     *
     * @return right samples used for fundamental matrix estimation.
     */
    public List<Sample2D> getRightSamples() {
        return rightSamples;
    }

    /**
     * Sets right samples used for fundamental matrix estimation.
     *
     * @param rightSamples right samples used for fundamental matrix estimation.
     */
    public void setRightSamples(final List<Sample2D> rightSamples) {
        this.rightSamples = rightSamples;
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance having the same state.
     * @throws IllegalArgumentException if this instance belongs to a subclass that does not override this method, or if
     *                                  any of its nested objects cannot be copied.
     */
    @Override
    public EstimatedFundamentalMatrix copy() {
        return new EstimatedFundamentalMatrix(this);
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
    public void copyFrom(final EstimatedFundamentalMatrix other) {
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
    public void copyTo(final EstimatedFundamentalMatrix result) {
        result.copyFrom(this);
    }

    /**
     * Copies a list of samples into a new list.
     *
     * @param samples samples to copy, or null.
     * @param copier  copier shared by all the lists of a copy.
     * @return a new list having the copies of the samples, or null if there is no list.
     * @throws IllegalArgumentException if any of the samples cannot be copied.
     */
    private static List<Sample2D> copySamples(final List<Sample2D> samples, final SampleCopier copier) {
        return samples == null ? null : samples.stream().map(copier::copy)
                .collect(Collectors.toCollection(ArrayList::new));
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
    private void copyState(final EstimatedFundamentalMatrix other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }

        // every nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var copier = new SampleCopier();
        final var fundamentalMatrixCopy = other.fundamentalMatrix == null ? null : other.fundamentalMatrix.copy();
        final var covarianceCopy = other.covariance == null ? null : new Matrix(other.covariance);
        final var inliersCopy = other.inliers == null ? null : (BitSet) other.inliers.clone();
        final var leftSamplesCopy = copySamples(other.leftSamples, copier);
        final var rightSamplesCopy = copySamples(other.rightSamples, copier);

        id = other.id;
        fundamentalMatrix = fundamentalMatrixCopy;
        qualityScore = other.qualityScore;
        covariance = covarianceCopy;
        viewId1 = other.viewId1;
        viewId2 = other.viewId2;
        inliers = inliersCopy;
        leftSamples = leftSamplesCopy;
        rightSamples = rightSamplesCopy;
    }
}
