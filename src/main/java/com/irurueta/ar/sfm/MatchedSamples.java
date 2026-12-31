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

import com.irurueta.geometry.Copyable;

import java.io.Serial;
import java.io.Serializable;
import java.util.BitSet;

/**
 * Contains data relating matched 2D points and their reconstructions.
 * <p>
 * Samples are identified by their view id, given by {@link #getViewIds()} at the position of the sample, and by
 * {@link Sample2D#getId()}, which is unique in its view. A reconstructed point is identified by
 * {@link ReconstructedPoint3D#getId()}. Sparse re-constructors keep samples, cameras and points themselves, so a match
 * only needs those ids for earlier samples and points, along with the sample of the new view.
 * <p>
 * Instances can be copied. Copies are deep, so that they do not share the samples, the reconstructed points, the view ids
 * nor the inliers with the original instance. Samples and points that are shared within the original instance are copied
 * only once, so that they are also shared within the copy. A subclass having its own state must override
 * {@link #copy()} and {@link #copyFrom(MatchedSamples)}, calling {@code super.copyFrom(other)} in the latter.
 */
public class MatchedSamples implements Serializable, Copyable<MatchedSamples> {

    /**
     * Default quality score value.
     */
    public static final double DEFAULT_QUALITY_SCORE = 1.0;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = 5357347608804301156L;

    /**
     * 2D matched samples on different views.
     * Each of these points correspond to projections of the same 3D point into
     * different views.
     */
    private Sample2D[] samples;

    /**
     * ID's of views where matched points belong to.
     */
    private int[] viewIds;

    /**
     * 3D reconstructed point. Initially, might not be available
     */
    private ReconstructedPoint3D reconstructedPoint;

    /**
     * Quality score of a match.
     */
    private double qualityScore = DEFAULT_QUALITY_SCORE;

    /**
     * Indicates whether match between a pair of views has been considered an
     * inlier or not.
     * Position 0 of this bitset corresponds to viewIds in positions 0 and 1,
     * position 1 of bitset corresponds to viewIds in positions 1 and 2, and so
     * on.
     */
    private BitSet inliers;

    /**
     * Creates an instance having default values.
     */
    public MatchedSamples() {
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
    public MatchedSamples(final MatchedSamples other) {
        copyState(other);
    }

    /**
     * Gets 2D matched samples on different views containing matched points.
     * Each of these points correspond to projections of the same 3D point into
     * different views.
     *
     * @return 2D matched samples on different views.
     */
    public Sample2D[] getSamples() {
        return samples;
    }

    /**
     * Sets 2D matched samples on different views containing matched points.
     * Each of these points correspond to projections of the same 3D point into
     * different views.
     *
     * @param samples 2D matched samples on different views.
     */
    public void setSamples(final Sample2D[] samples) {
        this.samples = samples;
    }

    /**
     * Gets id's of views where matched points belong to.
     *
     * @return id's of view where matched points belong to.
     */
    public int[] getViewIds() {
        return viewIds;
    }

    /**
     * Sets id's of views where matched points belong to.
     *
     * @param viewIds id's of views where matched points belong to.
     */
    public void setViewIds(final int[] viewIds) {
        this.viewIds = viewIds;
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
        if (samples != null) {
            for (final var sample : samples) {
                sample.setReconstructedPoint(reconstructedPoint);
            }
        }
    }

    /**
     * Gets quality score of match. The larger the value, the better the
     * quality. This is used for robust estimators such as PROSAC or PROMedS.
     * This value is typically obtained from algorithms determining scores for
     * matches.
     *
     * @return quality score of match.
     */
    public double getQualityScore() {
        return qualityScore;
    }

    /**
     * Sets quality score of match. The larger the value, the better the
     * quality. This is used for robust estimators such as PROSAC or PROMedS.
     * This value is typically obtained from algorithms determining scores for
     * matches.
     *
     * @param qualityScore quality score of match.
     */
    public void setQualityScore(final double qualityScore) {
        this.qualityScore = qualityScore;
    }

    /**
     * Indicates whether match between a pair of views has been considered an
     * inlier or not.
     * Position 0 of this bitset corresponds to viewIds in positions 0 and 1,
     * position 1 of bitset corresponds to viewIds in positions 1 and 2, and so
     * on.
     *
     * @return indicates whether match between a pair of views has been
     * considered an inlier or not.
     */
    public BitSet getInliers() {
        return inliers;
    }

    /**
     * Specifies whether match between a pair of views has been considered an
     * inlier or not.
     * Position 0 of this bitset corresponds to viewIds in positions 0 and 1,
     * position 1 of bitset corresponds to viewIds in positions 1 and 2, and so
     * on.
     *
     * @param inliers set indicating whether a match between a pair of views has
     *                been considered an inlier or not.
     */
    public void setInliers(final BitSet inliers) {
        this.inliers = inliers;
    }

    /**
     * Creates a deep copy of this instance.
     *
     * @return a new instance having the same state.
     * @throws IllegalArgumentException if this instance belongs to a subclass that does not override this method, or if
     *                                  any of its nested objects cannot be copied.
     */
    @Override
    public MatchedSamples copy() {
        return new MatchedSamples(this);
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
    public void copyFrom(final MatchedSamples other) {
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
    public void copyTo(final MatchedSamples result) {
        result.copyFrom(this);
    }

    /**
     * Replaces the state defined by this class with a deep copy of the state of the provided instance. It is private so
     * that the copy constructor does not call any overridable method. Fields are assigned directly, because
     * {@link #setReconstructedPoint(ReconstructedPoint3D)} would replace the points of the samples.
     *
     * @param other instance to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance, or if any of its
     *                                  nested objects cannot be copied.
     */
    private void copyState(final MatchedSamples other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }

        // every nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var copier = new SampleCopier();
        Sample2D[] samplesCopy = null;
        if (other.samples != null) {
            // cloning keeps the runtime type of the array
            samplesCopy = other.samples.clone();
            for (var i = 0; i < samplesCopy.length; i++) {
                samplesCopy[i] = copier.copy(samplesCopy[i]);
            }
        }

        final var reconstructedPointCopy = copier.copy(other.reconstructedPoint);

        samples = samplesCopy;
        viewIds = other.viewIds == null ? null : other.viewIds.clone();
        reconstructedPoint = reconstructedPointCopy;
        qualityScore = other.qualityScore;
        inliers = other.inliers == null ? null : (BitSet) other.inliers.clone();
    }
}
