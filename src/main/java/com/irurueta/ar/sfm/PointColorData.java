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

/**
 * Contains color information for a given point.
 * <p>
 * Subclasses must implement {@link #copy()}, returning a new instance of their own class. A subclass having state of
 * its own must also override {@link #copyFrom(PointColorData)}, calling {@code super.copyFrom(other)} before copying
 * that state.
 */
public abstract class PointColorData implements Serializable, Copyable<PointColorData> {
    /**
     * Default quality score value.
     */
    public static final double DEFAULT_QUALITY_SCORE = 1.0;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = -9215353403980405929L;

    /**
     * ID to identify this instance. This is useful in case that this data is
     * stored in some sort of database and must be set externally.
     */
    private String id;

    /**
     * Quality score of color data. The larger the value the higher the
     * quality of color data.
     */
    private double qualityScore = DEFAULT_QUALITY_SCORE;

    /**
     * Constructor.
     */
    protected PointColorData() {
    }

    /**
     * Copy constructor.
     *
     * @param other instance to be copied.
     * @throws NullPointerException     if the provided instance is null.
     * @throws IllegalArgumentException if the provided instance is not of the same class as the one being created.
     */
    protected PointColorData(final PointColorData other) {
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
     * Quality score of color data. The larger the value the higher the quality
     * of color data.
     *
     * @return quality score.
     */
    public double getQualityScore() {
        return qualityScore;
    }

    /**
     * Sets quality score of color data. The larger the value the higher the
     * quality of color data.
     *
     * @param qualityScore quality score to be set.
     */
    public void setQualityScore(final double qualityScore) {
        this.qualityScore = qualityScore;
    }

    /**
     * Averages this color data with provided one and stores the result into
     * provided instance.
     *
     * @param other  other instance to average color data with.
     * @param result instance where result of average will be stored.
     */
    public abstract void average(PointColorData other, PointColorData result);

    /**
     * Creates a copy of this instance.
     *
     * @return a new instance of the same class as this one, containing the same data.
     */
    @Override
    public abstract PointColorData copy();

    /**
     * Copies the data of the provided instance into this one.
     * <p>
     * A subclass having state of its own must override this method, calling {@code super.copyFrom(other)} before
     * copying that state.
     *
     * @param other instance to copy data from.
     * @throws NullPointerException     if the provided instance is null.
     * @throws IllegalArgumentException if the provided instance is not of the same class as this one.
     */
    @Override
    public void copyFrom(final PointColorData other) {
        copyState(other);
    }

    /**
     * Copies the data of this instance into the provided one.
     *
     * @param result instance where data will be copied to.
     * @throws NullPointerException     if the provided instance is null.
     * @throws IllegalArgumentException if the provided instance is not of the same class as this one.
     */
    @Override
    public void copyTo(final PointColorData result) {
        result.copyFrom(this);
    }

    /**
     * Copies the data held by this class from the provided instance. It is shared by the copy constructor and
     * {@link #copyFrom(PointColorData)}, so that the constructor does not call an overridable method.
     *
     * @param other instance to copy data from.
     * @throws NullPointerException     if the provided instance is null.
     * @throws IllegalArgumentException if the provided instance is not of the same class as this one.
     */
    private void copyState(final PointColorData other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }
        id = other.id;
        qualityScore = other.qualityScore;
    }
}
