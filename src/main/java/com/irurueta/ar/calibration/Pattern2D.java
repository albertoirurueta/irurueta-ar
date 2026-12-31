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
package com.irurueta.ar.calibration;

import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.Point2D;

import java.util.List;

/**
 * Abstract representation of the 2D samples contained in a pattern.
 * Implementations for each pattern type will return the ideal coordinates
 * of a pattern to be used for camera calibration.
 * Coordinates of points returned by a pattern will be measured values in
 * the real world (expressed in meters). Measures are ideal values not affected
 * by any kind of distortion and as precise as possible, so they can be used for
 * camera calibration.
 * <p>
 * Patterns are {@link Copyable}. A subclass must implement {@link #copy()} and
 * {@link #copyFrom(Pattern2D)} following the contract of {@link Copyable}:
 * <ul>
 * <li>{@link #copy()} returns a new instance of the same concrete class having the
 * same state. It can be overridden with the subclass as covariant return type.</li>
 * <li>{@link #copyFrom(Pattern2D)} replaces the whole state of the instance with a
 * deep copy of the state of the provided one. It throws
 * {@link NullPointerException} if the argument is {@code null}, and
 * {@link IllegalArgumentException}, leaving the instance unmodified, if the
 * argument is not of the same concrete class.</li>
 * </ul>
 * A subclass of a concrete pattern that adds state must override both methods,
 * calling {@code super.copyFrom(other)} before copying the new state.
 * {@link #copyTo(Pattern2D)} is already implemented.
 */
public abstract class Pattern2D implements Copyable<Pattern2D> {

    /**
     * Returns ideal points coordinates contained in a pattern and expressed
     * in meters. These values are use for calibration purposes.
     *
     * @return ideal points coordinates.
     */
    public abstract List<Point2D> getIdealPoints();

    /**
     * Returns number of 2D points used by this pattern.
     *
     * @return number of 2D points used by this pattern.
     */
    public abstract int getNumberOfPoints();

    /**
     * Returns type of pattern.
     *
     * @return type of pattern.
     */
    public abstract Pattern2DType getType();

    /**
     * Creates a deep copy of this pattern.
     *
     * @return a new instance of the same concrete class, with the same state.
     */
    @Override
    public abstract Pattern2D copy();

    /**
     * Replaces the whole state of this pattern with a deep copy of the state of
     * provided pattern.
     *
     * @param other pattern to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same
     *                                  concrete class as this pattern.
     */
    @Override
    public abstract void copyFrom(Pattern2D other);

    /**
     * Copies the state of this pattern into provided pattern.
     *
     * @param result pattern where the copy is stored.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same
     *                                  concrete class as this pattern.
     */
    @Override
    public void copyTo(final Pattern2D result) {
        result.copyFrom(this);
    }

    /**
     * Creates an instance of a 2D pattern using provided type.
     *
     * @param type type of 2D pattern to create.
     * @return an instance of a 2D pattern.
     */
    public static Pattern2D create(final Pattern2DType type) {
        return type == Pattern2DType.QR ? new QRPattern2D() : new CirclesPattern2D();
    }
}
