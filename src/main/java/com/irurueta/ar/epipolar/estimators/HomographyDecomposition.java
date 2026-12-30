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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.EuclideanTransformation3D;

/**
 * Contains decomposition data of an homography.
 */
public class HomographyDecomposition implements Copyable<HomographyDecomposition> {

    /**
     * Length of plane normal vector.
     */
    public static final int PLANE_NORMAL_LENGTH = 3;

    /**
     * Contains rotation and translation obtained from homography decomposition.
     */
    private EuclideanTransformation3D transformation;

    /**
     * Contains computed plane normal obtained from homography decomposition.
     */
    private double[] planeNormal;

    /**
     * Distance to computed plane.
     */
    private double planeDistance;

    /**
     * Constructor.
     */
    public HomographyDecomposition() {
    }

    /**
     * Constructor.
     *
     * @param transformation transformation containing rotation and translation
     *                       obtained from homography decomposition.
     * @param planeNormal    computed plane normal obtained from homography
     *                       decomposition.
     * @param planeDistance  distance to computed plane.
     * @throws IllegalArgumentException if provided plane normal does not have
     *                                  length 3.
     */
    public HomographyDecomposition(final EuclideanTransformation3D transformation, final double[] planeNormal,
                                   final double planeDistance) {
        setPlaneNormal(planeNormal);
        this.transformation = transformation;
        this.planeDistance = planeDistance;
    }

    /**
     * Copy constructor.
     * Creates a deep copy of provided decomposition.
     *
     * @param other decomposition to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as the instance being created.
     */
    public HomographyDecomposition(final HomographyDecomposition other) {
        copyState(other);
    }

    /**
     * Gets rotation and translation obtained from homography decomposition.
     *
     * @return rotation and translation obtained from homography decomposition.
     */
    public EuclideanTransformation3D getTransformation() {
        return transformation;
    }

    /**
     * Sets rotation and translation obtained from homography decomposition.
     *
     * @param transformation rotation and translation obtained from homography
     *                       decomposition.
     */
    public void setTransformation(final EuclideanTransformation3D transformation) {
        this.transformation = transformation;
    }

    /**
     * Gets computed plane normal obtained from homography decomposition.
     *
     * @return plane normal obtained from homography decomposition.
     */
    public double[] getPlaneNormal() {
        return planeNormal;
    }

    /**
     * Sets computed plane normal obtained from homography decomposition.
     *
     * @param planeNormal plane normal obtained from homography decomposition.
     * @throws IllegalArgumentException if provided plane normal does not have
     *                                  length 3.
     */
    public final void setPlaneNormal(final double[] planeNormal) {
        if (planeNormal.length != PLANE_NORMAL_LENGTH) {
            throw new IllegalArgumentException();
        }
        this.planeNormal = planeNormal;
    }

    /**
     * Gets distance to computed plane.
     *
     * @return distance to computed plane.
     */
    public double getPlaneDistance() {
        return planeDistance;
    }

    /**
     * Sets distance to computed plane.
     *
     * @param planeDistance distance to computed plane.
     */
    public void setPlaneDistance(final double planeDistance) {
        this.planeDistance = planeDistance;
    }

    /**
     * Creates a deep copy of this decomposition.
     *
     * @return a new instance with a deep copy of the state of this instance.
     */
    @Override
    public HomographyDecomposition copy() {
        return new HomographyDecomposition(this);
    }

    /**
     * Replaces the whole state of this instance with a deep copy of the state of provided decomposition.
     *
     * @param other decomposition to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance (this instance is
     *                                  left unmodified).
     */
    @Override
    public void copyFrom(final HomographyDecomposition other) {
        copyState(other);
    }

    /**
     * Copies the state of this instance into provided decomposition.
     *
     * @param result decomposition where the copy is stored.
     * @throws NullPointerException     if {@code result} is {@code null}.
     * @throws IllegalArgumentException if {@code result} is not of the same class as this instance ({@code result} is
     *                                  left unmodified).
     */
    @Override
    public void copyTo(final HomographyDecomposition result) {
        result.copyFrom(this);
    }

    /**
     * Deep copies the state of provided decomposition into this instance. It is shared by the copy constructor and
     * {@link #copyFrom(HomographyDecomposition)}, so that the constructor does not call an overridable method.
     *
     * @param other decomposition to copy from.
     * @throws NullPointerException     if {@code other} is {@code null}.
     * @throws IllegalArgumentException if {@code other} is not of the same class as this instance.
     */
    private void copyState(final HomographyDecomposition other) {
        if (other.getClass() != getClass()) {
            throw new IllegalArgumentException("Instances must be of the same class");
        }
        if (other == this) {
            return;
        }

        // every nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var transformationCopy = other.transformation != null ? other.transformation.copy() : null;

        transformation = transformationCopy;
        planeNormal = other.planeNormal != null ? other.planeNormal.clone() : null;
        planeDistance = other.planeDistance;
    }
}
