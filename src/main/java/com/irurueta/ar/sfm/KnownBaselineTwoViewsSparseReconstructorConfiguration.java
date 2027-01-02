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

import java.io.Serial;
import java.io.Serializable;

/**
 * Contains configuration for a two view sparse re-constructor assuming that the
 * baseline (separation between cameras) is known.
 */
public class KnownBaselineTwoViewsSparseReconstructorConfiguration extends
        BaseTwoViewsSparseReconstructorConfiguration<KnownBaselineTwoViewsSparseReconstructorConfiguration> implements
        Serializable {

    /**
     * Default camera baseline (expressed in a unit of distance such as meters).
     * Methods such as DIAC or Essential assume that the camera baseline is 1.0,
     * which yields a reconstruction up to scale, unless the real baseline is
     * provided.
     */
    public static final double DEFAULT_BASELINE = 1.0;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = -2050001000750505441L;

    /**
     * Camera baseline (expressed in a unit of distance such as meters).
     * Contains the real separation between camera centers so that the real
     * scale of cameras and reconstructed points can be retrieved.
     */
    private double baseline = DEFAULT_BASELINE;

    /**
     * Constructor.
     */
    public KnownBaselineTwoViewsSparseReconstructorConfiguration() {
    }

    /**
     * Copy constructor. Creates a deep copy of the provided configuration.
     *
     * @param other configuration to be copied.
     * @throws NullPointerException     if the provided configuration is null.
     * @throws IllegalArgumentException if the provided configuration is not of the same concrete class as the
     *                                  instance being created.
     */
    public KnownBaselineTwoViewsSparseReconstructorConfiguration(
            final KnownBaselineTwoViewsSparseReconstructorConfiguration other) {
        super(other);
        copyState(other);
    }

    /**
     * Creates an instance of a two views sparse re-constructor configuration
     * with known camera baseline.
     *
     * @return configuration instance.
     */
    public static KnownBaselineTwoViewsSparseReconstructorConfiguration make() {
        return new KnownBaselineTwoViewsSparseReconstructorConfiguration();
    }

    /**
     * Gets camera baseline (expressed in a unit of distance such as meters).
     * Contains the real separation between camera centers so that the real
     * scale of cameras and reconstructed points can be retrieved.
     *
     * @return camera baseline.
     */
    public double getBaseline() {
        return baseline;
    }

    /**
     * Sets camera baseline (expressed in a unit of distance such as meters).
     * Contains the real separation between camera centers so that the real
     * scale of cameras and reconstructed points can be retrieved.
     * <p>
     * The value is not checked here. A baseline that is not finite and greater than zero makes the reconstruction
     * fail with reason {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE}.
     *
     * @param baseline camera baseline.
     * @return this instance so that method can be easily chained.
     */
    public KnownBaselineTwoViewsSparseReconstructorConfiguration setBaseline(final double baseline) {
        this.baseline = baseline;
        return this;
    }

    /**
     * Creates a deep copy of this configuration.
     *
     * @return a new instance having the same state as this one.
     * @throws IllegalArgumentException if this instance belongs to a subclass that does not override this method.
     */
    @Override
    public KnownBaselineTwoViewsSparseReconstructorConfiguration copy() {
        return new KnownBaselineTwoViewsSparseReconstructorConfiguration(this);
    }

    /**
     * Copies the whole state of the provided configuration into this instance. Nested objects are deep copied and
     * replace the ones held by this instance. Copying an instance into itself has no effect.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException     if the provided configuration is null.
     * @throws IllegalArgumentException if the provided configuration is not of the same concrete class as this
     *                                  instance.
     */
    @Override
    public void copyFrom(final KnownBaselineTwoViewsSparseReconstructorConfiguration other) {
        super.copyFrom(other);
        copyState(other);
    }

    /**
     * Copies the fields declared by this class. The class of the provided configuration must have already been checked
     * by the parent class.
     *
     * @param other configuration to copy from.
     */
    private void copyState(final KnownBaselineTwoViewsSparseReconstructorConfiguration other) {
        baseline = other.baseline;
    }
}
