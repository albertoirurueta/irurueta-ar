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
 * Contains configuration for a paired view sparse re-constructor.
 */
@SuppressWarnings("WeakerAccess")
public class PairedViewsSparseReconstructorConfiguration extends
        BasePairedViewsSparseReconstructorConfiguration<PairedViewsSparseReconstructorConfiguration> implements
        Serializable {

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = 7662067265408590749L;

    /**
     * Constructor.
     */
    public PairedViewsSparseReconstructorConfiguration() {
    }

    /**
     * Copy constructor. Creates a deep copy of the provided configuration.
     *
     * @param other configuration to be copied.
     * @throws NullPointerException     if the provided configuration is null.
     * @throws IllegalArgumentException if the provided configuration is not of the same concrete class as the
     *                                  instance being created.
     */
    public PairedViewsSparseReconstructorConfiguration(final PairedViewsSparseReconstructorConfiguration other) {
        super(other);
    }

    /**
     * Creates an instance of a sparse re-constructor configuration.
     *
     * @return configuration instance.
     */
    public static PairedViewsSparseReconstructorConfiguration make() {
        return new PairedViewsSparseReconstructorConfiguration();
    }

    /**
     * Creates a deep copy of this configuration.
     *
     * @return a new instance having the same state as this one.
     * @throws IllegalArgumentException if this instance belongs to a subclass that does not override this method.
     */
    @Override
    public PairedViewsSparseReconstructorConfiguration copy() {
        return new PairedViewsSparseReconstructorConfiguration(this);
    }
}
