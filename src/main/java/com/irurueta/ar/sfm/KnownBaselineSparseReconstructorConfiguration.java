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

import java.io.Serializable;

/**
 * Contains configuration for a multiple view sparse re-constructor assuming that the
 * initial baseline (separation between initial cameras) is known.
 */
public class KnownBaselineSparseReconstructorConfiguration extends
        BaseSparseReconstructorConfiguration<KnownBaselineSparseReconstructorConfiguration> implements Serializable {

    /**
     * Default camera baseline (expressed in a unit of distance such as meters).
     * Methods such as DIAC or Essential assume that the camera baseline is 1.0,
     * which yields a reconstruction up to scale, unless the real baseline is provided.
     */
    public static final double DEFAULT_BASELINE = 1.0;

    /**
     * Default standard deviation of the camera baseline (expressed in the same unit as the baseline). Zero means that
     * the baseline is taken as exact.
     */
    public static final double DEFAULT_BASELINE_STANDARD_DEVIATION = 0.0;

    /**
     * Camera baseline (expressed in a unit of distance such as meters).
     * Contains the real separation between camera centers so that the real scale of
     * cameras and reconstructed points can be retrieved.
     */
    private double baseline = DEFAULT_BASELINE;

    /**
     * Standard deviation of the camera baseline, expressed in the same unit as the baseline.
     */
    private double baselineStandardDeviation = DEFAULT_BASELINE_STANDARD_DEVIATION;

    /**
     * Creates an instance of a multiple view sparse re-constructor configuration with
     * known camera baseline.
     *
     * @return configuration instance.
     */
    public static KnownBaselineSparseReconstructorConfiguration make() {
        return new KnownBaselineSparseReconstructorConfiguration();
    }

    /**
     * Gets camera baseline (expressed in a unit of distance such as meters).
     * Contains the real separation between camera centers so that the real scale of
     * cameras and reconstructed points can be retrieved.
     *
     * @return camera baseline.
     */
    public double getBaseline() {
        return baseline;
    }

    /**
     * Sets camera baseline (expressed in a unit of distance such as meters).
     * Contains the real separation between camera centers so that the real scale
     * of cameras and reconstructed points can be retrieved.
     *
     * @param baseline camera baseline.
     * @return this instance so that methods can be easily chained.
     */
    public KnownBaselineSparseReconstructorConfiguration setBaseline(final double baseline) {
        this.baseline = baseline;
        return this;
    }

    /**
     * Gets the standard deviation of the camera baseline, expressed in the same unit as the baseline.
     * It describes the uncertainty of the scale of the reconstruction and is not added to any covariance.
     *
     * @return standard deviation of the camera baseline.
     */
    public double getBaselineStandardDeviation() {
        return baselineStandardDeviation;
    }

    /**
     * Sets the standard deviation of the camera baseline, expressed in the same unit as the baseline.
     * It describes the uncertainty of the scale of the reconstruction and is not added to any covariance.
     *
     * @param baselineStandardDeviation standard deviation of the camera baseline, zero or greater.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if the value is negative, NaN or infinite.
     */
    public KnownBaselineSparseReconstructorConfiguration setBaselineStandardDeviation(
            final double baselineStandardDeviation) {
        if (!Double.isFinite(baselineStandardDeviation) || baselineStandardDeviation < 0.0) {
            throw new IllegalArgumentException("baselineStandardDeviation must be finite and zero or greater");
        }
        this.baselineStandardDeviation = baselineStandardDeviation;
        return this;
    }
}
