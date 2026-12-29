/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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

/**
 * Distance between two reconstructed points, or length of the path through several of them, together with its
 * variance.
 * <p>
 * The distance and its standard deviation are expressed in the units of the points, and the variance in their square.
 * <p>
 * Instances of this class are immutable, and are created by {@link ReconstructionDistanceEstimator}.
 */
public final class ReconstructionDistance {

    /**
     * Distance between two points, or length of a path.
     */
    private final double distance;

    /**
     * Variance of the distance.
     */
    private final double variance;

    /**
     * Mode used to compute the variance.
     */
    private final ReconstructionDistanceCorrelationMode correlationMode;

    /**
     * Constructor.
     *
     * @param distance        distance between two points, or length of a path.
     * @param variance        variance of the distance, zero or greater.
     * @param correlationMode mode used to compute the variance, either
     *                        {@link ReconstructionDistanceCorrelationMode#INDEPENDENT} or
     *                        {@link ReconstructionDistanceCorrelationMode#CORRELATED}.
     */
    ReconstructionDistance(
            final double distance, final double variance,
            final ReconstructionDistanceCorrelationMode correlationMode) {
        this.distance = distance;
        this.variance = variance;
        this.correlationMode = correlationMode;
    }

    /**
     * Gets the distance between two points, or the length of the path.
     *
     * @return distance between two points, or length of the path.
     */
    public double getDistance() {
        return distance;
    }

    /**
     * Gets the variance of the distance.
     *
     * @return variance of the distance, which is zero or positive.
     */
    public double getVariance() {
        return variance;
    }

    /**
     * Gets the standard deviation of the distance.
     *
     * @return square root of the variance of the distance.
     */
    public double getStandardDeviation() {
        return Math.sqrt(variance);
    }

    /**
     * Gets the mode used to compute the variance.
     *
     * @return {@link ReconstructionDistanceCorrelationMode#INDEPENDENT} or
     * {@link ReconstructionDistanceCorrelationMode#CORRELATED}, never
     * {@link ReconstructionDistanceCorrelationMode#AUTOMATIC}.
     */
    public ReconstructionDistanceCorrelationMode getCorrelationMode() {
        return correlationMode;
    }
}
