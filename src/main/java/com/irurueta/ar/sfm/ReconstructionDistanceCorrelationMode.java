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
 * Indicates how the correlation between the errors of reconstructed points is treated when the variance of a distance
 * or of the length of a path is computed.
 */
public enum ReconstructionDistanceCorrelationMode {

    /**
     * The errors of different points are taken as independent, and only the covariance of each point is used.
     */
    INDEPENDENT,

    /**
     * The joint covariance of all the points is used, which includes the correlation between them.
     */
    CORRELATED,

    /**
     * {@link #CORRELATED} when a joint covariance of the points is provided, and {@link #INDEPENDENT} otherwise.
     */
    AUTOMATIC
}
