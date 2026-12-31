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

import java.util.IdentityHashMap;
import java.util.Map;

/**
 * Makes deep copies of the samples and reconstructed points held by an instance being copied.
 * <p>
 * Each sample and each point is copied only once, so that instances shared in the source are also shared in the copy. A
 * new copier must be used for each copy of an aggregate. Instances are not thread safe.
 */
final class SampleCopier {

    /**
     * Copies already made of samples, indexed by the identity of the original sample.
     */
    private final Map<Sample2D, Sample2D> sampleCopies = new IdentityHashMap<>();

    /**
     * Copies already made of reconstructed points, indexed by the identity of the original point.
     */
    private final Map<ReconstructedPoint3D, ReconstructedPoint3D> pointCopies = new IdentityHashMap<>();

    /**
     * Creates a copier that has not copied anything yet.
     */
    SampleCopier() {
        // maps start empty
    }

    /**
     * Gets the deep copy of a sample. The reconstructed point of the copy is the one given by
     * {@link #copy(ReconstructedPoint3D)}.
     *
     * @param sample sample to copy, or null.
     * @return copy of the sample, which is the same instance on every call for the same sample, or null if the sample is
     * null.
     * @throws IllegalArgumentException if the sample or any of its nested objects cannot be copied.
     */
    Sample2D copy(final Sample2D sample) {
        return sample == null ? null : sampleCopies.computeIfAbsent(sample, this::createCopy);
    }

    /**
     * Gets the deep copy of a reconstructed point.
     *
     * @param point point to copy, or null.
     * @return copy of the point, which is the same instance on every call for the same point, or null if the point is
     * null.
     * @throws IllegalArgumentException if the point cannot be copied.
     */
    ReconstructedPoint3D copy(final ReconstructedPoint3D point) {
        return point == null ? null : pointCopies.computeIfAbsent(point, ReconstructedPoint3D::copy);
    }

    /**
     * Copies a sample that has not been copied yet.
     *
     * @param sample sample to copy.
     * @return copy of the sample, referring to the shared copy of its reconstructed point.
     * @throws IllegalArgumentException if the sample or any of its nested objects cannot be copied.
     */
    private Sample2D createCopy(final Sample2D sample) {
        final var result = sample.copy();
        result.setReconstructedPoint(copy(sample.getReconstructedPoint()));
        return result;
    }
}
