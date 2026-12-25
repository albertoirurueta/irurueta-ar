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

import java.util.List;
import java.util.Objects;

/**
 * A group of consecutive points of a {@link BundleAdjusterInput}, with the 2D samples where each of them has been
 * observed.
 * <p>
 * The lists are copied and cannot be modified. The points and samples themselves are not copied.
 *
 * @param points  points of the group, in order; neither the list nor its elements can be {@code null}.
 * @param samples samples of each point: {@code samples.get(i)} are the samples of point {@code i}, so it has as many
 *                elements as {@code points}. A point can have no samples, but neither the list, the lists it contains
 *                nor their elements can be {@code null}.
 */
public record BundleAdjusterPointGroup(List<ReconstructedPoint3D> points, List<List<Sample2D>> samples) {

    /**
     * Validates and copies the components.
     *
     * @throws IllegalArgumentException if any list or element is {@code null}, or if {@code points} and
     *                                  {@code samples} have different sizes.
     */
    public BundleAdjusterPointGroup {
        if (points == null || points.stream().anyMatch(Objects::isNull)) {
            throw new IllegalArgumentException("points and their elements are required");
        }
        if (samples == null || samples.stream().anyMatch(
                list -> list == null || list.stream().anyMatch(Objects::isNull))) {
            throw new IllegalArgumentException("samples and their elements are required");
        }
        if (points.size() != samples.size()) {
            throw new IllegalArgumentException("points and samples must have the same size");
        }

        points = List.copyOf(points);
        samples = List.copyOf(samples.stream().map(List::copyOf).toList());
    }
}
