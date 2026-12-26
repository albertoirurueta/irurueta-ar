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

import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/**
 * Creates inputs of bundle adjustments that have their data split into several groups, as Mockito mocks.
 */
final class GroupedBundleAdjusterInputs {

    /**
     * Constructor, which is never used.
     */
    private GroupedBundleAdjusterInputs() {
    }

    /**
     * Splits an input of a single group into groups.
     *
     * @param input          input of a single group.
     * @param pointsPerGroup maximum number of points of each group.
     * @return an input with the same data in groups.
     * @throws ReconstructionException if the input cannot be read.
     */
    static BundleAdjusterInput split(final BundleAdjusterInput input, final int pointsPerGroup)
            throws ReconstructionException {
        final var data = input.read(0);
        final var numberOfPoints = data.points().size();
        final var numberOfGroups = (numberOfPoints + pointsPerGroup - 1) / pointsPerGroup;

        final var result = mock(BundleAdjusterInput.class);
        when(result.getCameras()).thenReturn(input.getCameras());
        when(result.getNumberOfGroups()).thenReturn(numberOfGroups);
        when(result.getNumberOfPoints(anyInt())).thenAnswer(invocation ->
                group(data, invocation.getArgument(0), pointsPerGroup).points().size());
        when(result.getNumberOfSamples(anyInt())).thenAnswer(invocation ->
                group(data, invocation.getArgument(0), pointsPerGroup).samples().stream().mapToInt(List::size).sum());
        when(result.read(anyInt())).thenAnswer(invocation ->
                group(data, invocation.getArgument(0), pointsPerGroup));
        return result;
    }

    /**
     * Gets a group of some data.
     *
     * @param data           all the data.
     * @param group          position of the group.
     * @param pointsPerGroup maximum number of points of each group.
     * @return the data of the group.
     */
    private static BundleAdjusterPointGroup group(
            final BundleAdjusterPointGroup data, final int group, final int pointsPerGroup) {
        final var start = group * pointsPerGroup;
        final var end = Math.min(start + pointsPerGroup, data.points().size());
        return new BundleAdjusterPointGroup(data.points().subList(start, end), data.samples().subList(start, end));
    }
}
