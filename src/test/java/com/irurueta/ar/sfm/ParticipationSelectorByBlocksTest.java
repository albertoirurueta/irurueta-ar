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
 * Runs the tests of {@link ParticipationSelectorTest} with a problem that works by blocks, whose input is split into several groups.
 */
class ParticipationSelectorByBlocksTest extends ParticipationSelectorTest {

    /**
     * Number of points of each group.
     */
    private static final int POINTS_PER_GROUP = 4;

    /**
     * Creates the problem under test by blocks. Inputs that keep all data in memory are split into several groups, and
     * the other ones are used as they are.
     *
     * @param input         input of the problem.
     * @param configuration configuration of the adjustment.
     * @return the problem.
     * @throws ReconstructionException if the input cannot be read.
     */
    @Override
    BundleAdjustmentProblem createProblem(
            final BundleAdjusterInput input, final BundleAdjusterConfiguration configuration)
            throws ReconstructionException {
        final var grouped = input instanceof InMemoryBundleAdjusterInput
                ? GroupedBundleAdjusterInputs.split(input, POINTS_PER_GROUP) : input;
        return new BundleAdjustmentProblem(grouped, configuration, true);
    }
}
