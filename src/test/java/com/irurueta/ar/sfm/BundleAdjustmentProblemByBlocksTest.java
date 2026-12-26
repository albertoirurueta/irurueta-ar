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

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.stream.Collectors;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

/**
 * Runs the tests of {@link BundleAdjustmentProblemTest} with a problem that works by blocks, whose input is split
 * into several groups.
 */
class BundleAdjustmentProblemByBlocksTest extends BundleAdjustmentProblemTest {

    /**
     * Number of points of each group.
     */
    private static final int POINTS_PER_GROUP = 4;

    /**
     * Number of views of the scenes.
     */
    private static final int VIEWS = 3;

    /**
     * Number of points of the scenes, which are split into 3 groups.
     */
    private static final int POINTS = 12;

    /**
     * Number of groups of the scenes.
     */
    private static final int GROUPS = 3;

    /**
     * Number of samples of each group.
     */
    private static final int GROUP_SAMPLES = VIEWS * POINTS_PER_GROUP;

    /**
     * Going through all the samples in order reads each group once, and only one group is kept at a time.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getSample_whenSamplesInOrder_readsEachGroupOnce() throws ReconstructionException {
        final var input = input();
        final var problem = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true);
        // the problem starts with the last group loaded once it has been validated
        problem.getSample(0);
        clearInvocations(input);

        for (var sample = 0; sample < problem.getNumberOfSamples(); sample++) {
            problem.getSample(sample);
        }

        verify(input, times(GROUPS - 1)).read(anyInt());
        verify(input).read(1);
        verify(input).read(2);
    }

    /**
     * A group that was replaced by another one is read again, also when a source point is requested.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getSourcePoint_whenAnotherGroupWasLoaded_readsGroupAgain() throws ReconstructionException {
        final var input = input();
        final var problem = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true);
        final var first = problem.getSourcePoint(0);
        clearInvocations(input);

        problem.getSample(GROUP_SAMPLES);
        final var again = problem.getSourcePoint(0);

        assertSame(first, again);
        verify(input).read(1);
        verify(input).read(0);
        verify(input, times(2)).read(anyInt());
    }

    /**
     * An input that reuses the same lists for all groups gives the same values as one that does not.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void getObservation_whenInputReusesBuffers_returnsValuesOfTheSample() throws ReconstructionException {
        final var input = input();
        final var expected = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make());
        final var problem = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true);

        for (var sample = problem.getNumberOfSamples() - 1; sample >= 0; sample -= GROUP_SAMPLES - 1) {
            final var observation = problem.getObservation(sample);
            assertEquals(expected.getObservation(sample).getInhomX(), observation.getInhomX());
            assertEquals(expected.getObservation(sample).getInhomY(), observation.getInhomY());
            assertEquals(expected.getSampleView(sample), problem.getSampleView(sample));
            assertEquals(expected.getSamplePoint(sample), problem.getSamplePoint(sample));
            assertArrayEquals(new double[]{expected.currentDistance(sample)},
                    new double[]{problem.currentDistance(sample)});
        }
    }

    /**
     * An input that fails while the problem is validated gives its own exception.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void constructor_whenSecondReadOfGroupFails_throwsExceptionOfInput() throws ReconstructionException {
        final var input = input();
        final var first = input.read(0);
        final var exception = new ReconstructionException();
        when(input.read(0)).thenReturn(first).thenThrow(exception);

        final var thrown = assertThrows(ReconstructionException.class,
                () -> new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true));

        assertSame(exception, thrown);
    }

    /**
     * An input that fails after the validation makes accessors throw an unchecked exception with its own one.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void getSample_whenGroupCannotBeReadAgain_throwsUncheckedReconstructionException()
            throws ReconstructionException {
        final var input = input();
        final var problem = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true);
        final var exception = new ReconstructionException();
        doThrow(exception).when(input).read(0);

        final var thrown = assertThrows(BundleAdjustmentProblem.UncheckedReconstructionException.class,
                () -> problem.getSample(0));

        assertSame(exception, thrown.getCause());
        // the failed group is not considered to be loaded
        assertThrows(BundleAdjustmentProblem.UncheckedReconstructionException.class, () -> problem.getSample(0));
    }

    /**
     * A group whose sizes change is rejected.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void getSample_whenGroupSizesChange_throwsIllegalArgumentException() throws ReconstructionException {
        final var input = input();
        final var problem = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true);
        final var other = input.read(1);
        when(input.read(0)).thenReturn(new BundleAdjusterPointGroup(
                other.points().subList(0, 1), other.samples().subList(0, 1)));

        assertThrows(IllegalArgumentException.class, () -> problem.getSample(0));
    }

    /**
     * A group whose points change their number of samples is rejected, even if the sizes of the group are the same.
     *
     * @throws ReconstructionException never.
     */
    @Test
    void getSample_whenSamplesMoveBetweenPoints_throwsIllegalArgumentException() throws ReconstructionException {
        final var input = input();
        final var problem = new BundleAdjustmentProblem(input, BundleAdjusterConfiguration.make(), true);
        final var data = input.read(0);
        final var samples = data.samples().stream().map(List::copyOf).collect(Collectors.toList());
        final var all = new ArrayList<>(samples.get(0));
        all.addAll(samples.get(1));
        samples.set(0, all);
        samples.set(1, List.of());
        when(input.read(0)).thenReturn(new BundleAdjusterPointGroup(data.points(), samples));

        assertThrows(IllegalArgumentException.class, () -> problem.getSample(0));
    }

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

    /**
     * Creates an input of 3 groups, as a spy that can be stubbed.
     *
     * @return the input.
     * @throws ReconstructionException never.
     */
    private static BundleAdjusterInput input() throws ReconstructionException {
        return GroupedBundleAdjusterInputs.split(BundleAdjustmentScene.builder().views(VIEWS).points(POINTS).build()
                .createInput().toInput(), POINTS_PER_GROUP);
    }
}
