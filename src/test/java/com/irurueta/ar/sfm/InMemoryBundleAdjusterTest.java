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

import com.irurueta.algebra.Matrix;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.mock;

/**
 * Tests {@link InMemoryBundleAdjuster}.
 */
class InMemoryBundleAdjusterTest extends BaseBundleAdjusterTest {

    /**
     * Noise of each coordinate of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Factor applied to the initial focal lengths when they are refined.
     */
    private static final double FOCAL_LENGTH_FACTOR = 1.05;

    /**
     * Number of cameras of the scene.
     */
    private static final int VIEWS = 5;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int COORDINATES = 3;

    /**
     * Relative tolerance between a block of a joint covariance and the covariance of its point.
     */
    private static final double BLOCK_TOLERANCE = 1e-9;

    /**
     * Positions of the requested points, which are not in the order of the input.
     */
    private static final List<Integer> REQUESTED = List.of(5, 0, 2);

    /**
     * Ids of the requested points.
     */
    private static final List<String> REQUESTED_IDS = REQUESTED.stream().map(i -> "point-" + i).toList();

    /**
     * Checks that a new adjuster has the default configuration, no listener and is not locked.
     */
    @Test
    void constructor_whenNoArguments_setsDefaults() {
        final var adjuster = new InMemoryBundleAdjuster();

        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_ITERATIONS,
                adjuster.getConfiguration().getMaxIterations());
        assertNull(adjuster.getListener());
        assertFalse(adjuster.isLocked());
    }

    /**
     * Checks that the given configuration is set.
     */
    @Test
    void constructor_whenConfiguration_setsIt() {
        final var configuration = BundleAdjusterConfiguration.make();

        final var adjuster = new InMemoryBundleAdjuster(configuration);

        assertSame(configuration, adjuster.getConfiguration());
        assertNull(adjuster.getListener());
    }

    /**
     * Checks that the given listener is set, together with a default configuration.
     */
    @Test
    void constructor_whenListener_setsIt() {
        final var listener = mock(BundleAdjusterListener.class);

        final var adjuster = new InMemoryBundleAdjuster(listener);

        assertSame(listener, adjuster.getListener());
        assertNotNull(adjuster.getConfiguration());
    }

    /**
     * Checks that the given configuration and listener are set.
     */
    @Test
    void constructor_whenConfigurationAndListener_setsThem() {
        final var configuration = BundleAdjusterConfiguration.make();
        final var listener = mock(BundleAdjusterListener.class);

        final var adjuster = new InMemoryBundleAdjuster(configuration, listener);

        assertSame(configuration, adjuster.getConfiguration());
        assertSame(listener, adjuster.getListener());
    }

    /**
     * Checks that a requested joint covariance has the covariances of the points in its diagonal blocks, and that it
     * does not depend on the covariances being kept, which are not turned on by the request.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenJointCovarianceRequested_returnsIt() throws Exception {
        final var kept = adjust(noisyConfiguration().setCovariancesKept(true)
                .setJointCovariancePointIds(REQUESTED_IDS));
        final var result = adjust(noisyConfiguration().setJointCovariancePointIds(REQUESTED_IDS));
        final var notRequested = adjust(noisyConfiguration());

        final var covariance = kept.getJointCovariance();
        assertJointCovariance(covariance, kept, REQUESTED);
        for (var i = 0; i < REQUESTED.size(); i++) {
            for (var j = 0; j < i; j++) {
                assertTrue(maxAbsolute(block(covariance, i, j)) > 0.0);
            }
        }
        assertArrayEquals(covariance.getBuffer(), result.getJointCovariance().getBuffer(), 0.0);
        assertFalse(result.isCovarianceAvailable());
        result.getCameras().forEach(camera -> assertNull(camera.getCovariance()));
        result.getPoints().forEach(point -> assertNull(point.getCovariance()));
        assertSameSolution(notRequested, result);
    }

    /**
     * Checks that there is no joint covariance when it is not requested.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenJointCovarianceNotRequested_returnsNull() throws Exception {
        final var result = adjust(noisyConfiguration().setCovariancesKept(true));

        assertNull(result.getJointCovariance());
        assertTrue(result.isCovarianceAvailable());
    }

    /**
     * Checks that an id that is not in the input is rejected.
     */
    @Test
    void adjust_whenJointCovarianceOfUnknownId_throwsIllegalArgumentException() {
        final var configuration = noisyConfiguration().setJointCovariancePointIds(List.of("unknown"));

        assertThrows(IllegalArgumentException.class, () -> adjust(configuration));
    }

    /**
     * Checks that the id of a held point is rejected.
     */
    @Test
    void adjust_whenJointCovarianceOfHeldPoint_throwsIllegalArgumentException() {
        final var configuration = noisyConfiguration().setHeldPoints(Set.of(REQUESTED.getFirst()))
                .setJointCovariancePointIds(REQUESTED_IDS);

        assertThrows(IllegalArgumentException.class, () -> adjust(configuration));
    }

    /**
     * Checks that an id that several points have is rejected.
     */
    @Test
    void adjust_whenJointCovarianceOfAmbiguousId_throwsIllegalArgumentException() {
        final var input = noisyScene().createInput();
        input.points().get(1).setId(REQUESTED_IDS.getFirst());
        final var adjuster = new InMemoryBundleAdjuster(
                noisyConfiguration().setJointCovariancePointIds(REQUESTED_IDS));

        assertThrows(IllegalArgumentException.class, () -> adjuster.adjust(input.toInput()));
    }

    /**
     * Checks that an adjustment that does not converge has no joint covariance and the same solution as without the
     * request.
     *
     * @param covariances whether covariances are kept.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void adjust_whenJointCovarianceRequestedAndNotConverged_keepsSolution(final boolean covariances)
            throws Exception {
        final var expected = adjust(noisyConfiguration().setCovariancesKept(covariances).setMaxIterations(1));

        final var result = adjust(noisyConfiguration().setCovariancesKept(covariances).setMaxIterations(1)
                .setJointCovariancePointIds(REQUESTED_IDS));

        assertFalse(result.isConverged());
        assertNull(result.getJointCovariance());
        assertSameSolution(expected, result);
    }

    /**
     * Checks that there is no joint covariance when a requested point is undetermined, and that the solution is the same
     * as without the request.
     *
     * @param covariances whether covariances are kept.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void adjust_whenJointCovarianceOfUndeterminedPoint_keepsSolution(final boolean covariances) throws Exception {
        final var scene = noisyScene();
        // a point with a single sample cannot be determined
        final var undetermined = scene.addPoint(0);
        final var input = scene.createInput().toInput();
        final var ids = List.of(REQUESTED_IDS.getFirst(), "point-" + undetermined);
        final var expected = new InMemoryBundleAdjuster(noisyConfiguration().setCovariancesKept(covariances))
                .adjust(input);

        final var result = new InMemoryBundleAdjuster(noisyConfiguration().setCovariancesKept(covariances)
                .setJointCovariancePointIds(ids)).adjust(input);

        assertTrue(result.isConverged());
        assertTrue(result.getUndeterminedPoints().contains(undetermined));
        assertNull(result.getJointCovariance());
        assertEquals(covariances, result.isCovarianceAvailable());
        assertSameSolution(expected, result);
    }

    /**
     * Checks that there is no joint covariance when covariances cannot be computed, and that the solution is the same as
     * without the request.
     *
     * @param covariances whether covariances are kept.
     * @throws Exception if the adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void adjust_whenJointCovarianceCannotBeComputed_keepsSolution(final boolean covariances) throws Exception {
        final var input = degenerateInput();
        final var expected = new InMemoryBundleAdjuster(
                BundleAdjusterConfiguration.make().setCovariancesKept(covariances)).adjust(input);

        final var result = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make()
                .setCovariancesKept(covariances).setJointCovariancePointIds(REQUESTED_IDS)).adjust(input);

        assertTrue(result.isConverged());
        assertNull(result.getJointCovariance());
        assertFalse(result.isCovarianceAvailable());
        assertSameSolution(expected, result);
    }

    /**
     * Checks the joint covariance when intrinsic parameters are shared.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenJointCovarianceAndSharedIntrinsics_returnsIt() throws Exception {
        final var input = BundleAdjustmentScene.builder().noise(NOISE).focalLengthFactor(FOCAL_LENGTH_FACTOR)
                .build().createInput().toInput();
        final var configuration = BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED).setJointCovariancePointIds(REQUESTED_IDS);

        final var result = new InMemoryBundleAdjuster(configuration).adjust(input);
        final var kept = new InMemoryBundleAdjuster(configuration.copy().setCovariancesKept(true)).adjust(input);

        assertJointCovariance(kept.getJointCovariance(), kept, REQUESTED);
        assertArrayEquals(kept.getJointCovariance().getBuffer(), result.getJointCovariance().getBuffer(), 0.0);
    }

    /**
     * Checks that points are not correlated when all cameras are held.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenJointCovarianceAndAllCamerasHeld_hasNullOffDiagonalBlocks() throws Exception {
        final var held = IntStream.range(0, VIEWS).map(BundleAdjustmentScene::viewId).boxed()
                .collect(Collectors.toSet());

        final var result = adjust(noisyConfiguration().setHeldViewIds(held).setCovariancesKept(true)
                .setJointCovariancePointIds(REQUESTED_IDS));

        final var covariance = result.getJointCovariance();
        assertJointCovariance(covariance, result, REQUESTED);
        for (var i = 0; i < REQUESTED.size(); i++) {
            for (var j = 0; j < i; j++) {
                assertEquals(0.0, maxAbsolute(block(covariance, i, j)), 0.0);
            }
        }
    }

    /**
     * Checks that a repeated id has equal blocks.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void adjust_whenJointCovarianceOfRepeatedId_hasEqualBlocks() throws Exception {
        final var ids = List.of(REQUESTED_IDS.getFirst(), REQUESTED_IDS.get(1), REQUESTED_IDS.getFirst());

        final var covariance = adjust(noisyConfiguration().setJointCovariancePointIds(ids)).getJointCovariance();

        final var first = block(covariance, 0, 0);
        assertEquals(first, block(covariance, 2, 2));
        assertEquals(first, block(covariance, 0, 2));
        assertEquals(first, block(covariance, 2, 0));
        // the blocks with another point are computed in a different order, so they are equal up to rounding
        final var cross = block(covariance, 0, 1);
        assertArrayEquals(cross.getBuffer(), block(covariance, 2, 1).getBuffer(),
                BLOCK_TOLERANCE * maxAbsolute(cross));
    }

    /**
     * Creates an in-memory adjuster.
     *
     * @param configuration configuration of the adjustment.
     * @param listener      listener to be notified of events, or null.
     * @return a new adjuster.
     */
    @Override
    BundleAdjuster createAdjuster(
            final BundleAdjusterConfiguration configuration, final BundleAdjusterListener listener) {
        return new InMemoryBundleAdjuster(configuration, listener);
    }

    /**
     * Gives the data in its single group.
     *
     * @param input all the data of the adjustment.
     * @return the same input.
     */
    @Override
    BundleAdjusterInput createInput(final InMemoryBundleAdjusterInput input) {
        return input;
    }

    /**
     * Creates the noisy scene used by the tests of joint covariances.
     *
     * @return the scene.
     */
    private static BundleAdjustmentScene noisyScene() {
        return BundleAdjustmentScene.builder().noise(NOISE).build();
    }

    /**
     * Creates the configuration used by the tests of joint covariances.
     *
     * @return a new default configuration.
     */
    private static BundleAdjusterConfiguration noisyConfiguration() {
        return BundleAdjusterConfiguration.make();
    }

    /**
     * Adjusts the noisy scene.
     *
     * @param configuration configuration of the adjustment.
     * @return the result.
     * @throws Exception if the adjustment fails.
     */
    private static BundleAdjusterResult adjust(final BundleAdjusterConfiguration configuration) throws Exception {
        return new InMemoryBundleAdjuster(configuration).adjust(noisyScene().createInput().toInput());
    }

    /**
     * Gets a block of a joint covariance.
     *
     * @param covariance joint covariance.
     * @param row        position of the point of the rows.
     * @param column     position of the point of the columns.
     * @return the 3 x 3 block.
     */
    private static Matrix block(final Matrix covariance, final int row, final int column) {
        return covariance.getSubmatrix(COORDINATES * row, COORDINATES * column,
                COORDINATES * row + COORDINATES - 1, COORDINATES * column + COORDINATES - 1);
    }

    /**
     * Gets the largest absolute value of the elements of a matrix.
     *
     * @param matrix a matrix.
     * @return the largest absolute value.
     */
    private static double maxAbsolute(final Matrix matrix) {
        var result = 0.0;
        for (final var value : matrix.getBuffer()) {
            result = Math.max(result, Math.abs(value));
        }
        return result;
    }

    /**
     * Checks the size and symmetry of a joint covariance, and that its diagonal blocks are the covariances of the
     * points.
     *
     * @param covariance joint covariance.
     * @param result     result of an adjustment with covariances kept.
     * @param positions  positions of the requested points.
     */
    private static void assertJointCovariance(
            final Matrix covariance, final BundleAdjusterResult result, final List<Integer> positions) {
        assertNotNull(covariance);
        assertEquals(COORDINATES * positions.size(), covariance.getRows());
        assertEquals(COORDINATES * positions.size(), covariance.getColumns());
        for (var i = 0; i < covariance.getRows(); i++) {
            for (var j = 0; j < i; j++) {
                assertEquals(covariance.getElementAt(i, j), covariance.getElementAt(j, i), 0.0);
            }
        }
        for (var i = 0; i < positions.size(); i++) {
            final var expected = result.getPoints().get(positions.get(i)).getCovariance();
            assertArrayEquals(expected.getBuffer(), block(covariance, i, i).getBuffer(),
                    BLOCK_TOLERANCE * maxAbsolute(expected));
        }
    }

    /**
     * Checks that two adjustments have exactly the same cameras, points and errors.
     *
     * @param expected expected result.
     * @param actual   actual result.
     */
    private static void assertSameSolution(final BundleAdjusterResult expected, final BundleAdjusterResult actual) {
        assertEquals(expected.getFinalError(), actual.getFinalError(), 0.0);
        for (var i = 0; i < expected.getPoints().size(); i++) {
            assertEquals(0.0, expected.getPoints().get(i).getPoint()
                    .distanceTo(actual.getPoints().get(i).getPoint()), 0.0);
        }
        for (var i = 0; i < expected.getCameras().size(); i++) {
            assertEquals(expected.getCameras().get(i).getCamera().getInternalMatrix(),
                    actual.getCameras().get(i).getCamera().getInternalMatrix());
        }
    }
}
