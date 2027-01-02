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
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.ArgumentMatchers.argThat;
import static org.mockito.Mockito.atLeastOnce;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.spy;
import static org.mockito.Mockito.verify;

/**
 * Tests for {@link StoredPointsCovariance}.
 */
class StoredPointsCovarianceTest {

    /**
     * Number of views of the scene.
     */
    private static final int VIEWS = 4;

    /**
     * Number of points of the scene, all of them seen by all views.
     */
    private static final int POINTS = 30;

    /**
     * Noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Number of points kept in memory by a limited storage.
     */
    private static final int LIMITED_BLOCK = 7;

    /**
     * Size of the joint covariance of the requested points.
     */
    private static final int SIZE = 9;

    /**
     * Position of a requested point.
     */
    private static final int FIRST_POINT = 17;

    /**
     * Position of another requested point.
     */
    private static final int SECOND_POINT = 2;

    /**
     * Error, relative to the largest element of the matrix, allowed against the covariance of the adjustment that gave
     * the stored state.
     */
    private static final double ADJUSTMENT_ERROR = 1e-3;

    /**
     * Error, relative to the largest element of the matrix, allowed between two computations on the same state.
     */
    private static final double ROUNDING_ERROR = 1e-9;

    /**
     * Factor applied to the focal length of one view to make its intrinsic parameters differ.
     */
    private static final double FOCAL_FACTOR = 1.01;

    /**
     * Id of a view that is not part of the reconstruction.
     */
    private static final int OTHER_VIEW_ID = 1000;

    /**
     * Id of a point that is not part of the reconstruction.
     */
    private static final String OTHER_POINT_ID = "other";

    /**
     * Checks that the matrix of the stored optimum of an adjustment is the one of the adjustment, that nothing is
     * written and that the given configuration is not modified.
     *
     * @throws Exception if the adjustment or the computation fail.
     */
    @Test
    void compute_whenStoredStateIsAdjusted_returnsCovarianceOfAdjustment() throws Exception {
        final var storage = spy(new InMemoryReconstructionStorage());
        final var ids = requestedIds();
        final var expected = loadAdjusted(storage, ids);
        final var configuration = new BundleAdjusterConfiguration();
        clearInvocations(storage);

        final var result = compute(storage, configuration, false, ids);

        assertEquals(SIZE, result.getRows());
        assertEquals(SIZE, result.getColumns());
        assertMatrixEquals(expected, result, ADJUSTMENT_ERROR);
        verify(storage, never()).putCamera(any());
        verify(storage, never()).putPoints(anyList());
        verify(storage, never()).putSamples(anyList());
        assertEquals(new BundleAdjusterConfiguration().getHeldViewIds(), configuration.getHeldViewIds());
        assertEquals(List.of(), configuration.getJointCovariancePointIds());
    }

    /**
     * Checks that held elements, requested ids and the outlier option of the configuration are not used, and that they
     * are kept in the configuration.
     *
     * @throws Exception if the computation fails.
     */
    @Test
    void compute_whenConfigurationHoldsElements_ignoresThem() throws Exception {
        final var storage = new InMemoryReconstructionStorage();
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var configuration = BundleAdjusterConfiguration.make()
                .setHeldViewIds(Set.of(BundleAdjustmentScene.viewId(VIEWS - 1), VIEWS * VIEWS * VIEWS))
                .setHeldPoints(Set.of(FIRST_POINT))
                .setOutliersIgnored(true)
                .setJointCovariancePointIds(List.of("unknown"));

        final var result = compute(storage, configuration, false, ids);

        assertMatrixEquals(compute(storage, new BundleAdjusterConfiguration(), false, ids), result, ROUNDING_ERROR);
        assertEquals(Set.of(FIRST_POINT), configuration.getHeldPoints());
        assertEquals(List.of("unknown"), configuration.getJointCovariancePointIds());
    }

    /**
     * Checks that working by blocks on a limited storage gives the same matrix.
     *
     * @throws Exception if the computation fails.
     */
    @Test
    void compute_whenByBlocks_returnsSameMatrix() throws Exception {
        final var storage = spy(new InMemoryReconstructionStorage());
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var expected = compute(storage, new BundleAdjusterConfiguration(), false, ids);
        doReturn(LIMITED_BLOCK).when(storage).getMaxPointsInMemory();
        clearInvocations(storage);

        final var result = compute(storage, new BundleAdjusterConfiguration(), true, ids);

        assertMatrixEquals(expected, result, ROUNDING_ERROR);
        verify(storage, atLeastOnce()).getPoints(anyList());
        verify(storage, never()).getPoints(argThat(block -> block.size() > LIMITED_BLOCK));
    }

    /**
     * Checks that the limit of iterations of the adjuster, even the lowest one, does not prevent the computation nor
     * change its result.
     *
     * @throws Exception if the computation fails.
     */
    @Test
    void compute_whenAdjusterAllowsOneIteration_returnsSameMatrix() throws Exception {
        final var storage = new InMemoryReconstructionStorage();
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var expected = compute(storage, new BundleAdjusterConfiguration(), false, ids);
        final var configuration = BundleAdjusterConfiguration.make().setMaxIterations(1);

        final var result = compute(storage, configuration, false, ids);

        assertMatrixEquals(expected, result, ROUNDING_ERROR);
        assertEquals(1, configuration.getMaxIterations());
    }

    /**
     * Checks that views sharing intrinsic parameters but having different ones are not modified.
     *
     * @throws Exception if the computation fails.
     */
    @Test
    void compute_whenSharedIntrinsicsDiffer_keepsThem() throws Exception {
        final var storage = spy(new InMemoryReconstructionStorage());
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var camera = storage.getCamera(BundleAdjustmentScene.viewId(1));
        camera.getCamera().decompose();
        final var intrinsics = new PinholeCameraIntrinsicParameters(camera.getCamera().getIntrinsicParameters());
        intrinsics.setHorizontalFocalLength(FOCAL_FACTOR * intrinsics.getHorizontalFocalLength());
        camera.getCamera().setIntrinsicParameters(intrinsics);
        storage.putCamera(camera);
        final var matrix = new Matrix(camera.getCamera().getInternalMatrix());
        clearInvocations(storage);

        final var result = compute(storage,
                BundleAdjusterConfiguration.make().setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED),
                false, ids);

        assertEquals(SIZE, result.getRows());
        assertEquals(matrix,
                storage.getCamera(BundleAdjustmentScene.viewId(1)).getCamera().getInternalMatrix());
        verify(storage, never()).putCamera(any());
    }

    /**
     * Checks that an outlier point has no covariance.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void compute_whenPointIsOutlier_throwsNotAvailableException() throws Exception {
        final var storage = new InMemoryReconstructionStorage();
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var point = storage.getPoints(List.of(ids.getFirst())).getFirst();
        point.setInlier(false);
        storage.putPoints(List.of(point));
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(NotAvailableException.class, () -> compute(storage, configuration, false, ids));
    }

    /**
     * Checks that views and points of the storage that are not given are not used.
     *
     * @throws Exception if the computation fails.
     */
    @Test
    void compute_whenStorageHoldsOtherData_usesOnlyGivenViewsAndPoints() throws Exception {
        final var storage = new InMemoryReconstructionStorage();
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var viewIds = storage.getViewIds();
        final var pointIds = storage.getPointIds();
        final var expected = compute(storage, new BundleAdjusterConfiguration(), false, ids);
        final var camera = new EstimatedCamera();
        camera.setViewId(OTHER_VIEW_ID);
        camera.setCamera(storage.getCamera(viewIds.getFirst()).getCamera());
        storage.putCamera(camera);
        final var point = new ReconstructedPoint3D();
        point.setId(OTHER_POINT_ID);
        point.setPoint(storage.getPoints(ids).getFirst().getPoint());
        point.setInlier(true);
        storage.putPoints(List.of(point));

        final var result = new StoredPointsCovariance(new GuardedReconstructionStorage(storage),
                new BundleAdjusterConfiguration(), false).compute(viewIds, pointIds, ids);

        assertMatrixEquals(expected, result, ROUNDING_ERROR);
    }

    /**
     * Checks that a point that is not one of the given ones has no covariance.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void compute_whenPointNotOfReconstruction_throwsNotAvailableException() throws Exception {
        final var storage = new InMemoryReconstructionStorage();
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var others = storage.getPointIds().stream().filter(id -> !ids.contains(id)).toList();
        final var covariance = new StoredPointsCovariance(new GuardedReconstructionStorage(storage),
                new BundleAdjusterConfiguration(), false);
        final var viewIds = storage.getViewIds();

        assertThrows(NotAvailableException.class, () -> covariance.compute(viewIds, others, ids));
    }

    /**
     * Checks that a point with a single inlier sample cannot be determined.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void compute_whenPointIsNotDetermined_throwsNotAvailableException() throws Exception {
        final var storage = new InMemoryReconstructionStorage();
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var samples = storage.getPointSamples(List.of(ids.getFirst())).getFirst();
        final var rejected = samples.subList(1, samples.size());
        rejected.forEach(sample -> sample.setInlier(false));
        storage.putSamples(rejected);
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(NotAvailableException.class, () -> compute(storage, configuration, false, ids));
    }

    /**
     * Checks that data rejected by the problem of an adjustment gives no covariance, keeping the reason as the cause.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void compute_whenNotEnoughViewsForIntrinsicsMode_throwsNotAvailableException() throws Exception {
        final var storage = new InMemoryReconstructionStorage();
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var configuration = BundleAdjusterConfiguration.make()
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW);

        final var exception = assertThrows(NotAvailableException.class,
                () -> compute(storage, configuration, false, ids));

        assertInstanceOf(IllegalArgumentException.class, exception.getCause());
    }

    /**
     * Checks that views with the same centre, which determine no point, give no covariance.
     */
    @Test
    void compute_whenViewsShareCentre_throwsNotAvailableException() {
        final var input = BundleAdjustmentScene.builder().views(2).points(POINTS).build().createInput();
        final var cameras = new ArrayList<>(input.cameras());
        cameras.get(1).setCamera(cameras.getFirst().getCamera());
        final var storage = new InMemoryReconstructionStorage();
        store(storage, cameras, input.points(), input.samples());
        final var configuration = new BundleAdjusterConfiguration();
        final var ids = List.of(input.points().getFirst().getId());

        assertThrows(NotAvailableException.class, () -> compute(storage, configuration, false, ids));
    }

    /**
     * Checks that a failure of the storage is thrown as it is.
     *
     * @throws Exception if the adjustment fails.
     */
    @Test
    void compute_whenStorageFails_throwsItsException() throws Exception {
        final var storage = spy(new InMemoryReconstructionStorage());
        final var ids = requestedIds();
        loadAdjusted(storage, ids);
        final var failure = new ReconstructionStorageException("failure");
        doThrow(failure).when(storage).getCamera(BundleAdjustmentScene.viewId(0));
        final var configuration = new BundleAdjusterConfiguration();

        assertSame(failure, assertThrows(ReconstructionStorageException.class,
                () -> compute(storage, configuration, false, ids)));
    }

    /**
     * Gets the ids of the requested points, not in the order of the points and with a repetition.
     *
     * @return the ids.
     */
    private static List<String> requestedIds() {
        return List.of("point-" + FIRST_POINT, "point-" + SECOND_POINT, "point-" + FIRST_POINT);
    }

    /**
     * Adjusts a noisy scene and stores its result.
     *
     * @param storage storage receiving the adjusted cameras, points and samples.
     * @param ids     ids of the points whose joint covariance is requested.
     * @return the joint covariance given by the adjustment.
     * @throws Exception if the adjustment fails.
     */
    private static Matrix loadAdjusted(final ReconstructionStorage storage, final List<String> ids) throws Exception {
        final var input = BundleAdjustmentScene.builder().views(VIEWS).points(POINTS).noise(NOISE).build()
                .createInput();
        final var adjuster = new InMemoryBundleAdjuster(BundleAdjusterConfiguration.make()
                .setCovariancesKept(true)
                .setJointCovariancePointIds(ids));
        final var result = adjuster.adjust(input.toInput());
        store(storage, result.getCameras(), result.getPoints(), input.samples());
        return result.getJointCovariance();
    }

    /**
     * Stores cameras, points and samples.
     *
     * @param storage storage.
     * @param cameras cameras.
     * @param points  points.
     * @param samples samples referring to their reconstructed points.
     */
    private static void store(
            final ReconstructionStorage storage, final List<EstimatedCamera> cameras,
            final List<ReconstructedPoint3D> points, final List<Sample2D> samples) {
        cameras.forEach(storage::putCamera);
        storage.putPoints(points);
        storage.putSamples(samples.stream().map(sample -> {
            final var copy = Sample2D.shallowCopyWithoutPoint(sample);
            copy.setPointId(sample.getReconstructedPoint().getId());
            return copy;
        }).toList());
    }

    /**
     * Computes the joint covariance of stored points.
     *
     * @param storage       storage.
     * @param configuration configuration of the adjuster.
     * @param byBlocks      true to work by blocks.
     * @param ids           ids of the points.
     * @return the joint covariance.
     * @throws NotAvailableException if it cannot be computed.
     */
    private static Matrix compute(
            final ReconstructionStorage storage, final BundleAdjusterConfiguration configuration,
            final boolean byBlocks, final List<String> ids) throws NotAvailableException {
        return new StoredPointsCovariance(new GuardedReconstructionStorage(storage), configuration, byBlocks)
                .compute(storage.getViewIds(), storage.getPointIds(), ids);
    }

    /**
     * Checks that two matrices are equal up to an error relative to the largest element of the expected one.
     *
     * @param expected expected matrix.
     * @param actual   actual matrix.
     * @param error    relative error.
     */
    private static void assertMatrixEquals(final Matrix expected, final Matrix actual, final double error) {
        var largest = 0.0;
        for (final var value : expected.getBuffer()) {
            largest = Math.max(largest, Math.abs(value));
        }
        assertArrayEquals(expected.getBuffer(), actual.getBuffer(), error * largest);
    }
}
