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
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Duration;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.logging.Level;
import java.util.logging.Logger;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.IntStream;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;

/**
 * Tests {@link TemporaryFileBundleAdjuster}. The shared tests of the adjusters read the data in groups of a few points.
 */
class TemporaryFileBundleAdjusterTest extends BaseBundleAdjusterTest {

    /**
     * Number of points of each group.
     */
    private static final int POINTS_PER_GROUP = 7;

    /**
     * Relative tolerance between the results of the adjustment by blocks and the one in memory.
     */
    private static final double RELATIVE_TOLERANCE = 1e-6;

    /**
     * Smallest magnitude, as a fraction of the scale of its vector or covariance matrix, that an element is compared
     * relative to, because a relative error of an element that is numerically zero has no meaning.
     */
    private static final double NEGLIGIBLE_FRACTION = 1e-3;

    /**
     * Noise of each coordinate of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Fraction of displaced samples of the scenes with outliers.
     */
    private static final double DISPLACED_FRACTION = 0.05;

    /**
     * Factor applied to the initial focal lengths when they are refined.
     */
    private static final double FOCAL_LENGTH_FACTOR = 1.05;

    /**
     * Number of views needed to refine intrinsic parameters per view.
     */
    private static final int PER_VIEW_VIEWS = 10;

    /**
     * Position of the camera held in the comparisons.
     */
    private static final int HELD_VIEW = 3;

    /**
     * Number of points held in the comparisons.
     */
    private static final int HELD_POINTS = 3;

    /**
     * Number of points of the group whose points are all left out.
     */
    private static final int LEFT_OUT_GROUP = 1;

    /**
     * Number of reads of the input, during the fit, before it fails or the adjustment is cancelled.
     */
    private static final int READS_BEFORE_EVENT = 2;

    /**
     * Maximum size of the heap of the process that adjusts the large scene, in bytes.
     */
    private static final long MAX_HEAP = 256L * 1024L * 1024L;

    /**
     * Maximum duration of the process that adjusts the large scene.
     */
    private static final Duration TIME_LIMIT = Duration.ofMinutes(5);

    /**
     * Number of coordinates of a sample.
     */
    private static final int SAMPLE_COORDINATES = 2;

    /**
     * Number of unknowns of a point.
     */
    private static final int POINT_UNKNOWNS = 3;

    /**
     * Number of unknowns of a camera with fixed intrinsic parameters.
     */
    private static final int CAMERA_UNKNOWNS = 6;

    /**
     * Number of unknowns that do not change the error: position, orientation and scale of the reconstruction.
     */
    private static final int GAUGE_UNKNOWNS = 7;

    /**
     * Relative tolerance between the error of the large scene and the one expected from its noise.
     */
    private static final double ERROR_TOLERANCE = 0.02;

    /**
     * Minimum ratio between the initial error of the large scene and its noise.
     */
    private static final double MIN_INITIAL_ERROR_RATIO = 10.0;

    /**
     * Number of cameras of the large scene that keep their pose, as the reference of the reconstruction.
     */
    private static final int REFERENCE_VIEWS = 1;

    /**
     * Ids of the points whose joint covariance is compared, in different groups and not in the order of the input.
     */
    private static final List<String> JOINT_POINT_IDS = List.of("point-150", "point-3", "point-70", "point-4");

    /**
     * Logger of the measures of the large scene.
     */
    private static final Logger LOGGER = Logger.getLogger(TemporaryFileBundleAdjusterTest.class.getName());

    /**
     * Checks that a new adjuster has the default configuration, no listener and is not locked.
     */
    @Test
    void constructor_whenNoArguments_setsDefaults() {
        final var adjuster = new TemporaryFileBundleAdjuster();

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

        final var adjuster = new TemporaryFileBundleAdjuster(configuration);

        assertSame(configuration, adjuster.getConfiguration());
        assertNull(adjuster.getListener());
    }

    /**
     * Checks that the given listener is set, together with a default configuration.
     */
    @Test
    void constructor_whenListener_setsIt() {
        final var listener = mock(BundleAdjusterListener.class);

        final var adjuster = new TemporaryFileBundleAdjuster(listener);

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

        final var adjuster = new TemporaryFileBundleAdjuster(configuration, listener);

        assertSame(configuration, adjuster.getConfiguration());
        assertSame(listener, adjuster.getListener());
    }

    /**
     * Checks that the adjustment by blocks gives the same cameras, points, errors, outliers, undetermined elements and
     * covariances as the one in memory.
     *
     * @param mode        how intrinsic parameters are refined.
     * @param outliers    whether the scene has outliers, which are left out.
     * @param held        whether a camera and some points are held.
     * @param covariances whether covariances are kept.
     * @throws Exception if an adjustment fails.
     */
    @ParameterizedTest
    @MethodSource("comparisons")
    void adjust_whenComparedWithMemory_givesSameResult(
            final BundleAdjusterIntrinsicsMode mode, final boolean outliers, final boolean held,
            final boolean covariances) throws Exception {
        final var builder = BundleAdjustmentScene.builder().noise(NOISE);
        if (outliers) {
            builder.displacedFraction(DISPLACED_FRACTION);
        }
        if (mode != BundleAdjusterIntrinsicsMode.FIXED) {
            builder.focalLengthFactor(FOCAL_LENGTH_FACTOR);
        }
        if (mode == BundleAdjusterIntrinsicsMode.PER_VIEW) {
            builder.views(PER_VIEW_VIEWS).scatteredTargets();
        }
        final var scene = builder.build();
        // a point with a single sample cannot be determined
        final var undetermined = scene.addPoint(0);
        final var input = scene.createInput().toInput();
        final var configuration = BundleAdjusterConfiguration.make().setIntrinsicsMode(mode)
                .setOutliersIgnored(outliers).setCovariancesKept(covariances);
        if (held) {
            configuration.setHeldViewIds(Set.of(BundleAdjustmentScene.viewId(HELD_VIEW)))
                    .setHeldPoints(IntStream.range(0, HELD_POINTS).boxed().collect(Collectors.toSet()));
        }

        final var expected = new InMemoryBundleAdjuster(configuration).adjust(input);
        final var result = new TemporaryFileBundleAdjuster(configuration).adjust(createInput(input));

        assertTrue(expected.getUndeterminedPoints().contains(undetermined));
        assertEquals(outliers, !expected.getOutliers().isEmpty());
        assertEquals(expected.isConverged(), result.isConverged());
        assertClose(expected.getInitialError(), result.getInitialError());
        assertClose(expected.getFinalError(), result.getFinalError());
        assertEquals(expected.getOutliers(), result.getOutliers());
        assertEquals(expected.getUndeterminedViewIds(), result.getUndeterminedViewIds());
        assertEquals(expected.getUndeterminedPoints(), result.getUndeterminedPoints());
        assertEquals(expected.isCovarianceAvailable(), result.isCovarianceAvailable());
        // with outliers, the covariances of the intrinsic parameters of each view cannot be computed in this scene
        assertEquals(covariances && !(outliers && mode == BundleAdjusterIntrinsicsMode.PER_VIEW),
                result.isCovarianceAvailable());
        // when intrinsic parameters are refined, the way the points are split into groups and the rounding errors of
        // the platform change some small elements by more than the tolerance, so vectors and matrices are compared by
        // norm
        final var elementWise = mode == BundleAdjusterIntrinsicsMode.FIXED;
        assertSameCameras(expected, result, elementWise);
        assertSamePoints(expected, result, elementWise);
    }

    /**
     * Checks that the adjustment by blocks gives the same joint covariance as the one in memory, with points in
     * different groups requested in an order that is not the one of the input.
     *
     * @param covariances whether covariances are kept.
     * @throws Exception if an adjustment fails.
     */
    @ParameterizedTest
    @ValueSource(booleans = {false, true})
    void adjust_whenJointCovarianceRequested_returnsSameAsInMemory(final boolean covariances) throws Exception {
        final var input = BundleAdjustmentScene.builder().noise(NOISE).build().createInput().toInput();
        final var configuration = BundleAdjusterConfiguration.make().setCovariancesKept(covariances)
                .setJointCovariancePointIds(JOINT_POINT_IDS);

        final var expected = new InMemoryBundleAdjuster(configuration).adjust(input).getJointCovariance();
        final var result = new TemporaryFileBundleAdjuster(configuration).adjust(createInput(input))
                .getJointCovariance();

        assertNotNull(expected);
        assertNotNull(result);
        assertEquals(POINT_UNKNOWNS * JOINT_POINT_IDS.size(), result.getRows());
        assertEquals(POINT_UNKNOWNS * JOINT_POINT_IDS.size(), result.getColumns());
        for (var row = 0; row < result.getRows(); row += POINT_UNKNOWNS) {
            for (var column = 0; column < result.getColumns(); column += POINT_UNKNOWNS) {
                final var expectedBlock = expected.getSubmatrix(
                        row, column, row + POINT_UNKNOWNS - 1, column + POINT_UNKNOWNS - 1).getBuffer();
                final var largest = Arrays.stream(expectedBlock).map(Math::abs).max().orElseThrow();
                assertTrue(largest > 0.0);
                assertArrayEquals(expectedBlock, result.getSubmatrix(
                                row, column, row + POINT_UNKNOWNS - 1, column + POINT_UNKNOWNS - 1).getBuffer(),
                        RELATIVE_TOLERANCE * largest);
            }
        }
    }

    /**
     * Checks that an input that fails in the middle of a fit gives its own exception.
     *
     * @throws Exception if the input cannot be created.
     */
    @Test
    void adjust_whenInputFailsDuringFit_throwsExceptionOfInput() throws Exception {
        final var exception = new ReconstructionException();
        final var listener = mock(BundleAdjusterListener.class);
        final var adjuster = new TemporaryFileBundleAdjuster(listener);
        final var fitting = new AtomicBoolean();
        doAnswer(invocation -> {
            fitting.set(true);
            return null;
        }).when(listener).onAdjustProgressChange(any(), anyFloat());
        final var reads = new AtomicInteger();
        final var input = interceptedInput(() -> {
            if (fitting.get() && reads.incrementAndGet() > READS_BEFORE_EVENT) {
                throw exception;
            }
        });

        assertSame(exception, assertThrows(ReconstructionException.class, () -> adjuster.adjust(input)));
        verify(listener, never()).onAdjustEnd(any());
        assertFalse(adjuster.isLocked());
    }

    /**
     * Checks that cancelling while a group is read stops the adjustment before the next one is read.
     *
     * @throws Exception if the input cannot be created.
     */
    @Test
    void adjust_whenCancelledBetweenGroups_readsNoMoreGroups() throws Exception {
        final var listener = mock(BundleAdjusterListener.class);
        final var adjuster = new TemporaryFileBundleAdjuster(listener);
        final var fitting = new AtomicBoolean();
        doAnswer(invocation -> {
            fitting.set(true);
            return null;
        }).when(listener).onAdjustProgressChange(any(), anyFloat());
        final var reads = new AtomicInteger();
        final var input = interceptedInput(() -> {
            if (fitting.get() && reads.incrementAndGet() == READS_BEFORE_EVENT) {
                adjuster.cancel();
            }
        });

        assertThrows(CancelledReconstructionException.class, () -> adjuster.adjust(input));
        assertEquals(READS_BEFORE_EVENT, reads.get());
        verify(listener, never()).onAdjustEnd(any());
        assertFalse(adjuster.isLocked());
    }

    /**
     * Checks that a group whose points are all left out does not change the result with respect to the adjustment in
     * memory.
     *
     * @throws Exception if an adjustment fails.
     */
    @Test
    void adjust_whenAllPointsOfGroupLeftOut_givesSameResultAsInMemory() throws Exception {
        final var scene = BundleAdjustmentScene.builder().noise(NOISE).build().createInput();
        final var leftOut = scene.points().subList(
                LEFT_OUT_GROUP * POINTS_PER_GROUP, (LEFT_OUT_GROUP + 1) * POINTS_PER_GROUP);
        final var samples = new ArrayList<>(scene.samples());
        for (final var point : leftOut) {
            final var ofPoint = samples.stream()
                    .filter(sample -> sample.getReconstructedPoint() == point).toList();
            samples.removeAll(ofPoint.subList(1, ofPoint.size()));
        }
        final var input = new InMemoryBundleAdjusterInput(scene.cameras(), scene.points(), samples);
        final var configuration = BundleAdjusterConfiguration.make().setCovariancesKept(true);

        final var expected = new InMemoryBundleAdjuster(configuration).adjust(input);
        final var result = new TemporaryFileBundleAdjuster(configuration).adjust(createInput(input));

        assertEquals(IntStream.range(LEFT_OUT_GROUP * POINTS_PER_GROUP, (LEFT_OUT_GROUP + 1) * POINTS_PER_GROUP)
                .boxed().collect(Collectors.toSet()), result.getUndeterminedPoints());
        assertTrue(result.isConverged());
        assertClose(expected.getFinalError(), result.getFinalError());
        assertSameCameras(expected, result, true);
        assertSamePoints(expected, result, true);
    }

    /**
     * Checks that the final adjustment of 20 views and 100000 points, each seen by 5 views, with points and samples on
     * disk, converges to the noise of the samples in less than 5 minutes in a virtual machine with 256 MB of heap.
     *
     * @param directory empty directory of the temporary files.
     * @throws IOException          if the process cannot be run.
     * @throws InterruptedException if the thread is interrupted while waiting for the process.
     */
    @Test
    void adjust_whenManyPoints_fitsInMemory(@TempDir final Path directory) throws IOException, InterruptedException {
        final var result = JavaProcess.run(TemporaryFileBundleAdjustmentProcess.class,
                List.of("-Xmx256m"), List.of(directory.toString()), TIME_LIMIT);

        final var output = result.output();
        LOGGER.log(Level.INFO, output);
        assertEquals(0, result.exitCode(), output);
        assertTrue(measure(output, TemporaryFileBundleAdjustmentProcess.MAX_MEMORY) <= MAX_HEAP, output);
        assertTrue(output.contains(TemporaryFileBundleAdjustmentProcess.CONVERGED + "=true"), output);
        // the result has been stored: all points have moved, and all cameras but the reference one
        assertEquals(TemporaryFileBundleAdjustmentProcess.VIEWS - REFERENCE_VIEWS,
                measure(output, TemporaryFileBundleAdjustmentProcess.CHANGED_VIEWS), output);
        assertEquals(TemporaryFileBundleAdjustmentProcess.POINTS,
                measure(output, TemporaryFileBundleAdjustmentProcess.CHANGED_POINTS), output);

        final var observations = (double) SAMPLE_COORDINATES * TemporaryFileBundleAdjustmentProcess.POINTS
                * TemporaryFileBundleAdjustmentProcess.VIEWS_PER_POINT;
        final var unknowns = (double) POINT_UNKNOWNS * TemporaryFileBundleAdjustmentProcess.POINTS
                + CAMERA_UNKNOWNS * TemporaryFileBundleAdjustmentProcess.VIEWS - GAUGE_UNKNOWNS;
        // the adjustment absorbs as many components of the noise as unknowns it has
        final var expectedError = TemporaryFileBundleAdjustmentProcess.NOISE
                * Math.sqrt(1.0 - unknowns / observations);
        assertEquals(expectedError, measure(output, TemporaryFileBundleAdjustmentProcess.FINAL_ERROR),
                ERROR_TOLERANCE * expectedError, output);
        assertTrue(measure(output, TemporaryFileBundleAdjustmentProcess.INITIAL_ERROR)
                > MIN_INITIAL_ERROR_RATIO * TemporaryFileBundleAdjustmentProcess.NOISE, output);

        try (var files = Files.list(directory)) {
            assertEquals(0, files.count());
        }
    }

    /**
     * Creates an adjuster that reads by blocks.
     *
     * @param configuration configuration of the adjustment.
     * @param listener      listener to be notified of events, or null.
     * @return a new adjuster.
     */
    @Override
    BundleAdjuster createAdjuster(
            final BundleAdjusterConfiguration configuration, final BundleAdjusterListener listener) {
        return new TemporaryFileBundleAdjuster(configuration, listener);
    }

    /**
     * Splits the data into groups of a few points.
     *
     * @param input all the data of the adjustment, in a single group.
     * @return an input with the same data in several groups.
     * @throws ReconstructionException if the data cannot be read.
     */
    @Override
    BundleAdjusterInput createInput(final InMemoryBundleAdjusterInput input) throws ReconstructionException {
        return GroupedBundleAdjusterInputs.split(input, POINTS_PER_GROUP);
    }

    /**
     * Provides the combinations compared between both adjusters.
     *
     * @return intrinsics mode, outliers, held elements and covariances of each case.
     */
    private static Stream<Arguments> comparisons() {
        final var flags = new boolean[]{false, true};
        final var result = new ArrayList<Arguments>();
        for (final var mode : BundleAdjusterIntrinsicsMode.values()) {
            for (final var outliers : flags) {
                for (final var held : flags) {
                    for (final var covariances : flags) {
                        result.add(Arguments.of(mode, outliers, held, covariances));
                    }
                }
            }
        }
        return result.stream();
    }

    /**
     * Creates an input of several groups of a noisy scene which runs an action before each read.
     *
     * @param beforeRead action run before a group is read.
     * @return the input.
     * @throws Exception if the input cannot be created.
     */
    private BundleAdjusterInput interceptedInput(final ReadInterceptor beforeRead) throws Exception {
        final var source = createInput(BundleAdjustmentScene.builder().noise(NOISE).build().createInput().toInput());
        final var input = mock(BundleAdjusterInput.class, invocation -> invocation.getMethod().invoke(
                source, invocation.getArguments()));
        doAnswer(invocation -> {
            beforeRead.run();
            return source.read(invocation.getArgument(0));
        }).when(input).read(anyInt());
        return input;
    }

    /**
     * Checks that two values are equal within the relative tolerance.
     *
     * @param expected value of the adjustment in memory.
     * @param actual   value of the adjustment by blocks.
     */
    private static void assertClose(final double expected, final double actual) {
        assertEquals(expected, actual, RELATIVE_TOLERANCE * Math.abs(expected));
    }

    /**
     * Checks that two vectors are equal within the relative tolerance.
     *
     * @param expected    vector of the adjustment in memory.
     * @param actual      vector of the adjustment by blocks.
     * @param elementWise true to compare each element, false to compare the norm of the difference.
     */
    private static void assertClose(final double[] expected, final double[] actual, final boolean elementWise) {
        assertEquals(expected.length, actual.length);
        var norm = 0.0;
        var difference = 0.0;
        for (var i = 0; i < expected.length; i++) {
            norm += expected[i] * expected[i];
            difference += (expected[i] - actual[i]) * (expected[i] - actual[i]);
        }
        if (!elementWise) {
            assertEquals(0.0, Math.sqrt(difference), RELATIVE_TOLERANCE * Math.sqrt(norm));
            return;
        }
        final var floor = NEGLIGIBLE_FRACTION * Math.sqrt(norm);
        for (var i = 0; i < expected.length; i++) {
            assertEquals(expected[i], actual[i],
                    RELATIVE_TOLERANCE * Math.max(Math.abs(expected[i]), floor));
        }
    }

    /**
     * Checks that two covariance matrices are both absent, or equal within the relative tolerance. An element that is
     * numerically zero is compared relative to the standard deviations of its row and column.
     *
     * @param expected    matrix of the adjustment in memory, or null.
     * @param actual      matrix of the adjustment by blocks, or null.
     * @param elementWise true to compare each element, false to compare the norm of the difference.
     */
    private static void assertSameCovariance(
            final Matrix expected, final Matrix actual, final boolean elementWise) {
        if (expected == null) {
            assertNull(actual);
            return;
        }
        assertEquals(expected.getRows(), actual.getRows());
        assertEquals(expected.getColumns(), actual.getColumns());
        if (!elementWise) {
            assertClose(expected.getBuffer(), actual.getBuffer(), false);
            return;
        }
        for (var row = 0; row < expected.getRows(); row++) {
            for (var column = 0; column < expected.getColumns(); column++) {
                final var value = expected.getElementAt(row, column);
                final var scale = Math.sqrt(Math.abs(
                        expected.getElementAt(row, row) * expected.getElementAt(column, column)));
                assertEquals(value, actual.getElementAt(row, column),
                        RELATIVE_TOLERANCE * Math.max(Math.abs(value), NEGLIGIBLE_FRACTION * scale));
            }
        }
    }

    /**
     * Checks that both results have the same cameras and camera covariances. Each camera is compared through its
     * intrinsic parameters, its rotation and its centre.
     *
     * @param expected    result of the adjustment in memory.
     * @param actual      result of the adjustment by blocks.
     * @param elementWise true to compare each element, false to compare the norm of the difference.
     * @throws Exception if a camera cannot be decomposed.
     */
    private static void assertSameCameras(
            final BundleAdjusterResult expected, final BundleAdjusterResult actual, final boolean elementWise)
            throws Exception {
        assertEquals(expected.getCameras().size(), actual.getCameras().size());
        for (var i = 0; i < expected.getCameras().size(); i++) {
            final var expectedCamera = expected.getCameras().get(i);
            final var camera = actual.getCameras().get(i);
            assertEquals(expectedCamera.getViewId(), camera.getViewId());
            assertSameCovariance(expectedCamera.getCovariance(), camera.getCovariance(), elementWise);

            final var expectedCopy = expectedCamera.getCamera().copy();
            final var copy = camera.getCamera().copy();
            expectedCopy.decompose();
            copy.decompose();
            final var expectedIntrinsics = expectedCopy.getIntrinsicParameters();
            final var intrinsics = copy.getIntrinsicParameters();
            assertClose(expectedIntrinsics.getHorizontalFocalLength(), intrinsics.getHorizontalFocalLength());
            assertClose(expectedIntrinsics.getVerticalFocalLength(), intrinsics.getVerticalFocalLength());
            assertClose(expectedIntrinsics.getHorizontalPrincipalPoint(), intrinsics.getHorizontalPrincipalPoint());
            assertClose(expectedIntrinsics.getVerticalPrincipalPoint(), intrinsics.getVerticalPrincipalPoint());
            // the skewness is null, so it has no relative tolerance
            assertEquals(expectedIntrinsics.getSkewness(), intrinsics.getSkewness(), RELATIVE_TOLERANCE);
            assertClose(expectedCopy.getCameraRotation().asInhomogeneousMatrix().getBuffer(),
                    copy.getCameraRotation().asInhomogeneousMatrix().getBuffer(), elementWise);
            assertClose(coordinates(expectedCopy.getCameraCenter()), coordinates(copy.getCameraCenter()),
                    elementWise);
        }
    }

    /**
     * Checks that both results have the same points and point covariances.
     *
     * @param expected    result of the adjustment in memory.
     * @param actual      result of the adjustment by blocks.
     * @param elementWise true to compare each element, false to compare the norm of the difference.
     */
    private static void assertSamePoints(
            final BundleAdjusterResult expected, final BundleAdjusterResult actual, final boolean elementWise) {
        assertEquals(expected.getPoints().size(), actual.getPoints().size());
        for (var i = 0; i < expected.getPoints().size(); i++) {
            final var expectedPoint = expected.getPoints().get(i);
            final var point = actual.getPoints().get(i);
            assertClose(coordinates(expectedPoint.getPoint()), coordinates(point.getPoint()), elementWise);
            assertSameCovariance(expectedPoint.getCovariance(), point.getCovariance(), elementWise);
        }
    }

    /**
     * Gets a measure logged by the process that adjusts the large scene.
     *
     * @param output output of the process.
     * @param name   name of the measure.
     * @return its value.
     */
    private static double measure(final String output, final String name) {
        final var matcher = Pattern.compile("\\b" + name + "=(\\S+)").matcher(output);
        assertTrue(matcher.find(), output);
        return Double.parseDouble(matcher.group(1));
    }

    /**
     * Gets the inhomogeneous coordinates of a point.
     *
     * @param point a point.
     * @return its coordinates.
     */
    private static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * Action run before a group of the input is read.
     */
    private interface ReadInterceptor {

        /**
         * Runs the action.
         *
         * @throws ReconstructionException to make the read fail.
         */
        void run() throws ReconstructionException;
    }
}
