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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.function.IntPredicate;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

/**
 * Tests for {@link OutlierSelector}.
 *
 * <p>All cameras of the scenes have an exact initial pose, and the current points of the problems are set to their exact
 * values, so that the problem is in the state an adjustment would leave it in. Without noise, samples are the
 * projections given by the views of the problem, so that their distances are zero: the ones of the scene differ from them
 * by the rounding errors of the decomposition of the cameras, which an adjustment would absorb. Samples are ordered by
 * point, and for each point by view.
 */
class OutlierSelectorTest {

    /**
     * Number of views of the scenes.
     */
    private static final int VIEWS = 3;

    /**
     * Number of points of the scenes, all of them seen by all views.
     */
    private static final int POINTS = 20;

    /**
     * Number of samples of the scenes.
     */
    private static final int SAMPLES = VIEWS * POINTS;

    /**
     * Third view.
     */
    private static final int THIRD = 2;

    /**
     * Azimuth of the third camera, in radians.
     */
    private static final double AZIMUTH = 0.1;

    /**
     * Elevation of the third camera, in radians.
     */
    private static final double ELEVATION = 0.3;

    /**
     * Standard deviation of the noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * A sample that is displaced in the tests.
     */
    private static final int DISPLACED = 7;

    /**
     * Another sample that is displaced in the tests.
     */
    private static final int OTHER_DISPLACED = 20;

    /**
     * Distance, in pixels, a sample is moved to be a clear outlier.
     */
    private static final double LARGE_DISPLACEMENT = 50.0;

    /**
     * Distance, in pixels, over the minimum distance of an outlier.
     */
    private static final double SMALL_DISPLACEMENT = 1e-4;

    /**
     * Distance, in pixels, under the minimum distance of an outlier.
     */
    private static final double TINY_DISPLACEMENT = 1e-7;

    /**
     * Offset added to each coordinate of a point to make its samples outliers.
     */
    private static final double POINT_OFFSET = 1.0;

    /**
     * Number of points left out of the adjustment that does not use them for the median.
     */
    private static final int WRONG_POINTS = 12;

    /**
     * An outlier factor so large that no sample of the tests exceeds it.
     */
    private static final double HUGE_FACTOR = 1e6;

    /**
     * Only the displaced samples are outliers.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenSamplesAreFarFromTheMedian_reportsThem() throws ReconstructionException {
        final var scene = scene(NOISE);
        final var input = scene.createInput();
        displace(input.samples(), DISPLACED, LARGE_DISPLACEMENT);
        displace(input.samples(), OTHER_DISPLACED, LARGE_DISPLACEMENT);
        final var problem = adjusted(scene, input, BundleAdjusterConfiguration.make());
        final var selector = new OutlierSelector(problem);

        final var outliers = selector.select(selection(problem, sample -> false));

        assertArrayEquals(flags(sample -> sample == DISPLACED || sample == OTHER_DISPLACED), outliers);
    }

    /**
     * The outlier factor of the configuration is used.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenOutlierFactorIsHuge_reportsNothing() throws ReconstructionException {
        final var scene = scene(NOISE);
        final var input = scene.createInput();
        displace(input.samples(), DISPLACED, LARGE_DISPLACEMENT);
        final var problem = adjusted(scene, input,
                BundleAdjusterConfiguration.make().setOutlierFactor(HUGE_FACTOR));
        final var selector = new OutlierSelector(problem);

        final var outliers = selector.select(selection(problem, sample -> false));

        assertArrayEquals(flags(sample -> false), outliers);
    }

    /**
     * A sample that was an outlier is not one once the next state fits it.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenOutlierFitsTheNextState_recoversIt() throws ReconstructionException {
        final var scene = scene(0.0);
        final var problem = adjusted(scene, exactInput(scene), BundleAdjusterConfiguration.make());
        movePoint(problem, scene, 0);
        final var selector = new OutlierSelector(problem);
        final var first = selector.select(selection(problem, sample -> false));
        assertArrayEquals(flags(sample -> sample < VIEWS), first);

        setTruePoints(problem, scene);
        final var second = selector.select(selection(problem, sample -> first[sample]));

        assertArrayEquals(flags(sample -> false), second);
    }

    /**
     * A point left out of the last adjustment that took part before is examined with its last value.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenLeftOutPointTookPartBefore_examinesIt() throws ReconstructionException {
        final var scene = scene(0.0);
        final var problem = adjusted(scene, exactInput(scene), BundleAdjusterConfiguration.make());
        final var selector = new OutlierSelector(problem);
        selector.select(selection(problem, sample -> false));
        movePoint(problem, scene, 0);

        final var outliers = selector.select(selection(problem, sample -> sample < VIEWS));

        assertArrayEquals(flags(sample -> sample < VIEWS), outliers);
    }

    /**
     * The samples of a point that has never taken part in an adjustment are not outliers.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenPointWasNeverAdjusted_doesNotReportItsSamples() throws ReconstructionException {
        final var scene = scene(0.0);
        final var problem = adjusted(scene, exactInput(scene), BundleAdjusterConfiguration.make());
        movePoint(problem, scene, 0);
        final var selector = new OutlierSelector(problem);

        final var outliers = selector.select(selection(problem, sample -> sample < VIEWS));

        assertArrayEquals(flags(sample -> false), outliers);
    }

    /**
     * The samples of a view that has never taken part in an adjustment are not outliers.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenViewWasNeverAdjusted_doesNotReportItsSamples() throws ReconstructionException {
        final var scene = scene(0.0);
        final var input = exactInput(scene);
        displace(input.samples(), THIRD, LARGE_DISPLACEMENT);
        final var problem = adjusted(scene, input, BundleAdjusterConfiguration.make());
        final var selector = new OutlierSelector(problem);

        final var outliers = selector.select(selection(problem, sample -> sample % VIEWS == THIRD));

        assertArrayEquals(flags(sample -> false), outliers);
    }

    /**
     * Samples left out of the last adjustment are not used to compute the median.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenMostSamplesAreLeftOut_doesNotUseThemInTheMedian() throws ReconstructionException {
        final var scene = scene(0.0);
        final var problem = adjusted(scene, exactInput(scene), BundleAdjusterConfiguration.make());
        final var selector = new OutlierSelector(problem);
        selector.select(selection(problem, sample -> false));
        IntStream.range(0, WRONG_POINTS).forEach(point -> movePoint(problem, scene, point));

        final var outliers = selector.select(selection(problem, sample -> sample < VIEWS * WRONG_POINTS));

        assertArrayEquals(flags(sample -> sample < VIEWS * WRONG_POINTS), outliers);
    }

    /**
     * Without noise the median is almost zero, but rounding errors are not outliers.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenNoNoise_doesNotReportRoundingErrors() throws ReconstructionException {
        final var scene = scene(0.0);
        final var input = exactInput(scene);
        displace(input.samples(), DISPLACED, TINY_DISPLACEMENT);
        displace(input.samples(), OTHER_DISPLACED, SMALL_DISPLACEMENT);
        final var problem = adjusted(scene, input, BundleAdjusterConfiguration.make());
        final var selector = new OutlierSelector(problem);

        final var outliers = selector.select(selection(problem, sample -> false));

        assertArrayEquals(flags(sample -> sample == OTHER_DISPLACED), outliers);
    }

    /**
     * A selection without enough data does not correspond to any adjustment.
     *
     * @throws ReconstructionException if the input cannot be read.
     */
    @Test
    void select_whenNotEnoughData_throwsIllegalArgumentException() throws ReconstructionException {
        final var scene = scene(0.0);
        final var problem = adjusted(scene, exactInput(scene), BundleAdjusterConfiguration.make());
        final var selector = new OutlierSelector(problem);
        final var selection = selection(problem, sample -> true);

        assertThrows(IllegalArgumentException.class, () -> selector.select(selection));
    }

    /**
     * Creates the problem under test. Subclasses create it in another mode.
     *
     * @param input         input of the problem.
     * @param configuration configuration of the adjustment.
     * @return the problem.
     * @throws ReconstructionException if the input cannot be read.
     */
    BundleAdjustmentProblem createProblem(
            final BundleAdjusterInput input, final BundleAdjusterConfiguration configuration)
            throws ReconstructionException {
        return new BundleAdjustmentProblem(input, configuration);
    }

    /**
     * Creates a scene whose cameras all have an exact initial pose.
     *
     * @param noise standard deviation of the noise of the samples, in pixels.
     * @return the scene.
     */
    private static BundleAdjustmentScene scene(final double noise) {
        // the first two cameras of a scene are the ones with an exact pose
        final var scene = BundleAdjustmentScene.builder().views(VIEWS - 1).points(0).noise(noise).build();
        final var third = scene.addCamera(AZIMUTH, ELEVATION, 0.0);
        IntStream.range(0, POINTS).forEach(i -> scene.addPoint(0, 1, third));
        return scene;
    }

    /**
     * Creates an input of a scene without noise, whose samples are exactly the projections of the exact points given by
     * the views of a problem.
     *
     * @param scene scene of the input.
     * @return the input.
     */
    private static BundleAdjustmentScene.SceneInput exactInput(final BundleAdjustmentScene scene) {
        final var input = scene.createInput();
        final var views = input.cameras().stream().map(AdjustedView::new).toList();
        final var points = scene.getTruePoints();
        for (var i = 0; i < SAMPLES; i++) {
            final var projection = new InhomogeneousPoint2D();
            views.get(i % VIEWS).project(points.get(i / VIEWS), projection);
            input.samples().get(i).setPoint(projection);
        }
        return input;
    }

    /**
     * Creates a problem in the state left by an exact adjustment.
     *
     * @param scene         scene of the input.
     * @param input         input of the problem.
     * @param configuration configuration of the adjustment.
     * @return the problem, whose current points are the exact ones.
     * @throws ReconstructionException if the input cannot be read.
     */
    private BundleAdjustmentProblem adjusted(
            final BundleAdjustmentScene scene, final BundleAdjustmentScene.SceneInput input,
            final BundleAdjusterConfiguration configuration) throws ReconstructionException {
        final var problem = createProblem(input.toInput(), configuration);
        setTruePoints(problem, scene);
        return problem;
    }

    /**
     * Sets the current points of a problem to the exact ones.
     *
     * @param problem problem to be updated.
     * @param scene   scene with the exact points.
     */
    private static void setTruePoints(final BundleAdjustmentProblem problem, final BundleAdjustmentScene scene) {
        final var points = scene.getTruePoints();
        for (var i = 0; i < points.size(); i++) {
            final var point = points.get(i);
            problem.setPoint(i, point);
        }
    }

    /**
     * Moves the current value of a point away from its exact one.
     *
     * @param problem problem to be updated.
     * @param scene   scene with the exact points.
     * @param point   position of the point.
     */
    private static void movePoint(
            final BundleAdjustmentProblem problem, final BundleAdjustmentScene scene, final int point) {
        final var truth = scene.getTruePoints().get(point);
        problem.setPoint(point, new InhomogeneousPoint3D(truth.getInhomX() + POINT_OFFSET,
                truth.getInhomY() + POINT_OFFSET, truth.getInhomZ() + POINT_OFFSET));
    }

    /**
     * Moves a sample horizontally.
     *
     * @param samples      samples of the input.
     * @param position     position of the sample.
     * @param displacement distance in pixels.
     */
    private static void displace(final List<Sample2D> samples, final int position, final double displacement) {
        final var sample = samples.get(position);
        final var point = sample.getPoint();
        sample.setPoint(new InhomogeneousPoint2D(point.getInhomX() + displacement, point.getInhomY()));
    }

    /**
     * Selects the elements of an adjustment.
     *
     * @param problem  problem of the adjustment.
     * @param excluded tells which samples are excluded.
     * @return the selection.
     */
    private static ParticipationSelector.Selection selection(
            final BundleAdjustmentProblem problem, final IntPredicate excluded) {
        return new ParticipationSelector(problem).select(flags(excluded));
    }

    /**
     * Creates an array with one element for each sample of a scene.
     *
     * @param condition tells which elements are true.
     * @return the array.
     */
    private static boolean[] flags(final IntPredicate condition) {
        final var result = new boolean[SAMPLES];
        for (var i = 0; i < SAMPLES; i++) {
            result[i] = condition.test(i);
        }
        return result;
    }
}
