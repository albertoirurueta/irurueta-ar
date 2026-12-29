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

import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupFitter;
import com.irurueta.numerical.fitting.FittingException;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.Set;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.verifyNoInteractions;

/**
 * Tests for {@link ReprojectionEvaluator}.
 */
class ReprojectionEvaluatorTest {

    /**
     * Number of views of the scene. The first one is the reference, the second one moves on a sphere and the third one
     * is free.
     */
    private static final int VIEWS = 3;

    /**
     * Number of points of the scene, all of them seen by all views.
     */
    private static final int POINTS = 20;

    /**
     * Number of samples of the scene.
     */
    private static final int SAMPLES = VIEWS * POINTS;

    /**
     * Number of common parameters with fixed intrinsic parameters: the free pose and the pose on the sphere.
     */
    private static final int COMMON_PARAMETERS = 11;

    /**
     * Number of common parameters with shared intrinsic parameters and skewness.
     */
    private static final int SHARED_COMMON_PARAMETERS = 16;

    /**
     * Shared intrinsic parameters, with skewness.
     */
    private static final double[] SHARED_INTRINSICS = {1010.0, 990.0, 645.0, 475.0, 1.5};

    /**
     * Number of intrinsic parameters.
     */
    private static final int INTRINSICS = 5;

    /**
     * Number of coordinates of a point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Number of coordinates of a sample.
     */
    private static final int SAMPLE_SIZE = 2;

    /**
     * Number of points of each group of an input that is split into several groups.
     */
    private static final int POINTS_PER_INPUT_GROUP = 7;

    /**
     * Step of the central differences.
     */
    private static final double STEP = 1e-6;

    /**
     * Tolerance of numerical derivatives, relative to their value if it is greater than 1.
     */
    private static final double DERIVATIVE_TOLERANCE = 1e-5;

    /**
     * Tolerance of values that must be equal up to rounding errors.
     */
    private static final double TOLERANCE = 1e-9;

    /**
     * Value used to check that derivatives are overwritten.
     */
    private static final double UNWRITTEN = 7.0;

    /**
     * Maximum number of iterations of the fits.
     */
    private static final int ITERATIONS = 100;

    /**
     * Number of passes without improvement needed to converge.
     */
    private static final int DONE_PASSES = 2;

    /**
     * Maximum weighted sum of squares of a fit without noise.
     */
    private static final double FITTED_SUM_OF_SQUARES = 1e-6;

    /**
     * Noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Quality scores of the samples of the weighted scene, taken in turns.
     */
    private static final double[] QUALITY_SCORES = {0.25, 1.0, 4.0, 0.5};

    /**
     * Checks that a null argument is rejected.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void constructor_whenNullArguments_throwsIllegalArgumentException() throws ReconstructionException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var selection = select(problem);
        final var listener = mock(ReprojectionEvaluator.PassListener.class);

        assertThrows(IllegalArgumentException.class,
                () -> new ReprojectionEvaluator(null, selection, null, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new ReprojectionEvaluator(problem, null, null, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new ReprojectionEvaluator(problem, selection, null, null));
    }

    /**
     * Checks that a selection without enough data is rejected.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void constructor_whenNotEnoughData_throwsIllegalArgumentException() throws ReconstructionException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var excluded = new boolean[SAMPLES];
        Arrays.fill(excluded, true);
        final var selection = new ParticipationSelector(problem).select(excluded);
        final var listener = mock(ReprojectionEvaluator.PassListener.class);

        assertThrows(IllegalArgumentException.class,
                () -> new ReprojectionEvaluator(problem, selection, null, listener));
    }

    /**
     * Checks that shared intrinsic parameters are required when they are shared.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void constructor_whenSharedIntrinsicsMissing_throwsIllegalArgumentException() throws ReconstructionException {
        final var problem = problem(scene(0.0), sharedConfiguration());
        final var selection = select(problem);
        final var listener = mock(ReprojectionEvaluator.PassListener.class);

        assertThrows(IllegalArgumentException.class,
                () -> new ReprojectionEvaluator(problem, selection, null, listener));
    }

    /**
     * Checks that a listener which only watches the passes lets every group be read.
     */
    @Test
    void onGroupRead_whenNotOverridden_doesNothing() {
        final ReprojectionEvaluator.PassListener listener = pass -> {
        };

        assertDoesNotThrow(() -> listener.onGroupRead(0));
    }

    /**
     * Checks that all used views start from the shared intrinsic parameters.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void constructor_whenSharedIntrinsics_setsThemIntoViews() throws ReconstructionException {
        final var problem = problem(scene(0.0), sharedConfiguration());

        final var evaluator = new ReprojectionEvaluator(
                problem, select(problem), sharedIntrinsics(), mock(ReprojectionEvaluator.PassListener.class));

        assertEquals(SHARED_COMMON_PARAMETERS, evaluator.getNumberOfCommonParameters());
        for (var view = 0; view < VIEWS; view++) {
            final var values = problem.getView(view).getIntrinsics();
            final var intrinsics = new double[]{values.getHorizontalFocalLength(), values.getVerticalFocalLength(),
                    values.getHorizontalPrincipalPoint(), values.getVerticalPrincipalPoint(), values.getSkewness()};
            assertArrayEquals(SHARED_INTRINSICS, intrinsics, 0.0);
        }
        assertArrayEquals(SHARED_INTRINSICS, Arrays.copyOf(evaluator.createInitialParametersArray(), INTRINSICS), 0.0);
    }

    /**
     * Checks that input points have one dimension.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void getNumberOfDimensions_whenCalled_returnsOne() throws ReconstructionException {
        final var evaluator = evaluator(problem(scene(0.0), new BundleAdjusterConfiguration()));

        assertEquals(1, evaluator.getNumberOfDimensions());
    }

    /**
     * Checks that a problem kept in memory gives the fitter a single group, whatever the groups of its input, so that
     * the fitter evaluates each sample once per iteration.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void getNumberOfGroups_whenInMemoryAndInputHasSeveralGroups_returnsOne() throws ReconstructionException {
        final var input = GroupedBundleAdjusterInputs.split(scene(0.0).toInput(), POINTS_PER_INPUT_GROUP);
        final var problem = new BundleAdjustmentProblem(input, new BundleAdjusterConfiguration());

        final var evaluator = evaluator(problem);

        assertTrue(input.getNumberOfGroups() > 1);
        assertEquals(1, evaluator.getNumberOfGroups());
        assertEquals(POINTS, evaluator.getNumberOfBlocks(0));
        assertEquals(SAMPLE_SIZE * SAMPLES, evaluator.getNumberOfSamples(0));
    }

    /**
     * Checks the layout of the initial parameters.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void createInitialParametersArray_whenCalled_returnsCommonParametersAndPoints() throws ReconstructionException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var evaluator = evaluator(problem);

        final var result = evaluator.createInitialParametersArray();

        assertEquals(COMMON_PARAMETERS, evaluator.getNumberOfCommonParameters());
        assertEquals(COMMON_PARAMETERS + POINT_SIZE * POINTS, result.length);
        final var expected = new double[result.length];
        for (var view = 0; view < VIEWS; view++) {
            problem.getView(view).initialParameters(expected);
        }
        for (var i = 0; i < POINTS; i++) {
            final var point = coordinates(problem.getPoint(i));
            System.arraycopy(point, 0, expected, COMMON_PARAMETERS + POINT_SIZE * i, POINT_SIZE);
        }
        assertArrayEquals(expected, result, 0.0);
    }

    /**
     * Checks that a dummy parameter is added when there are no common parameters.
     *
     * @throws ReconstructionException if the scene cannot be read.
     * @throws EvaluationException     never.
     */
    @Test
    void createInitialParametersArray_whenNoCommonParameters_addsDummyParameter()
            throws ReconstructionException, EvaluationException {
        final var problem = problem(scene(0.0), heldViewsConfiguration());
        final var evaluator = evaluator(problem);

        final var result = evaluator.createInitialParametersArray();

        assertEquals(1, evaluator.getNumberOfCommonParameters());
        assertEquals(1 + POINT_SIZE * POINTS, result.length);
        assertEquals(0.0, result[0], 0.0);
        final var blockDerivatives = new double[POINT_SIZE];
        final var value = evaluator.evaluate(0, 0, 0, new double[1], new double[0],
                Arrays.copyOfRange(result, 1, 1 + POINT_SIZE), new double[0], blockDerivatives);
        assertEquals(projection(problem, 0)[0], value, TOLERANCE);
    }

    /**
     * Checks that both coordinates of all samples are the projection of their point.
     *
     * @throws ReconstructionException if the scene cannot be read.
     * @throws EvaluationException     never.
     */
    @Test
    void evaluate_whenInitialParameters_returnsProjections() throws ReconstructionException, EvaluationException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var evaluator = evaluator(problem);
        final var parameters = evaluator.createInitialParametersArray();

        for (var i = 0; i < SAMPLE_SIZE * SAMPLES; i++) {
            final var expected = projection(problem, i / SAMPLE_SIZE)[i % SAMPLE_SIZE];

            assertEquals(expected, evaluate(evaluator, problem, parameters, i), TOLERANCE);
        }
    }

    /**
     * Checks that a vertical coordinate is projected when the horizontal one has not just been evaluated.
     *
     * @throws ReconstructionException if the scene cannot be read.
     * @throws EvaluationException     never.
     */
    @Test
    void evaluate_whenOnlyVerticalCoordinate_returnsProjection()
            throws ReconstructionException, EvaluationException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var evaluator = evaluator(problem);
        final var parameters = evaluator.createInitialParametersArray();
        evaluate(evaluator, problem, parameters, 0);

        final var value = evaluate(evaluator, problem, parameters, SAMPLE_SIZE + 1);

        assertEquals(projection(problem, 1)[1], value, TOLERANCE);
    }

    /**
     * Checks the derivatives of samples of a held view, a view on a sphere and a free view, against central
     * differences.
     *
     * @throws ReconstructionException if the scene cannot be read.
     * @throws EvaluationException     never.
     */
    @Test
    void evaluate_whenCalled_computesDerivatives() throws ReconstructionException, EvaluationException {
        final var problem = problem(scene(0.0), sharedConfiguration());
        final var evaluator = new ReprojectionEvaluator(
                problem, select(problem), sharedIntrinsics(), mock(ReprojectionEvaluator.PassListener.class));
        final var parameters = evaluator.createInitialParametersArray();

        for (var i = 0; i < SAMPLE_SIZE * VIEWS; i++) {
            final var commons = positions(problem, i / SAMPLE_SIZE);
            final var commonParams = Arrays.stream(commons).mapToDouble(position -> parameters[position]).toArray();
            final var offset = evaluator.getNumberOfCommonParameters();
            final var blockParams = Arrays.copyOfRange(parameters, offset, offset + POINT_SIZE);
            final var commonDerivatives = new double[commons.length];
            final var blockDerivatives = new double[POINT_SIZE];

            evaluator.evaluate(0, i, 0, new double[1], commonParams, blockParams, commonDerivatives,
                    blockDerivatives);

            assertDerivatives(evaluator, i, commonParams, blockParams, commonParams, commonDerivatives);
            assertDerivatives(evaluator, i, commonParams, blockParams, blockParams, blockDerivatives);
        }
    }

    /**
     * Checks that a projection that is not finite gives a large residual and null derivatives.
     *
     * @throws ReconstructionException if the scene cannot be read.
     * @throws EvaluationException     never.
     */
    @Test
    void evaluate_whenProjectionNotFinite_returnsLargeResidualAndNullDerivatives()
            throws ReconstructionException, EvaluationException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var evaluator = evaluator(problem);
        // the third view is free, so its centre is one of its parameters
        final var sample = 2;
        final var commons = positions(problem, sample);
        final var parameters = evaluator.createInitialParametersArray();
        final var commonParams = Arrays.stream(commons).mapToDouble(position -> parameters[position]).toArray();
        final var centre = coordinates(problem.getView(sample).getCenter());
        final var observation = coordinates(problem.getObservation(sample));

        for (var coordinate = 0; coordinate < SAMPLE_SIZE; coordinate++) {
            final var commonDerivatives = new double[commons.length];
            Arrays.fill(commonDerivatives, UNWRITTEN);
            final var blockDerivatives = new double[POINT_SIZE];
            Arrays.fill(blockDerivatives, UNWRITTEN);

            final var value = evaluator.evaluate(0, SAMPLE_SIZE * sample + coordinate, 0, new double[1],
                    commonParams, centre, commonDerivatives, blockDerivatives);

            assertEquals(observation[coordinate] + ReprojectionEvaluator.UNEVALUABLE_RESIDUAL, value, 0.0);
            assertArrayEquals(new double[commons.length], commonDerivatives, 0.0);
            assertArrayEquals(new double[POINT_SIZE], blockDerivatives, 0.0);
        }
    }

    /**
     * Checks that only the first sample of a pass is counted and notified.
     *
     * @throws ReconstructionException if the scene cannot be read.
     * @throws EvaluationException     never.
     */
    @Test
    void evaluate_whenFirstSample_countsAndNotifiesPass() throws ReconstructionException, EvaluationException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var listener = mock(ReprojectionEvaluator.PassListener.class);
        final var evaluator = new ReprojectionEvaluator(problem, select(problem), null, listener);
        final var parameters = evaluator.createInitialParametersArray();
        evaluate(evaluator, problem, parameters, 1);
        verifyNoInteractions(listener);
        assertEquals(0, evaluator.getNumberOfPasses());

        evaluate(evaluator, problem, parameters, 0);
        evaluate(evaluator, problem, parameters, 1);
        evaluate(evaluator, problem, parameters, 0);

        assertEquals(2, evaluator.getNumberOfPasses());
        verify(listener).onPass(1);
        verify(listener).onPass(2);
        verify(listener, times(2)).onPass(anyInt());
    }

    /**
     * Checks that an exception of the listener stops a fit as its cause.
     *
     * @throws ReconstructionException if the scene cannot be read.
     * @throws EvaluationException     never.
     */
    @Test
    void evaluate_whenListenerThrows_fitFailsWithItAsCause() throws ReconstructionException, EvaluationException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var listener = mock(ReprojectionEvaluator.PassListener.class);
        final var exception = new EvaluationException();
        doThrow(exception).when(listener).onPass(2);
        final var evaluator = new ReprojectionEvaluator(problem, select(problem), null, listener);
        final var fitter = fitter(evaluator);

        final var e = assertThrows(FittingException.class, fitter::fit);

        assertSame(exception, e.getCause());
        assertEquals(2, evaluator.getNumberOfPasses());
    }

    /**
     * Checks that a fit of the samples of a scene without noise reaches them.
     *
     * @throws Exception if the fit fails.
     */
    @Test
    void read_whenFitted_reachesSamples() throws Exception {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var selection = select(problem);
        final var evaluator = new ReprojectionEvaluator(
                problem, selection, null, mock(ReprojectionEvaluator.PassListener.class));
        final var fitter = fitter(evaluator);

        fitter.fit();
        evaluator.accept(fitter.getA());

        assertEquals(SAMPLE_SIZE * SAMPLES, numberOfSamples(evaluator));
        assertTrue(problem.currentSumOfSquares(selection.getUsedSamples()) < FITTED_SUM_OF_SQUARES);
        assertTrue(evaluator.getNumberOfPasses() > 1);
    }

    /**
     * Checks that the chi square of the fitter is the weighted sum of squared distances.
     *
     * @throws Exception if the fit fails.
     */
    @Test
    void read_whenQualityScoresUsed_weightsSamples() throws Exception {
        final var input = scene(NOISE);
        for (var i = 0; i < input.samples().size(); i++) {
            input.samples().get(i).setQualityScore(QUALITY_SCORES[i % QUALITY_SCORES.length]);
        }
        final var configuration = new BundleAdjusterConfiguration();
        configuration.setQualityScoresUsed(true);
        final var problem = problem(input, configuration);
        final var selection = select(problem);
        final var evaluator = new ReprojectionEvaluator(
                problem, selection, null, mock(ReprojectionEvaluator.PassListener.class));
        final var fitter = fitter(evaluator);

        fitter.fit();
        evaluator.accept(fitter.getA());

        final var expected = problem.currentSumOfSquares(selection.getUsedSamples());
        assertEquals(expected, fitter.getChisq(), TOLERANCE * expected);
    }

    /**
     * Checks that only the points that take part are blocks.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void getBlockPoint_whenPointLeftOut_skipsIt() throws ReconstructionException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var excluded = new boolean[SAMPLES];
        // only one sample of the second point remains
        excluded[VIEWS] = true;
        excluded[VIEWS + 1] = true;
        final var evaluator = new ReprojectionEvaluator(problem,
                new ParticipationSelector(problem).select(excluded), null,
                mock(ReprojectionEvaluator.PassListener.class));

        assertEquals(POINTS - 1, evaluator.getNumberOfBlocks());
        assertEquals(0, evaluator.getBlockPoint(0));
        assertEquals(2, evaluator.getBlockPoint(1));
        final var sizes = new int[POINTS - 1];
        Arrays.fill(sizes, POINT_SIZE);
        assertArrayEquals(sizes, evaluator.getBlockSizes());
        assertEquals(SAMPLE_SIZE * (SAMPLES - VIEWS), numberOfSamples(evaluator));
    }

    /**
     * Checks that accepted parameters update the points, except the held ones.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void accept_whenHeldPoint_keepsItAndUpdatesOthers() throws ReconstructionException {
        final var configuration = new BundleAdjusterConfiguration();
        configuration.setHeldPoints(Set.of(0));
        final var problem = problem(scene(0.0), configuration);
        final var evaluator = evaluator(problem);
        final var parameters = evaluator.createInitialParametersArray();
        final var offset = evaluator.getNumberOfCommonParameters();
        for (var i = offset; i < parameters.length; i++) {
            parameters[i] += 1.0;
        }
        final var held = coordinates(problem.getPoint(0));

        evaluator.accept(parameters);

        assertArrayEquals(held, coordinates(problem.getPoint(0)), 0.0);
        assertArrayEquals(Arrays.copyOfRange(parameters, offset + POINT_SIZE, offset + 2 * POINT_SIZE),
                coordinates(problem.getPoint(1)), 0.0);
    }

    /**
     * Checks that the function linearized at the current state requires its arguments.
     *
     * @throws ReconstructionException if the scene cannot be read.
     */
    @Test
    void atCurrentState_whenNullArguments_throwsIllegalArgumentException() throws ReconstructionException {
        final var problem = problem(scene(0.0), new BundleAdjusterConfiguration());
        final var selection = select(problem);
        final var listener = mock(ReprojectionEvaluator.PassListener.class);

        assertThrows(IllegalArgumentException.class,
                () -> ReprojectionEvaluator.atCurrentState(null, selection, listener));
        assertThrows(IllegalArgumentException.class,
                () -> ReprojectionEvaluator.atCurrentState(problem, null, listener));
        assertThrows(IllegalArgumentException.class,
                () -> ReprojectionEvaluator.atCurrentState(problem, selection, null));
    }

    /**
     * Checks that all evaluated values of the linearized function are 0.
     *
     * @throws Exception if the scene cannot be evaluated.
     */
    @Test
    void atCurrentState_whenEvaluated_returnsNullValues() throws Exception {
        final var problem = problem(scene(NOISE), new BundleAdjusterConfiguration());
        final var evaluator = linearized(problem);
        final var parameters = evaluator.createInitialParametersArray();

        for (var i = 0; i < numberOfSamples(evaluator); i++) {
            assertEquals(0.0, evaluate(evaluator, problem, parameters, i), 0.0);
        }
    }

    /**
     * Checks that derivatives of the linearized function are those of the current state, whatever the parameters.
     *
     * @throws Exception if the scene cannot be evaluated.
     */
    @Test
    void atCurrentState_whenOtherParameters_returnsDerivativesOfCurrentState() throws Exception {
        final var problem = problem(scene(NOISE), new BundleAdjusterConfiguration());
        final var normal = evaluator(problem);
        final var parameters = normal.createInitialParametersArray();
        final var other = parameters.clone();
        for (var i = 0; i < other.length; i++) {
            other[i] += 1.0;
        }
        final var linearized = linearized(problem);

        for (var i = 0; i < numberOfSamples(linearized); i++) {
            assertArrayEquals(derivatives(normal, problem, parameters, i),
                    derivatives(linearized, problem, other, i), 0.0);
        }
    }

    /**
     * Checks that the linearized function keeps the intrinsic parameters of views that share them, using those of each
     * view for its derivatives.
     *
     * @throws Exception if the scene cannot be evaluated.
     */
    @Test
    void atCurrentState_whenSharedIntrinsicsDiffer_keepsThoseOfEachView() throws Exception {
        final var problem = problem(scene(NOISE), sharedConfiguration());
        problem.getView(1).setIntrinsics(sharedIntrinsics());
        final var before = problem.getView(0).getIntrinsics().getHorizontalFocalLength();

        final var evaluator = linearized(problem);

        assertEquals(before, problem.getView(0).getIntrinsics().getHorizontalFocalLength(), 0.0);
        assertEquals(SHARED_INTRINSICS[0], problem.getView(1).getIntrinsics().getHorizontalFocalLength(), 0.0);
        final var parameters = evaluator.createInitialParametersArray();
        for (var sample = 0; sample < SAMPLES; sample++) {
            final var view = problem.getView(problem.getSampleView(sample));
            final var common = new double[evaluator.getNumberOfCommonParameters()];
            view.initialParameters(common);
            final var local = Arrays.stream(view.getCommonParameterPositions())
                    .mapToDouble(position -> common[position]).toArray();
            final var commonDerivatives = new double[2 * local.length];
            final var blockDerivatives = new double[SAMPLE_SIZE * POINT_SIZE];
            assertTrue(view.project(local, coordinates(problem.getPoint(problem.getSamplePoint(sample))),
                    new double[SAMPLE_SIZE], commonDerivatives, blockDerivatives));
            assertArrayEquals(Arrays.copyOf(commonDerivatives, local.length),
                    Arrays.copyOf(derivatives(evaluator, problem, parameters, SAMPLE_SIZE * sample), local.length),
                    0.0);
        }
    }

    /**
     * Checks that a fit of the linearized function moves neither its parameters nor the state of the problem.
     *
     * @throws Exception if the fit fails.
     */
    @Test
    void atCurrentState_whenFitted_keepsState() throws Exception {
        final var problem = problem(scene(NOISE), sharedConfiguration());
        final var samples = select(problem).getUsedSamples();
        final var sum = problem.currentSumOfSquares(samples);
        final var point = coordinates(problem.getPoint(0));
        final var evaluator = linearized(problem);
        final var fitter = fitter(evaluator);
        final var initial = evaluator.createInitialParametersArray();

        fitter.fit();

        assertArrayEquals(initial, fitter.getA(), 0.0);
        assertArrayEquals(point, coordinates(problem.getPoint(0)), 0.0);
        assertEquals(sum, problem.currentSumOfSquares(samples), 0.0);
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
     * Gets the coordinates of a 3D point.
     *
     * @param point a point.
     * @return its inhomogeneous coordinates.
     */
    private static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * Gets the coordinates of a 2D point.
     *
     * @param point a point.
     * @return its inhomogeneous coordinates.
     */
    private static double[] coordinates(final Point2D point) {
        return new double[]{point.getInhomX(), point.getInhomY()};
    }

    /**
     * Creates the shared intrinsic parameters used by the tests.
     *
     * @return intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters sharedIntrinsics() {
        return new PinholeCameraIntrinsicParameters(SHARED_INTRINSICS[0], SHARED_INTRINSICS[1], SHARED_INTRINSICS[2],
                SHARED_INTRINSICS[3], SHARED_INTRINSICS[4]);
    }

    /**
     * Creates the input of a scene.
     *
     * @param noise noise of the samples.
     * @return input of the scene.
     */
    private static BundleAdjustmentScene.SceneInput scene(final double noise) {
        return BundleAdjustmentScene.builder().views(VIEWS).points(POINTS).noise(noise).build().createInput();
    }

    /**
     * Creates a configuration that refines shared intrinsic parameters with skewness.
     *
     * @return configuration.
     */
    private static BundleAdjusterConfiguration sharedConfiguration() {
        final var result = new BundleAdjusterConfiguration();
        result.setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED);
        result.setSkewnessRefined(true);
        return result;
    }

    /**
     * Creates a configuration that holds all views.
     *
     * @return configuration.
     */
    private static BundleAdjusterConfiguration heldViewsConfiguration() {
        final var result = new BundleAdjusterConfiguration();
        result.setHeldViewIds(Set.of(BundleAdjustmentScene.viewId(0), BundleAdjustmentScene.viewId(1),
                BundleAdjustmentScene.viewId(2)));
        return result;
    }

    /**
     * Creates a problem.
     *
     * @param input         input of the scene.
     * @param configuration configuration.
     * @return the problem.
     * @throws ReconstructionException if the input cannot be read.
     */
    private BundleAdjustmentProblem problem(
            final BundleAdjustmentScene.SceneInput input, final BundleAdjusterConfiguration configuration)
            throws ReconstructionException {
        return createProblem(input.toInput(), configuration);
    }

    /**
     * Selects all samples of a problem.
     *
     * @param problem a problem.
     * @return the selection.
     */
    private static ParticipationSelector.Selection select(final BundleAdjustmentProblem problem) {
        return new ParticipationSelector(problem).select(new boolean[problem.getNumberOfSamples()]);
    }

    /**
     * Creates an evaluator of a problem without shared intrinsic parameters.
     *
     * @param problem a problem.
     * @return the evaluator.
     */
    private static ReprojectionEvaluator evaluator(final BundleAdjustmentProblem problem) {
        return new ReprojectionEvaluator(
                problem, select(problem), null, mock(ReprojectionEvaluator.PassListener.class));
    }

    /**
     * Creates a fitter of an evaluator without held points.
     *
     * @param evaluator an evaluator.
     * @return the fitter.
     */
    private static BlockLevenbergMarquardtGroupFitter fitter(final ReprojectionEvaluator evaluator) {
        final var result = new BlockLevenbergMarquardtGroupFitter(evaluator, evaluator,
                evaluator.getNumberOfCommonParameters(), evaluator.getBlockSizes());
        result.setCovarianceEnabled(false);
        result.setItmax(ITERATIONS);
        result.setNdone(DONE_PASSES);
        result.setTol(TOLERANCE);
        return result;
    }

    /**
     * Gets the positions of the common parameters of a sample, when all samples are used.
     *
     * @param problem a configured problem.
     * @param sample  position of the sample.
     * @return positions of its common parameters.
     */
    private static int[] positions(final BundleAdjustmentProblem problem, final int sample) {
        return problem.getView(problem.getSampleView(sample)).getCommonParameterPositions();
    }

    /**
     * Projects the point of a sample with the current state.
     *
     * @param problem a problem.
     * @param sample  position of the sample.
     * @return image coordinates.
     */
    private static double[] projection(final BundleAdjustmentProblem problem, final int sample) {
        final var result = Point2D.create();
        assertTrue(problem.getView(problem.getSampleView(sample))
                .project(problem.getPoint(problem.getSamplePoint(sample)), result));
        return coordinates(result);
    }

    /**
     * Evaluates a sample of a fitter when all samples are used.
     *
     * @param evaluator  an evaluator.
     * @param problem    its problem.
     * @param parameters all parameters.
     * @param i          position of the sample of the fitter.
     * @return value of the function.
     * @throws EvaluationException if the evaluation fails.
     */
    private static double evaluate(
            final ReprojectionEvaluator evaluator, final BundleAdjustmentProblem problem, final double[] parameters,
            final int i) throws EvaluationException {
        final var sample = i / SAMPLE_SIZE;
        final var block = problem.getSamplePoint(sample);
        final var commons = positions(problem, sample);
        final var commonParams = Arrays.stream(commons).mapToDouble(position -> parameters[position]).toArray();
        final var offset = evaluator.getNumberOfCommonParameters() + POINT_SIZE * block;
        var group = 0;
        var inGroup = i;
        while (inGroup >= evaluator.getNumberOfSamples(group)) {
            inGroup -= evaluator.getNumberOfSamples(group);
            group++;
        }
        return evaluator.evaluate(group, inGroup, block, new double[1], commonParams,
                Arrays.copyOfRange(parameters, offset, offset + POINT_SIZE), new double[commons.length],
                new double[POINT_SIZE]);
    }

    /**
     * Creates an evaluator of the function of a problem linearized at its current state.
     *
     * @param problem a problem.
     * @return the evaluator.
     */
    private static ReprojectionEvaluator linearized(final BundleAdjustmentProblem problem) {
        return ReprojectionEvaluator.atCurrentState(
                problem, select(problem), mock(ReprojectionEvaluator.PassListener.class));
    }

    /**
     * Gets the derivatives of a sample of a fitter when all samples are used.
     *
     * @param evaluator  an evaluator.
     * @param problem    its problem.
     * @param parameters all parameters.
     * @param i          position of the sample of the fitter.
     * @return derivatives respect to the common parameters of the sample followed by those respect to its point.
     * @throws EvaluationException if the evaluation fails.
     */
    private static double[] derivatives(
            final ReprojectionEvaluator evaluator, final BundleAdjustmentProblem problem, final double[] parameters,
            final int i) throws EvaluationException {
        final var sample = i / SAMPLE_SIZE;
        final var block = problem.getSamplePoint(sample);
        final var commons = positions(problem, sample);
        final var commonParams = Arrays.stream(commons).mapToDouble(position -> parameters[position]).toArray();
        final var offset = evaluator.getNumberOfCommonParameters() + POINT_SIZE * block;
        var group = 0;
        var inGroup = i;
        while (inGroup >= evaluator.getNumberOfSamples(group)) {
            inGroup -= evaluator.getNumberOfSamples(group);
            group++;
        }
        final var commonDerivatives = new double[commons.length];
        final var blockDerivatives = new double[POINT_SIZE];
        evaluator.evaluate(group, inGroup, block, new double[1], commonParams,
                Arrays.copyOfRange(parameters, offset, offset + POINT_SIZE), commonDerivatives, blockDerivatives);
        final var result = Arrays.copyOf(commonDerivatives, commons.length + POINT_SIZE);
        System.arraycopy(blockDerivatives, 0, result, commons.length, POINT_SIZE);
        return result;
    }

    /**
     * Counts the samples of all the groups of an evaluator.
     *
     * @param evaluator an evaluator.
     * @return number of samples.
     */
    private static int numberOfSamples(final ReprojectionEvaluator evaluator) {
        return IntStream.range(0, evaluator.getNumberOfGroups()).map(evaluator::getNumberOfSamples).sum();
    }

    /**
     * Checks some derivatives against central differences.
     *
     * @param evaluator    an evaluator.
     * @param i            position of the sample of the fitter.
     * @param commonParams common parameters of the sample.
     * @param blockParams  parameters of its block.
     * @param varied       the array, among the two previous ones, whose values are modified.
     * @param derivatives  derivatives respect to the modified values.
     * @throws EvaluationException if the evaluation fails.
     */
    private static void assertDerivatives(
            final ReprojectionEvaluator evaluator, final int i, final double[] commonParams,
            final double[] blockParams, final double[] varied, final double[] derivatives)
            throws EvaluationException {
        for (var j = 0; j < varied.length; j++) {
            final var value = varied[j];
            varied[j] = value + STEP;
            final var after = evaluator.evaluate(0, i, 0, new double[1], commonParams, blockParams,
                    new double[commonParams.length], new double[POINT_SIZE]);
            varied[j] = value - STEP;
            final var before = evaluator.evaluate(0, i, 0, new double[1], commonParams, blockParams,
                    new double[commonParams.length], new double[POINT_SIZE]);
            varied[j] = value;

            final var expected = (after - before) / (2.0 * STEP);
            assertEquals(expected, derivatives[j], DERIVATIVE_TOLERANCE * Math.max(1.0, Math.abs(expected)));
        }
    }
}
