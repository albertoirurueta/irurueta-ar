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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.numerical.EvaluationException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link RelativePoseRefinement}.
 */
class RelativePoseRefinementTest {

    /**
     * Number of matched samples of most tests.
     */
    private static final int POINTS = 200;

    /**
     * Number of samples that is larger than the one used by the additional starts.
     */
    private static final int MANY_POINTS = 1000;

    /**
     * Standard deviation of the noise, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Fraction of displaced samples.
     */
    private static final double DISPLACED_FRACTION = 0.1;

    /**
     * Distance between the camera centres, large enough to determine the direction of the translation.
     */
    private static final double BASELINE = 2.0;

    /**
     * Error of each component of the rotation vector of an initial pose, in radians.
     */
    private static final double ROTATION_ERROR = 0.01;

    /**
     * Error of each component of the unit translation of an initial pose.
     */
    private static final double TRANSLATION_ERROR = 0.05;

    /**
     * Maximum angle, in radians, of a refined rotation or translation with the true one.
     */
    private static final double ANGLE_TOLERANCE = 0.03;

    /**
     * Number of scenes whose points lie on a plane.
     */
    private static final int PLANAR_SCENES = 20;

    /**
     * Maximum difference between two refinements of samples that only differ in the displaced ones.
     */
    private static final double OUTLIER_TOLERANCE = 0.01;

    /**
     * Tolerance of exact values.
     */
    private static final double EXACT_TOLERANCE = 1e-9;

    /**
     * Tolerance of exact angles obtained with an arc cosine, which is less accurate near zero.
     */
    private static final double EXACT_ANGLE_TOLERANCE = 1e-6;

    /**
     * Parameters where the derivatives are checked.
     */
    private static final double[] DERIVATIVE_PARAMETERS = {0.02, -0.03, 0.01, 0.05, -0.04};

    /**
     * Number of coordinates of a rotation vector.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Number of samples that is not enough to refine a pose.
     */
    private static final int FEW_POINTS = 4;

    /**
     * Minimum number of samples that can be used to refine a pose.
     */
    private static final int MINIMUM_POINTS = 5;

    /**
     * Displacement of a wrong sample, in pixels.
     */
    private static final double DISPLACEMENT = 40.0;

    /**
     * Seed of the first noisy scene.
     */
    private static final long FIRST_SEED = 1L;

    /**
     * Seed of the second noisy scene.
     */
    private static final long SECOND_SEED = 2L;

    /**
     * Seed of the third noisy scene.
     */
    private static final long THIRD_SEED = 3L;

    /**
     * Number of parameters of a pose.
     */
    private static final int PARAMETERS = 5;

    /**
     * Step of the central differences.
     */
    private static final double STEP = 1e-6;

    /**
     * Relative tolerance of the comparison against central differences.
     */
    private static final double DIFFERENCE_ERROR = 1e-5;

    /**
     * Number of samples whose derivatives are checked.
     */
    private static final int DERIVATIVE_SAMPLES = 20;

    /**
     * Exact samples keep the given pose.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenExactSamples_keepsPose() throws AlgebraException, CameraException, NotAvailableException,
            InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, 0.0, 0.0));

        final var result = refine(data, data.truth());

        assertEquals(0.0, rotationAngle(result.rotation(), data.truth().rotation()), EXACT_TOLERANCE);
        assertEquals(0.0, translationAngle(result.translation(), data.truth().translation()),
                EXACT_ANGLE_TOLERANCE);
    }

    /**
     * Exact samples of a plane are fitted by two different poses, and rounding errors must not replace the given one by
     * the other.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenExactSamplesOfPlane_keepsGivenPose() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        for (var seed = 1; seed <= PLANAR_SCENES; seed++) {
            final var scene = SequenceScene.builder().views(2).viewsPerPoint(2).baseline(BASELINE).seed(seed).build();
            final var data = data(scene);
            final var cameras = scene.getTrueCameras();
            final var points = scene.getTruePoints().stream()
                    .<Point3D>map(point -> new InhomogeneousPoint3D(point.getInhomX(), point.getInhomY(), 0.0))
                    .toList();
            final var planar = new Data(data.intrinsic(), points.stream().map(cameras.getFirst()::project).toList(),
                    points.stream().map(cameras.getLast()::project).toList(), data.truth());

            final var result = refine(planar, planar.truth());

            assertSame(planar.truth().rotation(), result.rotation(), "seed " + seed);
        }
    }

    /**
     * Noisy samples are closer to the refined epipolar geometry than to the initial one, and the refined pose is close
     * to the true one.
     *
     * @param seed seed of the scene.
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @ParameterizedTest
    @ValueSource(longs = {FIRST_SEED, SECOND_SEED, THIRD_SEED})
    void refine_whenNoisySamples_lowersDistance(final long seed) throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(SequenceScene.builder().views(2).viewsPerPoint(2).baseline(BASELINE).noise(NOISE)
                .seed(seed).build());
        final var initial = perturb(data.intrinsic(), data.truth());

        final var result = refine(data, initial);

        assertTrue(meanDistance(result.fundamentalMatrix(), data) < meanDistance(initial.fundamentalMatrix(), data));
        assertTrue(meanDistance(result.fundamentalMatrix(), data) < NOISE);
        assertTrue(rotationAngle(result.rotation(), data.truth().rotation()) < ANGLE_TOLERANCE);
        assertTrue(translationAngle(result.translation(), data.truth().translation()) < ANGLE_TOLERANCE);
    }

    /**
     * Displaced samples do not change the refined pose noticeably.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenDisplacedSamples_ignoresThem() throws AlgebraException, CameraException, NotAvailableException,
            InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var clean = data(scene(POINTS, NOISE, 0.0));
        final var displaced = data(scene(POINTS, NOISE, DISPLACED_FRACTION));

        final var expected = refine(clean, perturb(clean.intrinsic(), clean.truth()));
        final var result = refine(displaced, perturb(displaced.intrinsic(), displaced.truth()));

        assertEquals(0.0, rotationAngle(result.rotation(), expected.rotation()), OUTLIER_TOLERANCE);
        assertEquals(0.0, translationAngle(result.translation(), expected.translation()), OUTLIER_TOLERANCE);
    }

    /**
     * A pose with a wrong direction of the translation reaches the right one.
     *
     * @param points number of points, below and above the number used by the additional starts.
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @ParameterizedTest
    @ValueSource(ints = {POINTS, MANY_POINTS})
    void refine_whenWrongTranslation_reachesRightDirection(final int points) throws AlgebraException,
            CameraException, NotAvailableException, InvalidRotationMatrixException,
            InvalidFundamentalMatrixException {
        final var data = data(scene(points, NOISE, 0.0));
        final var t = data.truth().translation();
        final var wrong = pose(data.intrinsic(), data.truth().rotation(),
                new HomogeneousPoint2D(t.getHomW(), t.getHomX(), t.getHomY()));

        final var result = refine(data, wrong);

        assertTrue(rotationAngle(result.rotation(), data.truth().rotation()) < ANGLE_TOLERANCE);
        assertTrue(translationAngle(result.translation(), t) < ANGLE_TOLERANCE);
    }

    /**
     * Fewer than 5 samples return the given instances.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenFewSamples_returnsGivenPose() throws AlgebraException, CameraException, NotAvailableException,
            InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, NOISE, 0.0));
        final var few = new Data(data.intrinsic(), data.left().subList(0, FEW_POINTS),
                data.right().subList(0, FEW_POINTS), data.truth());

        assertGivenPose(few, perturb(data.intrinsic(), data.truth()));
    }

    /**
     * The given instances are returned when fewer than 5 samples agree with the given pose.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenFewSamplesAgree_returnsGivenPose() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, 0.0, 0.0));
        final var right = new ArrayList<>(data.right().subList(0, MINIMUM_POINTS));
        final var displaced = right.getFirst();
        right.set(0, new InhomogeneousPoint2D(
                displaced.getInhomX() + DISPLACEMENT, displaced.getInhomY() + DISPLACEMENT));
        final var few = new Data(data.intrinsic(), data.left().subList(0, MINIMUM_POINTS), right, data.truth());

        assertGivenPose(few, data.truth());
    }

    /**
     * Samples that are all the same return the given instances.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenDegenerateSamples_returnsGivenPose() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, NOISE, 0.0));
        final var degenerate = new Data(data.intrinsic(), Collections.nCopies(POINTS, data.left().getFirst()),
                Collections.nCopies(POINTS, data.right().getFirst()), data.truth());

        assertGivenPose(degenerate, data.truth());
    }

    /**
     * Samples at infinity are not used, so that only them return the given instances.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenSamplesAtInfinity_returnsGivenPose() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, NOISE, 0.0));
        final var infinite = Collections.<Point2D>nCopies(POINTS, new HomogeneousPoint2D(1.0, 1.0, 0.0));
        final var atInfinity = new Data(data.intrinsic(), infinite, data.right(), data.truth());

        assertGivenPose(atInfinity, perturb(data.intrinsic(), data.truth()));
    }

    /**
     * A translation of zero length returns the given instances.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenNoTranslation_returnsGivenPose() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, NOISE, 0.0));
        final var truth = data.truth();

        assertGivenPose(data, new RelativePoseRefinement.Result(truth.rotation(),
                new HomogeneousPoint2D(0.0, 0.0, 0.0), truth.fundamentalMatrix()));
    }

    /**
     * A translation that is not finite returns the given instances.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenInfiniteTranslation_returnsGivenPose() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, NOISE, 0.0));
        final var truth = data.truth();

        assertGivenPose(data, new RelativePoseRefinement.Result(truth.rotation(),
                new HomogeneousPoint2D(Double.POSITIVE_INFINITY, 0.0, 1.0), truth.fundamentalMatrix()));
    }

    /**
     * Lists of samples of different size are rejected.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    @Test
    void refine_whenDifferentSizes_throwsIllegalArgumentException() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var data = data(scene(POINTS, NOISE, 0.0));
        final var wrong = new Data(data.intrinsic(), data.left(), data.right().subList(0, FEW_POINTS), data.truth());

        assertThrows(IllegalArgumentException.class, () -> refine(wrong, data.truth()));
    }

    /**
     * The analytic derivatives of the distance match central differences.
     *
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     * @throws EvaluationException               if the distance cannot be evaluated.
     */
    @Test
    void evaluate_whenNonZeroParameters_returnsNumericDerivatives() throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException,
            EvaluationException {
        final var data = data(scene(POINTS, NOISE, 0.0));
        final var intrinsic = data.intrinsic().getInternalMatrix();
        final var t = data.truth().translation();
        final var translation = new double[]{t.getHomX(), t.getHomY(), t.getHomW()};
        final var norm = Utils.normF(translation);
        for (var i = 0; i < translation.length; i++) {
            translation[i] /= norm;
        }
        final var evaluator = new RelativePoseRefinement.SampsonEvaluator(Utils.inverse(intrinsic),
                Utils.inverse(intrinsic).transposeAndReturnNew(), data.truth().rotation().asInhomogeneousMatrix(),
                translation);

        for (var i = 0; i < DERIVATIVE_SAMPLES; i++) {
            final var point = new double[]{data.left().get(i).getInhomX(), data.left().get(i).getInhomY(),
                    data.right().get(i).getInhomX(), data.right().get(i).getInhomY()};
            final var derivatives = new double[PARAMETERS];
            evaluator.evaluate(i, point, DERIVATIVE_PARAMETERS, derivatives);

            final var numeric = new double[PARAMETERS];
            final var ignored = new double[PARAMETERS];
            for (var k = 0; k < PARAMETERS; k++) {
                final var plus = DERIVATIVE_PARAMETERS.clone();
                plus[k] += STEP;
                final var minus = DERIVATIVE_PARAMETERS.clone();
                minus[k] -= STEP;
                numeric[k] = (evaluator.evaluate(i, point, plus, ignored)
                        - evaluator.evaluate(i, point, minus, ignored)) / (2.0 * STEP);
            }

            final var scale = Math.max(1.0, Utils.normF(numeric));
            assertArrayEquals(numeric, derivatives, scale * DIFFERENCE_ERROR);
        }
    }

    /**
     * A sample at both epipoles gives no information, so its distance and derivatives are zero.
     *
     * @throws AlgebraException    if matrices cannot be computed.
     * @throws EvaluationException if the distance cannot be evaluated.
     */
    @Test
    void evaluate_whenSampleAtEpipoles_returnsZero() throws AlgebraException, EvaluationException {
        final var identity = Matrix.identity(DIMENSIONS, DIMENSIONS);
        final var evaluator = new RelativePoseRefinement.SampsonEvaluator(
                identity, identity, identity, new double[]{0.0, 0.0, 1.0});
        final var derivatives = new double[PARAMETERS];
        Arrays.fill(derivatives, 1.0);

        final var distance = evaluator.evaluate(0, new double[]{0.0, 0.0, 0.0, 0.0}, new double[PARAMETERS],
                derivatives);

        assertEquals(0.0, distance, 0.0);
        assertArrayEquals(new double[PARAMETERS], derivatives, 0.0);
    }

    /**
     * Asserts that the refinement returns the given instances.
     *
     * @param data    samples.
     * @param initial given pose.
     */
    private static void assertGivenPose(final Data data, final RelativePoseRefinement.Result initial) {
        final var result = refine(data, initial);

        assertSame(initial.rotation(), result.rotation());
        assertSame(initial.translation(), result.translation());
        assertSame(initial.fundamentalMatrix(), result.fundamentalMatrix());
    }

    /**
     * Refines a pose.
     *
     * @param data    samples.
     * @param initial initial pose.
     * @return the refined pose.
     */
    private static RelativePoseRefinement.Result refine(
            final Data data, final RelativePoseRefinement.Result initial) {
        return RelativePoseRefinement.refine(initial.fundamentalMatrix(), data.intrinsic(), data.intrinsic(),
                initial.rotation(), initial.translation(), data.left(), data.right());
    }

    /**
     * Creates a scene of two views.
     *
     * @param points            number of points.
     * @param noise             standard deviation of the noise, in pixels.
     * @param displacedFraction fraction of displaced samples.
     * @return the scene.
     */
    private static SequenceScene scene(final int points, final double noise, final double displacedFraction) {
        return SequenceScene.builder().views(2).viewsPerPoint(2).points(points).baseline(BASELINE).noise(noise)
                .displacedFraction(displacedFraction).build();
    }

    /**
     * Gets the matched samples and the true pose of a scene of two views.
     *
     * @param scene scene.
     * @return the data.
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws CameraException                   if cameras cannot be decomposed.
     * @throws NotAvailableException             if camera data is not available.
     * @throws InvalidRotationMatrixException    if a rotation is not valid.
     * @throws InvalidFundamentalMatrixException if a fundamental matrix is not valid.
     */
    private static Data data(final SequenceScene scene) throws AlgebraException, CameraException,
            NotAvailableException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var cameras = scene.getTrueCameras();
        final var first = decompose(cameras.get(0));
        final var second = decompose(cameras.get(1));
        final var rotation1 = first.getCameraRotation().asInhomogeneousMatrix();
        final var rotation2 = second.getCameraRotation().asInhomogeneousMatrix();

        final var centre1 = first.getCameraCenter();
        final var centre2 = second.getCameraCenter();
        final var difference = Matrix.newFromArray(new double[]{centre1.getInhomX() - centre2.getInhomX(),
                centre1.getInhomY() - centre2.getInhomY(), centre1.getInhomZ() - centre2.getInhomZ()});
        final var t = rotation2.multiplyAndReturnNew(difference);

        final var left = scene.createViewSamples(0).stream().map(Sample2D::getPoint).toList();
        final var right = scene.createViewSamples(1).stream().map(Sample2D::getPoint).toList();
        final var truth = pose(scene.getIntrinsics(),
                new MatrixRotation3D(rotation2.multiplyAndReturnNew(rotation1.transposeAndReturnNew())),
                new HomogeneousPoint2D(t.getElementAtIndex(0), t.getElementAtIndex(1), t.getElementAtIndex(2)));
        return new Data(scene.getIntrinsics(), left, right, truth);
    }

    /**
     * Gets a decomposed copy of a camera.
     *
     * @param camera camera.
     * @return the decomposed camera.
     * @throws CameraException if the camera cannot be decomposed.
     */
    private static PinholeCamera decompose(final PinholeCamera camera) throws CameraException {
        final var copy = camera.copy();
        copy.decompose(true, true);
        return copy;
    }

    /**
     * Creates a pose along with its fundamental matrix.
     *
     * @param intrinsic   intrinsic parameters of both cameras.
     * @param rotation    rotation.
     * @param translation translation.
     * @return the pose.
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws InvalidFundamentalMatrixException if the fundamental matrix is not valid.
     */
    private static RelativePoseRefinement.Result pose(
            final PinholeCameraIntrinsicParameters intrinsic, final Rotation3D rotation, final Point2D translation)
            throws AlgebraException, InvalidFundamentalMatrixException {
        final var inverse = Utils.inverse(intrinsic.getInternalMatrix());
        final var skew = Utils.skewMatrix(new double[]{translation.getHomX(), translation.getHomY(),
                translation.getHomW()});
        final var f = inverse.transposeAndReturnNew().multiplyAndReturnNew(skew)
                .multiplyAndReturnNew(rotation.asInhomogeneousMatrix()).multiplyAndReturnNew(inverse);
        return new RelativePoseRefinement.Result(rotation, translation, new FundamentalMatrix(f));
    }

    /**
     * Adds an error to a pose.
     *
     * @param intrinsic intrinsic parameters of both cameras.
     * @param truth     true pose.
     * @return the pose with an error.
     * @throws AlgebraException                  if matrices cannot be computed.
     * @throws InvalidRotationMatrixException    if the rotation is not valid.
     * @throws InvalidFundamentalMatrixException if the fundamental matrix is not valid.
     */
    private static RelativePoseRefinement.Result perturb(
            final PinholeCameraIntrinsicParameters intrinsic, final RelativePoseRefinement.Result truth)
            throws AlgebraException, InvalidRotationMatrixException, InvalidFundamentalMatrixException {
        final var increment = new Matrix(DIMENSIONS, DIMENSIONS);
        Quaternion.rotationVectorToMatrixRotation(
                new double[]{ROTATION_ERROR, -ROTATION_ERROR, ROTATION_ERROR}, increment);
        final var rotation = new MatrixRotation3D(
                increment.multiplyAndReturnNew(truth.rotation().asInhomogeneousMatrix()));

        final var t = truth.translation();
        final var norm = Utils.normF(new double[]{t.getHomX(), t.getHomY(), t.getHomW()});
        final var translation = new HomogeneousPoint2D(t.getHomX() / norm + TRANSLATION_ERROR,
                t.getHomY() / norm - TRANSLATION_ERROR, t.getHomW() / norm + TRANSLATION_ERROR);

        return pose(intrinsic, rotation, translation);
    }

    /**
     * Computes the mean Sampson distance of the samples that have not been displaced to an epipolar geometry.
     *
     * @param fundamentalMatrix fundamental matrix.
     * @param data              samples.
     * @return the mean distance in pixels.
     * @throws NotAvailableException if the matrix is not available.
     * @throws AlgebraException      if matrices cannot be computed.
     */
    private static double meanDistance(final FundamentalMatrix fundamentalMatrix, final Data data)
            throws NotAvailableException, AlgebraException {
        final var f = fundamentalMatrix.getInternalMatrix();
        final var transposed = f.transposeAndReturnNew();
        final var distances = new ArrayList<Double>();
        for (var i = 0; i < data.left().size(); i++) {
            final var x = new double[]{data.left().get(i).getInhomX(), data.left().get(i).getInhomY(), 1.0};
            final var y = new double[]{data.right().get(i).getInhomX(), data.right().get(i).getInhomY(), 1.0};
            final var line = f.multiplyAndReturnNew(Matrix.newFromArray(x)).toArray();
            final var otherLine = transposed.multiplyAndReturnNew(Matrix.newFromArray(y)).toArray();
            distances.add(Math.abs(Utils.dotProduct(y, line)) / Math.sqrt(line[0] * line[0] + line[1] * line[1]
                    + otherLine[0] * otherLine[0] + otherLine[1] * otherLine[1]));
        }
        return distances.stream().mapToDouble(Double::doubleValue).average().orElseThrow();
    }

    /**
     * Computes the angle of the rotation between two rotations.
     *
     * @param first  first rotation.
     * @param second second rotation.
     * @return the angle in radians.
     * @throws AlgebraException if matrices cannot be computed.
     */
    private static double rotationAngle(final Rotation3D first, final Rotation3D second) throws AlgebraException {
        final var difference = first.asInhomogeneousMatrix();
        difference.subtract(second.asInhomogeneousMatrix());
        // the Frobenius norm of the difference of two rotations is 2 sqrt(2) sin(angle / 2)
        return 2.0 * Math.asin(Math.min(1.0, Utils.normF(difference) / (2.0 * Math.sqrt(2.0))));
    }

    /**
     * Computes the angle between the lines of two translations, ignoring their sign.
     *
     * @param first  first translation.
     * @param second second translation.
     * @return the angle in radians.
     */
    private static double translationAngle(final Point2D first, final Point2D second) {
        final var a = new double[]{first.getHomX(), first.getHomY(), first.getHomW()};
        final var b = new double[]{second.getHomX(), second.getHomY(), second.getHomW()};
        final var cos = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (Utils.normF(a) * Utils.normF(b));
        return Math.acos(Math.min(1.0, cos));
    }

    /**
     * Matched samples of two views.
     *
     * @param intrinsic intrinsic parameters of both cameras.
     * @param left      samples of the left view.
     * @param right     samples of the right view.
     * @param truth     true pose.
     */
    private record Data(PinholeCameraIntrinsicParameters intrinsic, List<Point2D> left, List<Point2D> right,
                        RelativePoseRefinement.Result truth) {
    }
}
