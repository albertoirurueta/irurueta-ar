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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.DistanceUncertainty3D;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.Point3D;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.Arrays;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link ReconstructionDistanceEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class ReconstructionDistanceEstimatorTest {

    /**
     * Number of coordinates of a point.
     */
    private static final int COORDINATES = 3;

    /**
     * Size of the joint covariance of two points.
     */
    private static final int PAIR_SIZE = 6;

    /**
     * Size of the joint covariance of the path.
     */
    private static final int PATH_SIZE = 9;

    /**
     * Variance of each coordinate of the points.
     */
    private static final double VARIANCE = 1e-4;

    /**
     * Covariance between the same coordinate of different points in the joint covariances.
     */
    private static final double CROSS_COVARIANCE = 4e-5;

    /**
     * Horizontal coordinate of the second and third points.
     */
    private static final double X = 3.0;

    /**
     * Vertical coordinate of the second and third points.
     */
    private static final double Y = 4.0;

    /**
     * Depth of the third point.
     */
    private static final double Z = 12.0;

    /**
     * Distance between the first two points.
     */
    private static final double DISTANCE = 5.0;

    /**
     * Length of the path through the three points.
     */
    private static final double PATH_LENGTH = 17.0;

    /**
     * Baseline of the reconstructor giving the scale error.
     */
    private static final double BASELINE = 2.0;

    /**
     * Standard deviation of the baseline of the reconstructor giving the scale error.
     */
    private static final double BASELINE_STANDARD_DEVIATION = 0.02;

    /**
     * Relative scale error expected for that baseline and standard deviation.
     */
    private static final double RELATIVE_SCALE_ERROR = 0.01;

    /**
     * Relative tolerance of the effect of the scale error.
     */
    private static final double SCALE_TOLERANCE = 1e-9;

    /**
     * Tolerance of the rest of the comparisons.
     */
    private static final double ABSOLUTE_ERROR = 1e-12;

    /**
     * Id of a point.
     */
    private static final String ID = "point";

    /**
     * Number of views of the simulated scene.
     */
    private static final int SCENE_VIEWS = 5;

    /**
     * Number of points of the simulated scene.
     */
    private static final int SCENE_POINTS = 30;

    /**
     * Number of points of the path measured in the simulated scene.
     */
    private static final int SCENE_PATH_POINTS = 5;

    /**
     * Noise, in pixels, of the samples of the simulated scene.
     */
    private static final double NOISE = 0.5;

    /**
     * Number of times that the noise of the simulated scene is repeated.
     */
    private static final int REPETITIONS = 300;

    /**
     * Minimum ratio between the predicted standard deviation and the observed one.
     */
    private static final double MIN_DISPERSION_RATIO = 0.8;

    /**
     * Maximum ratio between the predicted standard deviation and the observed one.
     */
    private static final double MAX_DISPERSION_RATIO = 1.25;

    /**
     * Listener of the reconstructor giving the scale error.
     */
    @Mock
    private KnownBaselineSparseReconstructorListener listener;

    /**
     * First point.
     */
    private ReconstructedPoint3D point1;

    /**
     * Second point, at a distance of 5 from the first one.
     */
    private ReconstructedPoint3D point2;

    /**
     * Third point, at a distance of 12 from the second one.
     */
    private ReconstructedPoint3D point3;

    /**
     * Creates the points.
     *
     * @throws WrongSizeException never happens.
     */
    @BeforeEach
    void setUp() throws WrongSizeException {
        point1 = point(0.0, 0.0, 0.0);
        point2 = point(X, Y, 0.0);
        point3 = point(X, Y, Z);
    }

    /**
     * The default mode is automatic and the default scale error is 0.
     */
    @Test
    void constructor_whenCreated_hasDefaultValues() {
        final var estimator = new ReconstructionDistanceEstimator();

        assertEquals(ReconstructionDistanceCorrelationMode.AUTOMATIC, estimator.getCorrelationMode());
        assertEquals(0.0, estimator.getRelativeScaleError(), 0.0);
    }

    /**
     * The mode is set and the same instance returned.
     */
    @Test
    void setCorrelationMode_whenValidMode_setsIt() {
        final var estimator = new ReconstructionDistanceEstimator();

        assertSame(estimator, estimator.setCorrelationMode(ReconstructionDistanceCorrelationMode.CORRELATED));
        assertEquals(ReconstructionDistanceCorrelationMode.CORRELATED, estimator.getCorrelationMode());
    }

    /**
     * A null mode is rejected.
     */
    @Test
    void setCorrelationMode_whenNull_throwsIllegalArgumentException() {
        final var estimator = new ReconstructionDistanceEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setCorrelationMode(null));
    }

    /**
     * The scale error is set and the same instance returned.
     */
    @Test
    void setRelativeScaleError_whenValidError_setsIt() {
        final var estimator = new ReconstructionDistanceEstimator();

        assertSame(estimator, estimator.setRelativeScaleError(RELATIVE_SCALE_ERROR));
        assertEquals(RELATIVE_SCALE_ERROR, estimator.getRelativeScaleError(), 0.0);
    }

    /**
     * Negative and not finite scale errors are rejected.
     *
     * @param error invalid scale error.
     */
    @ParameterizedTest
    @ValueSource(doubles = {-RELATIVE_SCALE_ERROR, Double.NaN, Double.POSITIVE_INFINITY})
    void setRelativeScaleError_whenInvalid_throwsIllegalArgumentException(final double error) {
        final var estimator = new ReconstructionDistanceEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setRelativeScaleError(error));
    }

    /**
     * Without joint covariance, automatic and independent modes give the independent distance.
     *
     * @throws Exception if the distance cannot be computed.
     */
    @Test
    void estimateDistance_whenNoJointCovariance_returnsIndependentResult() throws Exception {
        final var expected = DistanceUncertainty3D.between(
                point1.getPoint(), point1.getCovariance(), point2.getPoint(), point2.getCovariance());

        final var automatic = new ReconstructionDistanceEstimator().estimateDistance(point1, point2);
        final var independent = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.INDEPENDENT)
                .estimateDistance(point1, point2);

        assertEquals(DISTANCE, automatic.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), automatic.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.INDEPENDENT, automatic.getCorrelationMode());
        assertEquals(automatic.getVariance(), independent.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.INDEPENDENT, independent.getCorrelationMode());
    }

    /**
     * With a joint covariance, automatic and correlated modes give the correlated distance.
     *
     * @throws Exception if the distance cannot be computed.
     */
    @Test
    void estimateDistance_whenJointCovariance_returnsCorrelatedResult() throws Exception {
        final var jointCovariance = jointCovariance(PAIR_SIZE);
        final var expected = DistanceUncertainty3D.alongPath(
                List.of(point1.getPoint(), point2.getPoint()), jointCovariance);

        final var automatic = new ReconstructionDistanceEstimator()
                .estimateDistance(point1, point2, jointCovariance);
        final var correlated = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.CORRELATED)
                .estimateDistance(point1, point2, jointCovariance);

        assertEquals(DISTANCE, automatic.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), automatic.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.CORRELATED, automatic.getCorrelationMode());
        assertEquals(automatic.getVariance(), correlated.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.CORRELATED, correlated.getCorrelationMode());
    }

    /**
     * Independent mode ignores a provided joint covariance.
     *
     * @throws Exception if the distance cannot be computed.
     */
    @Test
    void estimateDistance_whenIndependentWithJointCovariance_ignoresIt() throws Exception {
        final var estimator = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.INDEPENDENT);

        final var result = estimator.estimateDistance(point1, point2, jointCovariance(PAIR_SIZE));

        assertEquals(estimator.estimateDistance(point1, point2).getVariance(), result.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.INDEPENDENT, result.getCorrelationMode());
    }

    /**
     * The path in independent mode matches the geometry library.
     *
     * @throws Exception if the length cannot be computed.
     */
    @Test
    void estimatePathLength_whenNoJointCovariance_returnsIndependentResult() throws Exception {
        final var expected = DistanceUncertainty3D.alongPath(
                List.of(point1.getPoint(), point2.getPoint(), point3.getPoint()),
                List.of(point1.getCovariance(), point2.getCovariance(), point3.getCovariance()));

        final var result = new ReconstructionDistanceEstimator().estimatePathLength(path());

        assertEquals(PATH_LENGTH, result.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), result.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.INDEPENDENT, result.getCorrelationMode());
    }

    /**
     * The path with a joint covariance matches the geometry library, without needing covariances of the points.
     *
     * @throws Exception if the length cannot be computed.
     */
    @Test
    void estimatePathLength_whenCorrelatedAndPointsWithoutCovariance_returnsCorrelatedResult() throws Exception {
        final var jointCovariance = jointCovariance(PATH_SIZE);
        final var expected = DistanceUncertainty3D.alongPath(
                List.of(point1.getPoint(), point2.getPoint(), point3.getPoint()), jointCovariance);
        path().forEach(point -> point.setCovariance(null));

        final var result = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.CORRELATED)
                .estimatePathLength(path(), jointCovariance);

        assertEquals(PATH_LENGTH, result.getDistance(), ABSOLUTE_ERROR);
        assertEquals(expected.getVariance(), result.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.CORRELATED, result.getCorrelationMode());
    }

    /**
     * The scale error of a known baseline reconstructor adds {@code (e L)^2} to the variance of a distance.
     *
     * @param mode mode to treat the correlation.
     * @throws Exception if the distance cannot be computed.
     */
    @ParameterizedTest
    @EnumSource(value = ReconstructionDistanceCorrelationMode.class, names = {"INDEPENDENT", "CORRELATED"})
    void estimateDistance_whenScaleError_increasesVariance(final ReconstructionDistanceCorrelationMode mode)
            throws Exception {
        final var jointCovariance = jointCovariance(PAIR_SIZE);
        final var estimator = new ReconstructionDistanceEstimator().setCorrelationMode(mode);
        final var exact = estimator.estimateDistance(point1, point2, jointCovariance);

        final var result = estimator.setRelativeScaleError(knownBaselineScaleError())
                .estimateDistance(point1, point2, jointCovariance);

        final var expected = Math.pow(RELATIVE_SCALE_ERROR * exact.getDistance(), 2.0);
        assertEquals(expected, result.getVariance() - exact.getVariance(), SCALE_TOLERANCE * expected);
        assertEquals(exact.getDistance(), result.getDistance(), 0.0);
    }

    /**
     * The scale error is added once, for the whole length of a path.
     *
     * @param mode mode to treat the correlation.
     * @throws Exception if the length cannot be computed.
     */
    @ParameterizedTest
    @EnumSource(value = ReconstructionDistanceCorrelationMode.class, names = {"INDEPENDENT", "CORRELATED"})
    void estimatePathLength_whenScaleError_increasesVarianceOnce(final ReconstructionDistanceCorrelationMode mode)
            throws Exception {
        final var jointCovariance = jointCovariance(PATH_SIZE);
        final var estimator = new ReconstructionDistanceEstimator().setCorrelationMode(mode);
        final var exact = estimator.estimatePathLength(path(), jointCovariance);

        final var result = estimator.setRelativeScaleError(knownBaselineScaleError())
                .estimatePathLength(path(), jointCovariance);

        final var expected = Math.pow(RELATIVE_SCALE_ERROR * exact.getDistance(), 2.0);
        assertEquals(expected, result.getVariance() - exact.getVariance(), SCALE_TOLERANCE * expected);
    }

    /**
     * A closed path takes the repeated instance as a single error.
     *
     * @throws Exception if the length cannot be computed.
     */
    @Test
    void estimatePathLength_whenClosedPathWithSameInstance_sharesItsError() throws Exception {
        final var points = List.of(point1, point2, point3, point1);
        final var coordinates = points.stream().map(ReconstructedPoint3D::getPoint).toList();
        final var expected = DistanceUncertainty3D.alongPath(coordinates, closedPathCovariance());

        final var result = new ReconstructionDistanceEstimator().estimatePathLength(points);

        assertEquals(expected.getDistance(), result.getDistance(), 0.0);
        assertEquals(expected.getVariance(), result.getVariance(), ABSOLUTE_ERROR);
        final var independentAppearances = DistanceUncertainty3D.alongPath(
                coordinates, points.stream().map(ReconstructedPoint3D::getCovariance).toList());
        assertNotEquals(independentAppearances.getVariance(), result.getVariance(), ABSOLUTE_ERROR);
    }

    /**
     * Different instances with the same id are a single error.
     *
     * @throws Exception if the length cannot be computed.
     */
    @Test
    void estimatePathLength_whenRepeatedId_sharesItsError() throws Exception {
        final var repeated = point(0.0, 0.0, 0.0);
        repeated.setId(ID);
        point1.setId(ID);
        final var estimator = new ReconstructionDistanceEstimator();

        final var result = estimator.estimatePathLength(List.of(point1, point2, point3, repeated));

        final var expected = estimator.estimatePathLength(List.of(point1, point2, point3, point1));
        assertEquals(expected.getVariance(), result.getVariance(), 0.0);
    }

    /**
     * Coincident consecutive points have no gradient.
     *
     * @param mode mode to treat the correlation.
     * @throws WrongSizeException never happens.
     */
    @ParameterizedTest
    @EnumSource(value = ReconstructionDistanceCorrelationMode.class, names = {"INDEPENDENT", "CORRELATED"})
    void estimateDistance_whenCoincidentPoints_throwsCoincidentPointsException(
            final ReconstructionDistanceCorrelationMode mode) throws WrongSizeException {
        final var estimator = new ReconstructionDistanceEstimator().setCorrelationMode(mode);
        final var jointCovariance = jointCovariance(PAIR_SIZE);

        assertThrows(CoincidentPointsException.class,
                () -> estimator.estimateDistance(point1, point1, jointCovariance));
    }

    /**
     * Correlated mode needs a joint covariance.
     */
    @Test
    void estimateDistance_whenCorrelatedWithoutJointCovariance_throwsNotAvailableException() {
        final var estimator = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.CORRELATED);

        assertThrows(NotAvailableException.class, () -> estimator.estimateDistance(point1, point2));
        assertThrows(NotAvailableException.class, () -> estimator.estimatePathLength(path()));
    }

    /**
     * Independent mode, also when chosen automatically, needs the covariance of every point.
     *
     * @param mode mode to treat the correlation.
     */
    @ParameterizedTest
    @EnumSource(value = ReconstructionDistanceCorrelationMode.class, names = {"INDEPENDENT", "AUTOMATIC"})
    void estimatePathLength_whenPointWithoutCovariance_throwsNotAvailableException(
            final ReconstructionDistanceCorrelationMode mode) {
        point2.setCovariance(null);
        final var estimator = new ReconstructionDistanceEstimator().setCorrelationMode(mode);

        assertThrows(NotAvailableException.class, () -> estimator.estimatePathLength(path()));
    }

    /**
     * A null list and lists with fewer than 2 points are rejected.
     */
    @Test
    void estimatePathLength_whenFewerThanTwoPoints_throwsIllegalArgumentException() {
        final var estimator = new ReconstructionDistanceEstimator();
        final var single = List.of(point1);
        final var empty = List.<ReconstructedPoint3D>of();

        assertThrows(IllegalArgumentException.class, () -> estimator.estimatePathLength(null));
        assertThrows(IllegalArgumentException.class, () -> estimator.estimatePathLength(empty));
        assertThrows(IllegalArgumentException.class, () -> estimator.estimatePathLength(single));
    }

    /**
     * Null points and points without coordinates are rejected.
     */
    @Test
    void estimateDistance_whenNullPointOrCoordinates_throwsIllegalArgumentException() {
        final var estimator = new ReconstructionDistanceEstimator();
        final var withoutCoordinates = new ReconstructedPoint3D();
        final var withNull = Arrays.asList(point1, null);

        assertThrows(IllegalArgumentException.class, () -> estimator.estimatePathLength(withNull));
        assertThrows(IllegalArgumentException.class, () -> estimator.estimateDistance(null, point2));
        assertThrows(IllegalArgumentException.class, () -> estimator.estimateDistance(point1, withoutCoordinates));
    }

    /**
     * A joint covariance of a wrong size is rejected in every mode.
     *
     * @param mode mode to treat the correlation.
     * @throws WrongSizeException never happens.
     */
    @ParameterizedTest
    @EnumSource(ReconstructionDistanceCorrelationMode.class)
    void estimatePathLength_whenWrongJointCovarianceSize_throwsIllegalArgumentException(
            final ReconstructionDistanceCorrelationMode mode) throws WrongSizeException {
        final var estimator = new ReconstructionDistanceEstimator().setCorrelationMode(mode);
        final var small = jointCovariance(PAIR_SIZE);
        final var notSquare = new Matrix(PATH_SIZE, PAIR_SIZE);

        assertThrows(IllegalArgumentException.class, () -> estimator.estimatePathLength(path(), small));
        assertThrows(IllegalArgumentException.class, () -> estimator.estimatePathLength(path(), notSquare));
    }

    /**
     * Neither points nor the joint covariance are modified.
     *
     * @throws Exception if the length cannot be computed.
     */
    @Test
    void estimatePathLength_whenComputed_keepsInputsUnchanged() throws Exception {
        final var points = List.of(point1, point2, point1);
        final var covariance = new Matrix(point1.getCovariance());
        final var jointCovariance = jointCovariance(PATH_SIZE);
        final var originalJointCovariance = new Matrix(jointCovariance);
        final var coordinates = new InhomogeneousPoint3D(point1.getPoint());
        final var estimator = new ReconstructionDistanceEstimator().setRelativeScaleError(RELATIVE_SCALE_ERROR);

        estimator.estimatePathLength(points);
        estimator.estimatePathLength(points, jointCovariance);

        assertEquals(covariance, point1.getCovariance());
        assertEquals(originalJointCovariance, jointCovariance);
        assertEquals(coordinates, point1.getPoint());
    }

    /**
     * Checks that the standard deviations predicted in correlated mode for a distance and a path agree with their
     * dispersion over repeated noise of an adjusted scene.
     *
     * @throws Exception if an adjustment or an estimation fails.
     */
    @Test
    void estimate_whenAdjustedRepeatedly_predictsObservedDispersion() throws Exception {
        final var scene = BundleAdjustmentScene.builder().views(SCENE_VIEWS).points(SCENE_POINTS).build();
        final var estimator = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.CORRELATED);
        final var distances = new double[REPETITIONS];
        final var lengths = new double[REPETITIONS];
        var distanceDeviation = 0.0;
        var lengthDeviation = 0.0;
        for (var repetition = 0; repetition < REPETITIONS; repetition++) {
            final var result = adjust(scene, repetition);
            final var path = result.getPoints().subList(0, SCENE_PATH_POINTS);
            final var joint = result.getJointCovariance();

            final var distance = estimator.estimateDistance(path.get(0), path.get(1),
                    joint.getSubmatrix(0, 0, PAIR_SIZE - 1, PAIR_SIZE - 1));
            final var length = estimator.estimatePathLength(path, joint);

            distances[repetition] = distance.getDistance();
            lengths[repetition] = length.getDistance();
            distanceDeviation += distance.getStandardDeviation() / REPETITIONS;
            lengthDeviation += length.getStandardDeviation() / REPETITIONS;
        }

        assertDispersion(distances, distanceDeviation);
        assertDispersion(lengths, lengthDeviation);
    }

    /**
     * Checks that automatic mode is correlated with the joint covariance of an adjustment and independent without it.
     *
     * @throws Exception if the adjustment or an estimation fails.
     */
    @Test
    void estimatePathLength_whenAdjustedScene_choosesModeFromJointCovariance() throws Exception {
        final var scene = BundleAdjustmentScene.builder().views(SCENE_VIEWS).points(SCENE_POINTS).build();
        final var result = adjust(scene, 0);
        final var path = result.getPoints().subList(0, SCENE_PATH_POINTS);
        final var joint = result.getJointCovariance();
        final var automatic = new ReconstructionDistanceEstimator();
        final var correlated = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.CORRELATED);
        final var independent = new ReconstructionDistanceEstimator()
                .setCorrelationMode(ReconstructionDistanceCorrelationMode.INDEPENDENT);

        final var withJoint = automatic.estimatePathLength(path, joint);
        final var withoutJoint = automatic.estimatePathLength(path);

        assertEquals(ReconstructionDistanceCorrelationMode.CORRELATED, withJoint.getCorrelationMode());
        assertEquals(correlated.estimatePathLength(path, joint).getVariance(), withJoint.getVariance(), 0.0);
        assertEquals(ReconstructionDistanceCorrelationMode.INDEPENDENT, withoutJoint.getCorrelationMode());
        assertEquals(independent.estimatePathLength(path).getVariance(), withoutJoint.getVariance(), 0.0);
        assertNotEquals(withJoint.getVariance(), withoutJoint.getVariance());
    }

    /**
     * Adjusts a scene after adding noise to its samples, keeping covariances and requesting the joint covariance of the
     * points of the path.
     *
     * @param scene scene to be adjusted.
     * @param seed  seed of the noise.
     * @return the result of the adjustment.
     * @throws Exception if the adjustment fails.
     */
    private static BundleAdjusterResult adjust(final BundleAdjustmentScene scene, final int seed) throws Exception {
        final var input = scene.createInput();
        final var randomizer = new GaussianRandomizer(new Random(seed));
        input.samples().forEach(sample -> sample.setPoint(new InhomogeneousPoint2D(
                sample.getPoint().getInhomX() + NOISE * randomizer.nextDouble(),
                sample.getPoint().getInhomY() + NOISE * randomizer.nextDouble())));
        final var ids = input.points().stream().limit(SCENE_PATH_POINTS).map(ReconstructedPoint3D::getId).toList();
        final var configuration = BundleAdjusterConfiguration.make()
                .setCovariancesKept(true)
                .setJointCovariancePointIds(ids);

        return new InMemoryBundleAdjuster(configuration).adjust(input.toInput());
    }

    /**
     * Checks that a predicted standard deviation agrees with the dispersion of some values.
     *
     * @param values    observed values.
     * @param predicted predicted standard deviation.
     */
    private static void assertDispersion(final double[] values, final double predicted) {
        final var mean = Arrays.stream(values).average().orElseThrow();
        final var observed = Math.sqrt(Arrays.stream(values)
                .map(value -> (value - mean) * (value - mean)).sum() / (values.length - 1));
        final var ratio = predicted / observed;
        assertTrue(ratio >= MIN_DISPERSION_RATIO && ratio <= MAX_DISPERSION_RATIO, "ratio " + ratio);
    }

    /**
     * Gets the path through the three points.
     *
     * @return the path.
     */
    private List<ReconstructedPoint3D> path() {
        return List.of(point1, point2, point3);
    }

    /**
     * Gets the relative scale error of a known baseline reconstructor.
     *
     * @return relative scale error.
     */
    private double knownBaselineScaleError() {
        final var configuration = new KnownBaselineSparseReconstructorConfiguration()
                .setBaseline(BASELINE)
                .setBaselineStandardDeviation(BASELINE_STANDARD_DEVIATION);
        return new KnownBaselineSparseReconstructor(configuration, listener).getRelativeScaleError();
    }

    /**
     * Creates a point with an isotropic covariance.
     *
     * @param x x coordinate.
     * @param y y coordinate.
     * @param z z coordinate.
     * @return the point.
     * @throws WrongSizeException never happens.
     */
    private static ReconstructedPoint3D point(final double x, final double y, final double z)
            throws WrongSizeException {
        final var covariance = new Matrix(COORDINATES, COORDINATES);
        for (var i = 0; i < COORDINATES; i++) {
            covariance.setElementAt(i, i, VARIANCE);
        }
        final Point3D coordinates = new InhomogeneousPoint3D(x, y, z);
        final var result = new ReconstructedPoint3D();
        result.setPoint(coordinates);
        result.setCovariance(covariance);
        return result;
    }

    /**
     * Creates a positive definite joint covariance with correlated points.
     *
     * @param size number of rows and columns.
     * @return the joint covariance.
     * @throws WrongSizeException never happens.
     */
    private static Matrix jointCovariance(final int size) throws WrongSizeException {
        final var result = new Matrix(size, size);
        for (var row = 0; row < size; row++) {
            for (var column = row % COORDINATES; column < size; column += COORDINATES) {
                result.setElementAt(row, column, row == column ? VARIANCE : CROSS_COVARIANCE);
            }
        }
        return result;
    }

    /**
     * Creates the joint covariance of a closed path through three independent points.
     *
     * @return the joint covariance.
     * @throws WrongSizeException never happens.
     */
    private static Matrix closedPathCovariance() throws WrongSizeException {
        final var size = PATH_SIZE + COORDINATES;
        final var result = new Matrix(size, size);
        for (var i = 0; i < size; i++) {
            result.setElementAt(i, i, VARIANCE);
        }
        for (var i = 0; i < COORDINATES; i++) {
            result.setElementAt(i, PATH_SIZE + i, VARIANCE);
            result.setElementAt(PATH_SIZE + i, i, VARIANCE);
        }
        return result;
    }
}
