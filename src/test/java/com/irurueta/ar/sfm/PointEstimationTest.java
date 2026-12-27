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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PointEstimation}.
 */
class PointEstimationTest {

    /**
     * Number of views that see the point.
     */
    private static final int VIEWS = 6;

    /**
     * Index of the point used by the tests.
     */
    private static final int POINT = 0;

    /**
     * Position of the displaced sample.
     */
    private static final int DISPLACED = 2;

    /**
     * Seed of the robust triangulators.
     */
    private static final long SEED = 1L;

    /**
     * Threshold of the triangulation, in pixels.
     */
    private static final double THRESHOLD = 1.0;

    /**
     * Displacement of an outlier sample, in pixels.
     */
    private static final double DISPLACEMENT = 50.0;

    /**
     * Maximum error of a triangulated point.
     */
    private static final double MAXIMUM_ERROR = 1e-6;

    /**
     * Factor that reflects a point through the centre of a camera, placing it behind it.
     */
    private static final double BEHIND_FACTOR = 2.0;

    /**
     * Standard deviation of the noise of the noisy samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Threshold of the triangulation of noisy samples, in pixels.
     */
    private static final double NOISY_THRESHOLD = 3.0;

    /**
     * Number of samples that is too small to fit a point again.
     */
    private static final int TWO_SAMPLES = 2;

    /**
     * Maximum distance between two computations of the same point.
     */
    private static final double SAME_POINT_ERROR = 1e-9;

    /**
     * Number of points of the scenes used to check covariances.
     */
    private static final int COVARIANCE_POINTS = 20;

    /**
     * Number of repetitions of the noise used to observe the spread of points.
     */
    private static final int REPETITIONS = 300;

    /**
     * Minimum ratio between the predicted and observed standard deviations.
     */
    private static final double MINIMUM_RATIO = 0.8;

    /**
     * Maximum ratio between the predicted and observed standard deviations.
     */
    private static final double MAXIMUM_RATIO = 1.25;

    /**
     * Number of views of the point compared with all of them.
     */
    private static final int FIRST_VIEWS = 3;

    /**
     * Number of inhomogeneous coordinates of a point.
     */
    private static final int COORDINATES = 3;

    /**
     * Number of coordinates of a sample.
     */
    private static final int SAMPLE_COORDINATES = 2;

    /**
     * Number of iterations used to move a point to the position that minimizes its reprojection errors.
     */
    private static final int ADJUSTMENT_ITERATIONS = 10;

    /**
     * Displacement used to differentiate projections respect to a point.
     */
    private static final double POINT_STEP = 1e-6;

    /**
     * Maximum difference between two computations of the same covariance or variance.
     */
    private static final double SAME_VALUE_ERROR = 1e-12;

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().views(VIEWS).build();

    /**
     * Same scene as {@link #SCENE} with noisy samples.
     */
    private static final SequenceScene NOISY_SCENE = SequenceScene.builder().views(VIEWS).noise(NOISE).build();

    /**
     * Every robust method triangulates the point.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void triangulate_whenRobustMethod_returnsPoint(final RobustEstimatorMethod method) {
        final var result = estimation(method).triangulate(samples(), SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * Without robust method, the non-robust triangulator is used, with homogeneous or inhomogeneous coordinates.
     *
     * @param homogeneous whether homogeneous coordinates are used.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void triangulate_whenNullMethod_returnsPoint(final boolean homogeneous) {
        final var configuration = configuration(null).setHomogeneousPointTriangulatorUsed(homogeneous);

        final var result = new PointEstimation(configuration).triangulate(samples(), SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * The non-robust triangulator uses all samples, not only those of the first 2 views, so that displacing the last
     * one moves the point.
     *
     * @param homogeneous whether homogeneous coordinates are used.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void triangulate_whenNullMethodAndLastSampleDisplaced_movesPoint(final boolean homogeneous) {
        final var configuration = configuration(null).setHomogeneousPointTriangulatorUsed(homogeneous);
        final var samples = samples();
        displace(samples.getLast());

        final var result = new PointEstimation(configuration).triangulate(samples, SCENE.getTrueCameras());

        assertNotNull(result);
        assertTrue(result.distanceTo(truePoint()) > MAXIMUM_ERROR);
    }

    /**
     * A robust method ignores a displaced sample, which the non-robust triangulator cannot do.
     */
    @Test
    void triangulate_whenDisplacedSample_robustMethodIgnoresIt() {
        final var samples = samples();
        displace(samples.get(DISPLACED));

        final var result = estimation(RobustEstimatorMethod.RANSAC).triangulate(samples, SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * Without robust method, a sample already marked as outlier is left out of the triangulation.
     */
    @Test
    void triangulate_whenNullMethodAndSampleMarkedAsOutlier_ignoresIt() {
        final var samples = samples();
        displace(samples.get(DISPLACED));
        samples.get(DISPLACED).setInlier(false);

        final var result = estimation(null).triangulate(samples, SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * Without robust method, all samples are used when fewer than 2 of them are marked as inliers.
     */
    @Test
    void triangulate_whenNullMethodAndOneInlierSample_usesAllSamples() {
        final var samples = samples();
        samples.stream().skip(1).forEach(sample -> sample.setInlier(false));

        final var result = estimation(null).triangulate(samples, SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * A point triangulated by a robust method from noisy samples is fitted to all of them, so that over all points the
     * distance to the true points is lower than that of the robust method alone. The reprojection error is not compared,
     * because the point is fitted with a linear triangulator, which does not minimize it.
     *
     * @throws LockedException          if the triangulator is locked.
     * @throws NotReadyException        if the triangulator is not ready.
     * @throws RobustEstimatorException if robust estimation fails.
     */
    @Test
    void triangulate_whenNoisySamples_returnsLowerErrorThanRobustPointAlone()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimation = new PointEstimation(noisyConfiguration());
        final var cameras = NOISY_SCENE.getTrueCameras();
        var distance = 0.0;
        var robustDistance = 0.0;
        for (var point = 0; point < NOISY_SCENE.getNumberOfPoints(); point++) {
            final var samples = samples(NOISY_SCENE, point);
            final var truth = NOISY_SCENE.getTruePoints().get(point);

            final var result = estimation.triangulate(samples, cameras);
            final var robust = triangulateRobust(samples, cameras);

            assertNotNull(result);
            distance += result.distanceTo(truth);
            robustDistance += robust.distanceTo(truth);
        }

        assertTrue(distance < robustDistance);
    }

    /**
     * A displaced sample is left out when the point is fitted again, so that the result is the one of the non-robust
     * triangulator for the other samples.
     */
    @Test
    void triangulate_whenNoisySamplesAndDisplacedSample_fitsPointToOtherSamples() {
        final var samples = samples(NOISY_SCENE, POINT);
        displace(samples.get(DISPLACED));
        final var cameras = NOISY_SCENE.getTrueCameras();
        final var otherSamples = new ArrayList<>(samples);
        otherSamples.remove(DISPLACED);
        final var otherCameras = new ArrayList<>(cameras);
        otherCameras.remove(DISPLACED);
        final var expected = new PointEstimation(noisyConfiguration().setRobustPointTriangulatorMethod(null))
                .triangulate(otherSamples, otherCameras);

        final var result = new PointEstimation(noisyConfiguration()).triangulate(samples, cameras);

        assertNotNull(expected);
        assertNotNull(result);
        assertEquals(0.0, result.distanceTo(expected), SAME_POINT_ERROR);
    }

    /**
     * With 2 samples, the point of the robust method is kept. The non-robust triangulator uses inhomogeneous
     * coordinates, so that fitting the point again with it would give a different point.
     *
     * @throws LockedException          if the triangulator is locked.
     * @throws NotReadyException        if the triangulator is not ready.
     * @throws RobustEstimatorException if robust estimation fails.
     */
    @Test
    void triangulate_whenTwoSamples_keepsRobustPoint()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var samples = samples(NOISY_SCENE, POINT).subList(0, TWO_SAMPLES);
        final var cameras = NOISY_SCENE.getTrueCameras().subList(0, TWO_SAMPLES);
        final var configuration = noisyConfiguration().setHomogeneousPointTriangulatorUsed(false);

        final var result = new PointEstimation(configuration).triangulate(samples, cameras);

        assertNotNull(result);
        assertEquals(0.0, result.distanceTo(triangulateRobust(samples, cameras)), SAME_POINT_ERROR);
    }

    /**
     * A point is not triangulated from a single sample.
     */
    @Test
    void triangulate_whenOneSample_returnsNull() {
        assertNull(estimation(RobustEstimatorMethod.RANSAC).triangulate(samples().subList(0, 1),
                SCENE.getTrueCameras().subList(0, 1)));
    }

    /**
     * A point is not triangulated when the number of cameras and samples differ.
     */
    @Test
    void triangulate_whenCamerasMissing_returnsNull() {
        assertNull(estimation(RobustEstimatorMethod.RANSAC).triangulate(samples(),
                SCENE.getTrueCameras().subList(0, 1)));
    }

    /**
     * A point is not triangulated from samples that are not finite.
     */
    @Test
    void triangulate_whenSamplesNotFinite_returnsNull() {
        final var samples = samples();
        samples.forEach(sample -> sample.setPoint(new InhomogeneousPoint2D(Double.NaN, Double.NaN)));

        assertNull(estimation(null).triangulate(samples, SCENE.getTrueCameras()));
    }

    /**
     * All samples of an exact point are inliers, and so is the point.
     */
    @Test
    void classify_whenExactSamples_returnsTrue() {
        final var samples = samples();
        samples.forEach(sample -> sample.setInlier(false));

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(truePoint(), samples,
                SCENE.getTrueCameras());

        assertTrue(result);
        assertTrue(samples.stream().allMatch(Sample2D::isInlier));
    }

    /**
     * A displaced sample is marked as outlier, and the point remains an inlier.
     */
    @Test
    void classify_whenDisplacedSample_marksItAsOutlier() {
        final var samples = samples();
        displace(samples.get(DISPLACED));

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(truePoint(), samples,
                SCENE.getTrueCameras());

        assertTrue(result);
        for (var i = 0; i < samples.size(); i++) {
            assertEquals(i != DISPLACED, samples.get(i).isInlier());
        }
    }

    /**
     * A point with fewer than 2 inlier samples is an outlier.
     */
    @Test
    void classify_whenOneInlierSample_returnsFalse() {
        final var samples = samples();
        samples.subList(1, samples.size()).forEach(PointEstimationTest::displace);

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(truePoint(), samples,
                SCENE.getTrueCameras());

        assertFalse(result);
        assertTrue(samples.getFirst().isInlier());
    }

    /**
     * A point behind a camera that has a sample of it is an outlier, even if the other samples are inliers.
     *
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the camera parameters are not available.
     */
    @Test
    void classify_whenPointBehindCamera_returnsFalse() throws CameraException, NotAvailableException {
        final var cameras = new ArrayList<>(SCENE.getTrueCameras());
        final var point = truePoint();
        final var original = cameras.get(DISPLACED);
        original.decompose();
        // move the camera beyond the point, keeping its orientation, so that it looks away from the point
        final var centre = original.getCameraCenter();
        final var moved = new InhomogeneousPoint3D(
                point.getInhomX() + BEHIND_FACTOR * (point.getInhomX() - centre.getInhomX()),
                point.getInhomY() + BEHIND_FACTOR * (point.getInhomY() - centre.getInhomY()),
                point.getInhomZ() + BEHIND_FACTOR * (point.getInhomZ() - centre.getInhomZ()));
        final var camera = new PinholeCamera(SCENE.getIntrinsics(), original.getCameraRotation(), moved);
        cameras.set(DISPLACED, camera);
        final var samples = samples();

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(point, samples, cameras);

        assertFalse(result);
        assertFalse(camera.isPointInFrontOfCamera(point));
        assertTrue(samples.getFirst().isInlier());
    }

    /**
     * The predicted standard deviation of each coordinate of each point, averaged over all repetitions, matches the
     * standard deviation observed over them, whether samples have covariances or the pooled variance is used.
     *
     * @param views             number of cameras.
     * @param sampleCovariances whether samples have covariances.
     * @param homogeneous       whether the triangulator uses homogeneous coordinates.
     * @throws AlgebraException if a matrix operation fails.
     */
    @ParameterizedTest
    @CsvSource({"3, false, true", "3, true, true", "2, false, true", "2, true, true", "3, false, false",
            "3, true, false", "2, false, false", "2, true, false"})
    void triangulate_whenNoisySamples_returnsCovarianceMatchingSpread(
            final int views, final boolean sampleCovariances, final boolean homogeneous) throws AlgebraException {
        assertCovarianceMatchesSpread(views, sampleCovariances, homogeneous, PointEstimation.Origin.TRIANGULATED);
    }

    /**
     * The predicted standard deviation of each coordinate of points that minimize their reprojection errors matches the
     * standard deviation observed over all repetitions.
     *
     * @param views             number of cameras.
     * @param sampleCovariances whether samples have covariances.
     * @throws AlgebraException if a matrix operation fails.
     */
    @ParameterizedTest
    @CsvSource({"3, false", "3, true", "2, false", "2, true"})
    void covariance_whenAdjustedPoints_matchesSpread(final int views, final boolean sampleCovariances)
            throws AlgebraException {
        assertCovarianceMatchesSpread(views, sampleCovariances, true, PointEstimation.Origin.ADJUSTED);
    }

    /**
     * Repeats the noise of the samples of the points of a scene, and checks that the predicted standard deviations of
     * their coordinates match the observed ones.
     *
     * @param views             number of cameras.
     * @param sampleCovariances whether samples have covariances.
     * @param homogeneous       whether the triangulator uses homogeneous coordinates.
     * @param origin            whether points are those of the triangulator, or are moved to the position that
     *                          minimizes their reprojection errors.
     * @throws AlgebraException if a matrix operation fails.
     */
    private static void assertCovarianceMatchesSpread(
            final int views, final boolean sampleCovariances, final boolean homogeneous,
            final PointEstimation.Origin origin) throws AlgebraException {
        final var scene = SequenceScene.builder().views(views).points(COVARIANCE_POINTS).build();
        final var cameras = scene.getTrueCameras();
        final var truePoints = scene.getTruePoints();
        final var estimation = new PointEstimation(
                noisyConfiguration().setHomogeneousPointTriangulatorUsed(homogeneous));
        final var covariance = sampleCovariances ? sampleCovariance() : null;
        final var sum = new double[COVARIANCE_POINTS][COORDINATES];
        final var sumOfSquares = new double[COVARIANCE_POINTS][COORDINATES];
        final var sumOfPredicted = new double[COVARIANCE_POINTS][COORDINATES];

        for (var seed = 0; seed < REPETITIONS; seed++) {
            // the first values of generators with consecutive seeds are correlated, so they are not used directly
            final var randomizer = new GaussianRandomizer(new Random(new Random(seed).nextLong()));
            final var samples = new ArrayList<List<Sample2D>>();
            final var points = new ArrayList<Point3D>();
            final var pooled = new PointEstimation.PooledVariance();
            for (var i = 0; i < COVARIANCE_POINTS; i++) {
                final var pointSamples = noisySamples(cameras, truePoints.get(i), randomizer);
                pointSamples.forEach(sample -> sample.setCovariance(covariance));
                final var triangulated = estimation.triangulate(pointSamples, cameras);
                assertNotNull(triangulated);
                final var point = origin == PointEstimation.Origin.ADJUSTED
                        ? adjust(triangulated, pointSamples, cameras) : triangulated;
                estimation.addResiduals(point, pointSamples, cameras, origin, pooled);
                samples.add(pointSamples);
                points.add(point);
            }

            for (var i = 0; i < COVARIANCE_POINTS; i++) {
                final var result = estimation.covariance(points.get(i), samples.get(i), cameras, origin, pooled);
                assertNotNull(result);
                final var errors = difference(points.get(i), truePoints.get(i));
                for (var j = 0; j < COORDINATES; j++) {
                    sum[i][j] += errors[j];
                    sumOfSquares[i][j] += errors[j] * errors[j];
                    sumOfPredicted[i][j] += Math.sqrt(result.getElementAt(j, j));
                }
            }
        }

        var minimum = Double.MAX_VALUE;
        var maximum = 0.0;
        for (var i = 0; i < COVARIANCE_POINTS; i++) {
            for (var j = 0; j < COORDINATES; j++) {
                final var observed = Math.sqrt(
                        (sumOfSquares[i][j] - sum[i][j] * sum[i][j] / REPETITIONS) / (REPETITIONS - 1));
                final var ratio = sumOfPredicted[i][j] / REPETITIONS / observed;
                minimum = Math.min(minimum, ratio);
                maximum = Math.max(maximum, ratio);
            }
        }
        final var message = "ratios from " + minimum + " to " + maximum;
        assertTrue(minimum >= MINIMUM_RATIO && maximum <= MAXIMUM_RATIO, message);
    }

    /**
     * A point with a single inlier sample, or seen by cameras with the same centre, has no covariance, with and
     * without covariances of the samples.
     *
     * @param origin how the point was obtained.
     * @throws AlgebraException      if a matrix operation fails.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the camera parameters are not available.
     */
    @ParameterizedTest
    @EnumSource(PointEstimation.Origin.class)
    void triangulate_whenCovarianceCannotBeComputed_returnsPointWithoutCovariance(
            final PointEstimation.Origin origin)
            throws AlgebraException, CameraException, NotAvailableException {
        final var estimation = estimation(null);
        final var pooled = pooledVariance(estimation);
        final var identity = Matrix.identity(SAMPLE_COORDINATES, SAMPLE_COORDINATES);

        final var oneInlier = samples();
        oneInlier.stream().skip(1).forEach(sample -> sample.setInlier(false));
        final var point = estimation.triangulate(oneInlier, SCENE.getTrueCameras());
        assertPoint(point);
        assertNull(estimation.covariance(point, oneInlier, SCENE.getTrueCameras(), origin, pooled));
        oneInlier.forEach(sample -> sample.setCovariance(identity));
        assertNull(estimation.covariance(point, oneInlier, SCENE.getTrueCameras(), origin, pooled));

        final var first = SCENE.getTrueCameras().getFirst();
        first.decompose();
        final var second = SCENE.getTrueCameras().get(1);
        second.decompose();
        final var cameras = List.of(first,
                new PinholeCamera(SCENE.getIntrinsics(), second.getCameraRotation(), first.getCameraCenter()));
        final var samples = noisySamples(cameras, truePoint(), new GaussianRandomizer(new Random(SEED)));
        assertNull(estimation.covariance(truePoint(), samples, cameras, origin, pooled));
        samples.forEach(sample -> sample.setCovariance(identity));
        assertNull(estimation.covariance(truePoint(), samples, cameras, origin, pooled));
        final var triangulated = estimation.triangulate(samples, cameras);
        assertNotNull(triangulated);
        assertNull(estimation.covariance(triangulated, samples, cameras, origin, pooled));
    }

    /**
     * Samples marked as outliers are not used for the covariance nor for the pooled variance.
     *
     * @param origin how the point was obtained.
     */
    @ParameterizedTest
    @EnumSource(PointEstimation.Origin.class)
    void covariance_whenOutlierSample_ignoresIt(final PointEstimation.Origin origin) {
        final var estimation = estimation(null);
        final var cameras = NOISY_SCENE.getTrueCameras();
        final var point = NOISY_SCENE.getTruePoints().get(POINT);
        final var samples = samples(NOISY_SCENE, POINT);
        displace(samples.get(DISPLACED));
        samples.get(DISPLACED).setInlier(false);
        final var otherSamples = new ArrayList<>(samples);
        otherSamples.remove(DISPLACED);
        final var otherCameras = new ArrayList<>(cameras);
        otherCameras.remove(DISPLACED);
        final var pooled = new PointEstimation.PooledVariance();
        final var otherPooled = new PointEstimation.PooledVariance();

        estimation.addResiduals(point, samples, cameras, origin, pooled);
        estimation.addResiduals(point, otherSamples, otherCameras, origin, otherPooled);
        final var result = estimation.covariance(point, samples, cameras, origin, pooled);

        assertEquals(otherPooled.getVariance(), pooled.getVariance(), SAME_VALUE_ERROR);
        assertNotNull(result);
        assertTrue(result.equals(estimation.covariance(point, otherSamples, otherCameras, origin, otherPooled),
                SAME_VALUE_ERROR));
    }

    /**
     * The pooled variance is used when an inlier sample has no covariance.
     *
     * @throws WrongSizeException never.
     *
     * @param origin how the point was obtained.
     */
    @ParameterizedTest
    @EnumSource(PointEstimation.Origin.class)
    void covariance_whenSampleWithoutCovariance_usesPooledVariance(
            final PointEstimation.Origin origin) throws WrongSizeException {
        final var estimation = estimation(null);
        final var cameras = NOISY_SCENE.getTrueCameras();
        final var point = NOISY_SCENE.getTruePoints().get(POINT);
        final var pooled = pooledVariance(estimation);
        final var samples = samples(NOISY_SCENE, POINT);
        final var expected = estimation.covariance(point, samples, cameras, origin, pooled);
        final var covariance = sampleCovariance();
        samples.forEach(sample -> sample.setCovariance(covariance));
        final var fromSamples = estimation.covariance(point, samples, cameras, origin, pooled);
        samples.get(DISPLACED).setCovariance(null);

        final var result = estimation.covariance(point, samples, cameras, origin, pooled);

        assertNotNull(expected);
        assertNotNull(fromSamples);
        assertNotNull(result);
        assertTrue(result.equals(expected, SAME_VALUE_ERROR));
        assertFalse(fromSamples.equals(expected, SAME_VALUE_ERROR));
    }

    /**
     * Without pooled residuals there is no variance, so only samples with covariances give a covariance.
     *
     * @throws WrongSizeException never.
     *
     * @param origin how the point was obtained.
     */
    @ParameterizedTest
    @EnumSource(PointEstimation.Origin.class)
    void covariance_whenNoPooledResiduals_requiresSampleCovariances(
            final PointEstimation.Origin origin) throws WrongSizeException {
        final var estimation = estimation(null);
        final var pooled = new PointEstimation.PooledVariance();
        final var samples = samples();

        assertTrue(Double.isNaN(pooled.getVariance()));
        assertNull(estimation.covariance(truePoint(), samples, SCENE.getTrueCameras(), origin, pooled));

        final var covariance = sampleCovariance();
        samples.forEach(sample -> sample.setCovariance(covariance));

        assertNotNull(estimation.covariance(truePoint(), samples, SCENE.getTrueCameras(), origin, pooled));
    }

    /**
     * An adjusted point with n inlier samples adds 2n - 3 degrees of freedom to the pooled variance.
     */
    @Test
    void addResiduals_whenAdjustedPointWithTwoInliers_addsOneDegreeOfFreedom() {
        final var cameras = NOISY_SCENE.getTrueCameras().subList(0, TWO_SAMPLES);
        final var samples = samples(NOISY_SCENE, POINT).subList(0, TWO_SAMPLES);
        final var point = NOISY_SCENE.getTruePoints().get(POINT);
        final var pooled = new PointEstimation.PooledVariance();

        estimation(null).addResiduals(point, samples, cameras, PointEstimation.Origin.ADJUSTED, pooled);

        assertEquals(squaredError(point, samples, cameras), pooled.getVariance(), SAME_VALUE_ERROR);
    }

    /**
     * A point that has a single inlier sample, or residuals that are not finite, adds nothing to the pooled variance.
     *
     * @param origin how the point was obtained.
     */
    @ParameterizedTest
    @EnumSource(PointEstimation.Origin.class)
    void addResiduals_whenResidualsCannotBeUsed_addsNothing(final PointEstimation.Origin origin) {
        final var estimation = estimation(null);
        final var pooled = new PointEstimation.PooledVariance();
        final var oneInlier = samples();
        oneInlier.stream().skip(1).forEach(sample -> sample.setInlier(false));
        final var notFinite = samples();
        notFinite.getFirst().setPoint(new InhomogeneousPoint2D(Double.NaN, Double.NaN));

        estimation.addResiduals(truePoint(), oneInlier, SCENE.getTrueCameras(), origin, pooled);
        estimation.addResiduals(truePoint(), notFinite, SCENE.getTrueCameras(), origin, pooled);

        assertTrue(Double.isNaN(pooled.getVariance()));
    }

    /**
     * All inlier samples contribute to the covariance, so that 6 views give lower variances than the first 3 of them.
     *
     * @param origin how the point was obtained.
     * @throws WrongSizeException never.
     */
    @ParameterizedTest
    @EnumSource(PointEstimation.Origin.class)
    void covariance_whenMoreThanThreeSamples_usesAllOfThem(final PointEstimation.Origin origin)
            throws WrongSizeException {
        final var estimation = estimation(null);
        final var cameras = SCENE.getTrueCameras();
        final var pooled = new PointEstimation.PooledVariance();
        final var covariance = sampleCovariance();
        final var samples = samples();
        samples.forEach(sample -> sample.setCovariance(covariance));

        final var all = estimation.covariance(truePoint(), samples, cameras, origin, pooled);
        final var first = estimation.covariance(truePoint(), samples.subList(0, FIRST_VIEWS),
                cameras.subList(0, FIRST_VIEWS), origin, pooled);

        assertNotNull(all);
        assertNotNull(first);
        for (var i = 0; i < COORDINATES; i++) {
            assertTrue(all.getElementAt(i, i) < first.getElementAt(i, i));
        }
    }

    /**
     * A robust point with 2 samples is the homogeneous solution of both, so that it has the same covariance whether
     * the non-robust triangulator of the configuration uses homogeneous or inhomogeneous coordinates.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void covariance_whenRobustPointWithTwoSamples_propagatesThroughHomogeneousSolution() throws WrongSizeException {
        final var cameras = NOISY_SCENE.getTrueCameras().subList(0, TWO_SAMPLES);
        final var samples = samples(NOISY_SCENE, POINT).subList(0, TWO_SAMPLES);
        final var covariance = sampleCovariance();
        samples.forEach(sample -> sample.setCovariance(covariance));
        final var pooled = new PointEstimation.PooledVariance();
        final var homogeneous = new PointEstimation(noisyConfiguration());
        final var inhomogeneous = new PointEstimation(noisyConfiguration().setHomogeneousPointTriangulatorUsed(false));
        final var point = inhomogeneous.triangulate(samples, cameras);
        assertNotNull(point);
        final var expected = homogeneous.covariance(
                point, samples, cameras, PointEstimation.Origin.TRIANGULATED, pooled);

        final var result = inhomogeneous.covariance(
                point, samples, cameras, PointEstimation.Origin.TRIANGULATED, pooled);

        assertNotNull(expected);
        assertNotNull(result);
        assertTrue(result.equals(expected, SAME_VALUE_ERROR));
    }

    /**
     * The covariance is exactly symmetric.
     *
     * @param origin how the point was obtained.
     */
    @ParameterizedTest
    @EnumSource(PointEstimation.Origin.class)
    void covariance_whenComputed_isSymmetric(final PointEstimation.Origin origin) {
        final var estimation = estimation(null);

        final var result = estimation.covariance(NOISY_SCENE.getTruePoints().get(POINT),
                samples(NOISY_SCENE, POINT), NOISY_SCENE.getTrueCameras(), origin, pooledVariance(estimation));

        assertNotNull(result);
        for (var row = 0; row < COORDINATES; row++) {
            for (var column = 0; column < row; column++) {
                assertEquals(result.getElementAt(row, column), result.getElementAt(column, row));
            }
        }
    }

    /**
     * Creates a configuration.
     *
     * @param method robust method for points.
     * @return the configuration.
     */
    private static SparseReconstructorConfiguration configuration(final RobustEstimatorMethod method) {
        return new SparseReconstructorConfiguration()
                .setRobustPointTriangulatorMethod(method)
                .setPointTriangulatorThreshold(THRESHOLD)
                .setSeed(SEED);
    }

    /**
     * Creates a configuration for noisy samples.
     *
     * @return the configuration.
     */
    private static SparseReconstructorConfiguration noisyConfiguration() {
        return configuration(RobustEstimatorMethod.RANSAC).setPointTriangulatorThreshold(NOISY_THRESHOLD);
    }

    /**
     * Triangulates a point with the robust method alone, with the settings of the noisy configuration.
     *
     * @param samples samples of the point.
     * @param cameras camera of each sample.
     * @return the point.
     * @throws LockedException          if the triangulator is locked.
     * @throws NotReadyException        if the triangulator is not ready.
     * @throws RobustEstimatorException if robust estimation fails.
     */
    private static Point3D triangulateRobust(final List<Sample2D> samples, final List<PinholeCamera> cameras)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var configuration = noisyConfiguration();
        final var triangulator = new RANSACRobustSinglePoint3DTriangulator();
        triangulator.setPointsAndCameras(samples.stream().map(Sample2D::getPoint).toList(), cameras);
        triangulator.setConfidence(configuration.getPointTriangulatorConfidence());
        triangulator.setMaxIterations(configuration.getPointTriangulatorMaxIterations());
        triangulator.setSeed(configuration.getSeed());
        triangulator.setThreshold(configuration.getPointTriangulatorThreshold());
        return triangulator.triangulate();
    }

    /**
     * Computes the sum of squared reprojection errors of a point.
     *
     * @param point   point.
     * @param samples samples of the point.
     * @param cameras camera of each sample.
     * @return the sum of squared distances, in pixels.
     */
    private static double squaredError(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        var result = 0.0;
        for (var i = 0; i < samples.size(); i++) {
            final var distance = cameras.get(i).project(point).distanceTo(samples.get(i).getPoint());
            result += distance * distance;
        }
        return result;
    }

    /**
     * Creates the instance being tested.
     *
     * @param method robust method for points.
     * @return the instance.
     */
    private static PointEstimation estimation(final RobustEstimatorMethod method) {
        return new PointEstimation(configuration(method));
    }

    /**
     * Gets the exact point used by the tests.
     *
     * @return the point.
     */
    private static Point3D truePoint() {
        return SCENE.getTruePoints().get(POINT);
    }

    /**
     * Creates the exact samples of the point, one per view.
     *
     * @return the samples.
     */
    private static List<Sample2D> samples() {
        return samples(SCENE, POINT);
    }

    /**
     * Creates the samples of a point of a scene, one per view.
     *
     * @param scene scene where all views see all points.
     * @param point point index.
     * @return the samples.
     */
    private static List<Sample2D> samples(final SequenceScene scene, final int point) {
        final var result = new ArrayList<Sample2D>();
        for (var view = 0; view < VIEWS; view++) {
            result.add(scene.createViewSamples(view).get(scene.getPointIndices(view).indexOf(point)));
        }
        return result;
    }

    /**
     * Creates noisy samples of a point, one per camera.
     *
     * @param cameras    cameras.
     * @param point      exact point.
     * @param randomizer sequence of the noise.
     * @return the samples.
     */
    private static List<Sample2D> noisySamples(
            final List<PinholeCamera> cameras, final Point3D point, final GaussianRandomizer randomizer) {
        return cameras.stream().map(camera -> {
            final var projection = camera.project(point);
            final var sample = new Sample2D();
            sample.setPoint(new InhomogeneousPoint2D(projection.getInhomX() + NOISE * randomizer.nextDouble(),
                    projection.getInhomY() + NOISE * randomizer.nextDouble()));
            return sample;
        }).toList();
    }

    /**
     * Creates the covariance of samples whose noise has the standard deviation of the noisy samples.
     *
     * @return a 2 x 2 covariance.
     * @throws WrongSizeException never.
     */
    private static Matrix sampleCovariance() throws WrongSizeException {
        final var result = Matrix.identity(SAMPLE_COORDINATES, SAMPLE_COORDINATES);
        result.multiplyByScalar(NOISE * NOISE);
        return result;
    }

    /**
     * Creates the pooled residuals of the point of the noisy scene.
     *
     * @param estimation instance being tested.
     * @return the pooled residuals, which have a positive variance.
     */
    private static PointEstimation.PooledVariance pooledVariance(final PointEstimation estimation) {
        final var result = new PointEstimation.PooledVariance();
        estimation.addResiduals(NOISY_SCENE.getTruePoints().get(POINT), samples(NOISY_SCENE, POINT),
                NOISY_SCENE.getTrueCameras(), PointEstimation.Origin.ADJUSTED, result);
        return result;
    }

    /**
     * Computes the difference between the inhomogeneous coordinates of two points.
     *
     * @param point     a point.
     * @param reference point subtracted from it.
     * @return the difference of each coordinate.
     */
    private static double[] difference(final Point3D point, final Point3D reference) {
        return new double[]{point.getInhomX() - reference.getInhomX(), point.getInhomY() - reference.getInhomY(),
                point.getInhomZ() - reference.getInhomZ()};
    }

    /**
     * Moves a point to the position that minimizes its reprojection errors, with Gauss-Newton iterations.
     *
     * @param point   initial point.
     * @param samples samples of the point.
     * @param cameras camera of each sample.
     * @return the moved point.
     * @throws AlgebraException if a matrix operation fails.
     */
    private static Point3D adjust(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras)
            throws AlgebraException {
        final var coordinates = new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
        for (var iteration = 0; iteration < ADJUSTMENT_ITERATIONS; iteration++) {
            final var jacobian = new Matrix(SAMPLE_COORDINATES * samples.size(), COORDINATES);
            final var residuals = new double[SAMPLE_COORDINATES * samples.size()];
            for (var i = 0; i < samples.size(); i++) {
                final var projection = project(coordinates, cameras.get(i));
                residuals[SAMPLE_COORDINATES * i] = samples.get(i).getPoint().getInhomX() - projection[0];
                residuals[SAMPLE_COORDINATES * i + 1] = samples.get(i).getPoint().getInhomY() - projection[1];
                for (var j = 0; j < COORDINATES; j++) {
                    final var displaced = coordinates.clone();
                    displaced[j] += POINT_STEP;
                    final var moved = project(displaced, cameras.get(i));
                    for (var k = 0; k < SAMPLE_COORDINATES; k++) {
                        jacobian.setElementAt(SAMPLE_COORDINATES * i + k, j,
                                (moved[k] - projection[k]) / POINT_STEP);
                    }
                }
            }

            final var increment = Utils.solve(jacobian, residuals);
            for (var j = 0; j < COORDINATES; j++) {
                coordinates[j] += increment[j];
            }
        }

        return new InhomogeneousPoint3D(coordinates[0], coordinates[1], coordinates[2]);
    }

    /**
     * Projects a point.
     *
     * @param coordinates inhomogeneous coordinates of the point.
     * @param camera      camera.
     * @return the 2 coordinates of the projection.
     */
    private static double[] project(final double[] coordinates, final PinholeCamera camera) {
        final var projection = camera.project(
                new InhomogeneousPoint3D(coordinates[0], coordinates[1], coordinates[2]));
        return new double[]{projection.getInhomX(), projection.getInhomY()};
    }

    /**
     * Displaces a sample.
     *
     * @param sample a sample.
     */
    private static void displace(final Sample2D sample) {
        sample.setPoint(new InhomogeneousPoint2D(sample.getPoint().getInhomX() + DISPLACEMENT,
                sample.getPoint().getInhomY() + DISPLACEMENT));
    }

    /**
     * Checks that a point is the exact one.
     *
     * @param point a point.
     */
    private static void assertPoint(final Point3D point) {
        assertNotNull(point);
        assertEquals(0.0, point.distanceTo(truePoint()), MAXIMUM_ERROR);
    }
}
