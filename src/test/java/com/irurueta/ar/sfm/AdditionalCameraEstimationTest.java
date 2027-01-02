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
import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.DLTPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.EPnPPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.PinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.RANSACDLTPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.RANSACUPnPPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.UPnPPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;
import java.util.function.Supplier;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockStatic;

/**
 * Tests for {@link AdditionalCameraEstimation}.
 */
class AdditionalCameraEstimationTest {

    /**
     * View whose camera is estimated.
     */
    private static final int VIEW = 2;

    /**
     * Seed of the robust estimators.
     */
    private static final long SEED = 1L;

    /**
     * Maximum error, in pixels, of the projection of a point with an estimated camera.
     */
    private static final double MAXIMUM_ERROR = 1e-2;

    /**
     * Coordinates of the principal point of the cameras of the scene.
     */
    private static final double PRINCIPAL_POINT = 0.0;

    /**
     * Number of correspondences that are not enough to estimate a camera.
     */
    private static final int TOO_FEW_CORRESPONDENCES = 3;

    /**
     * Standard deviation, in pixels, of the noise of the noisy samples.
     */
    private static final double NOISE = 0.5;

    /**
     * Displacement, in pixels, of the displaced samples along each axis.
     */
    private static final double DISPLACEMENT = 40.0;

    /**
     * One of every this number of samples is displaced.
     */
    private static final int DISPLACED_PERIOD = 5;

    /**
     * Maximum error, in pixels, of a refined camera with respect to the exact projections.
     */
    private static final double MAXIMUM_REFINED_ERROR = 0.5;

    /**
     * Threshold, in pixels, that no noisy sample satisfies.
     */
    private static final double TINY_THRESHOLD = 1e-12;

    /**
     * Maximum error of a quality score.
     */
    private static final double SCORE_ERROR = 1e-6;

    /**
     * Maximum difference of an intrinsic parameter that has not changed.
     */
    private static final double INTRINSICS_ERROR = 1e-6;

    /**
     * Number of parameters of the pose of a camera, which is the size of its covariance.
     */
    private static final int POSE_PARAMETERS = 6;

    /**
     * Number of parameters of the pose and the intrinsic parameters of a camera.
     */
    private static final int FULL_PARAMETERS = 11;

    /**
     * Number of coordinates of a camera centre.
     */
    private static final int COORDINATES = 3;

    /**
     * Number of coordinates of a sample.
     */
    private static final int SAMPLE_COORDINATES = 2;

    /**
     * Number of repetitions of the estimation with noisy samples.
     */
    private static final int REPETITIONS = 300;

    /**
     * Number of points of the camera whose covariance is compared with the observed spread.
     */
    private static final int COVARIANCE_POINTS = 100;

    /**
     * Number of views of the scene of the camera whose covariance is compared with the observed spread.
     */
    private static final int COVARIANCE_VIEWS = 3;

    /**
     * Minimum ratio between the predicted and the observed standard deviations.
     */
    private static final double MINIMUM_RATIO = 0.8;

    /**
     * Maximum ratio between the predicted and the observed standard deviations.
     */
    private static final double MAXIMUM_RATIO = 1.25;

    /**
     * Ratio between two variances of samples.
     */
    private static final double VARIANCE_FACTOR = 4.0;

    /**
     * Maximum relative error of a variance.
     */
    private static final double VARIANCE_ERROR = 1e-3;

    /**
     * Maximum difference, in pixels, between a fitted intrinsic parameter and its suggested value.
     */
    private static final double SUGGESTED_PIXEL_ERROR = 5.0;

    /**
     * Maximum difference between a fitted skewness and its suggested value.
     */
    private static final double SKEWNESS_ERROR = 1.0;

    /**
     * Maximum difference between a fitted aspect ratio and its suggested value.
     */
    private static final double ASPECT_RATIO_ERROR = 1e-2;

    /**
     * Scene of the camera whose covariance is compared with the observed spread, whose view sees all points.
     */
    private static final SequenceScene COVARIANCE_SCENE =
            SequenceScene.builder().views(COVARIANCE_VIEWS).points(COVARIANCE_POINTS).build();

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().build();

    /**
     * Scene with noisy samples, whose cameras and points are those of the exact scene.
     */
    private static final SequenceScene NOISY_SCENE = SequenceScene.builder().noise(NOISE).build();

    /**
     * EPnP estimates the camera with every robust method.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void estimate_whenEPnP_returnsCamera(final RobustEstimatorMethod method) {
        assertCameraEstimated(configuration(method, true, false), SCENE.getIntrinsics());
    }

    /**
     * UPnP estimates the camera with every robust method.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void estimate_whenUPnP_returnsCamera(final RobustEstimatorMethod method) {
        assertCameraEstimated(configuration(method, false, true), null);
    }

    /**
     * DLT estimates the camera with every robust method.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void estimate_whenDLT_returnsCamera(final RobustEstimatorMethod method) {
        assertCameraEstimated(configuration(method, false, false), null);
    }

    /**
     * EPnP cannot estimate a camera without intrinsic parameters.
     */
    @Test
    void estimate_whenEPnPWithoutIntrinsics_returnsFailureWithoutCause() {
        assertFailure(null, AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false), points3D(), points2D(), unknownCovariances(),
                null, null));
    }

    /**
     * No camera is estimated by EPnP when there are too few correspondences.
     */
    @Test
    void estimate_whenEPnPWithoutEnoughPoints_returnsNull() {
        assertNotEstimatedWithTooFewPoints(true, false, SCENE.getIntrinsics());
    }

    /**
     * No camera is estimated by UPnP when there are too few correspondences.
     */
    @Test
    void estimate_whenUPnPWithoutEnoughPoints_returnsNull() {
        assertNotEstimatedWithTooFewPoints(false, true, null);
    }

    /**
     * No camera is estimated by DLT when there are too few correspondences.
     */
    @Test
    void estimate_whenDLTWithoutEnoughPoints_returnsNull() {
        assertNotEstimatedWithTooFewPoints(false, false, null);
    }

    /**
     * A camera cannot be estimated when the points of the view are not finite.
     */
    @Test
    void estimate_whenPointsAreNotFinite_returnsFailure() {
        final var points2D = points2D().stream()
                .<Point2D>map(point -> new InhomogeneousPoint2D(Double.NaN, Double.NaN))
                .toList();

        assertFailed(AdditionalCameraEstimation.estimate(configuration(RobustEstimatorMethod.RANSAC, false, false),
                points3D(), points2D, unknownCovariances(), null, null));
    }

    /**
     * With noisy samples, a refined EPnP camera has a lower reprojection error than one that is not refined.
     */
    @Test
    void estimate_whenNoisySamples_refinementReducesReprojectionError() {
        final var points3D = points3D();
        final var points2D = noisyPoints2D();

        final var refined = estimateWithEPnP(true, points2D);
        final var notRefined = estimateWithEPnP(false, points2D);

        assertTrue(meanSquaredError(refined, points3D, points2D) < meanSquaredError(notRefined, points3D, points2D));
    }

    /**
     * The refinement does not change the intrinsic parameters.
     *
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the intrinsic parameters are not available.
     */
    @Test
    void estimate_whenRefined_keepsIntrinsics() throws CameraException, NotAvailableException {
        final var camera = estimateWithEPnP(true, noisyPoints2D());

        camera.decompose();
        final var expected = SCENE.getIntrinsics();
        final var actual = camera.getIntrinsicParameters();
        assertEquals(expected.getHorizontalFocalLength(), actual.getHorizontalFocalLength(), INTRINSICS_ERROR);
        assertEquals(expected.getVerticalFocalLength(), actual.getVerticalFocalLength(), INTRINSICS_ERROR);
        assertEquals(expected.getSkewness(), actual.getSkewness(), INTRINSICS_ERROR);
        assertEquals(expected.getHorizontalPrincipalPoint(), actual.getHorizontalPrincipalPoint(),
                INTRINSICS_ERROR);
        assertEquals(expected.getVerticalPrincipalPoint(), actual.getVerticalPrincipalPoint(), INTRINSICS_ERROR);
    }

    /**
     * A refined camera has the covariance of its refined pose, which is a 6 x 6 matrix with positive variances.
     */
    @Test
    void estimate_whenRefinedAndCovarianceKept_returnsCovarianceOfRefinedPose() {
        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false), points3D(), noisyPoints2D(),
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        assertPoseCovariance(result.covariance());
    }

    /**
     * A refined camera has no covariance when the configuration does not keep it.
     */
    @Test
    void estimate_whenRefinedAndCovarianceNotKept_returnsNoCovariance() {
        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false).setAdditionalCamerasCovarianceKept(false),
                points3D(), noisyPoints2D(), unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        assertNull(result.covariance());
    }

    /**
     * Displaced samples are not used to refine the camera.
     */
    @Test
    void estimate_whenDisplacedSamples_ignoresThem() {
        final var noisy = noisyPoints2D();
        final var points2D = IntStream.range(0, noisy.size())
                .<Point2D>mapToObj(i -> i % DISPLACED_PERIOD == 0
                        ? new InhomogeneousPoint2D(noisy.get(i).getInhomX() + DISPLACEMENT,
                        noisy.get(i).getInhomY() + DISPLACEMENT)
                        : noisy.get(i))
                .toList();

        final var camera = estimateWithEPnP(true, points2D);

        final var points3D = points3D();
        final var exact = points2D();
        for (var i = 0; i < points3D.size(); i++) {
            assertEquals(0.0, camera.project(points3D.get(i)).distanceTo(exact.get(i)), MAXIMUM_REFINED_ERROR);
        }
    }

    /**
     * With exact samples, all of them are inliers with a negligible median error, and the quality score is the highest.
     */
    @Test
    void estimate_whenNoiseFreeSamples_allAreInliers() {
        final var points3D = points3D();

        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false), points3D, points2D(),
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        assertEquals(points3D.size(), result.inliers());
        assertEquals(0.0, result.medianReprojectionError(), SCORE_ERROR);
        assertEquals(1.0, result.qualityScore(points3D.size()), SCORE_ERROR);
    }

    /**
     * Displaced samples are not inliers, which lowers the quality score.
     */
    @Test
    void estimate_whenDisplacedSamples_doesNotCountThemAsInliers() {
        final var exact = points2D();
        final var points2D = IntStream.range(0, exact.size())
                .<Point2D>mapToObj(i -> i % DISPLACED_PERIOD == 0
                        ? new InhomogeneousPoint2D(exact.get(i).getInhomX() + DISPLACEMENT,
                        exact.get(i).getInhomY() + DISPLACEMENT)
                        : exact.get(i))
                .toList();
        final var displaced = (exact.size() + DISPLACED_PERIOD - 1) / DISPLACED_PERIOD;

        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false), points3D(), points2D,
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        assertEquals(exact.size() - displaced, result.inliers());
        assertEquals(0.0, result.medianReprojectionError(), SCORE_ERROR);
        assertEquals((double) (exact.size() - displaced) / exact.size(), result.qualityScore(exact.size()),
                SCORE_ERROR);
    }

    /**
     * When no sample is within the threshold, there are no inliers, the median error is NaN and the score is zero.
     */
    @Test
    void estimate_whenNoSampleWithinThreshold_returnsNoInliers() {
        final var configuration = configuration(RobustEstimatorMethod.LMEDS, true, false)
                .setAdditionalCamerasThreshold(TINY_THRESHOLD);

        final var result = AdditionalCameraEstimation.estimate(configuration, points3D(), noisyPoints2D(),
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        assertEquals(0, result.inliers());
        assertTrue(Double.isNaN(result.medianReprojectionError()));
        assertEquals(0.0, result.qualityScore(points3D().size()), 0.0);
    }

    /**
     * When refinement is disabled, the camera of the robust estimator is returned unchanged.
     *
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @Test
    void estimate_whenRefinementDisabled_returnsCameraOfEstimator()
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var points2D = noisyPoints2D();

        final var camera = estimateWithEPnP(false, points2D);

        assertEquals(robustEstimate(false, false, points2D).getInternalMatrix(), camera.getInternalMatrix());
    }

    /**
     * The predicted standard deviation of each coordinate of the centre of a refined camera agrees with the one
     * observed when the noise of the samples changes.
     *
     * @param estimation method used to estimate the camera.
     * @throws CameraException       if a camera cannot be decomposed.
     * @throws NotAvailableException if a camera centre is not available.
     */
    @ParameterizedTest
    @EnumSource(value = Estimation.class, names = {"EPNP", "UPNP", "DLT"})
    void estimate_whenNoisySamples_returnsCovarianceMatchingSpread(final Estimation estimation)
            throws CameraException, NotAvailableException {
        final var configuration = estimation.configuration();
        final var points3D = points3D(COVARIANCE_SCENE);
        final var exact = points2D(COVARIANCE_SCENE);
        assertEquals(COVARIANCE_POINTS, points3D.size());

        final var centres = new double[REPETITIONS][COORDINATES];
        final var sumOfPredicted = new double[COORDINATES];
        for (var seed = 0; seed < REPETITIONS; seed++) {
            final var randomizer = new GaussianRandomizer(new Random(seed));
            final var points2D = exact.stream()
                    .<Point2D>map(point -> new InhomogeneousPoint2D(
                            point.getInhomX() + NOISE * randomizer.nextDouble(),
                            point.getInhomY() + NOISE * randomizer.nextDouble()))
                    .toList();

            final var result = AdditionalCameraEstimation.estimate(configuration, points3D, points2D,
                    Collections.nCopies(points3D.size(), null), null, COVARIANCE_SCENE.getIntrinsics()).value();

            assertNotNull(result);
            assertCovarianceSize(estimation.covarianceSize(), result.covariance());
            final var centre = result.camera().computeCameraCenterFiniteCamera();
            for (var i = 0; i < COORDINATES; i++) {
                centres[seed][i] = centre.getInhomogeneousCoordinate(i);
                // the centre follows the 3 rotation increments
                sumOfPredicted[i] += Math.sqrt(result.covariance()
                        .getElementAt(COORDINATES + i, COORDINATES + i));
            }
        }

        for (var i = 0; i < COORDINATES; i++) {
            final var coordinate = i;
            final var mean = Arrays.stream(centres).mapToDouble(centre -> centre[coordinate]).average()
                    .orElseThrow();
            final var deviation = Math.sqrt(Arrays.stream(centres)
                    .mapToDouble(centre -> (centre[coordinate] - mean) * (centre[coordinate] - mean))
                    .sum() / (REPETITIONS - 1));
            final var ratio = sumOfPredicted[i] / REPETITIONS / deviation;

            assertTrue(ratio >= MINIMUM_RATIO && ratio <= MAXIMUM_RATIO,
                    () -> "ratio of coordinate " + coordinate + ": " + ratio);
        }
    }

    /**
     * A camera that is not refined is the one of the robust estimator, and has a covariance of the same size as a
     * refined one.
     *
     * @param estimation method used to estimate the camera.
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @ParameterizedTest
    @EnumSource(Estimation.class)
    void estimate_whenRefinementDisabled_returnsCovarianceInCommonLayout(final Estimation estimation)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var points2D = noisyPoints2D();

        final var result = AdditionalCameraEstimation.estimate(
                estimation.configuration().setAdditionalCamerasRefined(false), points3D(), points2D,
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        assertEquals(estimation.estimator(points2D).estimate().getInternalMatrix(),
                result.camera().getInternalMatrix());
        assertCovarianceSize(estimation.covarianceSize(), result.covariance());
    }

    /**
     * Without refinement, the camera is the same whether its covariance is kept or not.
     *
     * @param estimation method used to estimate the camera.
     */
    @ParameterizedTest
    @EnumSource(Estimation.class)
    void estimate_whenRefinementDisabledAndCovarianceNotKept_returnsSameCamera(final Estimation estimation) {
        final var points2D = noisyPoints2D();
        final var kept = AdditionalCameraEstimation.estimate(
                estimation.configuration().setAdditionalCamerasRefined(false), points3D(), points2D,
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        final var result = AdditionalCameraEstimation.estimate(
                estimation.configuration().setAdditionalCamerasRefined(false)
                        .setAdditionalCamerasCovarianceKept(false),
                points3D(), points2D, unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(kept);
        assertNotNull(result);
        assertNull(result.covariance());
        assertEquals(kept.camera().getInternalMatrix(), result.camera().getInternalMatrix());
    }

    /**
     * The covariances of the samples are propagated to the camera when all of them are known.
     */
    @Test
    void estimate_whenSampleCovariances_usesThem() {
        final var configuration = configuration(RobustEstimatorMethod.RANSAC, true, false);
        final var points2D = noisyPoints2D();
        final var one = sampleCovariance(1.0);
        final var four = sampleCovariance(VARIANCE_FACTOR);

        final var first = AdditionalCameraEstimation.estimate(configuration, points3D(), points2D,
                Collections.nCopies(points2D.size(), one), null, SCENE.getIntrinsics()).value();
        final var second = AdditionalCameraEstimation.estimate(configuration, points3D(), points2D,
                Collections.nCopies(points2D.size(), four), null, SCENE.getIntrinsics()).value();

        assertNotNull(first);
        assertNotNull(second);
        for (var i = 0; i < POSE_PARAMETERS; i++) {
            assertEquals(VARIANCE_FACTOR * first.covariance().getElementAt(i, i),
                    second.covariance().getElementAt(i, i), VARIANCE_ERROR * second.covariance().getElementAt(i, i));
        }
    }

    /**
     * A camera estimated with a suggested skewness is fitted to its inliers with the suggestion applied.
     *
     * @throws CameraException       if a camera cannot be decomposed.
     * @throws NotAvailableException if the intrinsic parameters are not available.
     * @throws LockedException       if the estimator is locked.
     * @throws NotReadyException     if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @Test
    void estimate_whenValueSuggested_fitsCameraToInliers() throws CameraException, NotAvailableException,
            LockedException, NotReadyException, RobustEstimatorException {
        final var points2D = noisyPoints2D();
        final var configuration = Estimation.EPNP_WITH_SKEWNESS.configuration();

        final var result = AdditionalCameraEstimation.estimate(configuration, points3D(), points2D,
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        assertTrue(meanSquaredError(result.camera(), points3D(), points2D)
                < meanSquaredError(robustEstimate(true, true, points2D), points3D(), points2D));
        result.camera().decompose();
        assertEquals(0.0, result.camera().getIntrinsicParameters().getSkewness(), SKEWNESS_ERROR);
        assertCovarianceSize(FULL_PARAMETERS, result.covariance());
    }

    /**
     * A camera estimated with any suggested intrinsic value is fitted to its inliers with the suggestion applied.
     *
     * @param suggestion suggested value.
     * @throws CameraException          if a camera cannot be decomposed.
     * @throws NotAvailableException    if the intrinsic parameters are not available.
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    @ParameterizedTest
    @EnumSource(Suggestion.class)
    void estimate_whenIntrinsicValueSuggested_fitsCameraToInliers(final Suggestion suggestion)
            throws CameraException, NotAvailableException, LockedException, NotReadyException,
            RobustEstimatorException {
        final var points2D = noisyPoints2D();
        final var configuration = configuration(RobustEstimatorMethod.RANSAC, true, false);
        suggestion.enable(configuration, SCENE.getIntrinsics());

        final var result = AdditionalCameraEstimation.estimate(configuration, points3D(), points2D,
                unknownCovariances(), null, SCENE.getIntrinsics()).value();

        final var estimator = estimator(true, points2D);
        suggestion.enable(estimator, SCENE.getIntrinsics());
        assertNotNull(result);
        assertTrue(meanSquaredError(result.camera(), points3D(), points2D)
                < meanSquaredError(estimator.estimate(), points3D(), points2D));
        result.camera().decompose();
        final var expected = SCENE.getIntrinsics();
        final var actual = result.camera().getIntrinsicParameters();
        switch (suggestion) {
            case HORIZONTAL_FOCAL_LENGTH -> assertEquals(expected.getHorizontalFocalLength(),
                    actual.getHorizontalFocalLength(), SUGGESTED_PIXEL_ERROR);
            case VERTICAL_FOCAL_LENGTH -> assertEquals(expected.getVerticalFocalLength(),
                    actual.getVerticalFocalLength(), SUGGESTED_PIXEL_ERROR);
            case ASPECT_RATIO -> assertEquals(Suggestion.aspectRatio(expected), Suggestion.aspectRatio(actual),
                    ASPECT_RATIO_ERROR);
            case PRINCIPAL_POINT -> assertEquals(0.0, Suggestion.principalPoint(expected)
                    .distanceTo(Suggestion.principalPoint(actual)), SUGGESTED_PIXEL_ERROR);
        }
        assertCovarianceSize(FULL_PARAMETERS, result.covariance());
    }

    /**
     * The intrinsic parameters estimated with the Dual Image of Absolute Conic have the configured principal point
     * and aspect ratio.
     *
     * @throws EpipolarException if the fundamental matrix cannot be computed.
     */
    @Test
    void estimateIntrinsicsDIAC_whenValid_returnsIntrinsics() throws EpipolarException {
        final var intrinsics = AdditionalCameraEstimation.estimateIntrinsicsDIAC(
                new SparseReconstructorConfiguration(), fundamentalMatrix()).value();

        assertNotNull(intrinsics);
        assertEquals(PRINCIPAL_POINT, intrinsics.getHorizontalPrincipalPoint(), MAXIMUM_ERROR);
        assertEquals(PRINCIPAL_POINT, intrinsics.getVerticalPrincipalPoint(), MAXIMUM_ERROR);
        assertEquals(intrinsics.getHorizontalFocalLength(), intrinsics.getVerticalFocalLength(), MAXIMUM_ERROR);
    }

    /**
     * No intrinsic parameters are estimated with the Dual Image of Absolute Conic without a fundamental matrix.
     */
    @Test
    void estimateIntrinsicsDIAC_whenNoFundamentalMatrix_returnsFailureWithCause() {
        final var outcome = AdditionalCameraEstimation.estimateIntrinsicsDIAC(new SparseReconstructorConfiguration(),
                new EstimatedFundamentalMatrix());

        assertFailed(outcome);
        assertNotNull(outcome.cause());
    }

    /**
     * The intrinsic parameters are estimated with the Dual Absolute Quadric.
     *
     * @throws EpipolarException if the fundamental matrix cannot be computed.
     */
    @Test
    void estimateIntrinsicsDAQ_whenValid_returnsIntrinsics() throws EpipolarException {
        final var intrinsics = AdditionalCameraEstimation.estimateIntrinsicsDAQ(
                new SparseReconstructorConfiguration(), fundamentalMatrix()).value();

        assertNotNull(intrinsics);
    }

    /**
     * No intrinsic parameters are estimated with the Dual Absolute Quadric without a fundamental matrix.
     */
    @Test
    void estimateIntrinsicsDAQ_whenNoFundamentalMatrix_returnsFailureWithCause() {
        final var outcome = AdditionalCameraEstimation.estimateIntrinsicsDAQ(new SparseReconstructorConfiguration(),
                new EstimatedFundamentalMatrix());

        assertFailed(outcome);
        assertNotNull(outcome.cause());
    }

    /**
     * A checked exception of the estimator is given wrapped as the cause of the failure.
     *
     * @throws Exception never thrown.
     */
    @Test
    void estimate_whenEstimatorFails_returnsWrappedCause() throws Exception {
        final var estimator = mock(RANSACDLTPointCorrespondencePinholeCameraRobustEstimator.class);
        final var exception = new RobustEstimatorException();
        doThrow(exception).when(estimator).estimate();

        final var outcome = estimateWithDLT(() -> estimator);

        assertFailed(outcome);
        assertInstanceOf(ReconstructionStepException.class, outcome.cause());
        assertSame(exception, outcome.cause().getCause());
    }

    /**
     * A runtime exception of the estimator is given as the cause of the failure.
     */
    @Test
    void estimate_whenRuntimeException_returnsItAsCause() {
        final var exception = new IllegalStateException();

        final var outcome = estimateWithDLT(() -> {
            throw exception;
        });

        assertFailure(exception, outcome);
    }

    /**
     * Estimates a camera with DLT and RANSAC, replacing the creation of the estimator.
     *
     * @param factory creates the estimator.
     * @return outcome of the estimation.
     */
    private static StepOutcome<AdditionalCameraEstimation.Result> estimateWithDLT(
            final Supplier<PinholeCameraRobustEstimator> factory) {
        try (final var mocked = mockStatic(DLTPointCorrespondencePinholeCameraRobustEstimator.class)) {
            mocked.when(() -> DLTPointCorrespondencePinholeCameraRobustEstimator.create(anyList(), anyList(), any(),
                    any(RobustEstimatorMethod.class))).thenAnswer(invocation -> factory.get());
            return AdditionalCameraEstimation.estimate(configuration(RobustEstimatorMethod.RANSAC, false, false),
                    points3D(), points2D(), unknownCovariances(), null, null);
        }
    }

    /**
     * Asserts that the estimation of a camera or of its intrinsic parameters has failed.
     *
     * @param outcome outcome of the estimation.
     */
    private static void assertFailed(final StepOutcome<?> outcome) {
        assertTrue(outcome.isFailure());
        assertNull(outcome.value());
        assertEquals(ReconstructionFailureReason.ADDITIONAL_CAMERA_ESTIMATION_FAILED, outcome.reason());
    }

    /**
     * Asserts that an estimation has failed with a given cause.
     *
     * @param cause   expected cause, or null if none is expected.
     * @param outcome outcome of the estimation.
     */
    private static void assertFailure(final RuntimeException cause, final StepOutcome<?> outcome) {
        assertFailed(outcome);
        assertSame(cause, outcome.cause());
    }

    /**
     * Creates a configuration.
     *
     * @param method  robust method of the camera estimation.
     * @param useEPnP whether EPnP is used.
     * @param useUPnP whether UPnP is used.
     * @return the configuration.
     */
    private static SparseReconstructorConfiguration configuration(
            final RobustEstimatorMethod method, final boolean useEPnP, final boolean useUPnP) {
        return new SparseReconstructorConfiguration()
                .setAdditionalCamerasRobustEstimationMethod(method)
                .setUseEPnPForAdditionalCamerasEstimation(useEPnP)
                .setUseUPnPForAdditionalCamerasEstimation(useUPnP)
                .setSeed(SEED);
    }

    /**
     * Gets the exact points seen by the view.
     *
     * @return 3D points.
     */
    private static List<Point3D> points3D() {
        return points3D(SCENE);
    }

    /**
     * Gets the exact points of a scene seen by the view.
     *
     * @param scene scene.
     * @return 3D points.
     */
    private static List<Point3D> points3D(final SequenceScene scene) {
        final var points = scene.getTruePoints();
        return scene.getPointIndices(VIEW).stream().map(points::get).toList();
    }

    /**
     * Gets the exact projections on the view.
     *
     * @return 2D points.
     */
    private static List<Point2D> points2D() {
        return points2D(SCENE);
    }

    /**
     * Gets the projections of a scene on the view.
     *
     * @param scene scene.
     * @return 2D points.
     */
    private static List<Point2D> points2D(final SequenceScene scene) {
        return scene.createViewSamples(VIEW).stream().map(Sample2D::getPoint).toList();
    }

    /**
     * Gets the covariances of the samples of the view when they are unknown.
     *
     * @return a list of null elements.
     */
    private static List<Matrix> unknownCovariances() {
        return Collections.nCopies(SCENE.getPointIndices(VIEW).size(), null);
    }

    /**
     * Creates the covariance of a sample whose coordinates have the same variance.
     *
     * @param variance variance.
     * @return 2 x 2 covariance.
     */
    private static Matrix sampleCovariance(final double variance) {
        try {
            final var result = Matrix.identity(SAMPLE_COORDINATES, SAMPLE_COORDINATES);
            result.multiplyByScalar(variance);
            return result;
        } catch (final WrongSizeException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Asserts that a matrix is a covariance of a given size.
     *
     * @param size       expected number of rows and columns.
     * @param covariance covariance to check.
     */
    private static void assertCovarianceSize(final int size, final Matrix covariance) {
        assertNotNull(covariance);
        assertEquals(size, covariance.getRows());
        assertEquals(size, covariance.getColumns());
    }

    /**
     * Gets the noisy projections on the view.
     *
     * @return 2D points.
     */
    private static List<Point2D> noisyPoints2D() {
        return NOISY_SCENE.createViewSamples(VIEW).stream().map(Sample2D::getPoint).toList();
    }

    /**
     * Asserts that a matrix is the covariance of the pose of a camera.
     *
     * @param covariance covariance to check.
     */
    private static void assertPoseCovariance(final Matrix covariance) {
        assertNotNull(covariance);
        assertEquals(POSE_PARAMETERS, covariance.getRows());
        assertEquals(POSE_PARAMETERS, covariance.getColumns());
        for (var i = 0; i < POSE_PARAMETERS; i++) {
            assertTrue(covariance.getElementAt(i, i) > 0.0);
        }
    }

    /**
     * Estimates the camera of the view with RANSAC and EPnP.
     *
     * @param refined  whether additional cameras are refined.
     * @param points2D projections on the view.
     * @return estimated camera.
     */
    private static PinholeCamera estimateWithEPnP(final boolean refined, final List<Point2D> points2D) {
        final var result = AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, true, false).setAdditionalCamerasRefined(refined),
                points3D(), points2D, unknownCovariances(), null, SCENE.getIntrinsics()).value();

        assertNotNull(result);
        return result.camera();
    }

    /**
     * Estimates the camera of the view directly with the robust estimator, set up as the configuration does.
     *
     * @param refined           whether the estimator refines its result.
     * @param skewnessSuggested whether a skewness value is suggested.
     * @param points2D          projections on the view.
     * @return estimated camera.
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if the camera cannot be estimated.
     */
    private static PinholeCamera robustEstimate(
            final boolean refined, final boolean skewnessSuggested, final List<Point2D> points2D)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = estimator(refined, points2D);
        estimator.setSuggestSkewnessValueEnabled(skewnessSuggested);
        return estimator.estimate();
    }

    /**
     * Creates the robust estimator of the camera of the view, set up as the configuration does.
     *
     * @param refined  whether the estimator refines its result.
     * @param points2D projections on the view.
     * @return the estimator.
     * @throws LockedException if the estimator is locked.
     */
    private static RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator estimator(
            final boolean refined, final List<Point2D> points2D) throws LockedException {
        final var configuration = configuration(RobustEstimatorMethod.RANSAC, true, false);
        final var estimator = (RANSACEPnPPointCorrespondencePinholeCameraRobustEstimator)
                EPnPPointCorrespondencePinholeCameraRobustEstimator.create(SCENE.getIntrinsics(), points3D(),
                        points2D, RobustEstimatorMethod.RANSAC);
        estimator.setPlanarConfigurationAllowed(configuration.getAdditionalCamerasAllowPlanarConfiguration());
        estimator.setNullspaceDimension2Allowed(configuration.getAdditionalCamerasAllowNullspaceDimension2());
        estimator.setNullspaceDimension3Allowed(configuration.getAdditionalCamerasAllowNullspaceDimension3());
        estimator.setPlanarThreshold(configuration.getAdditionalCamerasPlanarThreshold());
        estimator.setThreshold(configuration.getAdditionalCamerasThreshold());
        estimator.setResultRefined(refined);
        estimator.setFastRefinementUsed(configuration.getAdditionalCamerasUseFastRefinement());
        estimator.setConfidence(configuration.getAdditionalCamerasConfidence());
        estimator.setMaxIterations(configuration.getAdditionalCamerasMaxIterations());
        estimator.setSeed(configuration.getSeed());
        estimator.setSuggestedSkewnessValue(configuration.getAdditionalCamerasSuggestedSkewnessValue());
        return estimator;
    }

    /**
     * Computes the mean squared reprojection error of a camera.
     *
     * @param camera   camera.
     * @param points3D 3D points.
     * @param points2D observed projections.
     * @return mean squared error.
     */
    private static double meanSquaredError(
            final PinholeCamera camera, final List<Point3D> points3D, final List<Point2D> points2D) {
        return IntStream.range(0, points3D.size())
                .mapToDouble(i -> Math.pow(camera.project(points3D.get(i)).distanceTo(points2D.get(i)), 2.0))
                .average()
                .orElseThrow();
    }

    /**
     * Creates the exact fundamental matrix of the view and the previous one.
     *
     * @return estimated fundamental matrix.
     * @throws EpipolarException if it cannot be computed.
     */
    private static EstimatedFundamentalMatrix fundamentalMatrix() throws EpipolarException {
        final var cameras = SCENE.getTrueCameras();
        final var result = new EstimatedFundamentalMatrix();
        result.setFundamentalMatrix(new FundamentalMatrix(cameras.get(VIEW - 1), cameras.get(VIEW)));
        return result;
    }

    /**
     * Checks that the camera of the view is estimated.
     *
     * @param configuration configuration of the estimation.
     * @param intrinsics    intrinsic parameters given to the estimation.
     */
    private static void assertCameraEstimated(
            final SparseReconstructorConfiguration configuration,
            final PinholeCameraIntrinsicParameters intrinsics) {
        final var points3D = points3D();
        final var points2D = points2D();
        final var qualityScores = new double[points3D.size()];
        Arrays.fill(qualityScores, 1.0);

        final var result = AdditionalCameraEstimation.estimate(configuration, points3D, points2D,
                Collections.nCopies(points3D.size(), null), qualityScores, intrinsics).value();

        assertNotNull(result);
        assertProjections(result.camera(), points3D, points2D);
    }

    /**
     * Checks the projections of a camera.
     *
     * @param camera   camera.
     * @param points3D 3D points.
     * @param points2D expected projections.
     */
    private static void assertProjections(
            final PinholeCamera camera, final List<Point3D> points3D, final List<Point2D> points2D) {
        for (var i = 0; i < points3D.size(); i++) {
            assertEquals(0.0, camera.project(points3D.get(i)).distanceTo(points2D.get(i)), MAXIMUM_ERROR);
        }
    }

    /**
     * Checks that no camera is estimated from too few correspondences.
     *
     * @param useEPnP    whether EPnP is used.
     * @param useUPnP    whether UPnP is used.
     * @param intrinsics intrinsic parameters given to the estimation.
     */
    private static void assertNotEstimatedWithTooFewPoints(
            final boolean useEPnP, final boolean useUPnP, final PinholeCameraIntrinsicParameters intrinsics) {
        final var points3D = new ArrayList<>(points3D().subList(0, TOO_FEW_CORRESPONDENCES));
        final var points2D = new ArrayList<>(points2D().subList(0, TOO_FEW_CORRESPONDENCES));

        assertFailed(AdditionalCameraEstimation.estimate(
                configuration(RobustEstimatorMethod.RANSAC, useEPnP, useUPnP), points3D, points2D,
                Collections.nCopies(TOO_FEW_CORRESPONDENCES, null), null, intrinsics));
    }

    /**
     * Ways to estimate a camera.
     */
    private enum Estimation {
        /**
         * EPnP, which only fits the pose.
         */
        EPNP,

        /**
         * UPnP.
         */
        UPNP,

        /**
         * DLT.
         */
        DLT,

        /**
         * EPnP with a suggested skewness of zero.
         */
        EPNP_WITH_SKEWNESS;

        /**
         * Creates the configuration of the estimation.
         *
         * @return the configuration.
         */
        SparseReconstructorConfiguration configuration() {
            final var useEPnP = this == EPNP || this == EPNP_WITH_SKEWNESS;
            return AdditionalCameraEstimationTest.configuration(RobustEstimatorMethod.RANSAC, useEPnP, this == UPNP)
                    .setAdditionalCamerasSuggestSkewnessValueEnabled(this == EPNP_WITH_SKEWNESS);
        }

        /**
         * Gets the size of the covariance of the estimated camera.
         *
         * @return number of rows.
         */
        int covarianceSize() {
            return this == EPNP ? POSE_PARAMETERS : FULL_PARAMETERS;
        }

        /**
         * Creates the robust estimator of the camera of the view, without refinement and set up as the
         * configuration does.
         *
         * @param points2D projections on the view.
         * @return the estimator.
         * @throws LockedException if the estimator is locked.
         */
        PinholeCameraRobustEstimator estimator(final List<Point2D> points2D) throws LockedException {
            final var configuration = configuration();
            final PinholeCameraRobustEstimator result = switch (this) {
                case UPNP -> {
                    final var upnp = UPnPPointCorrespondencePinholeCameraRobustEstimator.create(points3D(),
                            points2D, RobustEstimatorMethod.RANSAC);
                    upnp.setPlanarConfigurationAllowed(configuration.getAdditionalCamerasAllowPlanarConfiguration());
                    upnp.setNullspaceDimension2Allowed(
                            configuration.getAdditionalCamerasAllowNullspaceDimension2());
                    upnp.setPlanarThreshold(configuration.getAdditionalCamerasPlanarThreshold());
                    upnp.setSkewness(configuration.getAdditionalCamerasSkewness());
                    upnp.setHorizontalPrincipalPoint(configuration.getAdditionalCamerasHorizontalPrincipalPoint());
                    upnp.setVerticalPrincipalPoint(configuration.getAdditionalCamerasVerticalPrincipalPoint());
                    ((RANSACUPnPPointCorrespondencePinholeCameraRobustEstimator) upnp)
                            .setThreshold(configuration.getAdditionalCamerasThreshold());
                    yield upnp;
                }
                case DLT -> {
                    final var dlt = DLTPointCorrespondencePinholeCameraRobustEstimator.create(points3D(), points2D,
                            RobustEstimatorMethod.RANSAC);
                    ((RANSACDLTPointCorrespondencePinholeCameraRobustEstimator) dlt)
                            .setThreshold(configuration.getAdditionalCamerasThreshold());
                    yield dlt;
                }
                default -> AdditionalCameraEstimationTest.estimator(false, points2D);
            };
            result.setResultRefined(false);
            result.setFastRefinementUsed(configuration.getAdditionalCamerasUseFastRefinement());
            result.setConfidence(configuration.getAdditionalCamerasConfidence());
            result.setMaxIterations(configuration.getAdditionalCamerasMaxIterations());
            result.setSeed(configuration.getSeed());
            result.setSuggestSkewnessValueEnabled(this == EPNP_WITH_SKEWNESS);
            result.setSuggestedSkewnessValue(configuration.getAdditionalCamerasSuggestedSkewnessValue());
            return result;
        }
    }

    /**
     * Intrinsic values that can be suggested to the estimation of a camera, other than the skewness.
     */
    private enum Suggestion {
        /**
         * Horizontal focal length.
         */
        HORIZONTAL_FOCAL_LENGTH,

        /**
         * Vertical focal length.
         */
        VERTICAL_FOCAL_LENGTH,

        /**
         * Aspect ratio.
         */
        ASPECT_RATIO,

        /**
         * Principal point.
         */
        PRINCIPAL_POINT;

        /**
         * Suggests the true value in a configuration.
         *
         * @param configuration configuration.
         * @param intrinsics    true intrinsic parameters.
         */
        void enable(final SparseReconstructorConfiguration configuration,
                    final PinholeCameraIntrinsicParameters intrinsics) {
            switch (this) {
                case HORIZONTAL_FOCAL_LENGTH -> configuration
                        .setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(true)
                        .setAdditionalCamerasSuggestedHorizontalFocalLengthValue(
                                intrinsics.getHorizontalFocalLength());
                case VERTICAL_FOCAL_LENGTH -> configuration
                        .setAdditionalCamerasSuggestVerticalFocalLengthEnabled(true)
                        .setAdditionalCamerasSuggestedVerticalFocalLengthValue(
                                intrinsics.getVerticalFocalLength());
                case ASPECT_RATIO -> configuration
                        .setAdditionalCamerasSuggestAspectRatioEnabled(true)
                        .setAdditionalCamerasSuggestedAspectRatioValue(aspectRatio(intrinsics));
                case PRINCIPAL_POINT -> configuration
                        .setAdditionalCamerasSuggestPrincipalPointEnabled(true)
                        .setAdditionalCamerasSuggestedPrincipalPointValue(principalPoint(intrinsics));
            }
        }

        /**
         * Suggests the true value to an estimator.
         *
         * @param estimator  estimator.
         * @param intrinsics true intrinsic parameters.
         * @throws LockedException if the estimator is locked.
         */
        void enable(final PinholeCameraRobustEstimator estimator,
                    final PinholeCameraIntrinsicParameters intrinsics) throws LockedException {
            switch (this) {
                case HORIZONTAL_FOCAL_LENGTH -> {
                    estimator.setSuggestHorizontalFocalLengthEnabled(true);
                    estimator.setSuggestedHorizontalFocalLengthValue(intrinsics.getHorizontalFocalLength());
                }
                case VERTICAL_FOCAL_LENGTH -> {
                    estimator.setSuggestVerticalFocalLengthEnabled(true);
                    estimator.setSuggestedVerticalFocalLengthValue(intrinsics.getVerticalFocalLength());
                }
                case ASPECT_RATIO -> {
                    estimator.setSuggestAspectRatioEnabled(true);
                    estimator.setSuggestedAspectRatioValue(aspectRatio(intrinsics));
                }
                case PRINCIPAL_POINT -> {
                    estimator.setSuggestPrincipalPointEnabled(true);
                    estimator.setSuggestedPrincipalPointValue(principalPoint(intrinsics));
                }
            }
        }

        /**
         * Gets the aspect ratio of intrinsic parameters.
         *
         * @param intrinsics intrinsic parameters.
         * @return the aspect ratio.
         */
        private static double aspectRatio(final PinholeCameraIntrinsicParameters intrinsics) {
            return intrinsics.getVerticalFocalLength() / intrinsics.getHorizontalFocalLength();
        }

        /**
         * Gets the principal point of intrinsic parameters.
         *
         * @param intrinsics intrinsic parameters.
         * @return the principal point.
         */
        private static InhomogeneousPoint2D principalPoint(final PinholeCameraIntrinsicParameters intrinsics) {
            return new InhomogeneousPoint2D(
                    intrinsics.getHorizontalPrincipalPoint(), intrinsics.getVerticalPrincipalPoint());
        }
    }
}
