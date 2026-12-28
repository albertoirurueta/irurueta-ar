/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.ar.calibration.ImageOfAbsoluteConic;
import com.irurueta.ar.calibration.Pattern2D;
import com.irurueta.ar.calibration.Pattern2DType;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;
import org.mockito.stubbing.Answer;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.logging.Level;
import java.util.logging.Logger;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/** Unit tests of {@link LMedSImageOfAbsoluteConicRobustEstimator}. */
@ExtendWith(MockitoExtension.class)
class LMedSImageOfAbsoluteConicRobustEstimatorTest {

    /** Minimum focal length of the simulated cameras. */
    private static final double MIN_FOCAL_LENGTH = 3.0;

    /** Maximum focal length of the simulated cameras. */
    private static final double MAX_FOCAL_LENGTH = 10.0;

    /** Minimum Euler angle of the simulated rotations, in degrees. */
    private static final double MIN_ANGLE_DEGREES = -10.0;

    /** Maximum Euler angle of the simulated rotations, in degrees. */
    private static final double MAX_ANGLE_DEGREES = 10.0;

    /** Number of inhomogeneous coordinates of a 3D point. */
    private static final int INHOM_3D_COORDS = 3;

    /** Minimum coordinate of the simulated camera centers. */
    private static final double MIN_RANDOM_VALUE = -50.0;

    /** Maximum coordinate of the simulated camera centers. */
    private static final double MAX_RANDOM_VALUE = -10.0;

    /** Tolerance of the focal lengths estimated from real data. */
    private static final double ABSOLUTE_ERROR = 5e-6;

    /** Tolerance of the values estimated from noisy data. */
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 5e-1;

    /** Tolerance of the values estimated from inaccurate homographies. */
    private static final double ULTRA_LARGE_ABSOLUTE_ERROR = 3.0;

    /** Minimum number of simulated homographies. */
    private static final int MIN_NUM_HOMOGRAPHIES = 100;

    /** Maximum number of simulated homographies. */
    private static final int MAX_NUM_HOMOGRAPHIES = 500;

    /** Stop threshold of the robust estimators. */
    private static final double STOP_THRESHOLD = 1e-9;

    /** Number of repetitions of the estimations on simulated data. */
    private static final int TIMES = 50;

    /** Percentage of projected points that are outliers. */
    // LMedS can effectively handle less outliers than RANSAC in this estimator!
    private static final int PERCENTAGE_OUTLIERS = 10;

    /** Standard deviation of the error added to outliers. */
    private static final double STD_ERROR = 1.0;

    /** Seed of the simulated data of the seeded estimation. */
    private static final long SIMULATION_SEED = 123456789L;

    /** Seed of the seeded estimation. */
    private static final long ESTIMATION_SEED = 987654321L;

    /** Number of homographies of the seeded estimation. */
    private static final int NUM_SEEDED_HOMOGRAPHIES = 100;

    /** Standard deviation of the noise of the seeded homographies. */
    private static final double HOMOGRAPHY_NOISE = 1e-3;

    /** Percentage of outlier homographies of the seeded estimation. */
    private static final int SEEDED_PERCENTAGE_OUTLIERS = 30;

    /** Upper bound of a random percentage. */
    private static final int PERCENTAGE_SCALE = 100;

    /** Number of rows of a homography matrix. */
    private static final int HOMOGRAPHY_ROWS = 3;

    /** Focal distance aspect ratio set on the estimator. */
    private static final double NEW_ASPECT_RATIO = 0.5;

    /** Progress delta set on the estimator. */
    private static final float NEW_PROGRESS_DELTA = 0.5f;

    /** Confidence set on the estimator. */
    private static final double NEW_CONFIDENCE = 0.5;

    /** Maximum number of iterations set on the estimator. */
    private static final int NEW_MAX_ITERATIONS = 100;

    /** Seed set on the estimator. */
    private static final long NEW_SEED = 1234L;

    /** Threshold set while the estimator is locked. */
    private static final double LOCKED_THRESHOLD = 1e-6;

    /** Ratio of failures with a circles pattern must be below this. */
    private static final double MAX_CIRCLES_FAILED_RATIO = 0.6;

    /** Minimum ratio of successes with a circles pattern. */
    private static final double MIN_CIRCLES_SUCCEEDED_RATIO = 0.4;

    /** Ratio of failures with a QR pattern must be below this. */
    private static final double MAX_QR_FAILED_RATIO = 0.25;

    /** Minimum ratio of successes with a QR pattern. */
    private static final double MIN_QR_SUCCEEDED_RATIO = 0.75;

    /** Number of views used to check covariances. */
    private static final int NUM_COVARIANCE_VIEWS = 6;

    /** Seed of the estimator used to check covariances. */
    private static final long COVARIANCE_ESTIMATION_SEED = 1L;

    /** Listener notified by the estimators under test. */
    @Mock
    private ImageOfAbsoluteConicRobustEstimatorListener listener;

    /** Constructor without arguments sets default values. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertDefaultValues(estimator);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertNull(estimator.getHomographies());
        assertFalse(estimator.isReady());
    }

    /** Constructor with a listener sets the listener and default values. */
    @Test
    void constructor_whenListenerProvided_setsListener() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator(listener);

        assertDefaultValues(estimator);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertNull(estimator.getHomographies());
        assertFalse(estimator.isReady());
    }

    /** Constructor with homographies sets them and default values. */
    @Test
    void constructor_whenHomographiesProvided_setsHomographies() {
        final var homographies = createIdentityHomographies();
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator(homographies);

        assertDefaultValues(estimator);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.isReady());
    }

    /** Constructor rejects null homographies. */
    @Test
    void constructor_whenHomographiesAreNull_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSImageOfAbsoluteConicRobustEstimator((List<Transformation2D>) null));
    }

    /** Constructor rejects empty homographies. */
    @Test
    void constructor_whenHomographiesAreEmpty_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSImageOfAbsoluteConicRobustEstimator(emptyHomographies));
    }

    /** Constructor with homographies and a listener sets both. */
    @Test
    void constructor_whenHomographiesAndListenerProvided_setsBoth() {
        final var homographies = createIdentityHomographies();
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator(homographies, listener);

        assertDefaultValues(estimator);
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.isReady());
    }

    /** Constructor with a listener rejects null homographies. */
    @Test
    void constructor_whenNullHomographiesAndListener_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSImageOfAbsoluteConicRobustEstimator((List<Transformation2D>) null, listener));
    }

    /** Constructor with a listener rejects empty homographies. */
    @Test
    void constructor_whenEmptyHomographiesAndListener_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class,
                () -> new LMedSImageOfAbsoluteConicRobustEstimator(emptyHomographies, listener));
    }

    /** The default stop threshold is returned. */
    @Test
    void getStopThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(LMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
    }

    /** A valid stop threshold is stored. */
    @Test
    void setStopThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setStopThreshold(1.0);

        assertEquals(1.0, estimator.getStopThreshold(), 0.0);
    }

    /** A zero stop threshold is rejected. */
    @Test
    void setStopThreshold_whenZero_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setStopThreshold(0.0));
    }

    /** The default zero skewness flag is returned. */
    @Test
    void isZeroSkewness_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
    }

    /** The zero skewness flag is stored. */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setZeroSkewness(!ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS);

        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
    }

    /** The default principal point at origin flag is returned. */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /** The principal point at origin flag is stored. */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setPrincipalPointAtOrigin(!ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN);

        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /** The default known aspect ratio flag is returned. */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /** The known aspect ratio flag is stored. */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setFocalDistanceAspectRatioKnown(
                !ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN);

        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /** The default focal distance aspect ratio is returned. */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /** A valid focal distance aspect ratio is stored. */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setFocalDistanceAspectRatio(NEW_ASPECT_RATIO);

        assertEquals(NEW_ASPECT_RATIO, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /** A zero focal distance aspect ratio is rejected. */
    @Test
    void setFocalDistanceAspectRatio_whenZero_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setFocalDistanceAspectRatio(0.0));
    }

    /** No listener is set by default. */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
    }

    /** A listener is stored. */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /** The default progress delta is returned. */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
    }

    /** A valid progress delta is stored. */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setProgressDelta(NEW_PROGRESS_DELTA);

        assertEquals(NEW_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /** A negative progress delta is rejected. */
    @Test
    void setProgressDelta_whenNegative_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
    }

    /** A progress delta above one is rejected. */
    @Test
    void setProgressDelta_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /** The default confidence is returned. */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(),
                0.0);
    }

    /** A valid confidence is stored. */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setConfidence(NEW_CONFIDENCE);

        assertEquals(NEW_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /** A negative confidence is rejected. */
    @Test
    void setConfidence_whenNegative_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
    }

    /** A confidence above one is rejected. */
    @Test
    void setConfidence_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /** The default maximum number of iterations is returned. */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /** A valid maximum number of iterations is stored. */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setMaxIterations(NEW_MAX_ITERATIONS);

        assertEquals(NEW_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /** A zero maximum number of iterations is rejected. */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /** No seed is set by default. */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getSeed());
    }

    /** A seed is stored. */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        estimator.setSeed(NEW_SEED);

        assertEquals(NEW_SEED, estimator.getSeed());
    }

    /** A null seed removes the previous one. */
    @Test
    void setSeed_whenNull_removesSeed() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();
        estimator.setSeed(NEW_SEED);

        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    /** No homographies are set by default, so the estimator is not ready. */
    @Test
    void getHomographies_whenDefault_returnsNull() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getHomographies());
        assertFalse(estimator.isReady());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
    }

    /** Homographies are stored and make the estimator ready. */
    @Test
    void setHomographies_whenValid_updatesValue() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        final var randomizer = new UniformRandomizer();
        final var numHomographies = randomizer.nextInt(MIN_NUM_HOMOGRAPHIES, MAX_NUM_HOMOGRAPHIES);
        final var homographies = new ArrayList<Transformation2D>();
        for (var i = 0; i < numHomographies; i++) {
            homographies.add(new ProjectiveTransformation2D());
        }

        estimator.setHomographies(homographies);

        assertSame(homographies, estimator.getHomographies());
        assertTrue(estimator.isReady());
    }

    /** Null homographies are rejected. */
    @Test
    void setHomographies_whenNull_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(null));
    }

    /** Empty homographies are rejected. */
    @Test
    void setHomographies_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();
        final var emptyHomographies = new ArrayList<Transformation2D>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(emptyHomographies));
    }

    /** No quality scores are available by default. */
    @Test
    void getQualityScores_whenDefault_returnsNull() {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getQualityScores());
    }

    /** Quality scores are ignored by this estimator. */
    @Test
    void setQualityScores_whenProvided_ignoresThem() throws LockedException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();

        final var qualityScores = new double[1];
        estimator.setQualityScores(qualityScores);

        assertNull(estimator.getQualityScores());
    }

    /** The conic is estimated from homographies of a circles pattern. */
    @Test
    void estimate_whenCirclesPattern_estimatesConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException,
            NotReadyException, RobustEstimatorException {

        var succeededAtLeastOnce = false;
        var failed = 0;
        var succeeded = 0;
        var total = 0;
        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        stubLockedAssertions();
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var iac = new ImageOfAbsoluteConic(intrinsic);

            // create pattern to estimate homography
            final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
            final var patternPoints = pattern.getIdealPoints();

            // assume that pattern points are located on a 3D plane
            // (for instance Z = 0), but can be really any plane
            final var points3D = new ArrayList<Point3D>();
            for (final var patternPoint : patternPoints) {
                points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                        1.0));
            }

            // create homographies.
            // Create one random camera for each homography having a random
            // rotation and translation but all having the same intrinsic
            // parameters
            final var nHomographies = randomizer.nextInt(MIN_NUM_HOMOGRAPHIES, MAX_NUM_HOMOGRAPHIES);
            final var homographies = new ArrayList<Transformation2D>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            for (var i = 0; i < nHomographies; i++) {
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add random noise to projected points with a certain outlier
                // proportion
                final var projectedPatternPointsWithError = new ArrayList<Point2D>();
                for (final var projectedPatternPoint : projectedPatternPoints) {
                    if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
                        // outlier sample
                        final var errorX = errorRandomizer.nextDouble();
                        final var errorY = errorRandomizer.nextDouble();
                        projectedPatternPointsWithError.add(new HomogeneousPoint2D(
                                projectedPatternPoint.getInhomX() + errorX,
                                projectedPatternPoint.getInhomY() + errorY,
                                1.0));
                    } else {
                        // inlier
                        projectedPatternPointsWithError.add(projectedPatternPoint);
                    }
                }

                // estimate homography. Because a robust estimator is used,
                // probably the effect of outliers will already be removed by
                // the time the homography is obtained
                final var homographyEstimator = new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                                patternPoints, projectedPatternPointsWithError);
                // enforce a strict threshold to estimate homographies
                homographyEstimator.setThreshold(STOP_THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);
            }

            // Estimate IAC
            final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator(homographies, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setStopThreshold(STOP_THRESHOLD);

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verifyNoInteractions(listener);

            // estimate
            final var iac2 = estimator.estimate();

            assertFalse(estimator.isLocked());
            verifyEstimationNotified(estimator);
            clearInvocations(listener);

            // check that estimated iac corresponds to the initial one (up to
            // scale)
            iac.normalize();
            iac2.normalize();

            assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getB(), 0.0);
            assertEquals(0.0, iac2.getB(), 0.0);
            assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getD(), 0.0);
            assertEquals(0.0, iac2.getD(), 0.0);
            assertEquals(0.0, iac.getE(), 0.0);
            assertEquals(0.0, iac2.getE(), 0.0);
            assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), VERY_LARGE_ABSOLUTE_ERROR);

            try {
                // check intrinsic parameters
                final var intrinsic2 = iac2.getIntrinsicParameters();

                assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(0.0, intrinsic.getSkewness(), 0.0);
                assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
                assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
                assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
                assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
                assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

                horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                        - intrinsic2.getHorizontalFocalLength());
                verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                        - intrinsic2.getVerticalFocalLength());
                skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
                horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                        - intrinsic2.getHorizontalPrincipalPoint());
                verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                        - intrinsic2.getVerticalPrincipalPoint());

                avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
                avgVerticalFocalDistanceError += verticalFocalDistanceError;
                avgSkewnessError += skewnessError;
                avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
                avgVerticalPrincipalPointError += verticalPrincipalPointError;

                if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                    minHorizontalFocalDistanceError = horizontalFocalDistanceError;
                }
                if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                    minVerticalFocalDistanceError = verticalFocalDistanceError;
                }
                if (skewnessError < minSkewnessError) {
                    minSkewnessError = skewnessError;
                }
                if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                    minHorizontalPrincipalPointError = horizontalPrincipalPointError;
                }
                if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                    minVerticalPrincipalPointError = verticalPrincipalPointError;
                }

                if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                    maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
                }
                if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                    maxVerticalFocalDistanceError = verticalFocalDistanceError;
                }
                if (skewnessError > maxSkewnessError) {
                    maxSkewnessError = skewnessError;
                }
                if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                    maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
                }
                if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                    maxVerticalPrincipalPointError = verticalPrincipalPointError;
                }
                succeededAtLeastOnce = true;
                succeeded++;
            } catch (final InvalidPinholeCameraIntrinsicParametersException e) {
                failed++;
            }
            total++;
        }

        final var failedRatio = (double) failed / (double) total;
        final var succeededRatio = (double) succeeded / (double) total;

        avgHorizontalFocalDistanceError /= succeeded;
        avgVerticalFocalDistanceError /= succeeded;
        avgSkewnessError /= succeeded;
        avgHorizontalPrincipalPointError /= succeeded;
        avgVerticalPrincipalPointError /= succeeded;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgHorizontalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "Circles pattern - failed: " + failedRatio * 100.0
                + "% succeeded: " + succeededRatio * 100.0
                + "% avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: "
                + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: "
                + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: "
                + avgVerticalPrincipalPointError
                + " avg min horizontal focal distance error: "
                + minHorizontalFocalDistanceError
                + " min vertical focal distance error: "
                + minVerticalFocalDistanceError + " min skewness error: "
                + minSkewnessError + " min horizontal principal point error: "
                + minHorizontalPrincipalPointError
                + " min vertical principal point error: "
                + minVerticalPrincipalPointError
                + " max horizontal focal distance error: "
                + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: "
                + maxVerticalFocalDistanceError + " max skewness error: "
                + maxSkewnessError + " max horizontal principal point error: "
                + maxHorizontalPrincipalPointError
                + " max vertical principal point error: "
                + maxVerticalPrincipalPointError;
        Logger.getLogger(LMedSImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_CIRCLES_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_CIRCLES_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /** The conic is estimated from homographies of a QR pattern. */
    @Test
    void estimate_whenQrPattern_estimatesConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException,
            NotReadyException, RobustEstimatorException {

        var succeededAtLeastOnce = false;
        var failed = 0;
        var succeeded = 0;
        var total = 0;
        var avgHorizontalFocalDistanceError = 0.0;
        var avgVerticalFocalDistanceError = 0.0;
        var avgSkewnessError = 0.0;
        var avgHorizontalPrincipalPointError = 0.0;
        var avgVerticalPrincipalPointError = 0.0;
        var minHorizontalFocalDistanceError = Double.MAX_VALUE;
        var minVerticalFocalDistanceError = Double.MAX_VALUE;
        var minSkewnessError = Double.MAX_VALUE;
        var minHorizontalPrincipalPointError = Double.MAX_VALUE;
        var minVerticalPrincipalPointError = Double.MAX_VALUE;
        var maxHorizontalFocalDistanceError = -Double.MAX_VALUE;
        var maxVerticalFocalDistanceError = -Double.MAX_VALUE;
        var maxSkewnessError = -Double.MAX_VALUE;
        var maxHorizontalPrincipalPointError = -Double.MAX_VALUE;
        var maxVerticalPrincipalPointError = -Double.MAX_VALUE;
        double horizontalFocalDistanceError;
        double verticalFocalDistanceError;
        double skewnessError;
        double horizontalPrincipalPointError;
        double verticalPrincipalPointError;
        stubLockedAssertions();
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

            final var iac = new ImageOfAbsoluteConic(intrinsic);

            // create pattern to estimate homography
            final var pattern = Pattern2D.create(Pattern2DType.QR);
            final var patternPoints = pattern.getIdealPoints();

            // assume that pattern points are located on a 3D plane
            // (for instance Z = 0), but can be really any plane
            final var points3D = new ArrayList<Point3D>();
            for (final var patternPoint : patternPoints) {
                points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                        1.0));
            }

            // create homographies.
            // Create one random camera for each homography having a random
            // rotation and translation but all having the same intrinsic
            // parameters
            final var nHomographies = randomizer.nextInt(MIN_NUM_HOMOGRAPHIES, MAX_NUM_HOMOGRAPHIES);
            final var homographies = new ArrayList<Transformation2D>();
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            for (var i = 0; i < nHomographies; i++) {
                // rotation
                final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
                final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

                final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

                // camera center
                final var cameraCenterArray = new double[INHOM_3D_COORDS];
                randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

                // create camera with intrinsic parameters, rotation and camera
                // center
                final var camera = new PinholeCamera(intrinsic, rotation, cameraCenter);
                camera.normalize();

                // project 3D pattern points
                final var projectedPatternPoints = camera.project(points3D);

                // add random noise to projected points with a certain outlier
                // proportion
                final var projectedPatternPointsWithError = new ArrayList<Point2D>();
                for (final var projectedPatternPoint : projectedPatternPoints) {
                    if (randomizer.nextInt(0, PERCENTAGE_SCALE) < PERCENTAGE_OUTLIERS) {
                        // outlier sample
                        final var errorX = errorRandomizer.nextDouble();
                        final var errorY = errorRandomizer.nextDouble();
                        projectedPatternPointsWithError.add(new HomogeneousPoint2D(
                                projectedPatternPoint.getInhomX() + errorX,
                                projectedPatternPoint.getInhomY() + errorY,
                                1.0));
                    } else {
                        // inlier
                        projectedPatternPointsWithError.add(projectedPatternPoint);
                    }
                }

                // estimate affine homography using 3 points of qr pattern.
                // Affine homography is not robustly estimated but effect of
                // errors will be removed during robust IAC estimation
                try {
                    final var homography = new ProjectiveTransformation2D(patternPoints.get(0),
                            patternPoints.get(1), patternPoints.get(2),
                            patternPoints.get(3),
                            projectedPatternPointsWithError.get(0),
                            projectedPatternPointsWithError.get(1),
                            projectedPatternPointsWithError.get(2),
                            projectedPatternPointsWithError.get(3));
                    homographies.add(homography);
                } catch (final CoincidentPointsException ignore) {
                    // no action needed
                }
            }

            // Estimate IAC
            final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator(homographies, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setStopThreshold(STOP_THRESHOLD);

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verifyNoInteractions(listener);

            // estimate
            final var iac2 = estimator.estimate();

            assertFalse(estimator.isLocked());
            verifyEstimationNotified(estimator);
            clearInvocations(listener);

            // check that estimated iac corresponds to the initial one (up to
            // scale)
            iac.normalize();
            iac2.normalize();

            assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getB(), 0.0);
            assertEquals(0.0, iac2.getB(), 0.0);
            assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getD(), 0.0);
            assertEquals(0.0, iac2.getD(), 0.0);
            assertEquals(0.0, iac.getE(), 0.0);
            assertEquals(0.0, iac2.getE(), 0.0);
            assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), VERY_LARGE_ABSOLUTE_ERROR);

            try {
                // check intrinsic parameters
                final var intrinsic2 = iac2.getIntrinsicParameters();

                final var validHorizontalFocalLength = Math.abs(intrinsic.getHorizontalFocalLength()
                        - intrinsic2.getHorizontalFocalLength()) < 3.0 * ULTRA_LARGE_ABSOLUTE_ERROR;
                final var validVerticalFocalLength = Math.abs(intrinsic.getVerticalFocalLength()
                        - intrinsic2.getVerticalFocalLength()) < 3.0 * ULTRA_LARGE_ABSOLUTE_ERROR;
                if (validHorizontalFocalLength && validVerticalFocalLength) {
                    assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                            3.0 * ULTRA_LARGE_ABSOLUTE_ERROR);
                    assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                            3.0 * ULTRA_LARGE_ABSOLUTE_ERROR);
                    assertEquals(0.0, intrinsic.getSkewness(), 0.0);
                    assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
                    assertEquals(0.0, intrinsic.getHorizontalPrincipalPoint(), 0.0);
                    assertEquals(0.0, intrinsic2.getHorizontalPrincipalPoint(), 0.0);
                    assertEquals(0.0, intrinsic.getVerticalPrincipalPoint(), 0.0);
                    assertEquals(0.0, intrinsic2.getVerticalPrincipalPoint(), 0.0);

                    horizontalFocalDistanceError = Math.abs(intrinsic.getHorizontalFocalLength()
                            - intrinsic2.getHorizontalFocalLength());
                    verticalFocalDistanceError = Math.abs(intrinsic.getVerticalFocalLength()
                            - intrinsic2.getVerticalFocalLength());
                    skewnessError = Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness());
                    horizontalPrincipalPointError = Math.abs(intrinsic.getHorizontalPrincipalPoint()
                            - intrinsic2.getHorizontalPrincipalPoint());
                    verticalPrincipalPointError = Math.abs(intrinsic.getVerticalPrincipalPoint()
                            - intrinsic2.getVerticalPrincipalPoint());

                    avgHorizontalFocalDistanceError += horizontalFocalDistanceError;
                    avgVerticalFocalDistanceError += verticalFocalDistanceError;
                    avgSkewnessError += skewnessError;
                    avgHorizontalPrincipalPointError += horizontalPrincipalPointError;
                    avgVerticalPrincipalPointError += verticalPrincipalPointError;

                    if (horizontalFocalDistanceError < minHorizontalFocalDistanceError) {
                        minHorizontalFocalDistanceError = horizontalFocalDistanceError;
                    }
                    if (verticalFocalDistanceError < minVerticalFocalDistanceError) {
                        minVerticalFocalDistanceError = verticalFocalDistanceError;
                    }
                    if (skewnessError < minSkewnessError) {
                        minSkewnessError = skewnessError;
                    }
                    if (horizontalPrincipalPointError < minHorizontalPrincipalPointError) {
                        minHorizontalPrincipalPointError = horizontalPrincipalPointError;
                    }
                    if (verticalPrincipalPointError < minVerticalPrincipalPointError) {
                        minVerticalPrincipalPointError = verticalPrincipalPointError;
                    }

                    if (horizontalFocalDistanceError > maxHorizontalFocalDistanceError) {
                        maxHorizontalFocalDistanceError = horizontalFocalDistanceError;
                    }
                    if (verticalFocalDistanceError > maxVerticalFocalDistanceError) {
                        maxVerticalFocalDistanceError = verticalFocalDistanceError;
                    }
                    if (skewnessError > maxSkewnessError) {
                        maxSkewnessError = skewnessError;
                    }
                    if (horizontalPrincipalPointError > maxHorizontalPrincipalPointError) {
                        maxHorizontalPrincipalPointError = horizontalPrincipalPointError;
                    }
                    if (verticalPrincipalPointError > maxVerticalPrincipalPointError) {
                        maxVerticalPrincipalPointError = verticalPrincipalPointError;
                    }
                    succeededAtLeastOnce = true;
                    succeeded++;
                } else {
                    failed++;
                }
            } catch (final InvalidPinholeCameraIntrinsicParametersException e) {
                failed++;
            }
            total++;
        }

        final var failedRatio = (double) failed / (double) total;
        final var succeededRatio = (double) succeeded / (double) total;

        avgHorizontalFocalDistanceError /= total;
        avgVerticalFocalDistanceError /= total;
        avgSkewnessError /= total;
        avgHorizontalPrincipalPointError /= total;
        avgVerticalPrincipalPointError /= total;

        // check that average error of intrinsic parameters is small enough
        assertEquals(0.0, avgHorizontalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, VERY_LARGE_ABSOLUTE_ERROR);

        final var msg = "QR pattern - failed: " + failedRatio * 100.0
                + "% succeeded: " + succeededRatio * 100.0
                + "% avg horizontal focal distance error: "
                + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: "
                + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: "
                + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: "
                + avgVerticalPrincipalPointError
                + " avg min horizontal focal distance error: "
                + minHorizontalFocalDistanceError
                + " min vertical focal distance error: "
                + minVerticalFocalDistanceError + " min skewness error: "
                + minSkewnessError + " min horizontal principal point error: "
                + minHorizontalPrincipalPointError
                + " min vertical principal point error: "
                + minVerticalPrincipalPointError
                + " max horizontal focal distance error: "
                + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: "
                + maxVerticalFocalDistanceError + " max skewness error: "
                + maxSkewnessError + " max horizontal principal point error: "
                + maxHorizontalPrincipalPointError
                + " max vertical principal point error: "
                + maxVerticalPrincipalPointError;
        Logger.getLogger(LMedSImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_QR_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_QR_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /** The conic is estimated from points sampled with a real device. */
    @Test
    void estimate_whenRealData_estimatesConic() throws CoincidentPointsException, LockedException, NotReadyException,
            RobustEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        // For a QR pattern, assuming zero skewness, equal focal lengths and
        // principal point at origin on a nexus 5 device
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        final var patternPoints = pattern.getIdealPoints();
        
        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 774.5, 1084.5 | 6.5, -60.5
        Point[1] = 791.5, 840.0 | 23.5, 184.0
        Point[2] = 1037.5, 854.0 | 269.5, 170.0
        Point[3] = 999.0, 1074.0 | 231.0, -50.0        
        */
        final var sampledPoints1 = new ArrayList<Point2D>();
        sampledPoints1.add(new InhomogeneousPoint2D(6.5, -60.5));
        sampledPoints1.add(new InhomogeneousPoint2D(23.5, 184.0));
        sampledPoints1.add(new InhomogeneousPoint2D(269.5, 170.0));
        sampledPoints1.add(new InhomogeneousPoint2D(231.0, -50.0));
        
        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 382.5, 701.5 | -385.5, 322.5
        Point[1] = 351.0, 473.5 | -417.0, 550.5
        Point[2] = 585.0, 451.5 | -183.0, 572.5
        Point[3] = 592.0, 653.5 | -176.0, 370.5
        */
        final var sampledPoints2 = new ArrayList<Point2D>();
        sampledPoints2.add(new InhomogeneousPoint2D(-385.5, 322.5));
        sampledPoints2.add(new InhomogeneousPoint2D(-417.0, 550.5));
        sampledPoints2.add(new InhomogeneousPoint2D(-183.0, 572.5));
        sampledPoints2.add(new InhomogeneousPoint2D(-176.0, 370.5));

        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 988.0, 486.5 | 220.0, 537.5
        Point[1] = 1028.5, 278.5 | 260.5, 745.5
        Point[2] = 1241.0, 316.5 | 473.0, 707.5
        Point[3] = 1185.5, 498.5 | 417.5, 525.5
        */
        final var sampledPoints3 = new ArrayList<Point2D>();
        sampledPoints3.add(new InhomogeneousPoint2D(220.0, 537.5));
        sampledPoints3.add(new InhomogeneousPoint2D(260.5, 745.5));
        sampledPoints3.add(new InhomogeneousPoint2D(473.0, 707.5));
        sampledPoints3.add(new InhomogeneousPoint2D(417.5, 525.5));
        
        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 576.0, 1404.4166 | -192.0, -380.4166259765625
        Point[1] = 544.5, 1151.5 | -223.5, -127.5
        Point[2] = 792.0, 1117.5 | 24.0, -93.5
        Point[3] = 798.5, 1347.0 | 30.5, -323.0
        */
        final var sampledPoints4 = new ArrayList<Point2D>();
        sampledPoints4.add(new InhomogeneousPoint2D(-192.0, -380.4166259765625));
        sampledPoints4.add(new InhomogeneousPoint2D(-223.5, -127.5));
        sampledPoints4.add(new InhomogeneousPoint2D(24.0, -93.5));
        sampledPoints4.add(new InhomogeneousPoint2D(30.5, -323.0));

        /*
        Sampled data (before and after centering coordinates and setting correct y-axis
        direction)
        Point[0] = 913.5, 1596.0 | 145.5, -572.0
        Point[1] = 939.5, 1360.7 | 171.5, -336.699951171875
        Point[2] = 1170.5, 1391.0 | 402.5, -367.0
        Point[3] = 1126.5, 1600.5 | 358.5, -576.5 
        */
        final var sampledPoints5 = new ArrayList<Point2D>();
        sampledPoints5.add(new InhomogeneousPoint2D(145.5, -572.0));
        sampledPoints5.add(new InhomogeneousPoint2D(171.5, -336.699951171875));
        sampledPoints5.add(new InhomogeneousPoint2D(402.5, -367.0));
        sampledPoints5.add(new InhomogeneousPoint2D(358.5, -576.5));

        // obtain homographies
        final var homography1 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints1.get(0), sampledPoints1.get(1),
                sampledPoints1.get(2), sampledPoints1.get(3));

        final var homography2 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints2.get(0), sampledPoints2.get(1),
                sampledPoints2.get(2), sampledPoints2.get(3));

        final var homography3 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints3.get(0), sampledPoints3.get(1),
                sampledPoints3.get(2), sampledPoints3.get(3));

        final var homography4 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints4.get(0), sampledPoints4.get(1),
                sampledPoints4.get(2), sampledPoints4.get(3));

        final var homography5 = new ProjectiveTransformation2D(
                patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3),
                sampledPoints5.get(0), sampledPoints5.get(1),
                sampledPoints5.get(2), sampledPoints5.get(3));

        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(homography1);
        homographies.add(homography2);
        homographies.add(homography3);
        homographies.add(homography4);
        homographies.add(homography5);

        stubLockedAssertions();

        // estimate IAC
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator(homographies, listener);
        estimator.setZeroSkewness(true);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(true);
        estimator.setFocalDistanceAspectRatio(1.0);
        estimator.setStopThreshold(STOP_THRESHOLD);

        // check initial state
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        verifyNoInteractions(listener);

        // estimate
        final var iac = estimator.estimate();

        assertFalse(estimator.isLocked());
        verifyEstimationNotified(estimator);

        // obtain intrinsic parameters
        final var intrinsic = iac.getIntrinsicParameters();

        assertNotNull(intrinsic);

        final var horizontalFocalLength = intrinsic.getHorizontalFocalLength();
        final var verticalFocalLength = intrinsic.getVerticalFocalLength();
        final var skewness = intrinsic.getSkewness();
        final var horizontalPrincipalPoint = intrinsic.getHorizontalPrincipalPoint();
        final var verticalPrincipalPoint = intrinsic.getVerticalPrincipalPoint();
        assertTrue(horizontalFocalLength > 0);
        assertTrue(verticalFocalLength > 0);
        assertEquals(horizontalFocalLength, verticalFocalLength, ABSOLUTE_ERROR);
        assertEquals(0.0, skewness, 0.0);
        assertEquals(0.0, horizontalPrincipalPoint, 0.0);
        assertEquals(0.0, verticalPrincipalPoint, 0.0);

        final var msg = "Real data focal length: " + horizontalFocalLength;
        Logger.getLogger(LMedSImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);
    }

    /** Two estimations using the same seed give exactly the same result. */
    @Test
    void estimate_whenSameSeed_returnsSameResult()
            throws AlgebraException, InvalidPinholeCameraIntrinsicParametersException,
            LockedException, NotReadyException, RobustEstimatorException {
        final var homographies = createSeededHomographies(new Random(SIMULATION_SEED));

        stubLockedAssertions();

        // without a seed estimations might differ, with the same seed they must be exactly the same
        final var iac1 = estimateWithSeed(homographies);
        final var iterations1 = countNotifiedIterations();
        clearInvocations(listener);

        final var iac2 = estimateWithSeed(homographies);
        final var iterations2 = countNotifiedIterations();
        clearInvocations(listener);

        assertTrue(iterations1 > 0);
        assertEquals(iterations1, iterations2);
        assertEquals(iac1.getA(), iac2.getA(), 0.0);
        assertEquals(iac1.getB(), iac2.getB(), 0.0);
        assertEquals(iac1.getC(), iac2.getC(), 0.0);
        assertEquals(iac1.getD(), iac2.getD(), 0.0);
        assertEquals(iac1.getE(), iac2.getE(), 0.0);
        assertEquals(iac1.getF(), iac2.getF(), 0.0);
    }

    /** Checks that the covariance of the estimate is computed from the covariances of the homographies. */
    @Test
    void estimate_whenInputCovariances_returnsCovariance() throws Exception {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator();
        HomographyCovarianceScene.configure(estimator, HomographyCovarianceScene.addNoise(
                HomographyCovarianceScene.createHomographies(NUM_COVARIANCE_VIEWS), 0));
        estimator.setSeed(COVARIANCE_ESTIMATION_SEED);
        estimator.setCovariances(HomographyCovarianceScene.createCovariances(NUM_COVARIANCE_VIEWS));

        assertNotNull(estimator.estimate());

        final var covariance = estimator.getIntrinsicParametersCovariance();
        assertNotNull(covariance);
        assertTrue(covariance.getElementAt(0, 0) > 0.0);
        assertTrue(covariance.getElementAt(1, 1) > 0.0);
        assertNull(estimator.getInliers());
    }

    /**
     * Checks the values that do not depend on the arguments of the constructor.
     *
     * @param estimator estimator just built.
     */
    private static void assertDefaultValues(final LMedSImageOfAbsoluteConicRobustEstimator estimator) {
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertNull(estimator.getQualityScores());
        assertEquals(LMedSImageOfAbsoluteConicRobustEstimator.DEFAULT_STOP_THRESHOLD, estimator.getStopThreshold(),
                0.0);
        assertEquals(RobustEstimatorMethod.LMEDS, estimator.getMethod());
    }

    /**
     * Creates a list holding a single identity homography.
     *
     * @return the list of homographies.
     */
    private static List<Transformation2D> createIdentityHomographies() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());
        return homographies;
    }

    /**
     * Makes every callback of the listener check that the notifying estimator is locked.
     */
    private void stubLockedAssertions() {
        final Answer<Void> answer = invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        };
        doAnswer(answer).when(listener).onEstimateStart(any());
        doAnswer(answer).when(listener).onEstimateEnd(any());
        doAnswer(answer).when(listener).onEstimateNextIteration(any(), anyInt());
        // progress changes might not be notified when the estimation finishes quickly
        lenient().doAnswer(answer).when(listener).onEstimateProgressChange(any(), anyFloat());
    }

    /**
     * Checks that an estimator that is running cannot be modified nor run again.
     *
     * @param estimator running estimator.
     */
    private void assertLocked(final LMedSImageOfAbsoluteConicRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setConfidence(NEW_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setHomographies(null));
        assertThrows(LockedException.class, () -> estimator.setListener(listener));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(NEW_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setPrincipalPointAtOrigin(true));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(NEW_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setStopThreshold(LOCKED_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setZeroSkewness(true));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }

    /**
     * Verifies the notifications of a single successful estimation.
     *
     * @param estimator estimator that has been run.
     */
    private void verifyEstimationNotified(final LMedSImageOfAbsoluteConicRobustEstimator estimator) {
        verify(listener).onEstimateStart(estimator);
        verify(listener).onEstimateEnd(estimator);
        verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
    }

    /**
     * Counts the iterations notified to the listener since its invocations were last cleared.
     *
     * @return number of notified iterations.
     */
    private long countNotifiedIterations() {
        return mockingDetails(listener).getInvocations().stream()
                .filter(invocation -> "onEstimateNextIteration".equals(invocation.getMethod().getName()))
                .count();
    }

    /**
     * Estimates the conic using the estimation seed.
     *
     * @param homographies homographies to estimate the conic from.
     * @return the estimated conic.
     * @throws LockedException          if the estimator is locked.
     * @throws NotReadyException        if the estimator is not ready.
     * @throws RobustEstimatorException if estimation fails.
     */
    private ImageOfAbsoluteConic estimateWithSeed(
            final List<Transformation2D> homographies)
            throws LockedException, NotReadyException, RobustEstimatorException {
        final var estimator = new LMedSImageOfAbsoluteConicRobustEstimator(homographies, listener);
        estimator.setZeroSkewness(true);
        // principal point is estimated too, so minimal samples have more than one homography
        estimator.setPrincipalPointAtOrigin(false);
        estimator.setStopThreshold(STOP_THRESHOLD);
        estimator.setSeed(ESTIMATION_SEED);

        return estimator.estimate();
    }

    /**
     * Creates noisy homographies of a plane seen by random cameras, some of them being outliers.
     *
     * @param random source of randomness.
     * @return the homographies.
     * @throws AlgebraException                                if a homography cannot be built.
     * @throws InvalidPinholeCameraIntrinsicParametersException if intrinsic parameters are invalid.
     */
    private static List<Transformation2D> createSeededHomographies(final Random random)
            throws AlgebraException, InvalidPinholeCameraIntrinsicParametersException {
        final var randomizer = new UniformRandomizer(random);
        final var noiseRandomizer = new GaussianRandomizer(random, 0.0, HOMOGRAPHY_NOISE);

        final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, 0.0, 0.0, 0.0);

        final var homographies = new ArrayList<Transformation2D>();
        for (var i = 0; i < NUM_SEEDED_HOMOGRAPHIES; i++) {
            final var alphaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var rotation = new MatrixRotation3D(alphaEuler, betaEuler, gammaEuler);

            final var cameraCenterArray = new double[INHOM_3D_COORDS];
            randomizer.fill(cameraCenterArray, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            final var cameraCenter = new InhomogeneousPoint3D(cameraCenterArray);

            // outliers are generated by a camera having different (non-square) focal distances
            final var outlier = randomizer.nextInt(0, PERCENTAGE_SCALE) < SEEDED_PERCENTAGE_OUTLIERS;
            final PinholeCameraIntrinsicParameters cameraIntrinsic;
            if (outlier) {
                cameraIntrinsic = new PinholeCameraIntrinsicParameters(
                        focalLength * randomizer.nextDouble(1.5, 2.0), focalLength, 0.0, 0.0, 0.0);
            } else {
                cameraIntrinsic = intrinsic;
            }

            final var camera = new PinholeCamera(cameraIntrinsic, rotation, cameraCenter);
            camera.normalize();

            // homography of the plane Z = 0 is made of the 1st, 2nd and 4th columns of the camera matrix
            final var cameraMatrix = camera.getInternalMatrix();
            final var homographyMatrix = new Matrix(3, 3);
            for (var row = 0; row < HOMOGRAPHY_ROWS; row++) {
                homographyMatrix.setElementAt(row, 0, cameraMatrix.getElementAt(row, 0) + noiseRandomizer.nextDouble());
                homographyMatrix.setElementAt(row, 1, cameraMatrix.getElementAt(row, 1) + noiseRandomizer.nextDouble());
                homographyMatrix.setElementAt(row, 2, cameraMatrix.getElementAt(row, 3) + noiseRandomizer.nextDouble());
            }
            homographies.add(new ProjectiveTransformation2D(homographyMatrix));
        }

        return homographies;
    }
}
