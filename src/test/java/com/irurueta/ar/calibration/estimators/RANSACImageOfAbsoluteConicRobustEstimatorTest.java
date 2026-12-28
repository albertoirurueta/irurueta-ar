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

/** Unit tests of {@link RANSACImageOfAbsoluteConicRobustEstimator}. */
@ExtendWith(MockitoExtension.class)
class RANSACImageOfAbsoluteConicRobustEstimatorTest {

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

    /** Minimum number of simulated homographies. */
    private static final int MIN_NUM_HOMOGRAPHIES = 100;

    /** Maximum number of simulated homographies. */
    private static final int MAX_NUM_HOMOGRAPHIES = 500;

    /** Threshold of the robust estimators. */
    private static final double THRESHOLD = 1e-9;

    /** Threshold used with real data. */
    private static final double LARGE_THRESHOLD = 1e-8;

    /** Number of repetitions of the estimations on simulated data. */
    private static final int TIMES = 50;

    /** Percentage of projected points that are outliers. */
    private static final int PERCENTAGE_OUTLIERS = 20;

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
    private static final int COVARIANCE_VIEWS = 6;

    /** Number of views used to check the refinement. */
    private static final int REFINEMENT_VIEWS = 20;

    /** Number of repetitions of the estimations used to measure the spread of the focal length. */
    private static final int REPETITIONS = 50;

    /** Seed of the estimator used to check covariances. */
    private static final long COVARIANCE_ESTIMATION_SEED = 1L;

    /**
     * Threshold small enough so that only homographies solved exactly by a subset are its inliers. Hence, every subset
     * has the same number of inliers and the first one wins whatever the noise is.
     * <p>
     * Without refinement the covariance only describes the winning subset, so the spread test of the unrefined
     * estimator only holds when the same subset wins in every repetition. With the default threshold (1e-6) another
     * subset can win, and the ratio between the predicted and the observed deviations was measured at 1.30 to 1.40
     * with one estimator seed and up to 8.0 with another, outside the accepted limits. The refined estimator is
     * checked with the default threshold by
     * {@link #estimate_whenResultRefined_returnsCovarianceMatchingSpread()}.
     */
    private static final double SUBSET_THRESHOLD = 1e-12;

    /** Factor applied to the homographies to check that the covariance does not depend on their scale. */
    private static final double HOMOGRAPHY_SCALE = 250.0;

    /** Error allowed between covariances obtained in two scales, relative to the variance of the focal length. */
    private static final double SCALE_RELATIVE_ERROR = 1e-4;

    /** Minimum ratio between the predicted and the observed deviations. */
    private static final double MIN_DEVIATION_RATIO = 0.7;

    /** Maximum ratio between the predicted and the observed deviations. */
    private static final double MAX_DEVIATION_RATIO = 1.4;

    /** Horizontal focal length of the camera of the outlier homography. */
    private static final double OUTLIER_FOCAL_LENGTH = 12.0;

    /** Vertical focal length of the camera of the outlier homography. */
    private static final double OUTLIER_VERTICAL_FOCAL_LENGTH = 3.0;

    /** Seed of the pose of the outlier homography. */
    private static final long OUTLIER_SEED = 5L;

    /** Listener notified by the estimators under test. */
    @Mock
    private ImageOfAbsoluteConicRobustEstimatorListener listener;

    /** Constructor without arguments sets default values. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertDefaultValues(estimator);
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertNull(estimator.getHomographies());
        assertFalse(estimator.isReady());
    }

    /** Constructor with a listener sets the listener and default values. */
    @Test
    void constructor_whenListenerProvided_setsListener() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(listener);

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
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(homographies);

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
                () -> new RANSACImageOfAbsoluteConicRobustEstimator((List<Transformation2D>) null));
    }

    /** Constructor rejects empty homographies. */
    @Test
    void constructor_whenHomographiesAreEmpty_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class,
                () -> new RANSACImageOfAbsoluteConicRobustEstimator(emptyHomographies));
    }

    /** Constructor with homographies and a listener sets both. */
    @Test
    void constructor_whenHomographiesAndListenerProvided_setsBoth() {
        final var homographies = createIdentityHomographies();
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(homographies, listener);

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
                () -> new RANSACImageOfAbsoluteConicRobustEstimator((List<Transformation2D>) null, listener));
    }

    /** Constructor with a listener rejects empty homographies. */
    @Test
    void constructor_whenEmptyHomographiesAndListener_throwsIllegalArgumentException() {
        final var emptyHomographies = new ArrayList<Transformation2D>();
        assertThrows(IllegalArgumentException.class,
                () -> new RANSACImageOfAbsoluteConicRobustEstimator(emptyHomographies, listener));
    }

    /** The default threshold is returned. */
    @Test
    void getThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(RANSACImageOfAbsoluteConicRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /** A valid threshold is stored. */
    @Test
    void setThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setThreshold(1.0);

        assertEquals(1.0, estimator.getThreshold(), 0.0);
    }

    /** A zero threshold is rejected. */
    @Test
    void setThreshold_whenZero_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    /** The default zero skewness flag is returned. */
    @Test
    void isZeroSkewness_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
    }

    /** The zero skewness flag is stored. */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setZeroSkewness(!ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS);

        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
    }

    /** The default principal point at origin flag is returned. */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /** The principal point at origin flag is stored. */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setPrincipalPointAtOrigin(!ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN);

        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /** The default known aspect ratio flag is returned. */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /** The known aspect ratio flag is stored. */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setFocalDistanceAspectRatioKnown(
                !ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN);

        assertEquals(!ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /** The default focal distance aspect ratio is returned. */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /** A valid focal distance aspect ratio is stored. */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setFocalDistanceAspectRatio(NEW_ASPECT_RATIO);

        assertEquals(NEW_ASPECT_RATIO, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /** A zero focal distance aspect ratio is rejected. */
    @Test
    void setFocalDistanceAspectRatio_whenZero_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setFocalDistanceAspectRatio(0.0));
    }

    /** No listener is set by default. */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
    }

    /** A listener is stored. */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /** The default progress delta is returned. */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(),
                0.0);
    }

    /** A valid progress delta is stored. */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setProgressDelta(NEW_PROGRESS_DELTA);

        assertEquals(NEW_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /** A negative progress delta is rejected. */
    @Test
    void setProgressDelta_whenNegative_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
    }

    /** A progress delta above one is rejected. */
    @Test
    void setProgressDelta_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /** The default confidence is returned. */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(),
                0.0);
    }

    /** A valid confidence is stored. */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setConfidence(NEW_CONFIDENCE);

        assertEquals(NEW_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /** A negative confidence is rejected. */
    @Test
    void setConfidence_whenNegative_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
    }

    /** A confidence above one is rejected. */
    @Test
    void setConfidence_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /** The default maximum number of iterations is returned. */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertEquals(ImageOfAbsoluteConicRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /** A valid maximum number of iterations is stored. */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setMaxIterations(NEW_MAX_ITERATIONS);

        assertEquals(NEW_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /** A zero maximum number of iterations is rejected. */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /** No seed is set by default. */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getSeed());
    }

    /** A seed is stored. */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        estimator.setSeed(NEW_SEED);

        assertEquals(NEW_SEED, estimator.getSeed());
    }

    /** A null seed removes the previous one. */
    @Test
    void setSeed_whenNull_removesSeed() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();
        estimator.setSeed(NEW_SEED);

        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    /** No homographies are set by default, so the estimator is not ready. */
    @Test
    void getHomographies_whenDefault_returnsNull() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getHomographies());
        assertFalse(estimator.isReady());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
    }

    /** Homographies are stored and make the estimator ready. */
    @Test
    void setHomographies_whenValid_updatesValue() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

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
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(null));
    }

    /** Empty homographies are rejected. */
    @Test
    void setHomographies_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();
        final var emptyHomographies = new ArrayList<Transformation2D>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(emptyHomographies));
    }

    /** No quality scores are available by default. */
    @Test
    void getQualityScores_whenDefault_returnsNull() {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

        assertNull(estimator.getQualityScores());
    }

    /** Quality scores are ignored by this estimator. */
    @Test
    void setQualityScores_whenProvided_ignoresThem() throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();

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
                homographyEstimator.setThreshold(THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);
            }

            // Estimate IAC
            final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(homographies, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setThreshold(THRESHOLD);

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
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(RANSACImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_CIRCLES_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_CIRCLES_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /** The conic is estimated from points sampled with a real device. */
    @Test
    void estimate_whenRealData_estimatesConic() throws CoincidentPointsException, LockedException, NotReadyException,
            RobustEstimatorException, InvalidPinholeCameraIntrinsicParametersException {
        //For a QR pattern, assuming zero skewness, equal focal lengths and
        //principal point at origin on a nexus 5 device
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

        //obtain homographies
        final var homography1 = new ProjectiveTransformation2D(patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3), sampledPoints1.get(0), sampledPoints1.get(1),
                sampledPoints1.get(2), sampledPoints1.get(3));

        final var homography2 = new ProjectiveTransformation2D(patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3), sampledPoints2.get(0), sampledPoints2.get(1),
                sampledPoints2.get(2), sampledPoints2.get(3));

        final var homography3 = new ProjectiveTransformation2D(patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3), sampledPoints3.get(0), sampledPoints3.get(1),
                sampledPoints3.get(2), sampledPoints3.get(3));

        final var homography4 = new ProjectiveTransformation2D(patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3), sampledPoints4.get(0), sampledPoints4.get(1),
                sampledPoints4.get(2), sampledPoints4.get(3));

        final var homography5 = new ProjectiveTransformation2D(patternPoints.get(0), patternPoints.get(1),
                patternPoints.get(2), patternPoints.get(3), sampledPoints5.get(0), sampledPoints5.get(1),
                sampledPoints5.get(2), sampledPoints5.get(3));

        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(homography1);
        homographies.add(homography2);
        homographies.add(homography3);
        homographies.add(homography4);
        homographies.add(homography5);

        stubLockedAssertions();

        //estimate IAC
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(homographies, listener);
        estimator.setZeroSkewness(true);
        estimator.setPrincipalPointAtOrigin(true);
        estimator.setFocalDistanceAspectRatioKnown(true);
        estimator.setFocalDistanceAspectRatio(1.0);
        estimator.setThreshold(LARGE_THRESHOLD);

        //check initial state
        assertFalse(estimator.isLocked());
        assertTrue(estimator.isReady());
        verifyNoInteractions(listener);

        //estimate
        final var iac = estimator.estimate();

        assertFalse(estimator.isLocked());
        verifyEstimationNotified(estimator);

        //obtain intrinsic parameters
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
        Logger.getLogger(RANSACImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);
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
                    final var homography = new ProjectiveTransformation2D(patternPoints.get(0), patternPoints.get(1),
                            patternPoints.get(2), patternPoints.get(3), projectedPatternPointsWithError.get(0),
                            projectedPatternPointsWithError.get(1), projectedPatternPointsWithError.get(2),
                            projectedPatternPointsWithError.get(3));
                    homographies.add(homography);
                } catch (final CoincidentPointsException ignore) {
                    // if points are coincident, they cannot be used to estimate
                    // an affine homography
                }
            }

            // Estimate IAC
            final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(homographies, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setThreshold(THRESHOLD);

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
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " avg min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(RANSACImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_QR_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_QR_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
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

    /**
     * Checks that the predicted standard deviation of the focal lengths matches the one observed when noise is added
     * to the homographies and the same subset wins.
     */
    @Test
    void estimate_whenInputCovariances_returnsCovarianceMatchingSpread() throws Exception {
        assertCovarianceMatchesSpread(COVARIANCE_VIEWS, false);
    }

    /** Checks that without covariances there is no covariance and the estimate is not changed by them. */
    @Test
    void estimate_whenNoInputCovariances_returnsNoCovariance() throws Exception {
        final var homographies = HomographyCovarianceScene.addNoise(
                HomographyCovarianceScene.createHomographies(COVARIANCE_VIEWS), 0);
        final var estimator = createCovarianceEstimator(homographies, false);
        estimator.setCovariances(HomographyCovarianceScene.createCovariances(COVARIANCE_VIEWS));
        final var expected = estimator.estimate();
        assertNotNull(estimator.getIntrinsicParametersCovariance());

        estimator.setCovariances(null);
        final var iac = estimator.estimate();

        assertNull(estimator.getIntrinsicParametersCovariance());
        assertSameConic(expected, iac);

        final var covariances = HomographyCovarianceScene.createCovariances(COVARIANCE_VIEWS);
        covariances.set(1, null);
        estimator.setCovariances(covariances);
        assertSameConic(expected, estimator.estimate());
        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /** Checks that covariances of a wrong size are rejected. */
    @Test
    void setCovariances_whenWrongSize_throwsIllegalArgumentException() throws Exception {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();
        final var covariances = List.of(Matrix.identity(HomographyCovarianceScene.COVARIANCE_SIZE - 1,
                HomographyCovarianceScene.COVARIANCE_SIZE - 1));

        assertThrows(IllegalArgumentException.class, () -> estimator.setCovariances(covariances));
        assertNull(estimator.getCovariances());
    }

    /** Checks that the refinement reduces the spread of the estimated focal length. */
    @Test
    void estimate_whenResultRefined_reducesSpread() throws Exception {
        final var exact = HomographyCovarianceScene.createHomographies(REFINEMENT_VIEWS);
        final var focalLengths = new double[2][REPETITIONS];
        for (var seed = 0; seed < REPETITIONS; seed++) {
            for (var i = 0; i < focalLengths.length; i++) {
                final var estimator = createCovarianceEstimator(
                        HomographyCovarianceScene.addNoise(exact, seed), i == 1);
                focalLengths[i][seed] = estimator.estimate().getIntrinsicParameters().getHorizontalFocalLength();
            }
        }

        final var robustDeviation = HomographyCovarianceScene.standardDeviation(focalLengths[0]);
        final var refinedDeviation = HomographyCovarianceScene.standardDeviation(focalLengths[1]);
        final var msg = "Robust deviation: " + robustDeviation + ", refined deviation: " + refinedDeviation;
        Logger.getLogger(RANSACImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);
        assertTrue(refinedDeviation < robustDeviation, msg);
    }

    /** Checks that the covariance of the refined result matches the observed spread. */
    @Test
    void estimate_whenResultRefined_returnsCovarianceMatchingSpread() throws Exception {
        assertCovarianceMatchesSpread(REFINEMENT_VIEWS, true);
    }

    /**
     * Checks that the covariance does not change when the homographies and their covariances are given in another
     * scale, whether the result is refined or not.
     */
    @Test
    void estimate_whenHomographiesInAnotherScale_returnsSameCovariance() throws Exception {
        for (final var refined : new boolean[]{false, true}) {
            final var expected = covarianceInScale(1.0, refined);
            final var actual = covarianceInScale(HOMOGRAPHY_SCALE, refined);

            assertNotNull(expected);
            assertNotNull(actual);
            for (var i = 0; i < expected.getRows(); i++) {
                for (var j = 0; j < expected.getColumns(); j++) {
                    assertEquals(expected.getElementAt(i, j), actual.getElementAt(i, j),
                            SCALE_RELATIVE_ERROR * Math.abs(expected.getElementAt(0, 0)));
                }
            }
        }
    }

    /** Checks that a homography far from the others is not used by the refinement. */
    @Test
    void estimate_whenResultRefinedAndFarHomography_excludesItFromInliers() throws Exception {
        final var homographies = HomographyCovarianceScene.addNoise(
                HomographyCovarianceScene.createHomographies(REFINEMENT_VIEWS), 0);
        homographies.add(HomographyCovarianceScene.createHomography(new Random(OUTLIER_SEED), OUTLIER_FOCAL_LENGTH,
                OUTLIER_VERTICAL_FOCAL_LENGTH));
        final var estimator = createCovarianceEstimator(homographies, true);

        final var intrinsic = estimator.estimate().getIntrinsicParameters();

        final var inliers = estimator.getInliers();
        assertNotNull(inliers);
        assertFalse(inliers.get(REFINEMENT_VIEWS));
        assertTrue(inliers.cardinality() > REFINEMENT_VIEWS / 2);
        assertEquals(HomographyCovarianceScene.FOCAL_LENGTH, intrinsic.getHorizontalFocalLength(),
                VERY_LARGE_ABSOLUTE_ERROR);
        assertNull(estimator.getIntrinsicParametersCovariance());
    }

    /** Checks that disabling the refinement gives the same results as by default. */
    @Test
    void estimate_whenRefinementDisabled_returnsRobustResult() throws Exception {
        final var homographies = HomographyCovarianceScene.addNoise(
                HomographyCovarianceScene.createHomographies(REFINEMENT_VIEWS), 0);
        final var estimator = createCovarianceEstimator(homographies, false);
        final var expected = estimator.estimate();

        estimator.setResultRefined(true);
        estimator.estimate();
        assertNotNull(estimator.getInliers());
        estimator.setResultRefined(false);
        final var iac = estimator.estimate();

        assertNull(estimator.getInliers());
        assertSameConic(expected, iac);
    }

    /** Checks that the robust result is returned when the refinement cannot be fitted. */
    @Test
    void estimate_whenRefinementFails_returnsRobustResult() throws Exception {
        // residuals of the invalid homographies make their median invalid too, hence there are no inliers
        final var nan = new ProjectiveTransformation2D();
        final var matrix = new Matrix(HOMOGRAPHY_ROWS, HOMOGRAPHY_ROWS);
        matrix.initialize(Double.NaN);
        nan.setT(matrix);
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(HomographyCovarianceScene.createHomography(new Random(0),
                HomographyCovarianceScene.FOCAL_LENGTH, HomographyCovarianceScene.FOCAL_LENGTH));
        homographies.add(nan);
        homographies.add(nan);
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(homographies);
        estimator.setSeed(COVARIANCE_ESTIMATION_SEED);
        final var expected = estimator.estimate();

        estimator.setResultRefined(true);
        final var iac = estimator.estimate();

        assertNull(estimator.getInliers());
        assertSameConic(expected, iac);
    }

    /**
     * Checks the values that do not depend on the arguments of the constructor.
     *
     * @param estimator estimator just built.
     */
    private static void assertDefaultValues(final RANSACImageOfAbsoluteConicRobustEstimator estimator) {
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
        assertEquals(RANSACImageOfAbsoluteConicRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.RANSAC, estimator.getMethod());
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
     * Checks that the predicted standard deviation of both focal lengths matches the one observed when noise is added
     * to the homographies.
     *
     * @param views   number of homographies.
     * @param refined true to refine the result.
     * @throws Exception if the estimation fails.
     */
    private static void assertCovarianceMatchesSpread(final int views, final boolean refined) throws Exception {
        final var exact = HomographyCovarianceScene.createHomographies(views);
        final var covariances = HomographyCovarianceScene.createCovariances(views);

        final var focalLengths = new double[2][REPETITIONS];
        final var variances = new double[2];
        for (var seed = 0; seed < REPETITIONS; seed++) {
            final var estimator = createCovarianceEstimator(
                    HomographyCovarianceScene.addNoise(exact, seed), refined);
            estimator.setCovariances(covariances);
            if (!refined) {
                // the spread of the robust result is only the one of a solution when the same subset always wins
                estimator.setThreshold(SUBSET_THRESHOLD);
            }

            final var intrinsic = estimator.estimate().getIntrinsicParameters();
            final var covariance = estimator.getIntrinsicParametersCovariance();

            assertNotNull(covariance);
            focalLengths[0][seed] = intrinsic.getHorizontalFocalLength();
            focalLengths[1][seed] = intrinsic.getVerticalFocalLength();
            variances[0] += covariance.getElementAt(0, 0) / REPETITIONS;
            variances[1] += covariance.getElementAt(1, 1) / REPETITIONS;
        }

        for (var i = 0; i < focalLengths.length; i++) {
            final var ratio = Math.sqrt(variances[i])
                    / HomographyCovarianceScene.standardDeviation(focalLengths[i]);

            final var msg = "Refined " + refined + ", predicted / observed deviation of focal length " + i + ": "
                    + ratio;
            Logger.getLogger(RANSACImageOfAbsoluteConicRobustEstimatorTest.class.getName()).log(Level.INFO, msg);
            assertTrue(ratio > MIN_DEVIATION_RATIO && ratio < MAX_DEVIATION_RATIO, msg);
        }
    }

    /**
     * Estimates the covariance of the intrinsic parameters with the homographies of the scene multiplied by a
     * factor, and their covariances by its square, which describes the same uncertainty.
     *
     * @param scale   factor of the homographies.
     * @param refined true to refine the result.
     * @return covariance of the intrinsic parameters.
     * @throws Exception if estimation fails.
     */
    private static Matrix covarianceInScale(final double scale, final boolean refined) throws Exception {
        final var homographies = new ArrayList<Transformation2D>();
        for (final var homography : HomographyCovarianceScene.addNoise(
                HomographyCovarianceScene.createHomographies(REFINEMENT_VIEWS), 0)) {
            final var matrix = homography.asMatrix();
            matrix.multiplyByScalar(scale);
            // the matrix is set afterwards because the constructor taking a matrix normalizes it
            final var scaled = new ProjectiveTransformation2D();
            scaled.setT(matrix);
            homographies.add(scaled);
        }
        final var covariances = HomographyCovarianceScene.createCovariances(homographies.size());
        for (final var covariance : covariances) {
            covariance.multiplyByScalar(scale * scale);
        }

        final var estimator = createCovarianceEstimator(homographies, refined);
        estimator.setCovariances(covariances);
        estimator.estimate();
        return estimator.getIntrinsicParametersCovariance();
    }

    /**
     * Creates the estimator used to check covariances.
     *
     * @param homographies homographies of the estimator.
     * @param refined      true to refine the result.
     * @return a new estimator.
     * @throws LockedException never expected.
     */
    private static RANSACImageOfAbsoluteConicRobustEstimator createCovarianceEstimator(
            final List<Transformation2D> homographies, final boolean refined) throws LockedException {
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator();
        HomographyCovarianceScene.configure(estimator, homographies);
        estimator.setResultRefined(refined);
        estimator.setSeed(COVARIANCE_ESTIMATION_SEED);
        return estimator;
    }

    /**
     * Checks that two conics are identical.
     *
     * @param expected expected conic.
     * @param actual   actual conic.
     */
    private static void assertSameConic(final ImageOfAbsoluteConic expected, final ImageOfAbsoluteConic actual) {
        assertEquals(expected.getA(), actual.getA(), 0.0);
        assertEquals(expected.getB(), actual.getB(), 0.0);
        assertEquals(expected.getC(), actual.getC(), 0.0);
        assertEquals(expected.getD(), actual.getD(), 0.0);
        assertEquals(expected.getE(), actual.getE(), 0.0);
        assertEquals(expected.getF(), actual.getF(), 0.0);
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
    private void assertLocked(final RANSACImageOfAbsoluteConicRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setConfidence(NEW_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setCovariances(null));
        assertThrows(LockedException.class, () -> estimator.setResultRefined(true));
        assertThrows(LockedException.class, () -> estimator.setHomographies(null));
        assertThrows(LockedException.class, () -> estimator.setListener(listener));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(NEW_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setPrincipalPointAtOrigin(true));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(NEW_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setThreshold(LOCKED_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setZeroSkewness(true));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }

    /**
     * Verifies the notifications of a single successful estimation.
     *
     * @param estimator estimator that has been run.
     */
    private void verifyEstimationNotified(final RANSACImageOfAbsoluteConicRobustEstimator estimator) {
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
        final var estimator = new RANSACImageOfAbsoluteConicRobustEstimator(homographies, listener);
        estimator.setZeroSkewness(true);
        // principal point is estimated too, so minimal samples have more than one homography
        estimator.setPrincipalPointAtOrigin(false);
        estimator.setThreshold(THRESHOLD);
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
