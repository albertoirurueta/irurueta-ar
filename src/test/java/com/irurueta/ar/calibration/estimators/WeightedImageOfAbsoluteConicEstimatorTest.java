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

import com.irurueta.ar.calibration.ImageOfAbsoluteConic;
import com.irurueta.ar.calibration.Pattern2D;
import com.irurueta.ar.calibration.Pattern2DType;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;
import java.util.List;
import java.util.logging.Level;
import java.util.logging.Logger;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyFloat;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link WeightedImageOfAbsoluteConicEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class WeightedImageOfAbsoluteConicEstimatorTest {

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 3.0;

    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 10.0;

    /**
     * Minimum random skewness.
     */
    private static final double MIN_SKEWNESS = -0.01;

    /**
     * Maximum random skewness.
     */
    private static final double MAX_SKEWNESS = 0.01;

    /**
     * Minimum random principal point coordinate.
     */
    private static final double MIN_PRINCIPAL_POINT = -0.2;

    /**
     * Maximum random principal point coordinate.
     */
    private static final double MAX_PRINCIPAL_POINT = 0.2;

    /**
     * Minimum random rotation angle, in degrees.
     */
    private static final double MIN_ANGLE_DEGREES = -10.0;

    /**
     * Maximum random rotation angle, in degrees.
     */
    private static final double MAX_ANGLE_DEGREES = 10.0;

    /**
     * Number of inhomogeneous coordinates of a 3D point.
     */
    private static final int INHOM_3D_COORDS = 3;

    /**
     * Minimum random value of weights and camera center coordinates.
     */
    private static final double MIN_RANDOM_VALUE = -50.0;

    /**
     * Maximum random value of weights and camera center coordinates.
     */
    private static final double MAX_RANDOM_VALUE = -10.0;

    /**
     * Tolerance for noiseless values.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Tolerance for average errors.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 5e-3;

    /**
     * Tolerance for individual estimations.
     */
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 5e-1;

    /**
     * Tolerance for focal lengths of the most constrained estimations.
     */
    private static final double ULTRA_LARGE_ABSOLUTE_ERROR = 3.0;

    /**
     * Number of random trials.
     */
    private static final int TIMES = 50;

    /**
     * Number of random views, and weights, used by each estimation.
     */
    private static final int NUMBER_OF_VIEWS = 50;

    /**
     * Number of weights used by the constructor and setter tests.
     */
    private static final int NUMBER_OF_WEIGHTS = 3;

    /**
     * Homographies required when there are no constraints.
     */
    private static final int MIN_HOMOGRAPHIES_NO_CONSTRAINTS = 3;

    /**
     * Aspect ratio used to check the setter.
     */
    private static final double ASPECT_RATIO = 0.5;

    /**
     * Maximum accepted ratio of failed estimations.
     */
    private static final double MAX_FAILED_RATIO = 0.75;

    /**
     * Minimum accepted ratio of successful estimations.
     */
    private static final double MIN_SUCCEEDED_RATIO = 0.25;

    /**
     * Threshold used to estimate homographies from noiseless points. The default one (1.0) is larger than the pattern
     * itself, so any sample of 4 points is accepted, even an ill-conditioned one, and the error of its homography
     * sometimes made the estimated IAC too inaccurate for these tests.
     */
    private static final double HOMOGRAPHY_THRESHOLD = 1e-9;

    /**
     * Listener notified by the estimators under test.
     */
    @Mock
    private ImageOfAbsoluteConicEstimatorListener listener;

    /**
     * Checks the default values of the constructor without arguments.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        // check default values
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertNull(estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertNull(estimator.getWeights());
        assertFalse(estimator.areWeightsAvailable());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_MAX_HOMOGRAPHIES, estimator.getMaxHomographies());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
    }

    /**
     * Checks the values set by the constructor with a listener.
     */
    @Test
    void constructor_whenListener_setsListenerAndDefaultValues() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator(listener);

        // check default values
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertNull(estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertFalse(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertNull(estimator.getWeights());
        assertFalse(estimator.areWeightsAvailable());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_MAX_HOMOGRAPHIES, estimator.getMaxHomographies());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
    }

    /**
     * Checks the values set by the constructor with homographies and weights.
     */
    @Test
    void constructor_whenHomographiesAndWeights_setsValues() {
        final var homographies = createHomographies();
        final var weights = new double[NUMBER_OF_WEIGHTS];

        final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights);

        // check default values
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertNull(estimator.getListener());
        assertSame(homographies, estimator.getHomographies());
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertSame(weights, estimator.getWeights());
        assertTrue(estimator.areWeightsAvailable());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_MAX_HOMOGRAPHIES, estimator.getMaxHomographies());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
    }

    /**
     * Checks that invalid homographies or weights are rejected.
     */
    @Test
    void constructor_whenInvalidHomographiesOrWeights_throwsIllegalArgumentException() {
        final var homographies = createHomographies();
        final var weights = new double[NUMBER_OF_WEIGHTS];
        final var emptyHomographies = new ArrayList<Transformation2D>();
        final var shortWeights = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(null, weights));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(homographies, shortWeights));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(emptyHomographies, weights));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(homographies, shortWeights));
    }

    /**
     * Checks the values set by the constructor with homographies, weights and listener.
     */
    @Test
    void constructor_whenHomographiesWeightsAndListener_setsValues() {
        final var homographies = createHomographies();
        final var weights = new double[NUMBER_OF_WEIGHTS];

        final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);

        // check default values
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS, estimator.isZeroSkewness());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(estimator.isLocked());
        assertSame(listener, estimator.getListener());
        assertSame(estimator.getHomographies(), homographies);
        assertEquals(1, estimator.getMinNumberOfRequiredHomographies());
        assertTrue(estimator.isReady());
        assertEquals(ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR, estimator.getType());
        assertSame(weights, estimator.getWeights());
        assertTrue(estimator.areWeightsAvailable());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_MAX_HOMOGRAPHIES, estimator.getMaxHomographies());
        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_SORT_WEIGHTS, estimator.isSortWeightsEnabled());
    }

    /**
     * Checks that invalid homographies or weights are rejected when a listener is provided.
     */
    @Test
    void constructor_whenInvalidHomographiesOrWeightsAndListener_throwsIllegalArgumentException() {
        final var homographies = createHomographies();
        final var weights = new double[NUMBER_OF_WEIGHTS];
        final var emptyHomographies = new ArrayList<Transformation2D>();
        final var shortWeights = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(null, weights, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(homographies, shortWeights, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(emptyHomographies, weights, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new WeightedImageOfAbsoluteConicEstimator(homographies, shortWeights, listener));
    }

    /**
     * Checks the default value of the zero skewness flag.
     */
    @Test
    void isZeroSkewness_whenDefault_returnsDefaultValue() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS,
                estimator.isZeroSkewness());
    }

    /**
     * Checks that the zero skewness flag can be changed.
     */
    @Test
    void setZeroSkewness_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        estimator.setZeroSkewness(
                !WeightedImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS);

        assertEquals(!WeightedImageOfAbsoluteConicEstimator.DEFAULT_ZERO_SKEWNESS,
                estimator.isZeroSkewness());
    }

    /**
     * Checks the default value of the principal point at origin flag.
     */
    @Test
    void isPrincipalPointAtOrigin_whenDefault_returnsDefaultValue() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks that the principal point at origin flag can be changed.
     */
    @Test
    void setPrincipalPointAtOrigin_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        estimator.setPrincipalPointAtOrigin(
                !WeightedImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN);

        assertEquals(!WeightedImageOfAbsoluteConicEstimator.DEFAULT_PRINCIPAL_POINT_AT_ORIGIN,
                estimator.isPrincipalPointAtOrigin());
    }

    /**
     * Checks the default value of the known aspect ratio flag.
     */
    @Test
    void isFocalDistanceAspectRatioKnown_whenDefault_returnsDefaultValue() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks that the known aspect ratio flag can be changed.
     */
    @Test
    void setFocalDistanceAspectRatioKnown_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        estimator.setFocalDistanceAspectRatioKnown(
                !WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN);

        assertEquals(!WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO_KNOWN,
                estimator.isFocalDistanceAspectRatioKnown());
    }

    /**
     * Checks the default focal distance aspect ratio.
     */
    @Test
    void getFocalDistanceAspectRatio_whenDefault_returnsDefaultValue() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_FOCAL_DISTANCE_ASPECT_RATIO,
                estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that the focal distance aspect ratio can be changed.
     */
    @Test
    void setFocalDistanceAspectRatio_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        estimator.setFocalDistanceAspectRatio(ASPECT_RATIO);

        assertEquals(ASPECT_RATIO, estimator.getFocalDistanceAspectRatio(), 0.0);
    }

    /**
     * Checks that a zero focal distance aspect ratio is rejected.
     */
    @Test
    void setFocalDistanceAspectRatio_whenZero_throwsIllegalArgumentException() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setFocalDistanceAspectRatio(0.0));
    }

    /**
     * Checks that there is no default listener.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertNull(estimator.getListener());
    }

    /**
     * Checks that the listener can be changed.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
    }

    /**
     * Checks that there are no default homographies nor weights.
     */
    @Test
    void getHomographiesAndWeights_whenDefault_returnsNull() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertNull(estimator.getHomographies());
        assertNull(estimator.getWeights());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that homographies and weights can be set.
     */
    @Test
    void setHomographiesAndWeights_whenValid_updatesValues() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        final var homographies = createHomographies();
        final var weights = new double[NUMBER_OF_WEIGHTS];

        estimator.setHomographiesAndWeights(homographies, weights);

        assertSame(estimator.getHomographies(), homographies);
        assertSame(estimator.getWeights(), weights);
        assertTrue(estimator.isReady());
    }

    /**
     * Checks that invalid homographies or weights are rejected.
     */
    @Test
    void setHomographiesAndWeights_whenInvalid_throwsIllegalArgumentException() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        final var homographies = createHomographies();
        final var weights = new double[NUMBER_OF_WEIGHTS];
        final var emptyHomographies = new ArrayList<Transformation2D>();
        final var shortWeights = new double[1];

        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographiesAndWeights(null,
                weights));
        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographiesAndWeights(homographies,
                shortWeights));
        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographiesAndWeights(emptyHomographies,
                weights));
        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographiesAndWeights(homographies,
                shortWeights));
    }

    /**
     * Checks that setting only homographies always fails, because weights are required too.
     */
    @Test
    void setHomographies_whenWeightsNotProvided_throwsIllegalArgumentException() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        final var homographies = createHomographies();

        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(homographies));
    }

    /**
     * Checks the default maximum number of homographies.
     */
    @Test
    void getMaxHomographies_whenDefault_returnsDefaultValue() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_MAX_HOMOGRAPHIES, estimator.getMaxHomographies());
    }

    /**
     * Checks that the maximum number of homographies can be changed.
     */
    @Test
    void setMaxHomographies_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        estimator.setMaxHomographies(estimator.getMinNumberOfRequiredHomographies());

        assertEquals(1, estimator.getMaxHomographies());
    }

    /**
     * Checks that fewer homographies than required are rejected.
     */
    @Test
    void setMaxHomographies_whenBelowMinimum_throwsIllegalArgumentException() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        final var wrong = estimator.getMinNumberOfRequiredHomographies() - 1;
        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxHomographies(wrong));
    }

    /**
     * Checks the default value of weight sorting.
     */
    @Test
    void isSortWeightsEnabled_whenDefault_returnsDefaultValue() {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        assertEquals(WeightedImageOfAbsoluteConicEstimator.DEFAULT_SORT_WEIGHTS,
                estimator.isSortWeightsEnabled());
    }

    /**
     * Checks that weight sorting can be changed.
     */
    @Test
    void setSortWeightsEnabled_whenValid_updatesValue() throws LockedException {
        final var estimator = new WeightedImageOfAbsoluteConicEstimator();

        estimator.setSortWeightsEnabled(
                !WeightedImageOfAbsoluteConicEstimator.DEFAULT_SORT_WEIGHTS);

        assertEquals(!WeightedImageOfAbsoluteConicEstimator.DEFAULT_SORT_WEIGHTS,
                estimator.isSortWeightsEnabled());
    }

    /**
     * Estimates the IAC without any constraint on the intrinsic parameters.
     */
    @Test
    void estimate_whenNoConstraints_estimatesImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException,
            NotReadyException, RobustEstimatorException, ImageOfAbsoluteConicEstimatorException {

        stubListenerLockChecks();

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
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
            for (var j = 0; j < TIMES; j++) {
                // create intrinsic parameters
                final var randomizer = new UniformRandomizer();
                final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
                final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
                final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
                final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
                final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

                final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                        horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

                final var iac = new ImageOfAbsoluteConic(intrinsic);

                // create pattern to estimate homography
                final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
                final var patternPoints = pattern.getIdealPoints();

                // assume that pattern points are located on a 3D plane
                // (for instance Z = 0), but can be really any plane
                final var points3D = new ArrayList<Point3D>();
                for (final var patternPoint : patternPoints) {
                    points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(),
                            patternPoint.getInhomY(), 0.0, 1.0));
                }

                // create 3 random cameras having random rotation and translation but
                // created intrinsic parameters in order to obtain 3 homographies to
                // estimate the IAC
                final var homographies = new ArrayList<Transformation2D>();
                final var weights = new double[NUMBER_OF_VIEWS];
                randomizer.fill(weights, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                for (var i = 0; i < NUMBER_OF_VIEWS; i++) {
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

                    // project 3D pattern points in a plane
                    final var projectedPatternPoints = camera.project(points3D);

                    final var homographyEstimator =
                            new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                            patternPoints, projectedPatternPoints);
                    homographyEstimator.setThreshold(HOMOGRAPHY_THRESHOLD);

                    final var homography = homographyEstimator.estimate();
                    homographies.add(homography);
                }

                // Estimate  IAC
                final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);
                estimator.setZeroSkewness(false);
                estimator.setPrincipalPointAtOrigin(false);
                estimator.setFocalDistanceAspectRatioKnown(false);

                assertEquals(MIN_HOMOGRAPHIES_NO_CONSTRAINTS, estimator.getMinNumberOfRequiredHomographies());

                // check initial state
                assertFalse(estimator.isLocked());
                assertTrue(estimator.isReady());
                verify(listener, never()).onEstimateStart(any());
                verify(listener, never()).onEstimateEnd(any());
                verify(listener, never()).onEstimationProgressChange(any(), anyFloat());

                // estimate
                final var iac2 = estimator.estimate();

                verify(listener).onEstimateStart(estimator);
                verify(listener).onEstimateEnd(estimator);
                clearInvocations(listener);

                // check that estimated iac corresponds to the initial one (up to
                // scale)

                iac.normalize();
                iac2.normalize();

                assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(Math.abs(iac.getB()), Math.abs(iac2.getB()), VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(Math.abs(iac.getD()), Math.abs(iac2.getD()), VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(Math.abs(iac.getE()), Math.abs(iac2.getE()), VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), VERY_LARGE_ABSOLUTE_ERROR);

                try {
                    final var intrinsic2 = iac2.getIntrinsicParameters();

                    assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                            VERY_LARGE_ABSOLUTE_ERROR);
                    assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                            VERY_LARGE_ABSOLUTE_ERROR);
                    assertEquals(intrinsic.getSkewness(), intrinsic2.getSkewness(),
                            VERY_LARGE_ABSOLUTE_ERROR);
                    assertEquals(intrinsic.getHorizontalPrincipalPoint(), intrinsic2.getHorizontalPrincipalPoint(),
                            VERY_LARGE_ABSOLUTE_ERROR);
                    assertEquals(intrinsic.getVerticalPrincipalPoint(), intrinsic2.getVerticalPrincipalPoint(),
                            VERY_LARGE_ABSOLUTE_ERROR);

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
            if (Math.abs(avgHorizontalFocalDistanceError) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            if (Math.abs(avgHorizontalPrincipalPointError) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }

            assertEquals(0.0, avgHorizontalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, avgVerticalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, avgSkewnessError, LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, avgHorizontalPrincipalPointError, LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, avgVerticalPrincipalPointError, LARGE_ABSOLUTE_ERROR);

            final var msg = "No constraints - failed: " + failedRatio * 100.0
                    + "% succeeded: " + succeededRatio * 100.0
                    + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                    + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                    + " avg skewness error: " + avgSkewnessError
                    + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                    + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                    + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                    + " min vertical focal distance error: " + minVerticalFocalDistanceError
                    + " min skewness error: " + minSkewnessError
                    + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                    + " min vertical principal point error: " + minVerticalPrincipalPointError
                    + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                    + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                    + " max skewness error: " + maxSkewnessError
                    + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                    + " max vertical principal point error: " + maxVerticalPrincipalPointError;
            Logger.getLogger(WeightedImageOfAbsoluteConicEstimatorTest.class.getName()).log(Level.INFO, msg);

            assertTrue(failedRatio < MAX_FAILED_RATIO);
            assertTrue(succeededRatio >= MIN_SUCCEEDED_RATIO);
            assertTrue(succeededAtLeastOnce);

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /**
     * Estimates the IAC assuming zero skewness.
     */
    @Test
    void estimate_whenZeroSkewness_estimatesImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException,
            NotReadyException, RobustEstimatorException, ImageOfAbsoluteConicEstimatorException {

        stubListenerLockChecks();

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
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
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

            // create 3 random cameras having random rotation and translation but
            // created intrinsic parameters in order to obtain 3 homographies to
            // estimate the IAC
            final var homographies = new ArrayList<Transformation2D>();
            final var weights = new double[NUMBER_OF_VIEWS];
            randomizer.fill(weights, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            for (var i = 0; i < NUMBER_OF_VIEWS; i++) {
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

                // project 3D pattern points in a plane
                final var projectedPatternPoints = camera.project(points3D);

                final var homographyEstimator = new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                        patternPoints, projectedPatternPoints);
                homographyEstimator.setThreshold(HOMOGRAPHY_THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);
            }

            // Estimate  IAC
            final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(false);
            estimator.setFocalDistanceAspectRatioKnown(false);

            assertEquals(2, estimator.getMinNumberOfRequiredHomographies());

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            verify(listener, never()).onEstimationProgressChange(any(), anyFloat());

            // estimate
            final var iac2 = estimator.estimate();

            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            clearInvocations(listener);

            // check that estimated iac corresponds to the initial one (up to
            // scale)

            iac.normalize();
            iac2.normalize();

            assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getB(), 0.0);
            assertEquals(0.0, iac2.getB(), 0.0);
            assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getD()), Math.abs(iac2.getD()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getE()), Math.abs(iac2.getE()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), VERY_LARGE_ABSOLUTE_ERROR);

            try {
                final var intrinsic2 = iac2.getIntrinsicParameters();

                assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(0.0, intrinsic.getSkewness(), 0.0);
                assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
                assertEquals(intrinsic.getHorizontalPrincipalPoint(), intrinsic2.getHorizontalPrincipalPoint(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(intrinsic.getVerticalPrincipalPoint(), intrinsic2.getVerticalPrincipalPoint(),
                        VERY_LARGE_ABSOLUTE_ERROR);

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
        assertEquals(0.0, avgHorizontalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, LARGE_ABSOLUTE_ERROR);

        final var msg = "Zero skewness - failed: " + failedRatio * 100.0
                + "% succeeded: " + succeededRatio * 100.0
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(LMSEImageOfAbsoluteConicEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /**
     * Estimates the IAC assuming the principal point is at the origin.
     */
    @Test
    void estimate_whenPrincipalPointAtOrigin_estimatesImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException,
            NotReadyException, RobustEstimatorException, ImageOfAbsoluteConicEstimatorException {

        stubListenerLockChecks();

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
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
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

            // create 3 random cameras having random rotation and translation but
            // created intrinsic parameters in order to obtain 3 homographies to
            // estimate the IAC
            final var homographies = new ArrayList<Transformation2D>();
            final var weights = new double[NUMBER_OF_VIEWS];
            randomizer.fill(weights, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            for (var i = 0; i < NUMBER_OF_VIEWS; i++) {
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

                // project 3D pattern points in a plane
                final var projectedPatternPoints = camera.project(points3D);

                final var homographyEstimator = new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                        patternPoints, projectedPatternPoints);
                homographyEstimator.setThreshold(HOMOGRAPHY_THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);
            }

            // Estimate  IAC
            final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);
            estimator.setZeroSkewness(false);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(false);

            assertEquals(2, estimator.getMinNumberOfRequiredHomographies());

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            verify(listener, never()).onEstimationProgressChange(any(), anyFloat());

            // estimate
            final var iac2 = estimator.estimate();

            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            clearInvocations(listener);

            // check that estimated iac corresponds to the initial one (up to
            // scale)

            iac.normalize();
            iac2.normalize();

            assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getB()), Math.abs(iac2.getB()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getD(), 0.0);
            assertEquals(0.0, iac2.getD(), 0.0);
            assertEquals(0.0, iac.getE(), 0.0);
            assertEquals(0.0, iac2.getE(), 0.0);
            assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), VERY_LARGE_ABSOLUTE_ERROR);

            try {
                final var intrinsic2 = iac2.getIntrinsicParameters();

                if (Math.abs(intrinsic.getHorizontalFocalLength() - intrinsic2.getHorizontalFocalLength())
                        > VERY_LARGE_ABSOLUTE_ERROR) {
                    continue;
                }
                assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                if (Math.abs(intrinsic.getVerticalFocalLength() - intrinsic2.getVerticalFocalLength())
                        > VERY_LARGE_ABSOLUTE_ERROR) {
                    continue;
                }
                assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                if (Math.abs(intrinsic.getSkewness() - intrinsic2.getSkewness()) > VERY_LARGE_ABSOLUTE_ERROR) {
                    continue;
                }
                assertEquals(intrinsic.getSkewness(), intrinsic2.getSkewness(), VERY_LARGE_ABSOLUTE_ERROR);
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
            } catch (final InvalidPinholeCameraIntrinsicParametersException ignore) {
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
        assertEquals(0.0, avgHorizontalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, LARGE_ABSOLUTE_ERROR);

        final var msg = "Principal point at origin - failed: " + failedRatio * 100.0
                + "% succeeded: " + succeededRatio * 100.0
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(LMSEImageOfAbsoluteConicEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /**
     * Estimates the IAC assuming zero skewness and principal point at the origin.
     */
    @Test
    void estimate_whenZeroSkewnessAndPrincipalPointAtOrigin_estimatesImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException,
            LockedException, NotReadyException, RobustEstimatorException, ImageOfAbsoluteConicEstimatorException {

        stubListenerLockChecks();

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
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var horizontalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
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

            // create 3 random cameras having random rotation and translation but
            // created intrinsic parameters in order to obtain 3 homographies to
            // estimate the IAC
            final var homographies = new ArrayList<Transformation2D>();
            final var weights = new double[NUMBER_OF_VIEWS];
            randomizer.fill(weights, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            for (var i = 0; i < NUMBER_OF_VIEWS; i++) {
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

                // project 3D pattern points in a plane
                final var projectedPatternPoints = camera.project(points3D);

                final var homographyEstimator = new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                        patternPoints, projectedPatternPoints);
                homographyEstimator.setThreshold(HOMOGRAPHY_THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);
            }

            // Estimate  IAC
            final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(false);

            assertEquals(1, estimator.getMinNumberOfRequiredHomographies());

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            verify(listener, never()).onEstimationProgressChange(any(), anyFloat());

            // estimate
            final var iac2 = estimator.estimate();

            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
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
                final var intrinsic2 = iac2.getIntrinsicParameters();

                assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                        ULTRA_LARGE_ABSOLUTE_ERROR);
                assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                        ULTRA_LARGE_ABSOLUTE_ERROR);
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
        assertEquals(0.0, avgSkewnessError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, LARGE_ABSOLUTE_ERROR);

        final var msg = "No skewness and Principal point at origin - failed: " + failedRatio * 100.0
                + "% succeeded: " + succeededRatio * 100.0
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(LMSEImageOfAbsoluteConicEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /**
     * Estimates the IAC assuming zero skewness and known aspect ratio.
     */
    @Test
    void estimate_whenZeroSkewnessAndAspectRatioKnown_estimatesImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException,
            LockedException, NotReadyException, RobustEstimatorException, ImageOfAbsoluteConicEstimatorException {

        stubListenerLockChecks();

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
        for (var j = 0; j < TIMES; j++) {
            // create intrinsic parameters
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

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

            // create 3 random cameras having random rotation and translation but
            // created intrinsic parameters in order to obtain 3 homographies to
            // estimate the IAC
            final var homographies = new ArrayList<Transformation2D>();
            final var weights = new double[NUMBER_OF_VIEWS];
            randomizer.fill(weights, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            for (var i = 0; i < NUMBER_OF_VIEWS; i++) {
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

                // project 3D pattern points in a plane
                final var projectedPatternPoints = camera.project(points3D);

                final var homographyEstimator = new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                        patternPoints, projectedPatternPoints);
                homographyEstimator.setThreshold(HOMOGRAPHY_THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);
            }

            // Estimate  IAC
            final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(false);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);

            assertEquals(2, estimator.getMinNumberOfRequiredHomographies());

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            verify(listener, never()).onEstimationProgressChange(any(), anyFloat());

            // estimate
            final var iac2 = estimator.estimate();

            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            clearInvocations(listener);

            // check that estimated iac corresponds to the initial one (up to
            // scale)

            iac.normalize();
            iac2.normalize();

            assertEquals(Math.abs(iac.getA()), Math.abs(iac2.getA()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(0.0, iac.getB(), 0.0);
            assertEquals(0.0, iac2.getB(), 0.0);
            assertEquals(Math.abs(iac.getC()), Math.abs(iac2.getC()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getD()), Math.abs(iac2.getD()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getE()), Math.abs(iac2.getE()), VERY_LARGE_ABSOLUTE_ERROR);
            assertEquals(Math.abs(iac.getF()), Math.abs(iac2.getF()), VERY_LARGE_ABSOLUTE_ERROR);

            try {
                final var intrinsic2 = iac2.getIntrinsicParameters();

                assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                        2.0 * VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                        2.0 * VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(0.0, intrinsic.getSkewness(), 0.0);
                assertEquals(0.0, intrinsic2.getSkewness(), 0.0);
                assertEquals(intrinsic.getHorizontalPrincipalPoint(), intrinsic2.getHorizontalPrincipalPoint(),
                        VERY_LARGE_ABSOLUTE_ERROR);
                assertEquals(intrinsic.getVerticalPrincipalPoint(), intrinsic2.getVerticalPrincipalPoint(),
                        VERY_LARGE_ABSOLUTE_ERROR);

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
        assertEquals(0.0, avgHorizontalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalFocalDistanceError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgSkewnessError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgHorizontalPrincipalPointError, LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgVerticalPrincipalPointError, LARGE_ABSOLUTE_ERROR);

        final var msg = "Zero skewness, aspect ratio known - failed: " + failedRatio * 100.0
                + "% succeeded: " + succeededRatio * 100.0
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(LMSEImageOfAbsoluteConicEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /**
     * Estimates the IAC assuming zero skewness, principal point at origin and known aspect ratio.
     */
    @Test
    void estimate_whenAllConstraints_estimatesImageOfAbsoluteConic()
            throws InvalidPinholeCameraIntrinsicParametersException, LockedException, NotReadyException,
            RobustEstimatorException, ImageOfAbsoluteConicEstimatorException {

        stubListenerLockChecks();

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

            // create 3 random cameras having random rotation and translation but
            // created intrinsic parameters in order to obtain 3 homographies to
            // estimate the IAC
            final var homographies = new ArrayList<Transformation2D>();
            final var weights = new double[NUMBER_OF_VIEWS];
            randomizer.fill(weights, MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
            for (var i = 0; i < NUMBER_OF_VIEWS; i++) {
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

                // project 3D pattern points in a plane
                final var projectedPatternPoints = camera.project(points3D);

                final var homographyEstimator = new RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator(
                        patternPoints, projectedPatternPoints);
                homographyEstimator.setThreshold(HOMOGRAPHY_THRESHOLD);

                final var homography = homographyEstimator.estimate();
                homographies.add(homography);
            }

            // Estimate IAC
            final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);
            estimator.setZeroSkewness(true);
            estimator.setPrincipalPointAtOrigin(true);
            estimator.setFocalDistanceAspectRatioKnown(true);
            estimator.setFocalDistanceAspectRatio(1.0);

            assertEquals(1, estimator.getMinNumberOfRequiredHomographies());

            // check initial state
            assertFalse(estimator.isLocked());
            assertTrue(estimator.isReady());
            verify(listener, never()).onEstimateStart(any());
            verify(listener, never()).onEstimateEnd(any());
            verify(listener, never()).onEstimationProgressChange(any(), anyFloat());

            // estimate
            final var iac2 = estimator.estimate();

            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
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
                final var intrinsic2 = iac2.getIntrinsicParameters();

                if (Math.abs(intrinsic.getHorizontalFocalLength() - intrinsic2.getHorizontalFocalLength())
                        > ULTRA_LARGE_ABSOLUTE_ERROR) {
                    continue;
                }
                assertEquals(intrinsic.getHorizontalFocalLength(), intrinsic2.getHorizontalFocalLength(),
                        ULTRA_LARGE_ABSOLUTE_ERROR);
                assertEquals(intrinsic.getVerticalFocalLength(), intrinsic2.getVerticalFocalLength(),
                        ULTRA_LARGE_ABSOLUTE_ERROR);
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

        final var msg = "No skewness, Principal point at origin, aspect ratio known - failed: " + failedRatio * 100.0
                + "% succeeded: " + succeededRatio * 100.0
                + "% avg horizontal focal distance error: " + avgHorizontalFocalDistanceError
                + " avg vertical focal distance error: " + avgVerticalFocalDistanceError
                + " avg skewness error: " + avgSkewnessError
                + " avg horizontal principal point error: " + avgHorizontalPrincipalPointError
                + " avg vertical principal point error: " + avgVerticalPrincipalPointError
                + " min horizontal focal distance error: " + minHorizontalFocalDistanceError
                + " min vertical focal distance error: " + minVerticalFocalDistanceError
                + " min skewness error: " + minSkewnessError
                + " min horizontal principal point error: " + minHorizontalPrincipalPointError
                + " min vertical principal point error: " + minVerticalPrincipalPointError
                + " max horizontal focal distance error: " + maxHorizontalFocalDistanceError
                + " max vertical focal distance error: " + maxVerticalFocalDistanceError
                + " max skewness error: " + maxSkewnessError
                + " max horizontal principal point error: " + maxHorizontalPrincipalPointError
                + " max vertical principal point error: " + maxVerticalPrincipalPointError;
        Logger.getLogger(LMSEImageOfAbsoluteConicEstimatorTest.class.getName()).log(Level.INFO, msg);

        assertTrue(failedRatio < MAX_FAILED_RATIO);
        assertTrue(succeededRatio >= MIN_SUCCEEDED_RATIO);
        assertTrue(succeededAtLeastOnce);
    }

    /**
     * Estimates the IAC from points sampled with a real camera.
     */
    @Test
    void estimate_whenRealData_estimatesImageOfAbsoluteConic()
            throws CoincidentPointsException, InvalidPinholeCameraIntrinsicParametersException,
            LockedException, NotReadyException, ImageOfAbsoluteConicEstimatorException {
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

        final var weights = new double[]{0.001, 1.0, 0.1, 0.003, 0.002};

        // estimate IAC
        final var estimator = new WeightedImageOfAbsoluteConicEstimator(homographies, weights);

        assertTrue(estimator.isZeroSkewness());
        assertTrue(estimator.isPrincipalPointAtOrigin());
        assertTrue(estimator.isFocalDistanceAspectRatioKnown());
        assertEquals(1.0, estimator.getFocalDistanceAspectRatio(), 0.0);

        final var iac = estimator.estimate();

        assertNotNull(iac);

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
        Logger.getLogger(WeightedImageOfAbsoluteConicEstimatorTest.class.getName()).log(Level.INFO, msg);
    }

    /**
     * Makes every listener callback check that the notifying estimator is locked. Progress notifications are stubbed
     * leniently because the estimator does not currently send them.
     */
    private void stubListenerLockChecks() {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateEnd(any());
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimationProgressChange(any(), anyFloat());
    }

    /**
     * Checks that an estimator cannot be modified while it is locked.
     *
     * @param estimator estimator to be checked.
     */
    private void assertLocked(final WeightedImageOfAbsoluteConicEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setZeroSkewness(true));
        assertThrows(LockedException.class, () -> estimator.setPrincipalPointAtOrigin(true));
        assertThrows(LockedException.class, () -> estimator.setListener(listener));
        assertThrows(IllegalArgumentException.class, () -> estimator.setHomographies(null));
        assertThrows(LockedException.class, () -> estimator.setHomographiesAndWeights(null, null));
        assertThrows(LockedException.class, () -> estimator.setMaxHomographies(1));
        assertThrows(LockedException.class, () -> estimator.setSortWeightsEnabled(true));
    }

    /**
     * Creates the homographies used to instantiate ready estimators.
     *
     * @return a list of identity homographies.
     */
    private static List<Transformation2D> createHomographies() {
        final var homographies = new ArrayList<Transformation2D>();
        homographies.add(new ProjectiveTransformation2D());
        homographies.add(new ProjectiveTransformation2D());
        homographies.add(new ProjectiveTransformation2D());
        return homographies;
    }
}
