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
package com.irurueta.ar.calibration;

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.PointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.mockito.MockMakers;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests for {@link CameraCalibratorSample}.
 */
class CameraCalibratorSampleTest {

    /**
     * First distortion coefficient of the distorted camera used by the tests.
     */
    private static final double FIRST_COEFFICIENT = -0.2;

    /**
     * Second distortion coefficient of the distorted camera used by the tests.
     */
    private static final double SECOND_COEFFICIENT = 0.05;

    /**
     * Minimum value of random parameters.
     */
    private static final double MIN_RANDOM_VALUE = -1.0;
    /**
     * Maximum value of random parameters.
     */
    private static final double MAX_RANDOM_VALUE = 1.0;

    /**
     * Minimum random number of markers.
     */
    private static final int MIN_NUM_MARKERS = 4;
    /**
     * Maximum random number of markers.
     */
    private static final int MAX_NUM_MARKERS = 50;

    /**
     * Tolerance used to compare values.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;
    /**
     * Large tolerance used to compare values.
     */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-4;
    /**
     * Very large tolerance used to compare values.
     */
    private static final double VERY_LARGE_ABSOLUTE_ERROR = 1e-1;
    /**
     * Loosest tolerance used to compare values.
     */
    private static final double ULTRA_LARGE_ABSOLUTE_ERROR = 3.0;

    /**
     * Minimum random focal length.
     */
    private static final double MIN_FOCAL_LENGTH = 3.0;
    /**
     * Maximum random focal length.
     */
    private static final double MAX_FOCAL_LENGTH = 10.0;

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
     * Number of repetitions of randomized tests.
     */
    private static final int TIMES = 1000;

    /**
     * Number of markers of the samples built by the tests.
     */
    private static final int NUM_MARKERS = 4;

    /**
     * Number of rows and columns of a rotation matrix.
     */
    private static final int ROTATION_SIZE = 3;

    /**
     * Horizontal coordinate of the first marker of a filled sample.
     */
    private static final double MARKER_X = 1.5;

    /**
     * Vertical coordinate of the first marker of a filled sample.
     */
    private static final double MARKER_Y = -2.5;

    /**
     * Value used to modify a copied value.
     */
    private static final double MODIFIED_VALUE = 7.0;

    /**
     * Quality score of the first marker of a filled sample.
     */
    private static final double QUALITY_SCORE = 0.5;

    /**
     * Roll angle of the rotation of a filled sample, in radians.
     */
    private static final double ROLL_ANGLE = 0.3;

    /**
     * Number of columns of the pattern of a filled sample.
     */
    private static final int PATTERN_COLS = 3;

    /**
     * Focal length of the camera of a filled sample.
     */
    private static final double FOCAL_LENGTH = 2.0;

    /**
     * Checks the values of an empty sample.
     */
    @Test
    void constructor_whenNoArguments_createsEmptySample() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getPattern());
        assertNull(sample.getSampledMarkers());
        assertNull(sample.getSampledMarkersQualityScores());
        assertNoEstimations(sample);
    }

    /**
     * Checks the constructor taking markers.
     */
    @Test
    void constructor_whenSampledMarkers_setsMarkers() {
        final var sampledMarkers = createMarkers();

        final var sample = new CameraCalibratorSample(sampledMarkers);

        assertNull(sample.getPattern());
        assertSame(sampledMarkers, sample.getSampledMarkers());
        assertNull(sample.getSampledMarkersQualityScores());
        assertNoEstimations(sample);
    }

    /**
     * Checks that empty markers are rejected.
     */
    @Test
    void constructor_whenEmptyMarkers_throwsIllegalArgumentException() {
        final var emptyMarkers = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> new CameraCalibratorSample(emptyMarkers));
    }

    /**
     * Checks the constructor taking markers and quality scores.
     */
    @Test
    void constructor_whenMarkersAndQualityScores_setsValues() {
        final var sampledMarkers = createMarkers();
        final var qualityScores = new double[NUM_MARKERS];

        final var sample = new CameraCalibratorSample(sampledMarkers, qualityScores);

        assertNull(sample.getPattern());
        assertSame(sampledMarkers, sample.getSampledMarkers());
        assertSame(qualityScores, sample.getSampledMarkersQualityScores());
        assertNoEstimations(sample);
    }

    /**
     * Checks that too few quality scores are rejected.
     */
    @Test
    void constructor_whenShortQualityScores_throwsIllegalArgumentException() {
        final var sampledMarkers = createMarkers();
        final var shortQualityScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new CameraCalibratorSample(sampledMarkers, shortQualityScores));
    }

    /**
     * Checks the constructor taking a pattern and markers.
     */
    @Test
    void constructor_whenPatternAndMarkers_setsValues() {
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        final var sampledMarkers = createMarkers();

        final var sample = new CameraCalibratorSample(pattern, sampledMarkers);

        assertSame(pattern, sample.getPattern());
        assertSame(sampledMarkers, sample.getSampledMarkers());
        assertNull(sample.getSampledMarkersQualityScores());
        assertNoEstimations(sample);
    }

    /**
     * Checks that empty markers are rejected along with a pattern.
     */
    @Test
    void constructor_whenPatternAndEmptyMarkers_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        final var emptyMarkers = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> new CameraCalibratorSample(pattern, emptyMarkers));
    }

    /**
     * Checks the constructor taking a pattern, markers and quality scores.
     */
    @Test
    void constructor_whenPatternMarkersAndQualityScores_setsValues() {
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        final var sampledMarkers = createMarkers();
        final var qualityScores = new double[NUM_MARKERS];

        final var sample = new CameraCalibratorSample(pattern, sampledMarkers, qualityScores);

        assertSame(pattern, sample.getPattern());
        assertSame(sampledMarkers, sample.getSampledMarkers());
        assertSame(qualityScores, sample.getSampledMarkersQualityScores());
        assertNoEstimations(sample);
    }

    /**
     * Checks that too few quality scores are rejected along with a pattern.
     */
    @Test
    void constructor_whenPatternAndShortQualityScores_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.QR);
        final var sampledMarkers = createMarkers();
        final var shortQualityScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new CameraCalibratorSample(pattern, sampledMarkers, shortQualityScores));
    }

    /**
     * Checks the default pattern.
     */
    @Test
    void getPattern_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getPattern());
    }

    /**
     * Checks that the pattern can be modified.
     */
    @Test
    void setPattern_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample();

        final var pattern = Pattern2D.create(Pattern2DType.QR);
        sample.setPattern(pattern);

        assertSame(pattern, sample.getPattern());
    }

    /**
     * Checks the default sampled markers.
     */
    @Test
    void getSampledMarkers_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getSampledMarkers());
    }

    /**
     * Checks that the sampled markers can be modified.
     */
    @Test
    void setSampledMarkers_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample();

        final var sampledMarkers = createMarkers();
        sample.setSampledMarkers(sampledMarkers);

        assertSame(sampledMarkers, sample.getSampledMarkers());
    }

    /**
     * Checks that empty sampled markers are rejected.
     */
    @Test
    void setSampledMarkers_whenEmpty_throwsIllegalArgumentException() {
        final var sample = new CameraCalibratorSample();
        final var emptyMarkers = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> sample.setSampledMarkers(emptyMarkers));
    }

    /**
     * Checks the default quality scores.
     */
    @Test
    void getSampledMarkersQualityScores_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getSampledMarkersQualityScores());
    }

    /**
     * Checks that the quality scores can be modified.
     */
    @Test
    void setSampledMarkersQualityScores_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample();

        final var qualityScores = new double[NUM_MARKERS];
        sample.setSampledMarkersQualityScores(qualityScores);

        assertSame(qualityScores, sample.getSampledMarkersQualityScores());
    }

    /**
     * Checks that too few quality scores are rejected.
     */
    @Test
    void setSampledMarkersQualityScores_whenTooShort_throwsIllegalArgumentException() {
        final var sample = new CameraCalibratorSample();
        final var shortScores = new double[1];

        assertThrows(IllegalArgumentException.class, () -> sample.setSampledMarkersQualityScores(shortScores));
    }

    /**
     * Checks the quality scores computed from the distance to a center.
     */
    @Test
    void computeSampledMarkersQualityScores_whenWithOrWithoutCenter_returnsDistanceBasedScores() {
        final var randomizer = new UniformRandomizer();

        final var numMarkers = randomizer.nextInt(MIN_NUM_MARKERS, MAX_NUM_MARKERS);

        final var center = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var sampledMarkers = new ArrayList<Point2D>();
        final var scoresWithCenter = new double[numMarkers];
        final var scoresNoCenter = new double[numMarkers];
        for (var i = 0; i < numMarkers; i++) {
            final var marker = new InhomogeneousPoint2D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            sampledMarkers.add(marker);

            // distance with center at origin of coordinates
            final var distanceToOrigin = Math.sqrt(Math.pow(marker.getInhomX(), 2.0)
                    + Math.pow(marker.getInhomY(), 2.0));
            scoresNoCenter[i] = 1.0 / (1.0 + distanceToOrigin);

            // distance respect to center
            final var distanceToCenter = Math.sqrt(Math.pow(marker.getInhomX() - center.getInhomX(), 2.0)
                    + Math.pow(marker.getInhomY() - center.getInhomY(), 2.0));
            scoresWithCenter[i] = 1.0 / (1.0 + distanceToCenter);
        }

        // check correctness
        assertArrayEquals(scoresNoCenter, CameraCalibratorSample.computeSampledMarkersQualityScores(sampledMarkers),
                ABSOLUTE_ERROR);

        assertArrayEquals(scoresWithCenter, CameraCalibratorSample.computeSampledMarkersQualityScores(sampledMarkers,
                        center), ABSOLUTE_ERROR);
    }

    /**
     * Checks the default undistorted markers.
     */
    @Test
    void getUndistortedMarkers_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample(createMarkers());

        assertNull(sample.getUndistortedMarkers());
    }

    /**
     * Checks that the undistorted markers can be modified.
     */
    @Test
    void setUndistortedMarkers_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample(createMarkers());

        final var undistortedMarkers = createMarkers();
        sample.setUndistortedMarkers(undistortedMarkers);

        assertSame(undistortedMarkers, sample.getUndistortedMarkers());
    }

    /**
     * Checks the default homography.
     */
    @Test
    void getHomography_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getHomography());
    }

    /**
     * Checks that the homography can be modified.
     */
    @Test
    void setHomography_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample();

        final var homography = new ProjectiveTransformation2D();
        sample.setHomography(homography);

        assertSame(homography, sample.getHomography());
    }

    /**
     * Checks the default rotation.
     */
    @Test
    void getRotation_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getRotation());
    }

    /**
     * Checks that the rotation can be modified.
     */
    @Test
    void setRotation_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample();

        final var r = Rotation3D.create();
        sample.setRotation(r);

        assertSame(r, sample.getRotation());
    }

    /**
     * Checks the default camera center.
     */
    @Test
    void getCameraCenter_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getCameraCenter());
    }

    /**
     * Checks that the camera center can be modified.
     */
    @Test
    void setCameraCenter_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample();

        final var center = Point3D.create();
        sample.setCameraCenter(center);

        assertSame(center, sample.getCameraCenter());
    }

    /**
     * Checks the default camera.
     */
    @Test
    void getCamera_whenDefault_returnsDefaultValue() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getCamera());
    }

    /**
     * Checks that the camera can be modified.
     */
    @Test
    void setCamera_whenValid_updatesValue() {
        final var sample = new CameraCalibratorSample();

        final var camera = new PinholeCamera();
        sample.setCamera(camera);

        assertSame(camera, sample.getCamera());
    }

    /**
     * Checks homography estimation with a circles pattern.
     */
    @Test
    void estimateHomography_whenCirclesPattern_mapsPatternPointsToSamples()
            throws LockedException, NotReadyException, RobustEstimatorException, CoincidentPointsException {

        var totalPoints = 0;
        var avgTotalError = 0.0;
        for (var j = 0; j < 2 * TIMES; j++) {
            final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
            final var patternPoints = pattern.getIdealPoints();

            // assume that pattern points are located on a 3D plane
            // (for instance Z = 0), but can be really any plane
            final var points3D = new ArrayList<Point3D>();
            for (final var patternPoint : patternPoints) {
                points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                        1.0));
            }

            // create random camera to project 3D points
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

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

            // create sample with projected pattern markers
            final var sample = new CameraCalibratorSample(projectedPatternPoints, CameraCalibratorSample.
                    computeSampledMarkersQualityScores(projectedPatternPoints));

            // estimate homography using ideal markers as reference
            final var estimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create();
            final var homography = sample.estimateHomography(estimator, patternPoints);

            // check that points are properly transformed
            for (var i = 0; i < patternPoints.size(); i++) {
                final var distance = projectedPatternPoints.get(i).distanceTo(
                        homography.transformAndReturnNew(patternPoints.get(i)));
                avgTotalError += distance;
                totalPoints++;
            }
        }

        avgTotalError /= totalPoints;
        assertEquals(0.0, avgTotalError, 5.0 * VERY_LARGE_ABSOLUTE_ERROR);
    }

    /**
     * Checks homography estimation with a QR pattern.
     */
    @Test
    void estimateHomography_whenQrPattern_mapsPatternPointsToSamples()
            throws LockedException, NotReadyException, RobustEstimatorException {

        var totalPoints = 0;
        var avgTotalError = 0.0;
        for (var j = 0; j < 2 * TIMES; j++) {
            final var pattern = Pattern2D.create(Pattern2DType.QR);
            final var patternPoints = pattern.getIdealPoints();

            // assume that pattern points are located on a 3D plane
            // (for instance Z = 0), but can be really any plane
            final var points3D = new ArrayList<Point3D>();
            for (final var patternPoint : patternPoints) {
                points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                        1.0));
            }

            // create random camera to project 3D points
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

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

            // create sample with projected pattern markers
            final var sample = new CameraCalibratorSample(projectedPatternPoints,
                    CameraCalibratorSample.computeSampledMarkersQualityScores(projectedPatternPoints));

            // estimate homography using ideal markers as reference
            final var estimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create();
            final Transformation2D homography;
            try {
                homography = sample.estimateHomography(estimator, patternPoints);
            } catch (final CoincidentPointsException e) {
                continue;
            }

            // check that points are properly transformed
            for (var i = 0; i < patternPoints.size(); i++) {
                final var distance = projectedPatternPoints.get(i).distanceTo(homography.transformAndReturnNew(
                        patternPoints.get(i)));
                avgTotalError += distance;
                totalPoints++;
            }
        }

        avgTotalError /= totalPoints;
        assertEquals(0.0, avgTotalError, LARGE_ABSOLUTE_ERROR);
    }

    /**
     * Checks the estimation of rotation, center and camera.
     */
    @Test
    void computeCameraPose_whenHomographyIsSet_estimatesCameraPose()
            throws LockedException, NotReadyException, RobustEstimatorException, CoincidentPointsException,
            CalibrationException, NotAvailableException, WrongSizeException {

        var totalPoints = 0;
        var avgProjectionError = 0.0;
        var avgCenterError = 0.0;
        for (var j = 0; j < TIMES; j++) {
            final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
            final var patternPoints = pattern.getIdealPoints();

            // assume that pattern points are located on a 3D plane
            // (for instance Z = 0)
            final var points3D = new ArrayList<Point3D>();
            for (final var patternPoint : patternPoints) {
                points3D.add(new HomogeneousPoint3D(patternPoint.getInhomX(), patternPoint.getInhomY(), 0.0,
                        1.0));
            }

            // create random camera to project 3D points
            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var skewness = 0.0;
            final var horizontalPrincipalPoint = 0.0;
            final var verticalPrincipalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);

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

            // create sample with projected pattern markers
            final var sample = new CameraCalibratorSample(projectedPatternPoints,
                    CameraCalibratorSample.computeSampledMarkersQualityScores(projectedPatternPoints));

            // estimate homography using ideal markers as reference
            final var estimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create();
            final var homography = sample.estimateHomography(estimator, patternPoints);

            // set homography
            sample.setHomography(homography);

            // initially rotation, camera center and camera are null
            assertNull(sample.getRotation());
            assertNull(sample.getCameraCenter());
            assertNull(sample.getCamera());

            // compute camera pose
            sample.computeCameraPose(intrinsic);

            // check correctness

            // compare rotation
            final var sRotMat = sample.getRotation().asInhomogeneousMatrix();
            final var rotMat = rotation.asInhomogeneousMatrix();
            final var rotDiff = new Matrix(3, 3);
            for (var r = 0; r < ROTATION_SIZE; r++) {
                for (var c = 0; c < ROTATION_SIZE; c++) {
                    // signs of columns 1,2 and column 3 of rotation might
                    // be reversed and rotation would still be equal
                    rotDiff.setElementAt(r, c, Math.abs(sRotMat.getElementAt(r, c))
                            - Math.abs(rotMat.getElementAt(r, c)));
                }
            }
            assertEquals(0.0, Utils.normF(rotDiff), LARGE_ABSOLUTE_ERROR);

            // compare center
            avgCenterError += sample.getCameraCenter().distanceTo(cameraCenter);

            // compare camera parameters
            assertSame(sample.getCamera().getIntrinsicParameters(), intrinsic);
            assertSame(sample.getCamera().getCameraRotation(), sample.getRotation());
            assertEquals(0.0, sample.getCamera().getCameraCenter().distanceTo(sample.getCameraCenter()),
                    ABSOLUTE_ERROR);

            // project ideal pattern points using estimated camera and
            // compare against sampled points
            final var projectedPatternPoints2 = sample.getCamera().project(points3D);
            for (var i = 0; i < patternPoints.size(); i++) {
                final var distance = projectedPatternPoints.get(i).distanceTo(projectedPatternPoints2.get(i));
                avgProjectionError += distance;
                totalPoints++;
            }
        }

        avgProjectionError /= totalPoints;
        avgCenterError /= TIMES;
        assertEquals(0.0, avgProjectionError, ULTRA_LARGE_ABSOLUTE_ERROR);
        assertEquals(0.0, avgCenterError, ULTRA_LARGE_ABSOLUTE_ERROR);
    }

    /**
     * Checks that a sample has no distorted camera before being calibrated.
     */
    @Test
    void getDistortedCamera_whenNotCalibrated_returnsNull() {
        final var sample = new CameraCalibratorSample();

        assertNull(sample.getDistortedCamera());
    }

    /**
     * Checks that a copy of the distorted camera that has been set is returned on each call.
     *
     * @throws Exception if cameras cannot be compared.
     */
    @Test
    void getDistortedCamera_whenSet_returnsEquivalentNewInstance() throws Exception {
        final var sample = new CameraCalibratorSample();
        final var coefficients = new double[]{FIRST_COEFFICIENT, SECOND_COEFFICIENT};
        final var distortedCamera = new DistortedPinholeCamera(new PinholeCamera(), new RadialDistortion(coefficients));

        sample.setDistortedCamera(distortedCamera);
        final var result = sample.getDistortedCamera();

        assertNotSame(distortedCamera, result);
        assertNotSame(result, sample.getDistortedCamera());
        assertNotSame(distortedCamera.getCamera(), result.getCamera());
        assertEquals(distortedCamera.getCamera().getInternalMatrix(), result.getCamera().getInternalMatrix());
        assertArrayEquals(coefficients, ((RadialDistortion) result.getDistortion()).getKParams(), 0.0);
    }

    /**
     * Checks that the copy constructor creates a deep copy having the same state.
     *
     * @throws Exception if the sample cannot be created.
     */
    @Test
    void constructor_whenCopy_createsDeepCopy() throws Exception {
        final var sample = createFilledSample();

        final var result = new CameraCalibratorSample(sample);

        assertDeepCopy(sample, result);
    }

    /**
     * Checks that copying an empty sample keeps null values.
     */
    @Test
    void constructor_whenCopyOfEmptySample_keepsNullValues() {
        final var result = new CameraCalibratorSample(new CameraCalibratorSample());

        assertNull(result.getPattern());
        assertNull(result.getSampledMarkers());
        assertNull(result.getSampledMarkersQualityScores());
        assertNull(result.getDistortedCamera());
        assertNoEstimations(result);
    }

    /**
     * Checks that null markers are kept in copied lists.
     */
    @Test
    void constructor_whenCopyOfNullMarkers_keepsNullElements() {
        final var sample = new CameraCalibratorSample();
        final var markers = createMarkers();
        markers.set(0, null);
        sample.setSampledMarkers(markers);
        sample.setUndistortedMarkers(markers);

        final var result = new CameraCalibratorSample(sample);

        assertEquals(NUM_MARKERS, result.getSampledMarkers().size());
        assertNull(result.getSampledMarkers().getFirst());
        assertEquals(NUM_MARKERS, result.getUndistortedMarkers().size());
        assertNull(result.getUndistortedMarkers().getFirst());
    }

    /**
     * Checks that a null sample cannot be copied.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class,
                () -> new CameraCalibratorSample((CameraCalibratorSample) null));
    }

    /**
     * Checks that copy creates a deep copy having the same state.
     *
     * @throws Exception if the sample cannot be created.
     */
    @Test
    void copy_whenFilled_returnsDeepCopy() throws Exception {
        final var sample = createFilledSample();

        final var result = sample.copy();

        assertDeepCopy(sample, result);
    }

    /**
     * Checks that modifying nested objects of a copy does not change the original sample.
     *
     * @throws Exception if the sample cannot be created.
     */
    @Test
    void copy_whenCopyIsModified_doesNotChangeOriginal() throws Exception {
        final var sample = createFilledSample();
        final var result = sample.copy();

        ((CirclesPattern2D) result.getPattern()).setCols(PATTERN_COLS + 1);
        result.getSampledMarkers().getFirst().setInhomogeneousCoordinates(MODIFIED_VALUE, MODIFIED_VALUE);
        result.getUndistortedMarkers().getFirst().setInhomogeneousCoordinates(MODIFIED_VALUE, MODIFIED_VALUE);
        result.getSampledMarkersQualityScores()[0] = MODIFIED_VALUE;
        ((ProjectiveTransformation2D) result.getHomography()).setTranslation(MODIFIED_VALUE, MODIFIED_VALUE);
        result.getRotation().setAxisAndRotation(1.0, 0.0, 0.0, MODIFIED_VALUE);
        result.getCameraCenter().setInhomogeneousCoordinates(0.0, 0.0, 0.0);
        result.getCamera().setInternalMatrix(new PinholeCamera().getInternalMatrix());

        final var expected = createFilledSample();
        assertEquals(PATTERN_COLS, ((CirclesPattern2D) sample.getPattern()).getCols());
        assertEquals(MARKER_X, sample.getSampledMarkers().getFirst().getInhomX(), 0.0);
        assertEquals(MARKER_X, sample.getUndistortedMarkers().getFirst().getInhomX(), 0.0);
        assertEquals(QUALITY_SCORE, sample.getSampledMarkersQualityScores()[0], 0.0);
        assertEquals(((ProjectiveTransformation2D) expected.getHomography()).asMatrix(),
                ((ProjectiveTransformation2D) sample.getHomography()).asMatrix());
        assertEquals(expected.getRotation().asInhomogeneousMatrix(), sample.getRotation().asInhomogeneousMatrix());
        assertEquals(0.0, expected.getCameraCenter().distanceTo(sample.getCameraCenter()), 0.0);
        assertEquals(expected.getCamera().getInternalMatrix(), sample.getCamera().getInternalMatrix());
    }

    /**
     * Checks that the whole state is replaced, without writing into the previous nested objects.
     *
     * @throws Exception if the sample cannot be created.
     */
    @Test
    void copyFrom_whenFilled_replacesState() throws Exception {
        final var sample = createFilledSample();
        final var previousMarker = Point2D.create();
        final var previousMarkers = createMarkers();
        previousMarkers.set(0, previousMarker);
        final var previousPattern = new CirclesPattern2D();
        final var result = new CameraCalibratorSample(previousPattern, previousMarkers);

        result.copyFrom(sample);

        assertDeepCopy(sample, result);
        assertNotSame(previousPattern, result.getPattern());
        assertNotSame(previousMarkers, result.getSampledMarkers());
        assertEquals(CirclesPattern2D.DEFAULT_COLS, previousPattern.getCols());
        assertSame(previousMarker, previousMarkers.getFirst());
    }

    /**
     * Checks that copying from an empty sample clears all values.
     *
     * @throws Exception if the sample cannot be created.
     */
    @Test
    void copyFrom_whenEmptySource_clearsState() throws Exception {
        final var result = createFilledSample();

        result.copyFrom(new CameraCalibratorSample());

        assertNull(result.getPattern());
        assertNull(result.getSampledMarkers());
        assertNull(result.getSampledMarkersQualityScores());
        assertNull(result.getDistortedCamera());
        assertNoEstimations(result);
    }

    /**
     * Checks that a null sample cannot be copied from.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var sample = new CameraCalibratorSample();

        assertThrows(NullPointerException.class, () -> sample.copyFrom(null));
    }

    /**
     * Checks that copying a sample from itself keeps its state.
     *
     * @throws Exception if the sample cannot be created.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() throws Exception {
        final var sample = createFilledSample();
        final var pattern = sample.getPattern();
        final var markers = sample.getSampledMarkers();
        final var camera = sample.getCamera();

        sample.copyFrom(sample);

        assertSame(pattern, sample.getPattern());
        assertSame(markers, sample.getSampledMarkers());
        assertSame(camera, sample.getCamera());
    }

    /**
     * Checks that an instance of another class cannot be copied from, keeping the state.
     */
    @Test
    void copyFrom_whenOtherClass_throwsIllegalArgumentException() {
        final var markers = createMarkers();
        final var sample = new CameraCalibratorSample(markers);
        final var other = mock(CameraCalibratorSample.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> sample.copyFrom(other));

        assertSame(markers, sample.getSampledMarkers());
    }

    /**
     * Checks that the state is copied into the provided sample.
     *
     * @throws Exception if the sample cannot be created.
     */
    @Test
    void copyTo_whenFilled_replacesResultState() throws Exception {
        final var sample = createFilledSample();
        final var result = new CameraCalibratorSample();

        sample.copyTo(result);

        assertDeepCopy(sample, result);
    }

    /**
     * Creates a sample having all of its fields set.
     *
     * @return a filled sample.
     * @throws Exception if the sample cannot be created.
     */
    private static CameraCalibratorSample createFilledSample() throws Exception {
        final var pattern = new CirclesPattern2D();
        pattern.setCols(PATTERN_COLS);
        final var sample = new CameraCalibratorSample(pattern, createDistinctMarkers(), createScores());
        sample.setUndistortedMarkers(createDistinctMarkers());
        final var homography = new ProjectiveTransformation2D();
        homography.setTranslation(MARKER_X, MARKER_Y);
        sample.setHomography(homography);
        sample.setRotation(new MatrixRotation3D(ROLL_ANGLE, 0.0, 0.0));
        sample.setCameraCenter(new InhomogeneousPoint3D(MARKER_X, MARKER_Y, MODIFIED_VALUE));
        sample.setCamera(createCamera());
        sample.setDistortedCamera(new DistortedPinholeCamera(createCamera(),
                new RadialDistortion(new double[]{FIRST_COEFFICIENT, SECOND_COEFFICIENT})));
        return sample;
    }

    /**
     * Creates a camera having non default parameters.
     *
     * @return a camera.
     */
    private static PinholeCamera createCamera() {
        return new PinholeCamera(new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, MARKER_X,
                MARKER_Y, 0.0), new MatrixRotation3D(ROLL_ANGLE, 0.0, 0.0),
                new InhomogeneousPoint3D(MARKER_X, MARKER_Y, MODIFIED_VALUE));
    }

    /**
     * Creates markers at distinct positions.
     *
     * @return list of markers.
     */
    private static List<Point2D> createDistinctMarkers() {
        final var markers = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_MARKERS; i++) {
            markers.add(new InhomogeneousPoint2D(MARKER_X + i, MARKER_Y - i));
        }
        return markers;
    }

    /**
     * Creates quality scores having a non default first value.
     *
     * @return quality scores.
     */
    private static double[] createScores() {
        final var scores = new double[NUM_MARKERS];
        scores[0] = QUALITY_SCORE;
        return scores;
    }

    /**
     * Checks that two lists of markers have equal points in other instances.
     *
     * @param expected expected markers.
     * @param actual   actual markers.
     */
    private static void assertEqualMarkers(final List<Point2D> expected, final List<Point2D> actual) {
        assertNotSame(expected, actual);
        assertEquals(expected.size(), actual.size());
        for (var i = 0; i < expected.size(); i++) {
            assertNotSame(expected.get(i), actual.get(i));
            assertEquals(expected.get(i).getInhomX(), actual.get(i).getInhomX(), 0.0);
            assertEquals(expected.get(i).getInhomY(), actual.get(i).getInhomY(), 0.0);
        }
    }

    /**
     * Checks that a filled sample has been deeply copied into another one.
     *
     * @param expected original sample.
     * @param actual   copied sample.
     * @throws Exception if values cannot be compared.
     */
    private static void assertDeepCopy(final CameraCalibratorSample expected, final CameraCalibratorSample actual)
            throws Exception {
        assertNotSame(expected, actual);
        assertSame(expected.getClass(), actual.getClass());

        assertNotSame(expected.getPattern(), actual.getPattern());
        assertSame(CirclesPattern2D.class, actual.getPattern().getClass());
        assertEquals(PATTERN_COLS, ((CirclesPattern2D) actual.getPattern()).getCols());

        assertEqualMarkers(expected.getSampledMarkers(), actual.getSampledMarkers());
        assertEqualMarkers(expected.getUndistortedMarkers(), actual.getUndistortedMarkers());

        assertNotSame(expected.getSampledMarkersQualityScores(), actual.getSampledMarkersQualityScores());
        assertArrayEquals(expected.getSampledMarkersQualityScores(), actual.getSampledMarkersQualityScores(), 0.0);

        assertNotSame(expected.getHomography(), actual.getHomography());
        assertEquals(((ProjectiveTransformation2D) expected.getHomography()).asMatrix(),
                ((ProjectiveTransformation2D) actual.getHomography()).asMatrix());

        assertNotSame(expected.getRotation(), actual.getRotation());
        assertEquals(expected.getRotation().asInhomogeneousMatrix(), actual.getRotation().asInhomogeneousMatrix());

        assertNotSame(expected.getCameraCenter(), actual.getCameraCenter());
        assertEquals(0.0, expected.getCameraCenter().distanceTo(actual.getCameraCenter()), 0.0);

        assertNotSame(expected.getCamera(), actual.getCamera());
        assertEquals(expected.getCamera().getInternalMatrix(), actual.getCamera().getInternalMatrix());

        final var expectedDistorted = expected.getDistortedCamera();
        final var actualDistorted = actual.getDistortedCamera();
        assertEquals(expectedDistorted.getCamera().getInternalMatrix(),
                actualDistorted.getCamera().getInternalMatrix());
        assertArrayEquals(((RadialDistortion) expectedDistorted.getDistortion()).getKParams(),
                ((RadialDistortion) actualDistorted.getDistortion()).getKParams(), 0.0);
    }

    /**
     * Creates the default markers used by the tests.
     *
     * @return list of markers.
     */
    private static ArrayList<Point2D> createMarkers() {
        final var markers = new ArrayList<Point2D>();
        for (var i = 0; i < NUM_MARKERS; i++) {
            markers.add(Point2D.create());
        }
        return markers;
    }

    /**
     * Checks that nothing has been estimated yet for a sample.
     *
     * @param sample sample to be checked.
     */
    private static void assertNoEstimations(final CameraCalibratorSample sample) {
        assertNull(sample.getUndistortedMarkers());
        assertNull(sample.getHomography());
        assertNull(sample.getRotation());
        assertNull(sample.getCameraCenter());
        assertNull(sample.getCamera());
    }
}
