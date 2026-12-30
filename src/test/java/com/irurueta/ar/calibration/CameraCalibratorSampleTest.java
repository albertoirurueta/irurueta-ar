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

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;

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
