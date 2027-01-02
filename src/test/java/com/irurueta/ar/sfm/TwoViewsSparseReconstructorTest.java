/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.MetricTransformation3DRobustEstimator;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.time.Duration;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/** Tests for {@link TwoViewsSparseReconstructor}. */
@ExtendWith(MockitoExtension.class)
class TwoViewsSparseReconstructorTest {

    /** Minimum random value for general configurations. */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /** Maximum random value for general configurations. */
    private static final double MAX_RANDOM_VALUE = 100.0;

    /** Minimum random value for planar configurations. */
    private static final double MIN_RANDOM_VALUE_PLANAR = -1500.0;

    /** Maximum random value for planar configurations. */
    private static final double MAX_RANDOM_VALUE_PLANAR = 1500.0;

    /** Minimum focal length for essential matrix based tests. */
    private static final double MIN_FOCAL_LENGTH_ESSENTIAL = 750.0;

    /** Maximum focal length for essential matrix based tests. */
    private static final double MAX_FOCAL_LENGTH_ESSENTIAL = 1500.0;

    /** Minimum focal length for DIAC based tests. */
    private static final double MIN_FOCAL_LENGTH_DIAC = 1.0;

    /** Maximum focal length for DIAC based tests. */
    private static final double MAX_FOCAL_LENGTH_DIAC = 100.0;

    /** Minimum principal point coordinate for essential matrix based tests. */
    private static final double MIN_PRINCIPAL_POINT_ESSENTIAL = 100.0;

    /** Maximum principal point coordinate for essential matrix based tests. */
    private static final double MAX_PRINCIPAL_POINT_ESSENTIAL = 400.0;

    /** Minimum principal point coordinate for DIAC based tests. */
    private static final double MIN_PRINCIPAL_POINT_DIAC = 10.0;

    /** Maximum principal point coordinate for DIAC based tests. */
    private static final double MAX_PRINCIPAL_POINT_DIAC = 20.0;

    /** Minimum rotation angle of the second camera, in degrees. */
    private static final double MIN_ANGLE_DEGREES = -30.0;

    /** Maximum rotation angle of the second camera, in degrees. */
    private static final double MAX_ANGLE_DEGREES = -15.0;

    /** Minimum camera separation for DIAC based tests. */
    private static final double MIN_CAMERA_SEPARATION_DIAC = 5.0;

    /** Maximum camera separation for DIAC based tests. */
    private static final double MAX_CAMERA_SEPARATION_DIAC = 10.0;

    /** Minimum camera separation for essential matrix based tests. */
    private static final double MIN_CAMERA_SEPARATION_ESSENTIAL = 500.0;

    /** Maximum camera separation for essential matrix based tests. */
    private static final double MAX_CAMERA_SEPARATION_ESSENTIAL = 1000.0;

    /** Minimum number of points to reconstruct. */
    private static final int MIN_NUM_POINTS = 25;

    /** Maximum number of points to reconstruct. */
    private static final int MAX_NUM_POINTS = 50;

    /** Minimum random offset of points for essential matrix based tests. */
    private static final double MIN_LAMBDA_ESSENTIAL = -1000.0;

    /** Maximum random offset of points for essential matrix based tests. */
    private static final double MAX_LAMBDA_ESSENTIAL = 1000.0;

    /** Minimum random offset of points for DIAC based tests. */
    private static final double MIN_LAMBDA_DIAC = 100.0;

    /** Maximum random offset of points for DIAC based tests. */
    private static final double MAX_LAMBDA_DIAC = 500.0;

    /** Maximum number of attempts of each randomized test. */
    private static final int TIMES = 500;

    /** Maximum number of tries to find a point in front of both cameras. */
    private static final int MAX_TRIES = 5000;

    /** Tolerance for accurate comparisons. */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /** Tolerance for less accurate comparisons. */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-3;

    /** Fewer samples than needed to estimate a fundamental matrix. */
    private static final int FEW_SAMPLES = 3;

    /** Fewer matches than needed to estimate a fundamental matrix. */
    private static final int FEW_MATCHES = 5;

    /** Number of samples and matches enough to estimate a fundamental matrix. */
    private static final int ENOUGH_MATCHES = 20;

    /** Coordinates of the samples that fit no fundamental matrix. */
    private static final double SAMPLE_COORDINATE = 1.0;

    /** Position of the id of the view when its samples are requested. */
    private static final int VIEW_ARGUMENT = 1;

    /** Position of the samples of the view when they are requested. */
    private static final int SAMPLES_ARGUMENT = 2;

    /** Position of the samples of the first view when matches are requested. */
    private static final int FIRST_SAMPLES_ARGUMENT = 1;

    /** Position of the samples of the second view when matches are requested. */
    private static final int SECOND_SAMPLES_ARGUMENT = 2;

    /** Position of the list of matches when they are requested. */
    private static final int MATCHES_ARGUMENT = 5;

    /** Maximum time a reconstruction can take before it is considered to be looping forever. */
    private static final Duration TIMEOUT = Duration.ofMinutes(1);

    /** Number of views processed by the listener. */
    private int viewCount = 0;

    /** Fundamental matrix received by the listener. */
    private EstimatedFundamentalMatrix estimatedFundamentalMatrix;

    /** First camera received by the listener. */
    private EstimatedCamera estimatedCamera1;

    /** Second camera received by the listener. */
    private EstimatedCamera estimatedCamera2;

    /** Reconstructed points received by the listener. */
    private List<ReconstructedPoint3D> reconstructedPoints;

    /** Whether the listener was notified of the start. */
    private boolean started;

    /** Whether the listener was notified of the finish. */
    private boolean finished;

    /** Whether the listener was notified of a failure. */
    private boolean failed;

    /** Whether the listener was notified of a cancellation. */
    private boolean cancelled;

    /** Listener given to reconstructors that are only constructed. */
    @Mock
    private TwoViewsSparseReconstructorListener listener;

    /** Resets the values received by the listeners. */
    @BeforeEach
    void setUp() {
        viewCount = 0;
        estimatedFundamentalMatrix = null;
        estimatedCamera1 = estimatedCamera2 = null;
        reconstructedPoints = null;
        started = finished = failed = cancelled = false;
    }

    /** Verifies that the constructor taking a listener sets default values. */
    @Test
    void constructor_whenListener_returnsDefaultValues() {
        final var reconstructor = new TwoViewsSparseReconstructor(listener);

        // check default values
        assertNotNull(reconstructor.getConfiguration());
        assertSame(listener, reconstructor.getListener());
        assertFalse(reconstructor.isRunning());
        assertFalse(reconstructor.isCancelled());
        assertFalse(reconstructor.hasFailed());
        assertFalse(reconstructor.isFinished());
        assertEquals(0, reconstructor.getViewCount());
        assertNull(reconstructor.getEstimatedFundamentalMatrix());
        assertNull(reconstructor.getEstimatedCamera1());
        assertNull(reconstructor.getEstimatedCamera2());
        assertNull(reconstructor.getReconstructedPoints());
    }

    /** Verifies that the constructor taking a configuration and a listener sets default values. */
    @Test
    void constructor_whenConfigurationAndListener_returnsDefaultValues() {
        final var configuration = new TwoViewsSparseReconstructorConfiguration();

        final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

        // check default values
        assertSame(configuration, reconstructor.getConfiguration());
        assertSame(listener, reconstructor.getListener());
        assertFalse(reconstructor.isRunning());
        assertFalse(reconstructor.isCancelled());
        assertFalse(reconstructor.hasFailed());
        assertEquals(0, reconstructor.getViewCount());
        assertNull(reconstructor.getEstimatedFundamentalMatrix());
        assertNull(reconstructor.getEstimatedCamera1());
        assertNull(reconstructor.getEstimatedCamera2());
        assertNull(reconstructor.getReconstructedPoints());
    }

    /** Verifies that general points are reconstructed using the essential matrix method. */
    @Test
    void start_whenGeneralPointsAndEssentialMatrix_reconstructsPoints()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPoint = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPoint,
                    principalPoint, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            final var listener = new TwoViewsSparseReconstructorListener() {

                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Ignores rejected samples. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    // no action needed
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints; i++) {
                final var p = reconstructedPoints3D.get(i);
                assertTrue(estCam1.isPointInFrontOfCamera(p));
                assertTrue(estCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    reconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints; i++) {
                if (!points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that general points are reconstructed using the DIAC method. */
    @Test
    void start_whenGeneralPointsAndDualImageOfAbsoluteConic_reconstructsPoints()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_DIAC, MAX_FOCAL_LENGTH_DIAC);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);
            configuration.setInitialCamerasAspectRatio(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_DIAC, MAX_CAMERA_SEPARATION_DIAC);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_DIAC, MAX_LAMBDA_DIAC);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!front1 || !front2);

                if (maxTriesReached) {
                    break;
                }

                points3D.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (maxTriesReached) {
                continue;
            }

            final var listener = new TwoViewsSparseReconstructorListener() {

                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Ignores rejected samples. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    // no action needed
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            if (!finished) {
                continue;
            }

            // check correctness
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that most of the points are in front of both cameras
            var valid = 0;
            var invalid = 0;
            for (var i = 0; i < numPoints; i++) {
                if (reconstructedPoints.get(i).isInlier()) {
                    final var p = reconstructedPoints3D.get(i);
                    assertTrue(estCam1.isPointInFrontOfCamera(p));
                    assertTrue(estCam2.isPointInFrontOfCamera(p));
                    valid++;
                } else {
                    invalid++;
                }
            }

            assertTrue(valid >= invalid);

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    reconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = new InhomogeneousPoint3D(scaledCamera1.getCameraCenter());
            final var scaledCenter2 = new InhomogeneousPoint3D(scaledCamera2.getCameraCenter());

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints; i++) {
                if (!points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that general points are reconstructed using DAQ and essential matrix with a zero principal point. */
    @Test
    void start_whenGeneralPointsDaqAndEssentialMatrixWithZeroPrincipalPoint_reconstructsPoints()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = 0.0;
            final var principalPointY = 0.0;

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    leftFront = camera1.isPointInFrontOfCamera(point3D);
                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!leftFront || !rightFront);

                if (maxTriesReached) {
                    break;
                }

                points3D.add(point3D);

                // here world point is in front of both cameras

                // project world point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (maxTriesReached) {
                continue;
            }

            final var listener = new TwoViewsSparseReconstructorListener() {
                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Ignores rejected samples. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    // no action needed
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints; i++) {
                final var p = reconstructedPoints3D.get(i);
                assertTrue(estCam1.isPointInFrontOfCamera(p));
                assertTrue(estCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    reconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints; i++) {
                if (!points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that general points are reconstructed using DAQ and essential matrix. */
    @Test
    void start_whenGeneralPointsDaqAndEssentialMatrix_reconstructsPoints()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D = new ArrayList<InhomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    leftFront = camera1.isPointInFrontOfCamera(point3D);
                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!leftFront || !rightFront);

                if (maxTriesReached) {
                    break;
                }

                points3D.add(point3D);

                // here world point is in front of both cameras

                // project world point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (maxTriesReached) {
                continue;
            }

            final var listener = new TwoViewsSparseReconstructorListener() {
                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Ignores rejected samples. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    // no action needed
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints; i++) {
                final var p = reconstructedPoints3D.get(i);
                assertTrue(estCam1.isPointInFrontOfCamera(p));
                assertTrue(estCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    reconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));

            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints; i++) {
                if (!points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that cameras are estimated from general points using the DAQ method. */
    @Test
    void start_whenGeneralPointsAndDualAbsoluteQuadric_estimatesCameras()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            LockedException, RobustEstimatorException, AlgebraException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            double lambdaX;
            double lambdaY;
            double lambdaZ;

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            InhomogeneousPoint3D point3D;
            final var points3D = new ArrayList<Point3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean leftFront;
            boolean rightFront;
            var maxTriesReached = false;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    lambdaX = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaY = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);
                    lambdaZ = randomizer.nextDouble(MIN_LAMBDA_ESSENTIAL, MAX_LAMBDA_ESSENTIAL);

                    point3D = new InhomogeneousPoint3D(
                            centralCommonPoint.getInhomX() + lambdaX,
                            centralCommonPoint.getInhomY() + lambdaY,
                            centralCommonPoint.getInhomZ() + lambdaZ);

                    leftFront = camera1.isPointInFrontOfCamera(point3D);
                    rightFront = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        maxTriesReached = true;
                        break;
                    }
                    numTry++;
                } while (!leftFront || !rightFront);

                if (maxTriesReached) {
                    break;
                }

                points3D.add(point3D);

                // here world point is in front of both cameras

                // project world point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            final var listener = new TwoViewsSparseReconstructorListener() {
                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Ignores rejected samples. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    // no action needed
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor,
                        final List<Sample2D> samples1, final List<Sample2D> samples2,
                        final int viewId1, final int viewId2, final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1,
                        final int viewId2, final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            if (maxTriesReached) {
                continue;
            }

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            assertTrue(started);
            assertTrue(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale, rotation and translation)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < points3D.size(); i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            final var transformationEstimator = MetricTransformation3DRobustEstimator.create(reconstructedPoints3D,
                    points3D, RobustEstimatorMethod.LMEDS);

            final var transformation = transformationEstimator.estimate();

            final var transformedCamera1 = transformation.transformAndReturnNew(estCam1);
            final var transformedCamera2 = transformation.transformAndReturnNew(estCam2);

            // check cameras intrinsics are correct (rotation, center and points
            // might contain large errors and for that reason we do not checked)
            transformedCamera1.decompose();
            transformedCamera2.decompose();

            final var transformedIntrinsic1 = transformedCamera1.getIntrinsicParameters();
            final var transformedIntrinsic2 = transformedCamera2.getIntrinsicParameters();

            assertEquals(transformedIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            assertEquals(transformedIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getSkewness(), intrinsic.getSkewness(), LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);
            assertEquals(transformedIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    LARGE_ABSOLUTE_ERROR);

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that planar points are reconstructed using the essential matrix method. */
    @Test
    void start_whenPlanarPointsAndEssentialMatrix_reconstructsPoints()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = 0.0;
            final var principalPointY = 0.0;

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setInitialIntrinsic1(intrinsic);
            configuration.setInitialIntrinsic2(intrinsic);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in
            // a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            final var points3D = new ArrayList<HomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            final var listener = new TwoViewsSparseReconstructorListener() {

                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Counts the rejected view too, so that no further views are requested. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR) ||
                    fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints; i++) {
                final var p = reconstructedPoints3D.get(i);
                assertTrue(estCam1.isPointInFrontOfCamera(p));
                assertTrue(estCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    reconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledIntrinsic1 = scaledCamera1.getIntrinsicParameters();
            final var scaledIntrinsic2 = scaledCamera2.getIntrinsicParameters();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();
            final var scaledRotation2 = scaledCamera2.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, ABSOLUTE_ERROR));
            if (!center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(center2.equals(scaledCenter2, LARGE_ABSOLUTE_ERROR));


            assertEquals(scaledIntrinsic1.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic1.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertEquals(scaledIntrinsic2.getHorizontalFocalLength(), intrinsic.getHorizontalFocalLength(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalFocalLength(), intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getSkewness(), intrinsic.getSkewness(), ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getHorizontalPrincipalPoint(), intrinsic.getHorizontalPrincipalPoint(),
                    ABSOLUTE_ERROR);
            assertEquals(scaledIntrinsic2.getVerticalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                    ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            if (!scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(scaledRotation2.asInhomogeneousMatrix().equals(rotation2.asInhomogeneousMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints; i++) {
                if (!points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that cameras are estimated from planar points using the DIAC method. */
    @Test
    void start_whenPlanarPointsAndDualImageOfAbsoluteConic_estimatesCameras()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {
        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_DIAC, MAX_PRINCIPAL_POINT_DIAC);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);
            configuration.setInitialCamerasAspectRatio(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in
            // a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            final var listener = new TwoViewsSparseReconstructorListener() {

                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Counts the rejected view too, so that no further views are requested. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1,
                        final int viewId2, final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that most of the points are in front of both cameras
            var valid = 0;
            var invalid = 0;
            for (var i = 0; i < numPoints; i++) {
                if (reconstructedPoints.get(i).isInlier()) {
                    final var p = reconstructedPoints3D.get(i);
                    assertTrue(estCam1.isPointInFrontOfCamera(p));
                    assertTrue(estCam2.isPointInFrontOfCamera(p));
                    valid++;
                } else {
                    invalid++;
                }
            }

            if (valid < invalid) {
                continue;
            }

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = new InhomogeneousPoint3D(scaledCamera1.getCameraCenter());
            final var scaledCenter2 = new InhomogeneousPoint3D(scaledCamera2.getCameraCenter());

            final var scaledRotation1 = scaledCamera1.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that planar points are reconstructed using DAQ and essential matrix with a zero principal point. */
    @Test
    void start_whenPlanarPointsDaqAndEssentialMatrixWithZeroPrincipalPoint_reconstructsPoints()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = 0.0;
            final var principalPointY = 0.0;

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in
            // a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            final var points3D = new ArrayList<HomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        fail("max tries reached");
                    }
                    numTry++;
                } while (!front1 || !front2);
                points3D.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            final var listener = new TwoViewsSparseReconstructorListener() {

                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Counts the rejected view too, so that no further views are requested. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final List<MatchedSamples> matches, final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints; i++) {
                final var p = reconstructedPoints3D.get(i);
                assertTrue(estCam1.isPointInFrontOfCamera(p));
                assertTrue(estCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    reconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(center1.equals(scaledCenter1, LARGE_ABSOLUTE_ERROR));

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints; i++) {
                if (!points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that planar points are reconstructed using DAQ and essential matrix. */
    @Test
    void start_whenPlanarPointsDaqAndEssentialMatrix_reconstructsPoints()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(
                    InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(
                    MIN_CAMERA_SEPARATION_ESSENTIAL, MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in
            // a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            final var points3D = new ArrayList<HomogeneousPoint3D>();
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            var failedIter = false;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        failedIter = true;
                        break;
                    }
                    numTry++;
                } while (!front1 || !front2);

                if (failedIter) {
                    break;
                }

                points3D.add(point3D);

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (failedIter) {
                continue;
            }

            final var listener = new TwoViewsSparseReconstructorListener() {

                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Counts the rejected view too, so that no further views are requested. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    TwoViewsSparseReconstructorTest.this.failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(this.failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(this.failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            final var reconstructedPoints3D = new ArrayList<Point3D>();
            for (var i = 0; i < numPoints; i++) {
                reconstructedPoints3D.add(reconstructedPoints.get(i).getPoint());
            }

            // check that all points are in front of both cameras
            for (var i = 0; i < numPoints; i++) {
                final var p = reconstructedPoints3D.get(i);
                assertTrue(estCam1.isPointInFrontOfCamera(p));
                assertTrue(estCam2.isPointInFrontOfCamera(p));
            }

            final var estimatedCenter1 = estCam1.getCameraCenter();
            final var estimatedCenter2 = estCam2.getCameraCenter();

            // transform points and cameras to account for scale change
            final var baseline = center1.distanceTo(center2);
            final var estimatedBaseline = estimatedCenter1.distanceTo(estimatedCenter2);
            final var scale = baseline / estimatedBaseline;

            final var scaleTransformation = new MetricTransformation3D(scale);

            final var scaledCamera1 = scaleTransformation.transformAndReturnNew(estCam1);
            final var scaledCamera2 = scaleTransformation.transformAndReturnNew(estCam2);

            final var scaledReconstructionPoints3D = scaleTransformation.transformPointsAndReturnNew(
                    reconstructedPoints3D);

            scaledCamera1.decompose();
            scaledCamera2.decompose();

            final var scaledCenter1 = scaledCamera1.getCameraCenter();
            final var scaledCenter2 = scaledCamera2.getCameraCenter();

            final var scaledRotation1 = scaledCamera1.getCameraRotation();

            final var scaledBaseline = scaledCenter1.distanceTo(scaledCenter2);

            // check cameras are correct
            if (Math.abs(scaledBaseline - baseline) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(scaledBaseline, baseline, LARGE_ABSOLUTE_ERROR);

            assertTrue(scaledRotation1.asInhomogeneousMatrix().equals(rotation1.asInhomogeneousMatrix(),
                    ABSOLUTE_ERROR));

            // check that points are correct
            var validPoints = true;
            for (var i = 0; i < numPoints; i++) {
                if (!points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(points3D.get(i).equals(scaledReconstructionPoints3D.get(i), LARGE_ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** Verifies that cameras are estimated from planar points using the DAQ method. */
    @Test
    void start_whenPlanarPointsAndDualAbsoluteQuadric_estimatesCameras()
            throws InvalidPairOfCamerasException, CameraException, NotReadyException, NotAvailableException,
            AlgebraException {

        var numValid = 0;
        for (var t = 0; t < TIMES; t++) {
            final var configuration = new TwoViewsSparseReconstructorConfiguration();
            configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);

            final var randomizer = new UniformRandomizer();
            final var focalLength = randomizer.nextDouble(MIN_FOCAL_LENGTH_ESSENTIAL, MAX_FOCAL_LENGTH_ESSENTIAL);
            final var aspectRatio = configuration.getInitialCamerasAspectRatio();
            final var skewness = 0.0;
            final var principalPointX = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);
            final var principalPointY = randomizer.nextDouble(MIN_PRINCIPAL_POINT_ESSENTIAL,
                    MAX_PRINCIPAL_POINT_ESSENTIAL);

            configuration.setPrincipalPointX(principalPointX);
            configuration.setPrincipalPointY(principalPointY);

            final var intrinsic = new PinholeCameraIntrinsicParameters(focalLength, focalLength, principalPointX,
                    principalPointY, skewness);
            intrinsic.setAspectRatioKeepingHorizontalFocalLength(aspectRatio);

            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION_ESSENTIAL,
                    MAX_CAMERA_SEPARATION_ESSENTIAL);

            final var center1 = new InhomogeneousPoint3D(0.0, 0.0, 0.0);
            final var center2 = new InhomogeneousPoint3D(
                    center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation,
                    center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var camera1 = new PinholeCamera(intrinsic, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic, rotation2, center2);

            final var fundamentalMatrix = new FundamentalMatrix(camera1, camera2);

            // create 3D points laying in front of both cameras and laying in
            // a plane

            // 1st find an approximate central point by intersecting the axis
            // planes of both cameras
            final var horizontalPlane1 = camera1.getHorizontalAxisPlane();
            final var verticalPlane1 = camera1.getVerticalAxisPlane();
            final var horizontalPlane2 = camera2.getHorizontalAxisPlane();
            final var verticalPlane2 = camera2.getVerticalAxisPlane();
            final var planesIntersectionMatrix = new Matrix(Plane.PLANE_NUMBER_PARAMS, Plane.PLANE_NUMBER_PARAMS);
            planesIntersectionMatrix.setElementAt(0, 0, verticalPlane1.getA());
            planesIntersectionMatrix.setElementAt(0, 1, verticalPlane1.getB());
            planesIntersectionMatrix.setElementAt(0, 2, verticalPlane1.getC());
            planesIntersectionMatrix.setElementAt(0, 3, verticalPlane1.getD());

            planesIntersectionMatrix.setElementAt(1, 0, horizontalPlane1.getA());
            planesIntersectionMatrix.setElementAt(1, 1, horizontalPlane1.getB());
            planesIntersectionMatrix.setElementAt(1, 2, horizontalPlane1.getC());
            planesIntersectionMatrix.setElementAt(1, 3, horizontalPlane1.getD());

            planesIntersectionMatrix.setElementAt(2, 0, verticalPlane2.getA());
            planesIntersectionMatrix.setElementAt(2, 1, verticalPlane2.getB());
            planesIntersectionMatrix.setElementAt(2, 2, verticalPlane2.getC());
            planesIntersectionMatrix.setElementAt(2, 3, verticalPlane2.getD());

            planesIntersectionMatrix.setElementAt(3, 0, horizontalPlane2.getA());
            planesIntersectionMatrix.setElementAt(3, 1, horizontalPlane2.getB());
            planesIntersectionMatrix.setElementAt(3, 2, horizontalPlane2.getC());
            planesIntersectionMatrix.setElementAt(3, 3, horizontalPlane2.getD());

            final var decomposer = new SingularValueDecomposer(planesIntersectionMatrix);
            decomposer.decompose();
            final var v = decomposer.getV();
            final var centralCommonPoint = new HomogeneousPoint3D(
                    v.getElementAt(0, 3),
                    v.getElementAt(1, 3),
                    v.getElementAt(2, 3),
                    v.getElementAt(3, 3));

            final var principalAxis1 = camera1.getPrincipalAxisArray();
            final var principalAxis2 = camera2.getPrincipalAxisArray();
            final var avgPrincipalAxis = ArrayUtils.multiplyByScalarAndReturnNew(
                    ArrayUtils.sumAndReturnNew(principalAxis1, principalAxis2), 0.5);

            final var plane = new Plane(centralCommonPoint, avgPrincipalAxis);
            plane.normalize();

            final var planeA = plane.getA();
            final var planeB = plane.getB();
            final var planeC = plane.getC();
            final var planeD = plane.getD();

            final var numPoints = randomizer.nextInt(MIN_NUM_POINTS, MAX_NUM_POINTS);

            HomogeneousPoint3D point3D;
            Point2D projectedPoint1;
            Point2D projectedPoint2;
            final var projectedPoints1 = new ArrayList<Point2D>();
            final var projectedPoints2 = new ArrayList<Point2D>();
            boolean front1;
            boolean front2;
            var failedIter = false;
            for (var i = 0; i < numPoints; i++) {
                // generate points and ensure they lie in front of both cameras
                var numTry = 0;
                do {
                    // get a random point belonging to the plane
                    // a*x + b*y + c*z + d*w = 0
                    // y = -(a*x + c*z + d*w)/b or x = -(b*y + c*z + d*w)/a
                    final double homX;
                    final double homY;
                    final var homW = 1.0;
                    final var homZ = randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE);
                    if (Math.abs(planeB) > ABSOLUTE_ERROR) {
                        homX = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homY = -(planeA * homX + planeC * homZ + planeD * homW) / planeB;
                    } else {
                        homY = randomizer.nextDouble(MIN_RANDOM_VALUE_PLANAR, MAX_RANDOM_VALUE_PLANAR);
                        homX = -(planeB * homY + planeC * homZ + planeD * homW) / planeA;
                    }

                    point3D = new HomogeneousPoint3D(homX, homY, homZ, homW);

                    assertTrue(plane.isLocus(point3D));

                    front1 = camera1.isPointInFrontOfCamera(point3D);
                    front2 = camera2.isPointInFrontOfCamera(point3D);
                    if (numTry > MAX_TRIES) {
                        failedIter = true;
                        break;
                    }
                    numTry++;
                } while (!front1 || !front2);

                if (failedIter) {
                    break;
                }

                // here 3D point is in front of both cameras

                // project 3D point into both cameras
                projectedPoint1 = new InhomogeneousPoint2D();
                camera1.project(point3D, projectedPoint1);
                projectedPoints1.add(projectedPoint1);

                projectedPoint2 = new InhomogeneousPoint2D();
                camera2.project(point3D, projectedPoint2);
                projectedPoints2.add(projectedPoint2);
            }

            if (failedIter) {
                continue;
            }

            final var listener = new TwoViewsSparseReconstructorListener() {

                /** Requests views until two of them have been accepted. */
                @Override
                public boolean hasMoreViewsAvailable(final TwoViewsSparseReconstructor reconstructor) {
                    return viewCount < 2;
                }

                /** Supplies the projected points of the current view as samples. */
                @Override
                public void onRequestSamplesForCurrentView(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {

                    samples.clear();

                    Sample2D sample;
                    if (viewCount == 0) {
                        // first view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints1.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    } else {
                        // second view
                        for (var i = 0; i < numPoints; i++) {
                            sample = new Sample2D();
                            sample.setPoint(projectedPoints2.get(i));
                            sample.setViewId(viewId);
                            samples.add(sample);
                        }
                    }
                }

                /** Counts the accepted view. */
                @Override
                public void onSamplesAccepted(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Counts the rejected view too, so that no further views are requested. */
                @Override
                public void onSamplesRejected(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId,
                        final List<Sample2D> samples) {
                    viewCount++;
                }

                /** Matches the samples of both views by their position. */
                @Override
                public void onRequestMatches(
                        final TwoViewsSparseReconstructor reconstructor, final List<Sample2D> samples1,
                        final List<Sample2D> samples2, final int viewId1, final int viewId2,
                        final List<MatchedSamples> matches) {
                    matches.clear();

                    MatchedSamples match;
                    for (var i = 0; i < numPoints; i++) {
                        match = new MatchedSamples();
                        match.setSamples(new Sample2D[]{
                                samples1.get(i), samples2.get(i)
                        });
                        match.setViewIds(new int[]{viewId1, viewId2});
                        matches.add(match);
                    }
                }

                /** Keeps the estimated fundamental matrix. */
                @Override
                public void onFundamentalMatrixEstimated(
                        final TwoViewsSparseReconstructor reconstructor,
                        final EstimatedFundamentalMatrix estimatedFundamentalMatrix) {
                    TwoViewsSparseReconstructorTest.this.estimatedFundamentalMatrix = estimatedFundamentalMatrix;
                }

                /** Keeps the estimated cameras. */
                @Override
                public void onCamerasEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final int viewId1, final int viewId2,
                        final EstimatedCamera camera1, final EstimatedCamera camera2) {
                    estimatedCamera1 = camera1;
                    estimatedCamera2 = camera2;
                }

                /** Keeps the reconstructed points. */
                @Override
                public void onReconstructedPointsEstimated(
                        final TwoViewsSparseReconstructor reconstructor, final List<MatchedSamples> matches,
                        final List<ReconstructedPoint3D> points) {
                    reconstructedPoints = points;
                }

                /** Records that reconstruction has started. */
                @Override
                public void onStart(final TwoViewsSparseReconstructor reconstructor) {
                    started = true;
                }

                /** Records that reconstruction has finished. */
                @Override
                public void onFinish(final TwoViewsSparseReconstructor reconstructor) {
                    finished = true;
                }

                /** Records that reconstruction has been cancelled. */
                @Override
                public void onCancel(final TwoViewsSparseReconstructor reconstructor) {
                    cancelled = true;
                }

                /** Records that reconstruction has failed. */
                @Override
                public void onFail(final TwoViewsSparseReconstructor reconstructor) {
                    TwoViewsSparseReconstructorTest.this.failed = true;
                }
            };

            final var reconstructor = new TwoViewsSparseReconstructor(configuration, listener);

            // check initial values
            reset();
            assertFalse(started);
            assertFalse(finished);
            assertFalse(cancelled);
            assertFalse(this.failed);
            assertFalse(reconstructor.isFinished());

            reconstructor.start();

            // check correctness
            if (!finished) {
                continue;
            }
            assertTrue(started);
            assertFalse(cancelled);
            assertFalse(this.failed);
            assertTrue(reconstructor.isFinished());

            // check that estimated fundamental matrix is correct
            fundamentalMatrix.normalize();
            estimatedFundamentalMatrix.getFundamentalMatrix().normalize();

            // matrices are equal up to scale
            if (!fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    && !fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundamentalMatrix.getInternalMatrix().equals(
                    estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(), LARGE_ABSOLUTE_ERROR)
                    || fundamentalMatrix.getInternalMatrix().multiplyByScalarAndReturnNew(-1).equals(
                            estimatedFundamentalMatrix.getFundamentalMatrix().getInternalMatrix(),
                    LARGE_ABSOLUTE_ERROR));

            // check that reconstructed points are in a metric stratum (up to a
            // certain scale)
            final var estCam1 = this.estimatedCamera1.getCamera();
            final var estCam2 = this.estimatedCamera2.getCamera();

            estCam1.decompose();
            estCam2.decompose();

            // cancel
            assertFalse(reconstructor.isCancelled());
            reconstructor.cancel();

            assertTrue(reconstructor.isCancelled());

            numValid++;
            break;
        }

        assertTrue(numValid > 0);
    }

    /** A view with fewer samples than needed is rejected for not having enough of them, without any cause. */
    @Test
    void processOneView_whenFewSamples_rejectsWithNotEnoughSamples() {
        supplyIdenticalViews(FEW_SAMPLES);
        final var reconstructor = new TwoViewsSparseReconstructor(listener);

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), anyList());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(0), anyList(),
                eq(ReconstructionFailureReason.NOT_ENOUGH_SAMPLES), isNull());
    }

    /** A view with fewer matches than needed against the previous one is rejected for not having enough of them. */
    @Test
    void processOneView_whenFewMatches_rejectsWithNotEnoughMatches() {
        supplyIdenticalViews(ENOUGH_MATCHES);
        supplyIdenticalMatches(FEW_MATCHES);
        final var reconstructor = new TwoViewsSparseReconstructor(listener);
        assertTrue(reconstructor.processOneView());

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList());
        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(),
                eq(ReconstructionFailureReason.NOT_ENOUGH_MATCHES), isNull());
    }

    /** A view whose matches fit no fundamental matrix is rejected for failing to estimate it. */
    @Test
    void processOneView_whenMatchesFitNoFundamentalMatrix_rejectsWithEstimationFailed() {
        supplyIdenticalViews(ENOUGH_MATCHES);
        supplyIdenticalMatches(ENOUGH_MATCHES);
        final var reconstructor = new TwoViewsSparseReconstructor(listener);
        assertTrue(reconstructor.processOneView());

        assertTrue(reconstructor.processOneView());

        verify(listener).onSamplesRejected(eq(reconstructor), eq(1), anyList(),
                eq(ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED), any());
        verify(listener, never()).onFail(reconstructor);
    }

    /**
     * When the initial cameras cannot be estimated, the process ends with a single failure notification and no more
     * views are processed until it is reset.
     */
    @Test
    void start_whenInitialCamerasCannotBeEstimated_failsOnceUntilReset() {
        final var scene = SequenceScene.builder().views(BaseTwoViewsSparseReconstructor.NUMBER_OF_VIEWS).build();
        supplyScene(scene);
        final var reconstructor = new TwoViewsSparseReconstructor(createEssentialConfiguration(scene), listener);

        // static mocks only apply to the thread creating them, so that no timeout on another thread can be used here
        try (final var estimation = mockStatic(InitialCamerasEstimation.class)) {
            estimation.when(() -> InitialCamerasEstimation.estimateEssential(any(), any(), any(), any(), any()))
                    .thenReturn(StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED,
                            null));

            reconstructor.start();
        }

        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isRunning());
        assertFalse(reconstructor.isFinished());
        assertEquals(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED,
                reconstructor.getFailureReason());
        assertNull(reconstructor.getFailureCause());
        verify(listener).onFail(reconstructor);
        verify(listener).onFail(reconstructor, ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, null);
        verify(listener, never()).onFinish(reconstructor);
        verify(listener, never()).onCancel(reconstructor);

        assertFalse(reconstructor.processOneView());
        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        reconstructor.reset();

        assertFalse(reconstructor.hasFailed());
        assertNull(reconstructor.getFailureReason());
        assertTrue(reconstructor.processOneView());
        assertEquals(1, reconstructor.getViewCount());
    }

    /**
     * A listener raising an exception when samples are requested makes the process fail because of the listener,
     * instead of propagating the exception.
     */
    @Test
    void start_whenListenerThrowsWhenSamplesRequested_failsOnceWithListenerException() {
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        final var exception = new IllegalStateException();
        doThrow(exception).when(listener).onRequestSamplesForCurrentView(any(), anyInt(), anyList());
        final var reconstructor = new TwoViewsSparseReconstructor(listener);

        assertTimeoutPreemptively(TIMEOUT, reconstructor::start);

        assertTrue(reconstructor.hasFailed());
        assertFalse(reconstructor.isRunning());
        assertSame(exception, reconstructor.getFailureCause());
        verify(listener).onFail(reconstructor);
        verify(listener).onFail(reconstructor, ReconstructionFailureReason.LISTENER_EXCEPTION, exception);
        verify(listener, never()).onFinish(reconstructor);
        verify(listener, never()).onCancel(reconstructor);
    }

    /**
     * Creates a configuration using the essential matrix with the intrinsic parameters of a scene.
     *
     * @param scene the scene.
     * @return a new configuration.
     */
    private static TwoViewsSparseReconstructorConfiguration createEssentialConfiguration(final SequenceScene scene) {
        return new TwoViewsSparseReconstructorConfiguration()
                .setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX)
                .setInitialIntrinsic1(scene.getIntrinsics())
                .setInitialIntrinsic2(scene.getIntrinsics());
    }

    /**
     * Makes the listener give the samples and matches of the views of a scene.
     *
     * @param scene the scene.
     */
    private void supplyScene(final SequenceScene scene) {
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        doAnswer(invocation -> {
            invocation.<List<Sample2D>>getArgument(SAMPLES_ARGUMENT)
                    .addAll(scene.createViewSamples(invocation.<Integer>getArgument(VIEW_ARGUMENT)));
            return null;
        }).when(listener).onRequestSamplesForCurrentView(any(), anyInt(), anyList());
        doAnswer(invocation -> {
            final var second = invocation.<List<Sample2D>>getArgument(SECOND_SAMPLES_ARGUMENT);
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            for (final var sample1 : invocation.<List<Sample2D>>getArgument(FIRST_SAMPLES_ARGUMENT)) {
                second.stream().filter(sample2 -> sample2.getId().equals(sample1.getId())).findFirst()
                        .ifPresent(sample2 -> matches.add(createMatch(sample1, sample2)));
            }
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Makes the listener give views whose samples are all at the same point.
     *
     * @param samples number of samples of each view.
     */
    private void supplyIdenticalViews(final int samples) {
        when(listener.hasMoreViewsAvailable(any())).thenReturn(true);
        doAnswer(invocation -> {
            IntStream.range(0, samples).forEach(i -> invocation.<List<Sample2D>>getArgument(SAMPLES_ARGUMENT)
                    .add(createIdenticalSample()));
            return null;
        }).when(listener).onRequestSamplesForCurrentView(any(), anyInt(), anyList());
    }

    /**
     * Makes the listener match samples that are all at the same point.
     *
     * @param matched number of matches.
     */
    private void supplyIdenticalMatches(final int matched) {
        doAnswer(invocation -> {
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            IntStream.range(0, matched).forEach(
                    i -> matches.add(createMatch(createIdenticalSample(), createIdenticalSample())));
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Creates a sample at a fixed point.
     *
     * @return a new sample.
     */
    private static Sample2D createIdenticalSample() {
        final var result = new Sample2D();
        result.setPoint(new InhomogeneousPoint2D(SAMPLE_COORDINATE, SAMPLE_COORDINATE));
        return result;
    }

    /**
     * Creates a match between a sample of the first view and one of the second view.
     *
     * @param sample1 sample of the first view.
     * @param sample2 sample of the second view.
     * @return a new match.
     */
    private static MatchedSamples createMatch(final Sample2D sample1, final Sample2D sample2) {
        final var result = new MatchedSamples();
        result.setSamples(new Sample2D[]{sample1, sample2});
        result.setViewIds(new int[]{0, 1});
        return result;
    }

    /** Resets the values received by the listeners before a new attempt. */
    private void reset() {
        viewCount = 0;
        estimatedFundamentalMatrix = null;
        estimatedCamera1 = estimatedCamera2 = null;
        reconstructedPoints = null;
        started = finished = cancelled = failed = false;
    }
}
