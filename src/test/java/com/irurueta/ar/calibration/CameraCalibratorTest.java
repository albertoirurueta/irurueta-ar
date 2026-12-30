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

import com.irurueta.geometry.*;
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

/**
 * Tests for the factory methods and the common behaviour of {@link CameraCalibrator}.
 */
class CameraCalibratorTest {

    /**
     * Seed of the noise of the simulations.
     */
    private static final long SEED = 1L;

    /**
     * Number of views of the simulations.
     */
    private static final int VIEWS = 10;

    /**
     * Standard deviation of the noise of the markers, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Number of intrinsic parameters.
     */
    private static final int INTRINSIC_PARAMETERS = 5;

    /**
     * Maximum error of the focal length, in pixels, when the conic is fitted to all the homographies.
     */
    private static final double FOCAL_LENGTH_TOLERANCE = 5.0;

    /**
     * Maximum difference, in pixels, between two ways of projecting the same point.
     */
    private static final double PROJECTION_TOLERANCE = 1e-6;

    /**
     * Maximum difference between values that must be equal up to rounding errors.
     */
    private static final double ABSOLUTE_ERROR = 1e-10;

    /**
     * Number of radial distortion coefficients used to check that any number of them is supported.
     */
    private static final int THREE_COEFFICIENTS = 3;

    /**
     * Number of callbacks of a calibrator listener.
     */
    private static final int LISTENER_CALLBACKS = 7;

    /**
     * Change applied to values of the returned instances to check that they are independent.
     */
    private static final double CHANGE = 1.0;

    /**
     * Horizontal and vertical coordinates, at unit depth, of the points projected with the camera of the device.
     */
    private static final double[] DEVICE_POINT_COORDINATES = {-0.3, -0.1, 0.0, 0.2, 0.35};

    /**
     * Checks that by default the homography of each view is the least squares fit of its markers.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void setHomographyFitted_whenDefault_keepsFittedHomographies() throws Exception {
        final var simulation = new CalibrationSimulation(SEED, VIEWS, NOISE);
        final var calibrator = simulation.createCalibrator();
        calibrator.setEstimateRadialDistortion(false);
        calibrator.setSeed(SEED);

        calibrator.calibrate();

        for (var i = 0; i < VIEWS; i++) {
            assertSame(calibrator.getHomographyFits().get(i).getHomography(),
                    simulation.samples.get(i).getHomography());
        }
    }

    /**
     * Checks that the homography of the robust estimator is kept when the fit of the homographies is disabled.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void setHomographyFitted_whenFalse_keepsRobustHomographies() throws Exception {
        final var simulation = new CalibrationSimulation(SEED, VIEWS, NOISE);
        final var calibrator = simulation.createCalibrator();
        calibrator.setEstimateRadialDistortion(false);
        calibrator.setSeed(SEED);
        calibrator.setHomographyFitted(false);

        calibrator.calibrate();

        for (var i = 0; i < VIEWS; i++) {
            assertNotNull(simulation.samples.get(i).getHomography());
            assertNotSame(calibrator.getHomographyFits().get(i).getHomography(),
                    simulation.samples.get(i).getHomography());
        }
    }

    /**
     * Checks the error optimization calibrator created without data.
     */
    @Test
    void create_whenErrorOptimizationMethod_returnsDefaultCalibrator() {
        final var calibrator = CameraCalibrator.create(CameraCalibratorMethod.ERROR_OPTIMIZATION);

        assertDefaultSettings(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator);
        assertNull(calibrator.getPattern());
        assertNull(calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertFalse(calibrator.isReady());
    }

    /**
     * Checks the error optimization calibrator created with pattern and samples.
     */
    @Test
    void create_whenPatternSamplesAndErrorOptimizationMethod_returnsReadyCalibrator() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();

        final var calibrator = CameraCalibrator.create(pattern, samples, CameraCalibratorMethod.ERROR_OPTIMIZATION);

        assertDefaultSettings(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks that empty samples are rejected by the error optimization factory.
     */
    @Test
    void create_whenEmptySamplesAndErrorOptimizationMethod_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, emptySamples, CameraCalibratorMethod.ERROR_OPTIMIZATION));
    }

    /**
     * Checks the error optimization calibrator created with quality scores.
     */
    @Test
    void create_whenQualityScoresAndErrorOptimizationMethod_returnsReadyCalibrator() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();
        final var samplesQualityScores = new double[1];

        final var calibrator = CameraCalibrator.create(pattern, samples, samplesQualityScores,
                CameraCalibratorMethod.ERROR_OPTIMIZATION);

        assertDefaultSettings(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertSame(samplesQualityScores, calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks that empty samples with quality scores are rejected by the error optimization factory.
     */
    @Test
    void create_whenEmptySamplesWithScoresAndErrorOptimizationMethod_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        final var samplesQualityScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, emptySamples,
                samplesQualityScores, CameraCalibratorMethod.ERROR_OPTIMIZATION));
    }

    /**
     * Checks that too few quality scores are rejected by the error optimization factory.
     */
    @Test
    void create_whenShortScoresAndErrorOptimizationMethod_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();
        final var shortSamplesQualityScores = new double[0];

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, samples,
                shortSamplesQualityScores, CameraCalibratorMethod.ERROR_OPTIMIZATION));
    }

    /**
     * Checks the alternating calibrator created without data.
     */
    @Test
    void create_whenAlternatingMethod_returnsDefaultCalibrator() {
        final var calibrator = CameraCalibrator.create(CameraCalibratorMethod.ALTERNATING_CALIBRATOR);

        assertDefaultSettings(CameraCalibratorMethod.ALTERNATING_CALIBRATOR, calibrator);
        assertNull(calibrator.getPattern());
        assertNull(calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertFalse(calibrator.isReady());
    }

    /**
     * Checks the alternating calibrator created with pattern and samples.
     */
    @Test
    void create_whenPatternSamplesAndAlternatingMethod_returnsReadyCalibrator() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();

        final var calibrator = CameraCalibrator.create(pattern, samples, CameraCalibratorMethod.ALTERNATING_CALIBRATOR);

        assertDefaultSettings(CameraCalibratorMethod.ALTERNATING_CALIBRATOR, calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks that empty samples are rejected by the alternating factory.
     */
    @Test
    void create_whenEmptySamplesAndAlternatingMethod_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, emptySamples, CameraCalibratorMethod.ALTERNATING_CALIBRATOR));
    }

    /**
     * Checks the alternating calibrator created with quality scores.
     */
    @Test
    void create_whenQualityScoresAndAlternatingMethod_returnsReadyCalibrator() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();
        final var samplesQualityScores = new double[1];

        final var calibrator = CameraCalibrator.create(pattern, samples, samplesQualityScores,
                CameraCalibratorMethod.ALTERNATING_CALIBRATOR);

        assertDefaultSettings(CameraCalibratorMethod.ALTERNATING_CALIBRATOR, calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertSame(samplesQualityScores, calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks that empty samples with quality scores are rejected by the alternating factory.
     */
    @Test
    void create_whenEmptySamplesWithScoresAndAlternatingMethod_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        final var samplesQualityScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, emptySamples,
                samplesQualityScores, CameraCalibratorMethod.ALTERNATING_CALIBRATOR));
    }

    /**
     * Checks that too few quality scores are rejected by the alternating factory.
     */
    @Test
    void create_whenShortScoresAndAlternatingMethod_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();
        final var shortSamplesQualityScores = new double[0];

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, samples,
                shortSamplesQualityScores, CameraCalibratorMethod.ALTERNATING_CALIBRATOR));
    }

    /**
     * Checks the calibrator created without arguments.
     */
    @Test
    void create_whenNoArguments_returnsDefaultErrorOptimizationCalibrator() {
        final var calibrator = CameraCalibrator.create();

        assertDefaultSettings(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator);
        assertNull(calibrator.getPattern());
        assertNull(calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertFalse(calibrator.isReady());
    }

    /**
     * Checks the default calibrator created with pattern and samples.
     */
    @Test
    void create_whenPatternAndSamples_returnsReadyErrorOptimizationCalibrator() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();

        final var calibrator = CameraCalibrator.create(pattern, samples);

        assertDefaultSettings(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertNull(calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks the default calibrator created with quality scores.
     */
    @Test
    void create_whenPatternSamplesAndQualityScores_returnsReadyErrorOptimizationCalibrator() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();
        final var samplesQualityScores = new double[1];

        final var calibrator = CameraCalibrator.create(pattern, samples, samplesQualityScores);

        assertDefaultSettings(CameraCalibratorMethod.ERROR_OPTIMIZATION, calibrator);
        assertSame(pattern, calibrator.getPattern());
        assertSame(samples, calibrator.getSamples());
        assertSame(samplesQualityScores, calibrator.getSamplesQualityScores());
        assertTrue(calibrator.isReady());
    }

    /**
     * Checks that empty samples with quality scores are rejected by the default factory.
     */
    @Test
    void create_whenEmptySamplesWithScores_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var emptySamples = new ArrayList<CameraCalibratorSample>();
        final var samplesQualityScores = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, emptySamples,
                samplesQualityScores));
    }

    /**
     * Checks that too few quality scores are rejected by the default factory.
     */
    @Test
    void create_whenShortScores_throwsIllegalArgumentException() {
        final var pattern = Pattern2D.create(Pattern2DType.CIRCLES);
        final var samples = createSamples();
        final var shortSamplesQualityScores = new double[0];

        assertThrows(IllegalArgumentException.class,
                () -> CameraCalibrator.create(pattern, samples,
                shortSamplesQualityScores));
    }

    /**
     * Checks that the covariance can be disabled.
     *
     * @throws LockedException never, since the calibrator is not locked.
     */
    @Test
    void setCovarianceKept_whenDisabled_updatesValue() throws LockedException {
        final var calibrator = CameraCalibrator.create();

        calibrator.setCovarianceKept(false);

        assertFalse(calibrator.isCovarianceKept());
    }

    /**
     * Checks that the covariance setting cannot be changed while calibrating.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void setCovarianceKept_whenLocked_throwsLockedException() throws Exception {
        final var calibrator = createSimulatedCalibrator(createSimulation());
        final var listener = mock(CameraCalibratorListener.class);
        doAnswer(invocation -> {
            assertThrows(LockedException.class, () -> calibrator.setCovarianceKept(false));
            return null;
        }).when(listener).onCalibrateStart(calibrator);
        calibrator.setListener(listener);

        calibrator.calibrate();

        verify(listener).onCalibrateStart(calibrator);
        assertTrue(calibrator.isCovarianceKept());
    }

    /**
     * Checks that the intrinsic parameters are fitted to all views and that their covariance is returned.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenNoDistortion_returnsFittedParametersAndCovariance() throws Exception {
        final var calibrator = createSimulatedCalibrator(createSimulation());

        calibrator.calibrate();

        assertEquals(CalibrationSimulation.FOCAL_LENGTH,
                calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength(), FOCAL_LENGTH_TOLERANCE);
        assertTrue(calibrator.getIACEstimator().isResultRefined());
        assertEquals(VIEWS, calibrator.getIACEstimator().getInliers().cardinality());
        final var covariance = calibrator.getCovariance();
        assertEquals(INTRINSIC_PARAMETERS, covariance.getRows());
        assertEquals(INTRINSIC_PARAMETERS, covariance.getColumns());
        assertTrue(covariance.getElementAt(0, 0) > 0.0);
    }

    /**
     * Checks that the homography fit of each view and the markers it uses are kept.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenNoDistortion_keepsHomographyFitAndInliersOfEachView() throws Exception {
        final var calibrator = createSimulatedCalibrator(createSimulation());

        calibrator.calibrate();

        assertEquals(VIEWS, calibrator.getHomographyFits().size());
        assertEquals(VIEWS, calibrator.getHomographyInliers().size());
        final var markers = calibrator.getPattern().getIdealPoints().size();
        for (var i = 0; i < VIEWS; i++) {
            assertNotNull(calibrator.getHomographyFits().get(i));
            assertTrue(calibrator.getHomographyInliers().get(i).cardinality() > markers / 2);
        }
    }

    /**
     * Checks that the conic is still fitted to all inlier homographies after changing its robust method.
     *
     * @throws LockedException never, since the calibrator is not locked.
     */
    @Test
    void setImageOfAbsoluteConicMethod_whenChanged_keepsRefinement() throws LockedException {
        final var calibrator = CameraCalibrator.create();

        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.RANSAC);

        assertTrue(calibrator.getIACEstimator().isResultRefined());
    }

    /**
     * Checks that no covariance is returned when it is not kept, even after a calibration that kept it.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenCovarianceNotKept_returnsNullCovariance() throws Exception {
        final var calibrator = createSimulatedCalibrator(createSimulation());
        calibrator.calibrate();
        calibrator.setCovarianceKept(false);

        calibrator.calibrate();

        assertNull(calibrator.getCovariance());
    }

    /**
     * Checks that no covariance is returned when the noise of the markers cannot be estimated, because homographies
     * are obtained from 4 markers.
     *
     * @throws Exception if the calibration fails.
     */
    @Test
    void calibrate_whenFourMarkers_returnsNullCovariance() throws Exception {
        final var calibrator = createSimulatedCalibrator(
                new CalibrationSimulation(SEED, VIEWS, 0.0, Pattern2D.create(Pattern2DType.QR)));

        calibrator.calibrate();

        assertNotNull(calibrator.getEstimatedIntrinsicParameters());
        assertNull(calibrator.getCovariance());
    }

    /**
     * Checks that the camera of the device projects points as the estimated intrinsic parameters and distortion do.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getEstimatedDistortedCamera_whenDistortionEstimated_projectsAsExistingResults(
            final CameraCalibratorMethod method) throws Exception {
        final var calibrator = createDistortedCalibrator(method, createDistortedSimulation());

        calibrator.calibrate();

        assertDeviceCamera(calibrator);
    }

    /**
     * Checks that the camera of each view projects the pattern markers as the estimated camera of the view and the
     * estimated distortion do.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getDistortedCamera_whenDistortionEstimated_projectsAsExistingResults(final CameraCalibratorMethod method)
            throws Exception {
        final var simulation = createDistortedSimulation();
        final var calibrator = createDistortedCalibrator(method, simulation);

        calibrator.calibrate();

        assertViewCameras(calibrator);
    }

    /**
     * Checks that the distortion of every camera is expressed in normalised coordinates.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getEstimatedDistortedCamera_whenDistortionEstimated_hasNormalisedDistortion(
            final CameraCalibratorMethod method) throws Exception {
        final var calibrator = createDistortedCalibrator(method, createDistortedSimulation());

        calibrator.calibrate();

        assertNormalisedDistortions(calibrator, calibrator.getDistortion().getKParams());
    }

    /**
     * Checks that cameras are also right when three radial distortion coefficients are estimated.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getEstimatedDistortedCamera_whenThreeCoefficients_projectsAsExistingResults(
            final CameraCalibratorMethod method) throws Exception {
        final var calibrator = createDistortedCalibrator(method, createDistortedSimulation());
        getRadialDistortionCalibrator(calibrator).getDistortionEstimator().setNumKParams(THREE_COEFFICIENTS);

        calibrator.calibrate();

        assertEquals(THREE_COEFFICIENTS, calibrator.getDistortion().getKParams().length);
        assertNormalisedDistortions(calibrator, calibrator.getDistortion().getKParams());
        assertDeviceCamera(calibrator);
        assertViewCameras(calibrator);
    }

    /**
     * Checks that cameras have no distortion and views have a pose when distortion is not estimated.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getEstimatedDistortedCamera_whenDistortionDisabled_hasZeroDistortion(final CameraCalibratorMethod method)
            throws Exception {
        final var calibrator = createDistortedCalibrator(method, createDistortedSimulation());
        calibrator.setEstimateRadialDistortion(false);

        calibrator.calibrate();

        assertNull(calibrator.getDistortion());
        final var numCoefficients = getRadialDistortionCalibrator(calibrator).getDistortionEstimator().getNumKParams();
        assertNormalisedDistortions(calibrator, new double[numCoefficients]);
        assertDeviceCamera(calibrator);
        assertViewCameras(calibrator);
    }

    /**
     * Checks that a view whose pose cannot be computed has no camera, even when the failing computation leaves a
     * partial result, while the remaining views and the device have one.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getDistortedCamera_whenPoseCannotBeComputed_returnsNull(final CameraCalibratorMethod method)
            throws Exception {
        final var simulation = createDistortedSimulation();
        final var failing = new CameraCalibratorSample(simulation.samples.getFirst().getSampledMarkers()) {
            /**
             * Fails after computing the pose.
             */
            @Override
            protected void computeCameraPose(final PinholeCameraIntrinsicParameters intrinsic)
                    throws CalibrationException {
                super.computeCameraPose(intrinsic);
                throw new CalibrationException();
            }
        };
        simulation.samples.set(0, failing);
        final var calibrator = createDistortedCalibrator(method, simulation);
        calibrator.setEstimateRadialDistortion(false);

        calibrator.calibrate();

        assertNotNull(failing.getHomography());
        assertNull(failing.getRotation());
        assertNull(failing.getCameraCenter());
        assertNull(failing.getCamera());
        assertNull(failing.getDistortedCamera());
        assertNotNull(calibrator.getEstimatedDistortedCamera());
        for (var i = 1; i < VIEWS; i++) {
            assertNotNull(simulation.samples.get(i).getDistortedCamera());
        }
    }

    /**
     * Checks that there are no cameras before calibrating.
     *
     * @param method calibration method.
     * @throws Exception if the simulation cannot be built.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getEstimatedDistortedCamera_whenNotCalibrated_returnsNull(final CameraCalibratorMethod method)
            throws Exception {
        final var simulation = createDistortedSimulation();
        final var calibrator = createDistortedCalibrator(method, simulation);

        assertNoDistortedCameras(calibrator);
    }

    /**
     * Checks that a view without homography has no camera.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getDistortedCamera_whenViewHasNoHomography_returnsNull(final CameraCalibratorMethod method)
            throws Exception {
        final var simulation = createDistortedSimulation();
        final var collinear = new ArrayList<Point2D>();
        for (final var marker : simulation.samples.getFirst().getSampledMarkers()) {
            collinear.add(new InhomogeneousPoint2D(marker.getInhomX(), 0.0));
        }
        final var degenerate = new CameraCalibratorSample(collinear);
        simulation.samples.add(degenerate);
        final var calibrator = createDistortedCalibrator(method, simulation);

        calibrator.calibrate();

        assertNull(degenerate.getHomography());
        assertNull(degenerate.getDistortedCamera());
        assertNotNull(calibrator.getEstimatedDistortedCamera());
        assertNotNull(simulation.samples.getFirst().getDistortedCamera());
    }

    /**
     * Checks that the cameras of a previous calibration are removed when a calibration fails.
     *
     * @param method calibration method.
     * @throws Exception if the first calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getEstimatedDistortedCamera_whenCalibrationFails_returnsNull(final CameraCalibratorMethod method)
            throws Exception {
        final var simulation = createDistortedSimulation();
        final var failing = new AtomicBoolean();
        final var calibrator = configure(createFailingCalibrator(method, simulation, failing));
        calibrator.calibrate();
        assertNotNull(calibrator.getEstimatedDistortedCamera());
        failing.set(true);

        assertThrows(CalibrationException.class, calibrator::calibrate);

        assertNoDistortedCameras(calibrator);
    }

    /**
     * Checks that cameras are kept when a calibration is rejected because the calibrator is not ready.
     *
     * @param method calibration method.
     * @throws Exception if the first calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void calibrate_whenNotReady_keepsDistortedCameras(final CameraCalibratorMethod method) throws Exception {
        final var simulation = createDistortedSimulation();
        final var calibrator = createDistortedCalibrator(method, simulation);
        calibrator.calibrate();
        final var expected = calibrator.getEstimatedDistortedCamera();
        calibrator.setPattern(null);

        assertThrows(NotReadyException.class, calibrator::calibrate);

        assertEquals(expected.getCamera().getInternalMatrix(),
                calibrator.getEstimatedDistortedCamera().getCamera().getInternalMatrix());
        for (final var sample : simulation.samples) {
            assertNotNull(sample.getDistortedCamera());
        }
    }

    /**
     * Checks that a calibration rejected because another one is in progress does not change the cameras, either when
     * the running one starts or when it has already published them.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void calibrate_whenLocked_keepsDistortedCameras(final CameraCalibratorMethod method) throws Exception {
        final var simulation = createDistortedSimulation();
        final var calibrator = createDistortedCalibrator(method, simulation);
        final var listener = mock(CameraCalibratorListener.class);
        doAnswer(invocation -> {
            assertThrows(LockedException.class, calibrator::calibrate);
            assertNoDistortedCameras(calibrator);
            return null;
        }).when(listener).onCalibrateStart(calibrator);
        doAnswer(invocation -> {
            assertThrows(LockedException.class, calibrator::calibrate);
            assertDeviceCamera(calibrator);
            assertViewCameras(calibrator);
            return null;
        }).when(listener).onCalibrateEnd(calibrator);
        calibrator.setListener(listener);

        calibrator.calibrate();

        verify(listener).onCalibrateStart(calibrator);
        verify(listener).onCalibrateEnd(calibrator);
        assertNotNull(calibrator.getEstimatedDistortedCamera());
    }

    /**
     * Checks that the cameras of a previous calibration are removed when a new one starts, and that the new ones are
     * only available once it ends.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void calibrate_whenCalibratedTwice_publishesCamerasAtTheEnd(final CameraCalibratorMethod method)
            throws Exception {
        final var simulation = createDistortedSimulation();
        final var calibrator = createDistortedCalibrator(method, simulation);
        calibrator.setProgressDelta(CameraCalibrator.MIN_PROGRESS_DELTA);
        calibrator.calibrate();

        final var notified = new HashSet<String>();
        final var listener = mock(CameraCalibratorListener.class, invocation -> {
            final var callback = invocation.getMethod().getName();
            notified.add(callback);
            if ("onCalibrateEnd".equals(callback)) {
                assertDeviceCamera(calibrator);
                assertViewCameras(calibrator);
            } else {
                assertNoDistortedCameras(calibrator);
            }
            return null;
        });
        calibrator.setListener(listener);

        calibrator.calibrate();

        assertEquals(LISTENER_CALLBACKS, notified.size());
        verify(listener).onCalibrateEnd(calibrator);
    }

    /**
     * Checks that changing the returned cameras or the existing results does not change the cameras.
     *
     * @param method calibration method.
     * @throws Exception if the calibration fails.
     */
    @ParameterizedTest
    @EnumSource(CameraCalibratorMethod.class)
    void getEstimatedDistortedCamera_whenReturnedInstancesChange_keepsResults(final CameraCalibratorMethod method)
            throws Exception {
        final var simulation = createDistortedSimulation();
        final var calibrator = createDistortedCalibrator(method, simulation);
        calibrator.calibrate();
        final var sample = simulation.samples.getFirst();
        final var expectedDevice = calibrator.getEstimatedDistortedCamera();
        final var expectedView = sample.getDistortedCamera();
        final var intrinsicMatrix = calibrator.getEstimatedIntrinsicParameters().getInternalMatrix();
        final var viewMatrix = sample.getCamera().getInternalMatrix();
        final var coefficients = calibrator.getDistortion().getKParams().clone();

        change(calibrator.getEstimatedDistortedCamera());
        change(sample.getDistortedCamera());

        assertSameCamera(expectedDevice, calibrator.getEstimatedDistortedCamera());
        assertSameCamera(expectedView, sample.getDistortedCamera());
        assertEquals(intrinsicMatrix, calibrator.getEstimatedIntrinsicParameters().getInternalMatrix());
        assertEquals(viewMatrix, sample.getCamera().getInternalMatrix());
        assertArrayEquals(coefficients, calibrator.getDistortion().getKParams(), 0.0);

        calibrator.getEstimatedIntrinsicParameters().setHorizontalFocalLength(
                CalibrationSimulation.FOCAL_LENGTH + CHANGE);
        calibrator.getDistortion().getKParams()[0] += CHANGE;
        sample.getCamera().setCameraCenter(new InhomogeneousPoint3D(CHANGE, CHANGE, CHANGE));

        assertSameCamera(expectedDevice, calibrator.getEstimatedDistortedCamera());
        assertSameCamera(expectedView, sample.getDistortedCamera());
    }

    /**
     * Creates the simulation of the acceptance tests without distortion.
     *
     * @return the simulation.
     * @throws Exception if the simulation cannot be built.
     */
    private static CalibrationSimulation createSimulation() throws Exception {
        return new CalibrationSimulation(SEED, VIEWS, NOISE, 1.0, 0.0, 0.0);
    }

    /**
     * Creates a seeded calibrator of a simulation that does not estimate distortion.
     *
     * @param simulation simulation to be calibrated.
     * @return the calibrator.
     * @throws Exception if the calibrator cannot be configured.
     */
    private static CameraCalibrator createSimulatedCalibrator(final CalibrationSimulation simulation)
            throws Exception {
        final var calibrator = CameraCalibrator.create(simulation.pattern, simulation.samples);
        calibrator.setEstimateRadialDistortion(false);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setSeed(SEED);
        return calibrator;
    }

    /**
     * Creates the simulation of the acceptance tests with distortion.
     *
     * @return the simulation.
     * @throws Exception if the simulation cannot be built.
     */
    private static CalibrationSimulation createDistortedSimulation() throws Exception {
        return new CalibrationSimulation(SEED, VIEWS, NOISE, 1.0, CalibrationSimulation.K1, CalibrationSimulation.K2);
    }

    /**
     * Creates a seeded calibrator of a simulation that estimates distortion.
     *
     * @param method     calibration method.
     * @param simulation simulation to be calibrated.
     * @return the calibrator.
     * @throws LockedException never, since the calibrator is not locked.
     */
    private static CameraCalibrator createDistortedCalibrator(
            final CameraCalibratorMethod method, final CalibrationSimulation simulation) throws LockedException {
        return configure(CameraCalibrator.create(simulation.pattern, simulation.samples, method));
    }

    /**
     * Configures a calibrator of the simulations with distortion.
     *
     * @param calibrator calibrator to be configured.
     * @return the calibrator.
     * @throws LockedException never, since the calibrator is not locked.
     */
    private static CameraCalibrator configure(final CameraCalibrator calibrator) throws LockedException {
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setSeed(SEED);
        return calibrator;
    }

    /**
     * Creates a calibrator that fails after estimating radial distortion when requested.
     *
     * @param method     calibration method.
     * @param simulation simulation to be calibrated.
     * @param failing    true to make the calibration fail.
     * @return the calibrator.
     */
    private static CameraCalibrator createFailingCalibrator(
            final CameraCalibratorMethod method, final CalibrationSimulation simulation,
            final AtomicBoolean failing) {
        if (method == CameraCalibratorMethod.ERROR_OPTIMIZATION) {
            return new ErrorOptimizationCameraCalibrator(simulation.pattern, simulation.samples) {
                /**
                 * Fails after estimating the distortion, when requested.
                 */
                @Override
                protected double estimateRadialDistortion(final List<Point2D> idealFallbackPatternMarkers)
                        throws CalibrationException {
                    final var result = super.estimateRadialDistortion(idealFallbackPatternMarkers);
                    if (failing.get()) {
                        throw new CalibrationException();
                    }
                    return result;
                }
            };
        }
        return new AlternatingCameraCalibrator(simulation.pattern, simulation.samples) {
            /**
             * Fails after estimating the distortion, when requested.
             */
            @Override
            protected double estimateRadialDistortion(final List<Point2D> idealFallbackPatternMarkers)
                    throws CalibrationException {
                final var result = super.estimateRadialDistortion(idealFallbackPatternMarkers);
                if (failing.get()) {
                    throw new CalibrationException();
                }
                return result;
            }
        };
    }

    /**
     * Gets a calibrator as one estimating radial distortion.
     *
     * @param calibrator calibrator.
     * @return the calibrator.
     */
    private static RadialDistortionCameraCalibrator getRadialDistortionCalibrator(final CameraCalibrator calibrator) {
        return (RadialDistortionCameraCalibrator) calibrator;
    }

    /**
     * Checks that the camera of the device has the estimated intrinsic parameters, is at the origin without rotation
     * and projects points as those parameters and the estimated distortion do.
     *
     * @param calibrator calibrator that has been run.
     * @throws Exception if points cannot be projected.
     */
    private static void assertDeviceCamera(final CameraCalibrator calibrator) throws Exception {
        final var distortedCamera = calibrator.getEstimatedDistortedCamera();
        final var intrinsic = calibrator.getEstimatedIntrinsicParameters();
        final var linearCamera = new PinholeCamera(intrinsic, new MatrixRotation3D(), new InhomogeneousPoint3D());

        for (final var x : DEVICE_POINT_COORDINATES) {
            for (final var y : DEVICE_POINT_COORDINATES) {
                assertSameProjection(linearCamera, calibrator.getDistortion(), distortedCamera,
                        new InhomogeneousPoint3D(x, y, 1.0));
            }
        }

        final var camera = distortedCamera.getCamera();
        camera.decompose();
        assertTrue(intrinsic.getInternalMatrix().equals(
                camera.getIntrinsicParameters().getInternalMatrix(), PROJECTION_TOLERANCE));
        assertTrue(camera.getCameraRotation().asInhomogeneousMatrix().equals(
                new MatrixRotation3D().asInhomogeneousMatrix(), ABSOLUTE_ERROR));
        assertTrue(camera.getCameraCenter().equals(new InhomogeneousPoint3D(), ABSOLUTE_ERROR));
    }

    /**
     * Checks that the camera of each view projects the pattern markers as the estimated camera of the view and the
     * estimated distortion do.
     *
     * @param calibrator calibrator that has been run.
     * @throws Exception if points cannot be projected.
     */
    private static void assertViewCameras(final CameraCalibrator calibrator) throws Exception {
        for (final var sample : calibrator.getSamples()) {
            final var distortedCamera = sample.getDistortedCamera();
            for (final var marker : calibrator.getPattern().getIdealPoints()) {
                assertSameProjection(sample.getCamera(), calibrator.getDistortion(), distortedCamera,
                        new InhomogeneousPoint3D(marker.getInhomX(), marker.getInhomY(), 0.0));
            }
        }
    }

    /**
     * Checks that a distorted camera projects a point as a linear camera followed by a distortion in pixels.
     *
     * @param linearCamera    camera without distortion.
     * @param distortion      distortion in pixels, or null if there is none.
     * @param distortedCamera camera to be checked.
     * @param point           point to be projected.
     * @throws Exception if the point cannot be projected.
     */
    private static void assertSameProjection(
            final PinholeCamera linearCamera, final RadialDistortion distortion,
            final DistortedPinholeCamera distortedCamera, final Point3D point) throws Exception {
        final var projected = linearCamera.project(point);
        final var expected = distortion != null ? distortion.distort(projected) : projected;

        assertEquals(0.0, expected.distanceTo(distortedCamera.project(point)), PROJECTION_TOLERANCE);
    }

    /**
     * Checks that the distortion of the camera of the device and of every view is in normalised coordinates and has
     * the expected coefficients.
     *
     * @param calibrator   calibrator that has been run.
     * @param coefficients expected coefficients.
     */
    private static void assertNormalisedDistortions(
            final CameraCalibrator calibrator, final double[] coefficients) {
        final var cameras = new ArrayList<DistortedPinholeCamera>();
        cameras.add(calibrator.getEstimatedDistortedCamera());
        for (final var sample : calibrator.getSamples()) {
            cameras.add(sample.getDistortedCamera());
        }

        for (final var camera : cameras) {
            final var distortion = (RadialDistortion) camera.getDistortion();
            assertArrayEquals(coefficients, distortion.getKParams(), 0.0);
            assertNull(distortion.getCenter());
            assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getHorizontalFocalLength(), 0.0);
            assertEquals(RadialDistortion.DEFAULT_FOCAL_LENGTH, distortion.getVerticalFocalLength(), 0.0);
            assertEquals(RadialDistortion.DEFAULT_SKEW, distortion.getSkew(), 0.0);
        }
    }

    /**
     * Checks that neither the calibrator nor any of its samples has a distorted camera.
     *
     * @param calibrator calibrator to be checked.
     */
    private static void assertNoDistortedCameras(final CameraCalibrator calibrator) {
        assertNull(calibrator.getEstimatedDistortedCamera());
        for (final var sample : calibrator.getSamples()) {
            assertNull(sample.getDistortedCamera());
        }
    }

    /**
     * Changes the focal length, rotation and center of the linear camera of a distorted camera, and the first
     * coefficient of its distortion.
     *
     * @param distortedCamera camera to be changed.
     * @throws Exception if the camera cannot be changed.
     */
    private static void change(final DistortedPinholeCamera distortedCamera) throws Exception {
        final var camera = distortedCamera.getCamera();
        camera.decompose();
        final var intrinsic = camera.getIntrinsicParameters();
        intrinsic.setHorizontalFocalLength(intrinsic.getHorizontalFocalLength() + CHANGE);
        camera.setIntrinsicParameters(intrinsic);
        camera.setCameraRotation(new MatrixRotation3D(CHANGE, CHANGE, CHANGE));
        camera.setCameraCenter(new InhomogeneousPoint3D(CHANGE, CHANGE, CHANGE));
        ((RadialDistortion) distortedCamera.getDistortion()).getKParams()[0] += CHANGE;
    }

    /**
     * Checks that two distorted cameras have the same linear camera and distortion coefficients.
     *
     * @param expected expected camera.
     * @param actual   camera to be checked.
     */
    private static void assertSameCamera(
            final DistortedPinholeCamera expected, final DistortedPinholeCamera actual) {
        assertNotSame(expected, actual);
        assertEquals(expected.getCamera().getInternalMatrix(), actual.getCamera().getInternalMatrix());
        assertArrayEquals(((RadialDistortion) expected.getDistortion()).getKParams(),
                ((RadialDistortion) actual.getDistortion()).getKParams(), 0.0);
    }

    /**
     * Creates a list containing a single empty sample.
     *
     * @return list of samples.
     */
    private static List<CameraCalibratorSample> createSamples() {
        final var samples = new ArrayList<CameraCalibratorSample>();
        samples.add(new CameraCalibratorSample());
        return samples;
    }

    /**
     * Checks the settings and results a calibrator has right after being created, regardless of its input data.
     *
     * @param method     expected calibration method.
     * @param calibrator calibrator to be checked.
     */
    private static void assertDefaultSettings(final CameraCalibratorMethod method, final CameraCalibrator calibrator) {
        assertEquals(method, calibrator.getMethod());
        assertNull(calibrator.getEstimatedImageOfAbsoluteConic());
        assertNull(calibrator.getEstimatedIntrinsicParameters());
        assertNull(calibrator.getDistortion());
        assertNull(calibrator.getCovariance());
        assertTrue(calibrator.isCovarianceKept());
        assertEquals(CameraCalibrator.DEFAULT_ESTIMATE_RADIAL_DISTORTION, calibrator.getEstimateRadialDistortion());
        assertEquals(CameraCalibrator.DEFAULT_HOMOGRAPHY_METHOD, calibrator.getHomographyMethod());
        assertEquals(CameraCalibrator.DEFAULT_IAC_METHOD, calibrator.getImageOfAbsoluteConicMethod());
        assertEquals(calibrator.getIACEstimator().isZeroSkewness(), calibrator.isZeroSkewness());
        assertEquals(calibrator.getIACEstimator().isPrincipalPointAtOrigin(), calibrator.isPrincipalPointAtOrigin());
        assertEquals(calibrator.getIACEstimator().isFocalDistanceAspectRatioKnown(),
                calibrator.isFocalDistanceAspectRatioKnown());
        assertEquals(calibrator.getIACEstimator().getFocalDistanceAspectRatio(),
                calibrator.getFocalDistanceAspectRatio(), 0.0);
        assertFalse(calibrator.isLocked());
        assertEquals(CameraCalibrator.DEFAULT_PROGRESS_DELTA, calibrator.getProgressDelta(), 0.0);
        assertTrue(calibrator.getHomographyEstimatorThreshold() > 0);
        assertEquals(calibrator.getHomographyEstimator().getConfidence(), calibrator.getHomographyEstimatorConfidence(),
                0.0);
        assertEquals(calibrator.getHomographyEstimator().getMaxIterations(),
                calibrator.getHomographyEstimatorMaxIterations());
        assertTrue(calibrator.getIACEstimatorThreshold() > 0);
        assertEquals(calibrator.getIACEstimator().getConfidence(), calibrator.getIACEstimatorConfidence(), 0.0);
        assertEquals(calibrator.getIACEstimator().getMaxIterations(), calibrator.getIACEstimatorMaxIterations());
        assertNull(calibrator.getListener());
    }
}
