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

import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.*;

/**
 * Tests for the factory methods of {@link CameraCalibrator}.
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
