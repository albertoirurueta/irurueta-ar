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

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for the factory methods of {@link CameraCalibrator}.
 */
class CameraCalibratorTest {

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
