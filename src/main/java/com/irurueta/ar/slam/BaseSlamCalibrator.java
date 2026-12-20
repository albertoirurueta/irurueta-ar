/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.slam;

import com.irurueta.algebra.ArrayUtils;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.numerical.signal.processing.MeasurementNoiseCovarianceEstimator;
import com.irurueta.numerical.signal.processing.SignalProcessingException;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import com.irurueta.statistics.MultivariateNormalDist;

import java.util.Arrays;

/**
 * Base class for estimating mean and covariance of noise in control values
 * when the system state is held constant (only noise is provided as control
 * input).
 *
 * @param <D> type of calibration data.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class BaseSlamCalibrator<D extends BaseCalibrationData> extends SampleAccumulator {

    /**
     * Minimum allowed sample length.
     */
    public static final int MIN_SAMPLE_LENGTH = 1;

    /**
     * Default minimum number of samples to take into account.
     */
    public static final int DEFAULT_MIN_NUM_SAMPLES = 20;

    /**
     * Default maximum number of samples to take into account.
     */
    public static final int DEFAULT_MAX_NUM_SAMPLES = 100;

    /**
     * Value to consider that mean and covariance have converged.
     */
    public static final double DEFAULT_CONVERGENCE_THRESHOLD = 1e-5;

    /**
     * Array containing a control sample used during SLAM prediction stage.
     */
    protected double[] sample;

    /**
     * Mean and covariance estimator.
     */
    protected MeasurementNoiseCovarianceEstimator estimator;

    /**
     * Contains previous mean value.
     */
    protected double[] previousMean;

    /**
     * Contains mean value of covariance.
     */
    protected Matrix previousCovariance;

    /**
     * Indicates whether this calibrator converged.
     */
    protected boolean converged;

    /**
     * Indicates whether this calibrator failed.
     */
    protected boolean failed;

    /**
     * Indicates whether calibrator has finished taking samples.
     */
    protected boolean finished;

    /**
     * Number of obtained samples.
     */
    protected int sampleCount;

    /**
     * Array to store the difference between average values to determine whether
     * the result has converged or not.
     */
    protected double[] meanDiff;

    /**
     * Matrix to store the difference between covariance matrices to determine
     * whether the result has converged or not.
     */
    protected Matrix covDiff;

    /**
     * Minimum number of samples to take into account.
     */
    protected int minNumSamples = DEFAULT_MIN_NUM_SAMPLES;

    /**
     * Maximum number of samples to take into account.
     */
    protected int maxNumSamples = DEFAULT_MAX_NUM_SAMPLES;

    /**
     * Threshold to consider whether calibration has converged or not.
     */
    protected double convergenceThreshold = DEFAULT_CONVERGENCE_THRESHOLD;

    /**
     * Listener in charge of handling events raised by instances of this class.
     */
    protected BaseSlamCalibratorListener<D> listener;

    /**
     * Sample length of control values used during prediction stage in SLAM
     * estimator.
     */
    private final int sampleLength;

    /**
     * Constructor.
     *
     * @param sampleLength sample length of control values used during
     *                     prediction stage in SLAM estimator.
     * @throws IllegalArgumentException if sample length is less than 1.
     */
    protected BaseSlamCalibrator(final int sampleLength) {
        if (sampleLength < MIN_SAMPLE_LENGTH) {
            throw new IllegalArgumentException("length must be greater than 0");
        }

        this.sampleLength = sampleLength;
        sample = new double[sampleLength];
        previousMean = new double[sampleLength];
        meanDiff = new double[sampleLength];
        try {
            previousCovariance = new Matrix(sampleLength, sampleLength);
            covDiff = new Matrix(sampleLength, sampleLength);
            estimator = new MeasurementNoiseCovarianceEstimator(sampleLength);
        } catch (final WrongSizeException | SignalProcessingException | RuntimeException ignored) {
            // never thrown
        }
    }

    /**
     * Gets sample length of control values used during prediction stage in SLAM
     * estimator.
     *
     * @return sample length of control values used during prediction stage in
     * SLAM estimator.
     */
    public int getSampleLength() {
        return sampleLength;
    }

    /**
     * Indicates whether calibrator converged or not.
     *
     * @return true if calibrator converged, false otherwise.
     */
    public boolean isConverged() {
        return converged;
    }

    /**
     * Indicates whether this calibrator failed or not.
     *
     * @return true if calibrator failed, false otherwise.
     */
    public boolean isFailed() {
        return failed;
    }

    /**
     * Indicates whether calibrator has finished taking samples or not.
     *
     * @return true if calibrator has finished taking samples, false otherwise.
     */
    public boolean isFinished() {
        return finished;
    }

    /**
     * Gets number of obtained samples.
     *
     * @return number of obtained samples.
     */
    public int getSampleCount() {
        return sampleCount;
    }

    /**
     * Obtains the minimum number of samples to use before taking convergence
     * into account.
     *
     * @return minimum number of samples to use before taking convergence into
     * account.
     */
    public int getMinNumSamples() {
        return minNumSamples;
    }

    /**
     * Specifies the minimum number of samples to take before taking convergence
     * into account.
     *
     * @param minNumSamples minimum number of samples to take before taking
     *                      convergence into account.
     * @throws IllegalArgumentException if provided value is negative.
     */
    public void setMinNumSamples(final int minNumSamples) {
        if (minNumSamples < 0) {
            throw new IllegalArgumentException("minNumSamples must be positive");
        }
        this.minNumSamples = minNumSamples;
    }

    /**
     * Gets maximum number of samples to take into account.
     *
     * @return maximum number of samples to take into account.
     */
    public int getMaxNumSamples() {
        return maxNumSamples;
    }

    /**
     * Specifies the maximum number of samples to take.
     *
     * @param maxNumSamples maximum number of samples to take.
     * @throws IllegalArgumentException if provided value is negative or zero.
     */
    public void setMaxNumSamples(final int maxNumSamples) {
        if (maxNumSamples <= 0) {
            throw new IllegalArgumentException("maxNumSamples must be positive");
        }
        this.maxNumSamples = maxNumSamples;
    }

    /**
     * Gets threshold to consider that calibration has converged.
     *
     * @return threshold to consider that calibration has converged.
     */
    public double getConvergenceThreshold() {
        return convergenceThreshold;
    }

    /**
     * Specifies threshold to determine that calibration has converged.
     *
     * @param convergenceThreshold threshold to determine that calibration has
     *                             converged.
     * @throws IllegalArgumentException if threshold is negative.
     */
    public void setConvergenceThreshold(final double convergenceThreshold) {
        if (convergenceThreshold < 0.0) {
            throw new IllegalArgumentException("convergenceThreshold must be positive");
        }
        this.convergenceThreshold = convergenceThreshold;
    }

    /**
     * Resets calibrator.
     */
    public void reset() {
        converged = failed = false;
        sampleCount = 0;
        finished = false;
        Arrays.fill(sample, 0.0);
        Arrays.fill(previousMean, 0.0);
        previousCovariance.initialize(0.0);
        try {
            estimator = new MeasurementNoiseCovarianceEstimator(sample.length);
        } catch (final SignalProcessingException ignored) {
            // never thrown
        }
        sampleCount = 0;
        Arrays.fill(meanDiff, 0.0);
        covDiff.initialize(0.0);
        accelerometerTimestampNanos = gyroscopeTimestampNanos = -1;
        accumulatedAccelerometerSamples = accumulatedGyroscopeSamples = 0;
        accumulatedAccelerationSampleX = accumulatedAccelerationSampleY = accumulatedAccelerationSampleZ = 0.0;
        accumulatedAngularSpeedSampleX = accumulatedAngularSpeedSampleY = accumulatedAngularSpeedSampleZ = 0.0;
    }

    /**
     * Gets listener in charge of handling events raised by instances of this
     * class.
     *
     * @return listener in charge of handling events raised by instances of this
     * class.
     */
    public BaseSlamCalibratorListener<D> getListener() {
        return listener;
    }

    /**
     * Sets listener in charge of handling events raised by instances of this
     * class.
     *
     * @param listener listener in charge of handling events raised by instances
     *                 of this class.
     */
    public void setListener(final BaseSlamCalibratorListener<D> listener) {
        this.listener = listener;
    }

    /**
     * Obtains mean values of control signal used for SLAM estimation during
     * prediction stage of Kalman filter in order to correct possible biases
     * and offsets.
     *
     * @return mean values of control signal.
     */
    public double[] getControlMean() {
        return estimator.getSampleAverage();
    }

    /**
     * Obtains mean values of control signal used for SLAM estimation during
     * prediction stage of Kalman filter in order to correct possible biases
     * and offsets.
     *
     * @param result array where mean values of control signal will be stored.
     *               Array must have the same length as the control signal.
     * @throws IllegalArgumentException if provided length is invalid.
     */
    public void getControlMean(final double[] result) {
        final var src = getControlMean();
        if (result.length != src.length) {
            throw new IllegalArgumentException("wrong length");
        }

        System.arraycopy(src, 0, result, 0, src.length);
    }

    /**
     * Gets covariance of control signal used for SLAM estimation during
     * prediction stage of Kalman filter in order to correct possible biases
     * and offsets.
     *
     * @return covariance matrix of control signal.
     */
    public Matrix getControlCovariance() {
        return estimator.getMeasurementNoiseCov();
    }

    /**
     * Gets covariance of control signal used for SLAM estimation during
     * prediction stage of Kalman filter in order to correct possible biases
     * and offsets.
     *
     * @param result matrix where covariance will be stored.
     */
    public void getControlCovariance(final Matrix result) {
        final var src = getControlCovariance();
        src.copyTo(result);
    }

    /**
     * Gets a multivariate normal distribution containing control signal mean
     * and covariance used for SLAM estimation during prediction stage of Kalman
     * filter in order to correct possible biases and offsets.
     *
     * @return a multivariate normal distribution.
     * @throws InvalidCovarianceMatrixException if estimated covariance is not
     *                                          valid.
     */
    public MultivariateNormalDist getControlDistribution() throws InvalidCovarianceMatrixException {
        final var cov = getControlCovariance();
        try {
            cov.symmetrize();
        } catch (final WrongSizeException ignored) {
            // never thrown
        }
        return new MultivariateNormalDist(getControlMean(), cov, false);
    }

    /**
     * Gets a multivariate normal distribution containing control signal mean
     * and covariance used for SLAM estimation during prediction stage of Kalman
     * filter in order to correct possible biases and offsets.
     *
     * @param dist a multivariate normal distribution.
     * @throws InvalidCovarianceMatrixException if estimated covariance is not
     *                                          valid.
     */
    public void getControlDistribution(final MultivariateNormalDist dist) throws InvalidCovarianceMatrixException {
        final var cov = getControlCovariance();
        try {
            cov.symmetrize();
        } catch (final WrongSizeException ignored) {
            // never thrown
        }
        dist.setMeanAndCovariance(getControlMean(), cov, false);
    }

    /**
     * Gets a new instance containing calibration data estimated by this
     * calibrator.
     *
     * @return a new calibration data instance.
     */
    public abstract D getCalibrationData();

    /**
     * Gets calibration data estimated by this calibrator.
     *
     * @param result instance where calibration data will be stored.
     */
    public void getCalibrationData(final D result) {
        result.setControlMeanAndCovariance(getControlMean(), getControlCovariance());
    }

    /**
     * Propagates calibrated control signal covariance using current control
     * jacobian matrix.
     * The propagated distribution can be used during prediction stage in Kalman
     * filtering.
     *
     * @param controlJacobian current control jacobian matrix.
     * @return propagated distribution.
     * @throws InvalidCovarianceMatrixException if estimated covariance is not
     *                                          valid.
     */
    public MultivariateNormalDist propagateWithControlJacobian(final Matrix controlJacobian)
            throws InvalidCovarianceMatrixException {
        return getCalibrationData().propagateWithControlJacobian(controlJacobian);
    }

    /**
     * Propagates calibrated control signal covariance using current control
     * jacobian matrix.
     * The propagated distribution can be used during prediction stage in Kalman
     * filtering.
     *
     * @param controlJacobian current control jacobian matrix.
     * @param result          instance where propagated distribution is stored.
     * @throws InvalidCovarianceMatrixException if estimated covariance is not
     *                                          valid.
     */
    public void propagateWithControlJacobian(final Matrix controlJacobian, final MultivariateNormalDist result)
            throws InvalidCovarianceMatrixException {
        getCalibrationData().propagateWithControlJacobian(controlJacobian, result);
    }

    /**
     * Notifies that a full sample has been received and resets flags indicating
     * whether partial samples have been received.
     */
    protected void notifyFullSampleAndResetSampleReceive() {
        if (isFullSampleAvailable()) {
            processFullSample();
            accumulatedAccelerometerSamples = accumulatedGyroscopeSamples = 0;
        }
    }

    /**
     * Obtains the number of state parameters in associated SLAM estimator.
     *
     * @return number of state parameters.
     */
    protected abstract int getEstimatorStateLength();

    /**
     * Method to be implemented in subclasses to process a full sample.
     */
    protected abstract void processFullSample();

    /**
     * Updates internal mean and covariance values and checks whether
     * convergence has been reached and calibrator has finished or failed.
     */
    protected void updateSample() {
        if (finished) {
            return;
        }

        try {
            estimator.update(sample);
        } catch (final SignalProcessingException e) {
            failed = finished = true;

            if (listener != null) {
                listener.onCalibratorFinished(this, converged, true);
            }
            return;
        }

        sampleCount++;

        final var mean = estimator.getSampleAverage();
        final var cov = estimator.getMeasurementNoiseCov();

        // check if minimum number of samples has been reached
        if (sampleCount >= maxNumSamples) {
            finished = true;

            if (listener != null) {
                listener.onCalibratorFinished(this, converged, failed);
            }
            return;
        }

        // check if estimator has converged
        if (sampleCount >= minNumSamples) {
            ArrayUtils.subtract(mean, previousMean, meanDiff);
            try {
                cov.subtract(previousCovariance, covDiff);
            } catch (final WrongSizeException ignored) {
                // never thrown
            }
            final var meanDiffNorm = com.irurueta.algebra.Utils.normF(meanDiff);
            final var covDiffNorm = com.irurueta.algebra.Utils.normF(covDiff);
            if (meanDiffNorm <= convergenceThreshold && covDiffNorm <= convergenceThreshold) {
                converged = finished = true;

                if (listener != null) {
                    listener.onCalibratorFinished(this, true, failed);
                }
                return;
            }
        }

        // copy current value for next iteration
        System.arraycopy(mean, 0, previousMean, 0, mean.length);
        cov.copyTo(previousCovariance);

        finished = false;
    }

    /**
     * Listener for implementations of this class.
     *
     * @param <D> type of calibration data.
     */
    public interface BaseSlamCalibratorListener<D extends BaseCalibrationData> {
        /**
         * Called when a full sample (accelerometer + gyroscope, etc.) has been
         * received.
         *
         * @param calibrator SLAM calibrator.
         */
        void onFullSampleReceived(BaseSlamCalibrator<D> calibrator);

        /**
         * Called when a full sample (accelerometer + gyroscope, etc.) has been
         * received and has already been processed.
         *
         * @param calibrator SLAM calibrator.
         */
        void onFullSampleProcessed(BaseSlamCalibrator<D> calibrator);

        /**
         * Called when calibration finishes.
         *
         * @param calibrator SLAM calibrator.
         * @param converged  true if calibration converged, false otherwise.
         * @param failed     true if calibration failed, false otherwise.
         */
        void onCalibratorFinished(
                BaseSlamCalibrator<D> calibrator, boolean converged, boolean failed);
    }
}
