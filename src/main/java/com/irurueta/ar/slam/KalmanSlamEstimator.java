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
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.signal.processing.KalmanFilter;
import com.irurueta.numerical.signal.processing.SignalProcessingException;
import com.irurueta.statistics.InvalidCovarianceMatrixException;
import com.irurueta.statistics.MultivariateNormalDist;

/**
 * Base class of SLAM estimators that use a Kalman filter to estimate the device
 * state, shared by {@link SlamEstimator}, {@link ConstantVelocityModelSlamEstimator},
 * {@link AbsoluteOrientationSlamEstimator} and
 * {@link AbsoluteOrientationConstantVelocityModelSlamEstimator}.
 * The state contains: position (3 components), orientation quaternion (4
 * components), linear velocity (3 components), linear acceleration (3
 * components, only for the constant acceleration model) and angular speed (3
 * components). The control signals contain: orientation change (4 components,
 * only when absolute orientation is used), linear velocity change (3
 * components), linear acceleration change (3 components, only for the constant
 * acceleration model) and angular speed change (3 components).
 *
 * @param <D> calibration data type.
 */
abstract class KalmanSlamEstimator<D extends BaseCalibrationData> extends BaseSlamEstimator<D> {

    /**
     * Length of position measurement, to correct any possible deviations of the
     * system after doing multiple predictions.
     */
    private static final int MEASUREMENT_LENGTH = 3;

    /**
     * Number of components of a linear velocity, linear acceleration or angular speed.
     */
    private static final int VECTOR_COMPONENTS = Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;

    /**
     * Index of the first component of linear acceleration on the state.
     */
    private static final int ACCELERATION_INDEX = ConstantAccelerationStateIndices.ACCELERATION_X_INDEX;

    /**
     * Index of the first component of angular speed on the state of the constant
     * acceleration model.
     */
    private static final int ANGULAR_SPEED_INDEX_WITH_ACCELERATION =
            ConstantAccelerationStateIndices.ANGULAR_SPEED_X_INDEX;

    /**
     * Index of the first component of angular speed on the state of the constant
     * velocity model.
     */
    private static final int ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION =
            ConstantVelocityStateIndices.ANGULAR_SPEED_X_INDEX;

    /**
     * Indicates whether the state contains linear acceleration (constant
     * acceleration model) or not (constant velocity model).
     */
    private final boolean accelerated;

    /**
     * Contains device status.
     */
    private final double[] x;

    /**
     * Control signals.
     */
    private final double[] u;

    /**
     * Jacobian respect x state during prediction.
     */
    private Matrix jacobianPredictionX;

    /**
     * Jacobian respect u control during state prediction.
     */
    private Matrix jacobianPredictionU;

    /**
     * Control signals as a column matrix to be fed to the Kalman filter.
     */
    private Matrix control;

    /**
     * Kalman filter to correct predictions of the device state.
     */
    private KalmanFilter kalmanFilter;

    /**
     * Matrix relating position measures with the internal status.
     */
    private Matrix measurementMatrix;

    /**
     * Position measure.
     */
    private Matrix measurement;

    /**
     * Last linear acceleration along x-axis.
     */
    private double lastAccelerationX;

    /**
     * Last linear acceleration along y-axis.
     */
    private double lastAccelerationY;

    /**
     * Last linear acceleration along z-axis.
     */
    private double lastAccelerationZ;

    /**
     * Last angular speed along x-axis.
     */
    private double lastAngularSpeedX;

    /**
     * Last angular speed along y-axis.
     */
    private double lastAngularSpeedY;

    /**
     * Last angular speed along z-axis.
     */
    private double lastAngularSpeedZ;

    /**
     * Last timestamp of a full sample expressed in nanoseconds since the epoch
     * time.
     */
    private long lastTimestampNanos = -1;

    /**
     * Indicates whether a prediction is available, so that a correction can be
     * made.
     */
    private boolean predictionAvailable;

    /**
     * Constructor for subclasses that do not use the Kalman filter of this class
     * and provide their own implementation.
     */
    KalmanSlamEstimator() {
        super();
        accelerated = false;
        x = null;
        u = null;
    }

    /**
     * Constructor.
     *
     * @param stateLength   length of the state.
     * @param controlLength length of the control signals.
     * @param accelerated   true if the state contains linear acceleration, false
     *                      otherwise.
     */
    KalmanSlamEstimator(final int stateLength, final int controlLength, final boolean accelerated) {
        super();
        this.accelerated = accelerated;
        x = new double[stateLength];

        // initial value of quaternion.
        x[StateIndices.QUATERNION_A_INDEX] = 1.0;
        u = new double[controlLength];
        try {
            jacobianPredictionX = new Matrix(stateLength, stateLength);
            jacobianPredictionU = new Matrix(stateLength, controlLength);
            control = new Matrix(controlLength, 1);
            measurement = new Matrix(MEASUREMENT_LENGTH, 1);
            measurementMatrix = Matrix.identity(MEASUREMENT_LENGTH, stateLength);
        } catch (final WrongSizeException ignored) {
            // never thrown
        }

        try {
            kalmanFilter = new KalmanFilter(stateLength, MEASUREMENT_LENGTH, controlLength);

            // setup matrix relating position measures with internal status.
            kalmanFilter.setMeasurementMatrix(measurementMatrix);
        } catch (final SignalProcessingException ignored) {
            // never thrown
        }

        updateKalmanFilterState();
    }

    /**
     * Gets current state covariance matrix.
     *
     * @return current state covariance matrix.
     */
    @Override
    public Matrix getStateCovariance() {
        return kalmanFilter.getStatePre();
    }

    /**
     * Specifies position covariance matrix to be used when correcting the state
     * with position measures.
     *
     * @param positionCovariance new position covariance matrix, or null to keep
     *                           the current one.
     */
    @Override
    public void setPositionCovarianceMatrix(final Matrix positionCovariance) {
        if (positionCovariance != null) {
            kalmanFilter.setMeasurementNoiseCov(positionCovariance);
        }
    }

    /**
     * Gets current position covariance matrix.
     *
     * @return current position covariance matrix.
     */
    @Override
    public Matrix getPositionCovarianceMatrix() {
        return kalmanFilter.getMeasurementNoiseCov();
    }

    /**
     * Corrects system state with provided position measure.
     *
     * @param positionX new position along x-axis expressed in meters (m).
     * @param positionY new position along y-axis expressed in meters (m).
     * @param positionZ new position along z-axis expressed in meters (m).
     */
    @Override
    public void correctWithPositionMeasure(final double positionX, final double positionY, final double positionZ) {
        if (!predictionAvailable) {
            // cannot correct without a previous prediction
            return;
        }

        if (listener != null) {
            listener.onCorrectWithPositionMeasure(this);
        }

        try {
            measurement.setElementAtIndex(0, positionX);
            measurement.setElementAtIndex(1, positionY);
            measurement.setElementAtIndex(2, positionZ);

            updateCorrectedState(kalmanFilter.correct(measurement));

            // copy corrected state to predicted state
            kalmanFilter.getStatePost().copyTo(kalmanFilter.getStatePre());
            kalmanFilter.getErrorCovPost().copyTo(kalmanFilter.getErrorCovPre());
        } catch (final SignalProcessingException e) {
            error = true;
        }

        if (listener != null) {
            listener.onCorrectedWithPositionMeasure(this);
        }
    }

    /**
     * Processes a full sample (accelerometer and gyroscope data, plus
     * orientation when absolute orientation is used), updating the state.
     */
    @Override
    protected void processFullSample() {
        if (listener != null) {
            listener.onFullSampleReceived(this);
        }

        final var timestamp = getMostRecentTimestampNanos();

        if (lastTimestampNanos < 0) {
            // first time receiving control data, we just set linear acceleration
            // and angular speed into system state
            setInitialAccelerationAndAngularSpeed();
            updateKalmanFilterState();

            lastTimestampNanos = timestamp;

            if (listener != null) {
                listener.onFullSampleProcessed(this);
            }

            return;
        }

        final var deltaTimestamp = (timestamp - lastTimestampNanos) * NANOS_TO_SECONDS;

        // when a full sample is received, we update the data model
        final var orientationAdjusted = fillControl(deltaTimestamp);

        if (calibrationData != null && calibrationData.getControlMean() != null) {
            // if calibrator is available, remove mean to correct possible biases
            ArrayUtils.subtract(u, calibrationData.getControlMean(), u);
        }

        predictState(deltaTimestamp, orientationAdjusted);

        // update Kalman filter transition matrix taking into account current
        // state
        kalmanFilter.setTransitionMatrix(jacobianPredictionX);

        // update control matrix from control vector jacobian
        kalmanFilter.setControlMatrix(jacobianPredictionU);

        if (calibrationData != null && calibrationData.getControlMean() != null
                && calibrationData.getControlCovariance() != null) {
            // if calibrator is available, propagate covariance to set process
            // covariance matrix
            if (normalDist == null) {
                normalDist = new MultivariateNormalDist(x.length);
            }

            try {
                calibrationData.propagateWithControlJacobian(jacobianPredictionU, normalDist);

                // update kalman filter process noise
                final var processNoise = kalmanFilter.getProcessNoiseCov();

                // copy normal dist covariance into processNoise
                normalDist.getCovariance(processNoise);
            } catch (final InvalidCovarianceMatrixException ignored) {
                // ignore
            }
        }

        try {
            // also predict the state using Kalman filter with current control
            // data
            control.fromArray(u, true);
            updatePredictedState(kalmanFilter.predict(control));

            // copy predicted state to corrected state
            kalmanFilter.getStatePre().copyTo(kalmanFilter.getStatePost());
            kalmanFilter.getErrorCovPre().copyTo(kalmanFilter.getErrorCovPost());

            predictionAvailable = true;
        } catch (final WrongSizeException | SignalProcessingException | RuntimeException e) {
            error = true;
        }

        onStatePredicted();

        if (accelerated) {
            lastAccelerationX = stateAccelerationX;
            lastAccelerationY = stateAccelerationY;
            lastAccelerationZ = stateAccelerationZ;
        }
        lastAngularSpeedX = stateAngularSpeedX;
        lastAngularSpeedY = stateAngularSpeedY;
        lastAngularSpeedZ = stateAngularSpeedZ;

        lastTimestampNanos = timestamp;

        if (listener != null) {
            listener.onFullSampleProcessed(this);
        }
    }

    /**
     * Resets the state of the estimator.
     *
     * @param statePositionX     position along x-axis expressed in meters (m).
     * @param statePositionY     position along y-axis expressed in meters (m).
     * @param statePositionZ     position along z-axis expressed in meters (m).
     * @param stateVelocityX     linear velocity along x-axis expressed in meters
     *                           per second (m/s).
     * @param stateVelocityY     linear velocity along y-axis expressed in meters
     *                           per second (m/s).
     * @param stateVelocityZ     linear velocity along z-axis expressed in meters
     *                           per second (m/s).
     * @param stateAccelerationX linear acceleration along x-axis expressed in
     *                           meters per squared second (m/s^2).
     * @param stateAccelerationY linear acceleration along y-axis expressed in
     *                           meters per squared second (m/s^2).
     * @param stateAccelerationZ linear acceleration along z-axis expressed in
     *                           meters per squared second (m/s^2).
     * @param stateQuaternionA   previous quaternion A value.
     * @param stateQuaternionB   previous quaternion B value.
     * @param stateQuaternionC   previous quaternion C value.
     * @param stateQuaternionD   previous quaternion D value.
     * @param stateAngularSpeedX angular speed along x-axis expressed in radians
     *                           per second (rad/s).
     * @param stateAngularSpeedY angular speed along y-axis expressed in radians
     *                           per second (rad/s).
     * @param stateAngularSpeedZ angular speed along z-axis expressed in radians
     *                           per second (rad/s).
     */
    @Override
    @SuppressWarnings("checkstyle:ParameterNumber")
    protected void reset(
            final double statePositionX, final double statePositionY, final double statePositionZ,
            final double stateVelocityX, final double stateVelocityY, final double stateVelocityZ,
            final double stateAccelerationX, final double stateAccelerationY, final double stateAccelerationZ,
            final double stateQuaternionA, final double stateQuaternionB,
            final double stateQuaternionC, final double stateQuaternionD,
            final double stateAngularSpeedX, final double stateAngularSpeedY, final double stateAngularSpeedZ) {
        super.reset(statePositionX, statePositionY, statePositionZ, stateVelocityX, stateVelocityY, stateVelocityZ,
                stateAccelerationX, stateAccelerationY, stateAccelerationZ,
                stateQuaternionA, stateQuaternionB, stateQuaternionC, stateQuaternionD,
                stateAngularSpeedX, stateAngularSpeedY, stateAngularSpeedZ);

        onStateQuaternionReset(stateQuaternionA, stateQuaternionB, stateQuaternionC, stateQuaternionD);

        if (x != null) {
            // position
            x[StateIndices.POSITION_X_INDEX] = statePositionX;
            x[StateIndices.POSITION_Y_INDEX] = statePositionY;
            x[StateIndices.POSITION_Z_INDEX] = statePositionZ;

            // quaternion
            x[StateIndices.QUATERNION_A_INDEX] = stateQuaternionA;
            x[StateIndices.QUATERNION_B_INDEX] = stateQuaternionB;
            x[StateIndices.QUATERNION_C_INDEX] = stateQuaternionC;
            x[StateIndices.QUATERNION_D_INDEX] = stateQuaternionD;

            // velocity
            x[StateIndices.VELOCITY_X_INDEX] = stateVelocityX;
            x[StateIndices.VELOCITY_Y_INDEX] = stateVelocityY;
            x[StateIndices.VELOCITY_Z_INDEX] = stateVelocityZ;

            var angularSpeedIndex = ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION;
            if (accelerated) {
                // linear acceleration
                x[ACCELERATION_INDEX] = stateAccelerationX;
                x[ACCELERATION_INDEX + 1] = stateAccelerationY;
                x[ACCELERATION_INDEX + 2] = stateAccelerationZ;
                angularSpeedIndex = ANGULAR_SPEED_INDEX_WITH_ACCELERATION;
            }

            // angular speed
            x[angularSpeedIndex] = stateAngularSpeedX;
            x[angularSpeedIndex + 1] = stateAngularSpeedY;
            x[angularSpeedIndex + 2] = stateAngularSpeedZ;

            updateKalmanFilterState();
        }

        error = false;
        lastTimestampNanos = -1;
        predictionAvailable = false;
    }

    /**
     * Fills the part of the control signals corresponding to the change of
     * orientation, if any.
     * This implementation does nothing, because orientation changes are only
     * available when absolute orientation is used.
     *
     * @param controlSignals control signals to be filled.
     * @return number of control components used by the orientation change.
     */
    int fillOrientationControl(final double[] controlSignals) {
        return 0;
    }

    /**
     * Notifies that the orientation of the state has been reset.
     * This implementation does nothing.
     *
     * @param quaternionA quaternion A value.
     * @param quaternionB quaternion B value.
     * @param quaternionC quaternion C value.
     * @param quaternionD quaternion D value.
     */
    void onStateQuaternionReset(
            final double quaternionA, final double quaternionB, final double quaternionC, final double quaternionD) {
        // does nothing by default
    }

    /**
     * Notifies that the state has been predicted.
     * This implementation does nothing.
     */
    void onStatePredicted() {
        // does nothing by default
    }

    /**
     * Notifies that the orientation of the state has been updated.
     * This implementation does nothing.
     *
     * @param normalize true if the new orientation must be normalized, false
     *                  otherwise.
     */
    void onStateOrientationUpdated(final boolean normalize) {
        // does nothing by default
    }

    /**
     * Sets the initial state of the Kalman filter from the current state.
     */
    private void updateKalmanFilterState() {
        try {
            // set initial Kalman filter state (state pre and pro must be two
            // different instances!)
            kalmanFilter.getStatePre().fromArray(x);
            kalmanFilter.getStatePost().fromArray(x);
        } catch (final WrongSizeException ignored) {
            // never thrown
        }
    }

    /**
     * Sets linear acceleration and angular speed of the first full sample into
     * the state.
     */
    private void setInitialAccelerationAndAngularSpeed() {
        var angularSpeedIndex = ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION;
        if (accelerated) {
            lastAccelerationX = stateAccelerationX = x[ACCELERATION_INDEX] = accumulatedAccelerationSampleX;
            lastAccelerationY = stateAccelerationY = x[ACCELERATION_INDEX + 1] = accumulatedAccelerationSampleY;
            lastAccelerationZ = stateAccelerationZ = x[ACCELERATION_INDEX + 2] = accumulatedAccelerationSampleZ;
            angularSpeedIndex = ANGULAR_SPEED_INDEX_WITH_ACCELERATION;
        } else {
            stateAccelerationX = accumulatedAccelerationSampleX;
            stateAccelerationY = accumulatedAccelerationSampleY;
            stateAccelerationZ = accumulatedAccelerationSampleZ;
        }

        lastAngularSpeedX = stateAngularSpeedX = x[angularSpeedIndex] = accumulatedAngularSpeedSampleX;
        lastAngularSpeedY = stateAngularSpeedY = x[angularSpeedIndex + 1] = accumulatedAngularSpeedSampleY;
        lastAngularSpeedZ = stateAngularSpeedZ = x[angularSpeedIndex + 2] = accumulatedAngularSpeedSampleZ;
    }

    /**
     * Fills the control signals using the accumulated samples.
     *
     * @param deltaTimestamp time elapsed since the previous full sample
     *                       expressed in seconds.
     * @return true if the control signals contain an orientation change, false
     * otherwise.
     */
    private boolean fillControl(final double deltaTimestamp) {
        final var deltaAngularSpeedX = accumulatedAngularSpeedSampleX - lastAngularSpeedX;
        final var deltaAngularSpeedY = accumulatedAngularSpeedSampleY - lastAngularSpeedY;
        final var deltaAngularSpeedZ = accumulatedAngularSpeedSampleZ - lastAngularSpeedZ;

        final var orientationComponents = fillOrientationControl(u);
        var i = orientationComponents;

        // change in linear speed
        if (accelerated || orientationComponents > 0) {
            // the constant velocity model with absolute orientation assumes no
            // change in linear speed, regardless of the measured acceleration
            u[i] = u[i + 1] = u[i + 2] = 0.0;
        } else {
            u[i] = accumulatedAccelerationSampleX * deltaTimestamp;
            u[i + 1] = accumulatedAccelerationSampleY * deltaTimestamp;
            u[i + 2] = accumulatedAccelerationSampleZ * deltaTimestamp;
        }
        i += VECTOR_COMPONENTS;

        if (accelerated) {
            // change in linear acceleration
            u[i] = accumulatedAccelerationSampleX - lastAccelerationX;
            u[i + 1] = accumulatedAccelerationSampleY - lastAccelerationY;
            u[i + 2] = accumulatedAccelerationSampleZ - lastAccelerationZ;
            i += VECTOR_COMPONENTS;
        }

        // change in angular speed
        u[i] = deltaAngularSpeedX;
        u[i + 1] = deltaAngularSpeedY;
        u[i + 2] = deltaAngularSpeedZ;

        return orientationComponents > 0;
    }

    /**
     * Predicts the state using the state predictor and current control signals.
     *
     * @param deltaTimestamp time elapsed since the previous full sample
     *                       expressed in seconds.
     * @param orientationAdjusted true if the control signals contain an
     *                            orientation change, false otherwise.
     */
    private void predictState(final double deltaTimestamp, final boolean orientationAdjusted) {
        if (accelerated) {
            if (orientationAdjusted) {
                StatePredictor.predictWithRotationAdjustment(x, u, deltaTimestamp, x, jacobianPredictionX,
                        jacobianPredictionU);
            } else {
                StatePredictor.predict(x, u, deltaTimestamp, x, jacobianPredictionX, jacobianPredictionU);
            }
        } else if (orientationAdjusted) {
            ConstantVelocityModelStatePredictor.predictWithRotationAdjustment(x, u, deltaTimestamp, x,
                    jacobianPredictionX, jacobianPredictionU);
        } else {
            ConstantVelocityModelStatePredictor.predict(x, u, deltaTimestamp, x, jacobianPredictionX,
                    jacobianPredictionU);
        }
    }

    /**
     * Updates the state with the predicted state obtained by the Kalman filter.
     * Orientation is not taken from the Kalman filter (the state predictor is
     * more reliable). Besides, typically gyroscope samples are much more
     * reliable than accelerometer ones.
     *
     * @param state state predicted by the Kalman filter.
     */
    private void updatePredictedState(final Matrix state) {
        // position
        statePositionX = x[StateIndices.POSITION_X_INDEX];
        x[StateIndices.POSITION_X_INDEX] = state.getElementAtIndex(StateIndices.POSITION_X_INDEX);
        statePositionY = x[StateIndices.POSITION_Y_INDEX];
        x[StateIndices.POSITION_Y_INDEX] = state.getElementAtIndex(StateIndices.POSITION_Y_INDEX);
        statePositionZ = x[StateIndices.POSITION_Z_INDEX];
        x[StateIndices.POSITION_Z_INDEX] = state.getElementAtIndex(StateIndices.POSITION_Z_INDEX);

        // quaternion
        stateQuaternionA = x[StateIndices.QUATERNION_A_INDEX];
        stateQuaternionB = x[StateIndices.QUATERNION_B_INDEX];
        stateQuaternionC = x[StateIndices.QUATERNION_C_INDEX];
        stateQuaternionD = x[StateIndices.QUATERNION_D_INDEX];
        onStateOrientationUpdated(false);

        // velocity
        stateVelocityX = x[StateIndices.VELOCITY_X_INDEX];
        x[StateIndices.VELOCITY_X_INDEX] = state.getElementAtIndex(StateIndices.VELOCITY_X_INDEX);
        stateVelocityY = x[StateIndices.VELOCITY_Y_INDEX];
        x[StateIndices.VELOCITY_Y_INDEX] = state.getElementAtIndex(StateIndices.VELOCITY_Y_INDEX);
        stateVelocityZ = x[StateIndices.VELOCITY_Z_INDEX];
        x[StateIndices.VELOCITY_Z_INDEX] = state.getElementAtIndex(StateIndices.VELOCITY_Z_INDEX);

        var angularSpeedIndex = ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION;
        if (accelerated) {
            // linear acceleration
            stateAccelerationX = x[ACCELERATION_INDEX];
            x[ACCELERATION_INDEX] = state.getElementAtIndex(ACCELERATION_INDEX);
            stateAccelerationY = x[ACCELERATION_INDEX + 1];
            x[ACCELERATION_INDEX + 1] = state.getElementAtIndex(ACCELERATION_INDEX + 1);
            stateAccelerationZ = x[ACCELERATION_INDEX + 2];
            x[ACCELERATION_INDEX + 2] = state.getElementAtIndex(ACCELERATION_INDEX + 2);
            angularSpeedIndex = ANGULAR_SPEED_INDEX_WITH_ACCELERATION;
        } else {
            // linear acceleration is not part of the state
            stateAccelerationX = accumulatedAccelerationSampleX;
            stateAccelerationY = accumulatedAccelerationSampleY;
            stateAccelerationZ = accumulatedAccelerationSampleZ;
        }

        // angular velocity
        stateAngularSpeedX = x[angularSpeedIndex];
        x[angularSpeedIndex] = state.getElementAtIndex(angularSpeedIndex);
        stateAngularSpeedY = x[angularSpeedIndex + 1];
        x[angularSpeedIndex + 1] = state.getElementAtIndex(angularSpeedIndex + 1);
        stateAngularSpeedZ = x[angularSpeedIndex + 2];
        x[angularSpeedIndex + 2] = state.getElementAtIndex(angularSpeedIndex + 2);
    }

    /**
     * Updates the state with the corrected state obtained by the Kalman filter.
     *
     * @param state state corrected by the Kalman filter.
     */
    private void updateCorrectedState(final Matrix state) {
        // position
        statePositionX = x[StateIndices.POSITION_X_INDEX] = state.getElementAtIndex(StateIndices.POSITION_X_INDEX);
        statePositionY = x[StateIndices.POSITION_Y_INDEX] = state.getElementAtIndex(StateIndices.POSITION_Y_INDEX);
        statePositionZ = x[StateIndices.POSITION_Z_INDEX] = state.getElementAtIndex(StateIndices.POSITION_Z_INDEX);

        // quaternion
        stateQuaternionA = x[StateIndices.QUATERNION_A_INDEX] =
                state.getElementAtIndex(StateIndices.QUATERNION_A_INDEX);
        stateQuaternionB = x[StateIndices.QUATERNION_B_INDEX] =
                state.getElementAtIndex(StateIndices.QUATERNION_B_INDEX);
        stateQuaternionC = x[StateIndices.QUATERNION_C_INDEX] =
                state.getElementAtIndex(StateIndices.QUATERNION_C_INDEX);
        stateQuaternionD = x[StateIndices.QUATERNION_D_INDEX] =
                state.getElementAtIndex(StateIndices.QUATERNION_D_INDEX);
        onStateOrientationUpdated(true);

        // velocity
        stateVelocityX = x[StateIndices.VELOCITY_X_INDEX] = state.getElementAtIndex(StateIndices.VELOCITY_X_INDEX);
        stateVelocityY = x[StateIndices.VELOCITY_Y_INDEX] = state.getElementAtIndex(StateIndices.VELOCITY_Y_INDEX);
        stateVelocityZ = x[StateIndices.VELOCITY_Z_INDEX] = state.getElementAtIndex(StateIndices.VELOCITY_Z_INDEX);

        if (accelerated) {
            // linear acceleration
            stateAccelerationX = x[ACCELERATION_INDEX] = state.getElementAtIndex(ACCELERATION_INDEX);
            stateAccelerationY = x[ACCELERATION_INDEX + 1] = state.getElementAtIndex(ACCELERATION_INDEX + 1);
            stateAccelerationZ = x[ACCELERATION_INDEX + 2] = state.getElementAtIndex(ACCELERATION_INDEX + 2);

            // angular velocity
            stateAngularSpeedX = x[ANGULAR_SPEED_INDEX_WITH_ACCELERATION] =
                    state.getElementAtIndex(ANGULAR_SPEED_INDEX_WITH_ACCELERATION);
            stateAngularSpeedY = x[ANGULAR_SPEED_INDEX_WITH_ACCELERATION + 1] =
                    state.getElementAtIndex(ANGULAR_SPEED_INDEX_WITH_ACCELERATION + 1);
            stateAngularSpeedZ = x[ANGULAR_SPEED_INDEX_WITH_ACCELERATION + 2] =
                    state.getElementAtIndex(ANGULAR_SPEED_INDEX_WITH_ACCELERATION + 2);
        } else {
            // NOTE: the constant velocity model has always read the three
            // components of angular speed from (and written them to) the first
            // one of them. This behaviour is kept unchanged.
            stateAngularSpeedX = x[ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION] =
                    state.getElementAtIndex(ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION);
            stateAngularSpeedY = x[ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION] =
                    state.getElementAtIndex(ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION);
            stateAngularSpeedZ = x[ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION] =
                    state.getElementAtIndex(ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION);
        }
    }
}
