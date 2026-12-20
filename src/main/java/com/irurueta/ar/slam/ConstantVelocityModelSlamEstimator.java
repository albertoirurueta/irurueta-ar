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

/**
 * Estimates position, velocity, acceleration and angular speed using
 * data from accelerometer and gyroscope and assuming a constant velocity model.
 */
@SuppressWarnings("DuplicatedCode")
public class ConstantVelocityModelSlamEstimator extends KalmanSlamEstimator<ConstantVelocityModelSlamCalibrationData> {

    /**
     * Internal state array length.
     */
    protected static final int STATE_LENGTH = 13;

    /**
     * Length of control array (changes in acceleration and angular speed).
     */
    protected static final int CONTROL_LENGTH = 6;

    /**
     * Constructor.
     */
    public ConstantVelocityModelSlamEstimator() {
        super(STATE_LENGTH, CONTROL_LENGTH, false);
    }

    /**
     * Creates an instance of a calibrator to be used with this SLAM estimator.
     *
     * @return a calibrator.
     */
    public static ConstantVelocityModelSlamCalibrator createCalibrator() {
        return new ConstantVelocityModelSlamCalibrator();
    }
}
