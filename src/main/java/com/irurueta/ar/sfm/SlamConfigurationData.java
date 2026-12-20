/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.algebra.Matrix;
import com.irurueta.ar.slam.BaseCalibrationData;
import com.irurueta.geometry.Point3D;

import java.io.Serializable;

/**
 * Holds the properties shared by the configurations of SLAM based sparse re-constructors.
 * Those configurations extend different parents, so their properties are kept in this holder, which they delegate to.
 *
 * @param <C> type defining calibration data.
 */
final class SlamConfigurationData<C extends BaseCalibrationData> implements Serializable {

    /**
     * Default variance for coordinates of estimated camera positions.
     */
    private static final double DEFAULT_CAMERA_POSITION_VARIANCE = 1e-6;

    /**
     * Calibration data for accelerometer and gyroscope.
     * If this is null, no calibration data will be used.
     */
    private C calibrationData;

    /**
     * Matrix containing covariance of measured camera positions.
     * This must be a 3x3 symmetric positive definite matrix.
     */
    private Matrix cameraPositionCovariance;

    /**
     * Indicates whether new available SLAM state is notified each time that a whole set of IMU (Inertial
     * Measurement Unit) data is received.
     */
    private boolean notifyAvailableSlamData = true;

    /**
     * Indicates whether any new camera that can be estimated by means of SLAM using IMU data, will be
     * notified each time that accelerometer, gyroscope and orientation data is received.
     */
    private boolean notifyEstimatedSlamCamera = true;

    /**
     * Constructor.
     * Initializes the camera position covariance with the default variance.
     */
    SlamConfigurationData() {
        // initialize default covariance
        try {
            cameraPositionCovariance = Matrix.identity(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH,
                    Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH);
            cameraPositionCovariance.multiplyByScalar(DEFAULT_CAMERA_POSITION_VARIANCE);
        } catch (final AlgebraException ignored) {
            // never happens
        }
    }

    /**
     * Gets calibration data for accelerometer and gyroscope.
     *
     * @return calibration data or null.
     */
    C getCalibrationData() {
        return calibrationData;
    }

    /**
     * Specifies calibration data for accelerometer and gyroscope.
     *
     * @param calibrationData calibration data or null.
     */
    void setCalibrationData(final C calibrationData) {
        this.calibrationData = calibrationData;
    }

    /**
     * Gets matrix containing covariance of measured camera positions.
     *
     * @return covariance of measured camera positions.
     */
    Matrix getCameraPositionCovariance() {
        return cameraPositionCovariance;
    }

    /**
     * Sets matrix containing covariance of measured camera positions.
     *
     * @param cameraPositionCovariance covariance of measured camera positions.
     * @throws IllegalArgumentException if provided matrix is not 3x3.
     */
    void setCameraPositionCovariance(final Matrix cameraPositionCovariance) {
        if (cameraPositionCovariance.getRows() != Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH
                || cameraPositionCovariance.getColumns() != Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH) {
            throw new IllegalArgumentException();
        }

        this.cameraPositionCovariance = cameraPositionCovariance;
    }

    /**
     * Sets independent variance of coordinates of measured camera positions.
     * The camera position covariance matrix is set as a diagonal matrix whose diagonal elements are equal to
     * provided value.
     *
     * @param variance variance of coordinates of measured camera positions.
     */
    void setCameraPositionVariance(final double variance) {
        try {
            cameraPositionCovariance = Matrix.identity(Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH,
                    Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH);
            cameraPositionCovariance.multiplyByScalar(variance);
        } catch (final AlgebraException ignored) {
            // never happens
        }
    }

    /**
     * Indicates whether new available SLAM state is notified each time that a whole set of IMU data is received.
     *
     * @return true if new available SLAM state is notified, false otherwise.
     */
    boolean isNotifyAvailableSlamDataEnabled() {
        return notifyAvailableSlamData;
    }

    /**
     * Specifies whether new available SLAM state is notified each time that a whole set of IMU data is received.
     *
     * @param newNotifyAvailableSlamData true if new available SLAM state is notified, false otherwise.
     */
    void setNotifyAvailableSlamDataEnabled(final boolean newNotifyAvailableSlamData) {
        this.notifyAvailableSlamData = newNotifyAvailableSlamData;
    }

    /**
     * Indicates whether any new camera that can be estimated by means of SLAM using IMU data is notified.
     *
     * @return true if any newly estimated camera is notified, false otherwise.
     */
    boolean isNotifyEstimatedSlamCameraEnabled() {
        return notifyEstimatedSlamCamera;
    }

    /**
     * Specifies whether any new camera that can be estimated by means of SLAM using IMU data is notified.
     *
     * @param newNotifyEstimatedSlamCamera true if any newly estimated camera is notified, false otherwise.
     */
    void setNotifyEstimatedSlamCameraEnabled(final boolean newNotifyEstimatedSlamCamera) {
        this.notifyEstimatedSlamCamera = newNotifyEstimatedSlamCamera;
    }
}
