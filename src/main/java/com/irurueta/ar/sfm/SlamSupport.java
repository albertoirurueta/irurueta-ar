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

import com.irurueta.algebra.Matrix;
import com.irurueta.ar.slam.BaseCalibrationData;
import com.irurueta.ar.slam.BaseSlamEstimator;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;

/**
 * Gathers the code that is common to the re-constructors that estimate the scale of the scene by means of SLAM
 * (Simultaneous Location And Mapping).
 * Those re-constructors do not share a parent class, so their SLAM related logic is shared here.
 */
final class SlamSupport {
    /**
     * Constructor.
     */
    private SlamSupport() {
    }

    /**
     * Provides a new accelerometer sample to update SLAM estimation, if there is a SLAM estimator.
     *
     * @param slamEstimator SLAM estimator. It can be null.
     * @param timestamp     timestamp of accelerometer sample since epoch time and expressed in nanoseconds.
     * @param accelerationX linear acceleration along x-axis expressed in meters per squared second (m/s^2).
     * @param accelerationY linear acceleration along y-axis expressed in meters per squared second (m/s^2).
     * @param accelerationZ linear acceleration along z-axis expressed in meters per squared second (m/s^2).
     */
    static void updateAccelerometerSample(
            final BaseSlamEstimator<?> slamEstimator, final long timestamp, final float accelerationX,
            final float accelerationY, final float accelerationZ) {
        if (slamEstimator != null) {
            slamEstimator.updateAccelerometerSample(timestamp, accelerationX, accelerationY, accelerationZ);
        }
    }

    /**
     * Provides a new accelerometer sample to update SLAM estimation, if there is a SLAM estimator.
     *
     * @param slamEstimator SLAM estimator. It can be null.
     * @param timestamp     timestamp of accelerometer sample since epoch time and expressed in nanoseconds.
     * @param data          array containing x,y,z components of linear acceleration expressed in meters per
     *                      squared second (m/s^2).
     * @throws IllegalArgumentException if provided array does not have length 3.
     */
    static void updateAccelerometerSample(final BaseSlamEstimator<?> slamEstimator, final long timestamp,
                                          final float[] data) {
        if (slamEstimator != null) {
            slamEstimator.updateAccelerometerSample(timestamp, data);
        }
    }

    /**
     * Provides a new gyroscope sample to update SLAM estimation, if there is a SLAM estimator.
     *
     * @param slamEstimator SLAM estimator. It can be null.
     * @param timestamp     timestamp of gyroscope sample since epoch time and expressed in nanoseconds.
     * @param angularSpeedX angular speed of rotation along x-axis expressed in radians per second (rad/s).
     * @param angularSpeedY angular speed of rotation along y-axis expressed in radians per second (rad/s).
     * @param angularSpeedZ angular speed of rotation along z-axis expressed in radians per second (rad/s).
     */
    static void updateGyroscopeSample(
            final BaseSlamEstimator<?> slamEstimator, final long timestamp, final float angularSpeedX,
            final float angularSpeedY, final float angularSpeedZ) {
        if (slamEstimator != null) {
            slamEstimator.updateGyroscopeSample(timestamp, angularSpeedX, angularSpeedY, angularSpeedZ);
        }
    }

    /**
     * Provides a new gyroscope sample to update SLAM estimation, if there is a SLAM estimator.
     *
     * @param slamEstimator SLAM estimator. It can be null.
     * @param timestamp     timestamp of gyroscope sample since epoch time and expressed in nanoseconds.
     * @param data          angular speed of rotation along x,y,z axes expressed in radians per second (rad/s).
     * @throws IllegalArgumentException if provided array does not have length 3.
     */
    static void updateGyroscopeSample(final BaseSlamEstimator<?> slamEstimator, final long timestamp,
                                      final float[] data) {
        if (slamEstimator != null) {
            slamEstimator.updateGyroscopeSample(timestamp, data);
        }
    }

    /**
     * Configures calibration data on SLAM estimator if available.
     *
     * @param slamEstimator   SLAM estimator.
     * @param calibrationData calibration data or null.
     * @param <D>             type defining calibration data.
     */
    static <D extends BaseCalibrationData> void setUpCalibrationData(
            final BaseSlamEstimator<D> slamEstimator, final D calibrationData) {
        if (calibrationData != null) {
            slamEstimator.setCalibrationData(calibrationData);
        }
    }

    /**
     * Configures the listener of a SLAM estimator so that provided notifier is called each time that a full sample
     * is processed or the state is corrected with a position measure.
     *
     * @param slamEstimator SLAM estimator.
     * @param notifier      notifies SLAM state and camera.
     * @param <D>           type defining calibration data.
     */
    static <D extends BaseCalibrationData> void setUpListener(
            final BaseSlamEstimator<D> slamEstimator, final Runnable notifier) {
        slamEstimator.setListener(new BaseSlamEstimator.BaseSlamEstimatorListener<>() {
            @Override
            public void onFullSampleReceived(final BaseSlamEstimator<D> estimator) {
                // not used
            }

            @Override
            public void onFullSampleProcessed(final BaseSlamEstimator<D> estimator) {
                notifier.run();
            }

            @Override
            public void onCorrectWithPositionMeasure(final BaseSlamEstimator<D> estimator) {
                // not used
            }

            @Override
            public void onCorrectedWithPositionMeasure(final BaseSlamEstimator<D> estimator) {
                notifier.run();
            }
        });
    }

    /**
     * Reads the current state of a SLAM estimator.
     *
     * @param slamEstimator SLAM estimator.
     * @return current state.
     */
    static State readState(final BaseSlamEstimator<?> slamEstimator) {
        return readState(slamEstimator, slamEstimator.getStatePositionX(), slamEstimator.getStatePositionY(),
                slamEstimator.getStatePositionZ());
    }

    /**
     * Reads the current state of a SLAM estimator, where position is relative to provided center.
     *
     * @param slamEstimator SLAM estimator.
     * @param center        center used as origin of the position, or null to use the world origin.
     * @return current state.
     */
    static State readState(final BaseSlamEstimator<?> slamEstimator, final Point3D center) {
        final var lastPosX = center != null ? center.getInhomX() : 0.0;
        final var lastPosY = center != null ? center.getInhomY() : 0.0;
        final var lastPosZ = center != null ? center.getInhomZ() : 0.0;

        return readState(slamEstimator, lastPosX + slamEstimator.getStatePositionX(),
                lastPosY + slamEstimator.getStatePositionY(), lastPosZ + slamEstimator.getStatePositionZ());
    }

    /**
     * Reads the current state of a SLAM estimator.
     *
     * @param slamEstimator SLAM estimator.
     * @param positionX     position along x-axis to be used.
     * @param positionY     position along y-axis to be used.
     * @param positionZ     position along z-axis to be used.
     * @return current state.
     */
    private static State readState(final BaseSlamEstimator<?> slamEstimator, final double positionX,
                                   final double positionY, final double positionZ) {
        final var velocityX = slamEstimator.getStateVelocityX();
        final var velocityY = slamEstimator.getStateVelocityY();
        final var velocityZ = slamEstimator.getStateVelocityZ();

        final var accelerationX = slamEstimator.getStateAccelerationX();
        final var accelerationY = slamEstimator.getStateAccelerationY();
        final var accelerationZ = slamEstimator.getStateAccelerationZ();

        final var quaternionA = slamEstimator.getStateQuaternionA();
        final var quaternionB = slamEstimator.getStateQuaternionB();
        final var quaternionC = slamEstimator.getStateQuaternionC();
        final var quaternionD = slamEstimator.getStateQuaternionD();

        final var angularSpeedX = slamEstimator.getStateAngularSpeedX();
        final var angularSpeedY = slamEstimator.getStateAngularSpeedY();
        final var angularSpeedZ = slamEstimator.getStateAngularSpeedZ();

        return new State(positionX, positionY, positionZ, velocityX, velocityY, velocityZ,
                accelerationX, accelerationY, accelerationZ, quaternionA, quaternionB, quaternionC, quaternionD,
                angularSpeedX, angularSpeedY, angularSpeedZ, slamEstimator.getStateCovariance());
    }

    /**
     * Notifies a SLAM state.
     *
     * @param listener      listener to be notified.
     * @param reconstructor re-constructor raising the event.
     * @param state         state to be notified.
     * @param <R>           type of re-constructor.
     */
    static <R> void notifyState(final SlamReconstructorListener<R> listener, final R reconstructor,
                                final State state) {
        listener.onSlamDataAvailable(reconstructor, state.positionX(), state.positionY(), state.positionZ(),
                state.velocityX(), state.velocityY(), state.velocityZ(),
                state.accelerationX(), state.accelerationY(), state.accelerationZ(),
                state.quaternionA(), state.quaternionB(), state.quaternionC(), state.quaternionD(),
                state.angularSpeedX(), state.angularSpeedY(), state.angularSpeedZ(), state.covariance());
    }

    /**
     * Gets the camera that is used to notify the intrinsic parameters of cameras estimated by means of SLAM.
     *
     * @param current  current Euclidean estimated camera. It can be null.
     * @param previous previous Euclidean estimated camera. It can be null.
     * @return current camera if available, otherwise the previous one. It can be null.
     */
    static PinholeCamera selectCamera(final EstimatedCamera current, final EstimatedCamera previous) {
        // try with current camera
        var camera = current != null ? current.getCamera() : null;
        if (camera == null) {
            // if not available try with previous camera
            camera = previous != null ? previous.getCamera() : null;
        }
        return camera;
    }

    /**
     * Gets the intrinsic parameters of a camera, decomposing it if needed.
     *
     * @param camera camera to be checked.
     * @return intrinsic parameters of the camera.
     * @throws CameraException       if camera cannot be decomposed.
     * @throws NotAvailableException if intrinsic parameters are not available.
     */
    static PinholeCameraIntrinsicParameters getIntrinsicParameters(final PinholeCamera camera)
            throws CameraException, NotAvailableException {
        if (!camera.areIntrinsicParametersAvailable()) {
            // decompose camera to obtain intrinsic parameters
            camera.decompose();
        }

        return camera.getIntrinsicParameters();
    }

    /**
     * State estimated by a SLAM estimator.
     *
     * @param positionX     position along x-axis.
     * @param positionY     position along y-axis.
     * @param positionZ     position along z-axis.
     * @param velocityX     linear velocity along x-axis.
     * @param velocityY     linear velocity along y-axis.
     * @param velocityZ     linear velocity along z-axis.
     * @param accelerationX linear acceleration along x-axis.
     * @param accelerationY linear acceleration along y-axis.
     * @param accelerationZ linear acceleration along z-axis.
     * @param quaternionA   a value of the orientation quaternion.
     * @param quaternionB   b value of the orientation quaternion.
     * @param quaternionC   c value of the orientation quaternion.
     * @param quaternionD   d value of the orientation quaternion.
     * @param angularSpeedX angular speed along x-axis.
     * @param angularSpeedY angular speed along y-axis.
     * @param angularSpeedZ angular speed along z-axis.
     * @param covariance    covariance of the state.
     */
    record State(double positionX, double positionY, double positionZ,
                 double velocityX, double velocityY, double velocityZ,
                 double accelerationX, double accelerationY, double accelerationZ,
                 double quaternionA, double quaternionB, double quaternionC, double quaternionD,
                 double angularSpeedX, double angularSpeedY, double angularSpeedZ, Matrix covariance) {
    }

    /**
     * Builds the camera estimated by means of SLAM, reusing the camera and rotation instances each time.
     */
    static final class CameraBuilder {
        /**
         * Camera estimated by means of SLAM. It is reused each time it is notified.
         */
        private final PinholeCamera slamCamera = new PinholeCamera();

        /**
         * Camera rotation estimated by means of SLAM. It is reused each time it is notified.
         */
        private final Quaternion slamRotation = new Quaternion();

        /**
         * Builds the camera estimated by means of SLAM.
         *
         * @param slamEstimator       SLAM estimator.
         * @param intrinsicParameters intrinsic parameters of the camera.
         * @param slamPosition        point where the position of the camera is stored.
         * @param positionX           position of the camera along x-axis.
         * @param positionY           position of the camera along y-axis.
         * @param positionZ           position of the camera along z-axis.
         * @return camera estimated by means of SLAM.
         */
        PinholeCamera build(final BaseSlamEstimator<?> slamEstimator,
                            final PinholeCameraIntrinsicParameters intrinsicParameters,
                            final InhomogeneousPoint3D slamPosition, final double positionX, final double positionY,
                            final double positionZ) {
            slamPosition.setInhomogeneousCoordinates(positionX, positionY, positionZ);

            final var quaternionA = slamEstimator.getStateQuaternionA();
            final var quaternionB = slamEstimator.getStateQuaternionB();
            final var quaternionC = slamEstimator.getStateQuaternionC();
            final var quaternionD = slamEstimator.getStateQuaternionD();
            slamRotation.setA(quaternionA);
            slamRotation.setB(quaternionB);
            slamRotation.setC(quaternionC);
            slamRotation.setD(quaternionD);

            slamCamera.setIntrinsicAndExtrinsicParameters(intrinsicParameters, slamRotation, slamPosition);
            return slamCamera;
        }

        /**
         * Builds the camera estimated by means of SLAM, whose position is relative to provided center.
         *
         * @param slamEstimator       SLAM estimator.
         * @param intrinsicParameters intrinsic parameters of the camera.
         * @param slamPosition        point where the position of the camera is stored.
         * @param center              center used as origin of the position, or null to use the world origin.
         * @return camera estimated by means of SLAM.
         */
        PinholeCamera build(final BaseSlamEstimator<?> slamEstimator,
                            final PinholeCameraIntrinsicParameters intrinsicParameters,
                            final InhomogeneousPoint3D slamPosition, final Point3D center) {
            final var lastPosX = center != null ? center.getInhomX() : 0.0;
            final var lastPosY = center != null ? center.getInhomY() : 0.0;
            final var lastPosZ = center != null ? center.getInhomZ() : 0.0;

            return build(slamEstimator, intrinsicParameters, slamPosition,
                    lastPosX + slamEstimator.getStatePositionX(), lastPosY + slamEstimator.getStatePositionY(),
                    lastPosZ + slamEstimator.getStatePositionZ());
        }
    }
}
