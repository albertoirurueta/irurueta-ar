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

import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;

/**
 * Utility class to predict position of device.
 */
@SuppressWarnings("DuplicatedCode")
public class PositionPredictor {

    /**
     * Number of components of speed.
     */
    public static final int SPEED_COMPONENTS = 3;

    /**
     * Number of components of acceleration.
     */
    public static final int ACCELERATION_COMPONENTS = 3;

    /**
     * Factor of the displacement due to a constant acceleration during a time
     * interval, which is one half of the acceleration times the squared time
     * interval.
     */
    private static final double DISPLACEMENT_FACTOR = 0.5;

    /**
     * Error message: jacobian wrt acceleration must be 3x3.
     */
    private static final String JACOBIAN_WRT_ACCELERATION_MUST_BE_3X3 = "jacobian wrt acceleration must be 3x3";

    /**
     * Error message: jacobian wrt r must be 3x3.
     */
    private static final String JACOBIAN_WRT_R_MUST_BE_3X3 = "jacobian wrt r must be 3x3";

    /**
     * Error message: jacobian wrt speed must be 3x3.
     */
    private static final String JACOBIAN_WRT_SPEED_MUST_BE_3X3 = "jacobian wrt speed must be 3x3";

    /**
     * Error message: v must have length 3.
     */
    private static final String V_MUST_HAVE_LENGTH_3 = "v must have length 3";

    /**
     * Constructor.
     */
    private PositionPredictor() {
    }

    /**
     * Predicts the updated position.
     *
     * @param r         current position. Expressed in meters.
     * @param vx        velocity in x-axis. Expressed in m/s.
     * @param vy        velocity in y-axis. Expressed in m/s.
     * @param vz        velocity in z-axis. Expressed in m/s.
     * @param ax        acceleration in x-axis. Expressed in m/s^2.
     * @param ay        acceleration in y-axis. Expressed in m/s^2.
     * @param az        acceleration in z-axis. Expressed in m/s^2.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated position is stored.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static void predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz,
            final double ax, final double ay, final double az, final double dt,
            final InhomogeneousPoint3D result, final Matrix jacobianR,
            final Matrix jacobianV, final Matrix jacobianA) {
        checkJacobianSize(jacobianR, Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH,
                JACOBIAN_WRT_R_MUST_BE_3X3);
        checkJacobianSize(jacobianV, SPEED_COMPONENTS,
                JACOBIAN_WRT_SPEED_MUST_BE_3X3);
        checkJacobianSize(jacobianA, ACCELERATION_COMPONENTS,
                JACOBIAN_WRT_ACCELERATION_MUST_BE_3X3);

        setScaledIdentity(jacobianR, 1.0);
        // identity multiplied by dt
        setScaledIdentity(jacobianV, dt);


        if (ax == 0.0 && ay == 0.0 && az == 0.0) {
            result.setCoordinates(
                    r.getInhomX() + vx * dt,
                    r.getInhomY() + vy * dt,
                    r.getInhomZ() + vz * dt);

            if (jacobianA != null) {
                jacobianA.initialize(0.0);
            }
        } else {
            result.setCoordinates(
                    r.getInhomX() + vx * dt + DISPLACEMENT_FACTOR * ax * dt * dt,
                    r.getInhomY() + vy * dt + DISPLACEMENT_FACTOR * ay * dt * dt,
                    r.getInhomZ() + vz * dt + DISPLACEMENT_FACTOR * az * dt * dt);

            // identity multiplied by 0.5*dt^2
            setScaledIdentity(jacobianA, DISPLACEMENT_FACTOR * dt * dt);
        }
    }

    /**
     * Predicts the updated position.
     *
     * @param r      current position. Expressed in meters.
     * @param vx     velocity in x-axis. Expressed in m/s.
     * @param vy     velocity in y-axis. Expressed in m/s.
     * @param vz     velocity in z-axis. Expressed in m/s.
     * @param ax     acceleration in x-axis. Expressed in m/s^2.
     * @param ay     acceleration in y-axis. Expressed in m/s^2.
     * @param az     acceleration in z-axis. Expressed in m/s^2.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated position is stored.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static void predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz,
            final double ax, final double ay, final double az, final double dt,
            final InhomogeneousPoint3D result) {
        predict(r, vx, vy, vz, ax, ay, az, dt, result, null, null, null);
    }

    /**
     * Predicts the updated position.
     *
     * @param r         point containing current position in 3D. Expressed in meters.
     * @param v         array containing 3 components of velocity. Expressed in m/s.
     *                  Must have length 3.
     * @param a         array containing 3 components of acceleration. Expressed in
     *                  m/s^2. Must have length 3.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated position is stored.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size of velocity or acceleration do not have length 3.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static void predict(
            final InhomogeneousPoint3D r, final double[] v, final double[] a, final double dt,
            final InhomogeneousPoint3D result, final Matrix jacobianR, final Matrix jacobianV,
            final Matrix jacobianA) {
        if (v.length != SPEED_COMPONENTS) {
            // v must have length 3
            throw new IllegalArgumentException();
        }
        if (a.length != ACCELERATION_COMPONENTS) {
            // a must have length 3
            throw new IllegalArgumentException();
        }
        predict(r, v[0], v[1], v[2], a[0], a[1], a[2], dt, result, jacobianR, jacobianV, jacobianA);
    }

    /**
     * Predicts the updated position.
     *
     * @param r      point containing current position in 3D. Expressed in meters.
     * @param v      array containing 3 components of velocity. Expressed in m/s.
     *               Must have length 3.
     * @param a      array containing 3 components of acceleration. Expressed in
     *               m/s^2. Must have length 3.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated position is stored.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static void predict(
            final InhomogeneousPoint3D r, final double[] v, final double[] a, final double dt,
            final InhomogeneousPoint3D result) {
        predict(r, v, a, dt, result, null, null, null);
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r         current position. Expressed in meters.
     * @param vx        velocity in x-axis. Expressed in m/s.
     * @param vy        velocity in y-axis. Expressed in m/s.
     * @param vz        velocity in z-axis. Expressed in m/s.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated position is stored.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static void predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz, final double dt,
            final InhomogeneousPoint3D result, final Matrix jacobianR, final Matrix jacobianV, final Matrix jacobianA) {
        predict(r, vx, vy, vz, 0.0, 0.0, 0.0, dt, result, jacobianR, jacobianV, jacobianA);
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r      current position. Expressed in meters.
     * @param vx     velocity in x-axis. Expressed in m/s.
     * @param vy     velocity in y-axis. Expressed in m/s.
     * @param vz     velocity in z-axis. Expressed in m/s.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated position is stored.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static void predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz, final double dt,
            final InhomogeneousPoint3D result) {
        predict(r, vx, vy, vz, dt, result, null, null, null);
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r         point containing current position in 3D. Expressed in meters.
     * @param v         array containing 3 components of velocity. Expressed in m/s.
     *                  Must have length 3.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated position is stored.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size of velocity does not have length 3.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static void predict(
            final InhomogeneousPoint3D r, final double[] v, final double dt, final InhomogeneousPoint3D result,
            final Matrix jacobianR, final Matrix jacobianV, final Matrix jacobianA) {
        if (v.length != SPEED_COMPONENTS) {
            throw new IllegalArgumentException(V_MUST_HAVE_LENGTH_3);
        }
        predict(r, v[0], v[1], v[2], dt, result, jacobianR, jacobianV, jacobianA);
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r      point containing current position in 3D. Expressed in meters.
     * @param v      array containing 3 components of velocity. Expressed in m/s.
     *               Must have length 3.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated position is stored.
     * @throws IllegalArgumentException if velocity array does not have length
     *                                  3.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static void predict(
            final InhomogeneousPoint3D r, final double[] v, final double dt, final InhomogeneousPoint3D result) {
        predict(r, v, dt, result, null, null, null);
    }

    /**
     * Predicts the updated position.
     *
     * @param r         current position. Expressed in meters.
     * @param vx        velocity in x-axis. Expressed in m/s.
     * @param vy        velocity in y-axis. Expressed in m/s.
     * @param vz        velocity in z-axis. Expressed in m/s.
     * @param ax        acceleration in x-axis. Expressed in m/s^2.
     * @param ay        acceleration in y-axis. Expressed in m/s^2.
     * @param az        acceleration in z-axis. Expressed in m/s^2.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @return a new instance containing the updated position.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz,
            final double ax, final double ay, final double az, final double dt,
            final Matrix jacobianR, final Matrix jacobianV, final Matrix jacobianA) {
        final var result = new InhomogeneousPoint3D();
        predict(r, vx, vy, vz, ax, ay, az, dt, result, jacobianR, jacobianV, jacobianA);
        return result;
    }

    /**
     * Predicts the updated position.
     *
     * @param r  current position. Expressed in meters.
     * @param vx velocity in x-axis. Expressed in m/s.
     * @param vy velocity in y-axis. Expressed in m/s.
     * @param vz velocity in z-axis. Expressed in m/s.
     * @param ax acceleration in x-axis. Expressed in m/s^2.
     * @param ay acceleration in y-axis. Expressed in m/s^2.
     * @param az acceleration in z-axis. Expressed in m/s^2.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new instance containing the updated position.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz,
            final double ax, final double ay, final double az, final double dt) {
        final var result = new InhomogeneousPoint3D();
        predict(r, vx, vy, vz, ax, ay, az, dt, result);
        return result;
    }

    /**
     * Predicts the updated position.
     *
     * @param r         point containing current position in 3D. Expressed in meters.
     * @param v         array containing 3 components of velocity. Expressed in m/s.
     *                  Must have length 3.
     * @param a         array containing 3 components of acceleration. Expressed in
     *                  m/s^2. Must have length 3.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @return a new instance containing the updated position.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double[] v, final double[] a, final double dt,
            final Matrix jacobianR, final Matrix jacobianV, final Matrix jacobianA) {
        final var result = new InhomogeneousPoint3D();
        predict(r, v, a, dt, result, jacobianR, jacobianV, jacobianA);
        return result;
    }

    /**
     * Predicts the updated position.
     *
     * @param r  point containing current position in 3D. Expressed in meters.
     * @param v  array containing 3 components of velocity. Expressed in m/s.
     *           Must have length 3.
     * @param a  array containing 3 components of acceleration. Expressed in
     *           m/s^2. Must have length 3.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new instance containing the updated position.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double[] v, final double[] a, final double dt) {
        final var result = new InhomogeneousPoint3D();
        predict(r, v, a, dt, result);
        return result;
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r         current position. Expressed in meters.
     * @param vx        velocity in x-axis. Expressed in m/s.
     * @param vy        velocity in y-axis. Expressed in m/s.
     * @param vz        velocity in z-axis. Expressed in m/s.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @return a new instance containing the updated position.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz,
            final double dt, final Matrix jacobianR, final Matrix jacobianV, final Matrix jacobianA) {
        final var result = new InhomogeneousPoint3D();
        predict(r, vx, vy, vz, dt, result, jacobianR, jacobianV, jacobianA);
        return result;
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r  current position. Expressed in meters.
     * @param vx velocity in x-axis. Expressed in m/s.
     * @param vy velocity in y-axis. Expressed in m/s.
     * @param vz velocity in z-axis. Expressed in m/s.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new instance containing the updated position.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double vx, final double vy, final double vz, final double dt) {
        final var result = new InhomogeneousPoint3D();
        predict(r, vx, vy, vz, dt, result);
        return result;
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r         current position. Expressed in meters.
     * @param v         array containing 3 components of velocity. Expressed in m/s.
     *                  Must have length 3.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianR jacobian wrt position. Must be 3x3.
     * @param jacobianV jacobian wrt speed. Must be 3x3.
     * @param jacobianA jacobian wrt acceleration. Must be 3x3.
     * @return a new instance containing the updated position.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size of velocity does not have length 3.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double[] v, final double dt,
            final Matrix jacobianR, final Matrix jacobianV, final Matrix jacobianA) {
        final var result = new InhomogeneousPoint3D();
        predict(r, v, dt, result, jacobianR, jacobianV, jacobianA);
        return result;
    }

    /**
     * Predicts the updated position assuming no acceleration.
     *
     * @param r  current position. Expressed in meters.
     * @param v  array containing 3 components of velocity. Expressed in m/s.
     *           Must have length 3.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new instance containing the updated position.
     * @throws IllegalArgumentException if size of v array is not 3.
     * @see <a href="https://github.com/joansola/slamtb">rpredict.m at https://github.com/joansola/slamtb</a>
     */
    public static InhomogeneousPoint3D predict(
            final InhomogeneousPoint3D r, final double[] v, final double dt) {
        final var result = new InhomogeneousPoint3D();
        predict(r, v, dt, result);
        return result;
    }

    /**
     * Predicts the updated position by using provided position variation,
     * current speed and current acceleration.
     *
     * @param r          current position. Expressed in meters.
     * @param drx        adjustment of position in x-axis. Expressed in meters.
     * @param dry        adjustment of position in y-axis. Expressed in meters.
     * @param drz        adjustment of position in z-axis. Expressed in meters.
     * @param vx         velocity in x-axis. Expressed in m/s.
     * @param vy         velocity in y-axis. Expressed in m/s.
     * @param vz         velocity in z-axis. Expressed in m/s.
     * @param ax         acceleration in x-axis. Expressed in m/s^2.
     * @param ay         acceleration in y-axis. Expressed in m/s^2.
     * @param az         acceleration in z-axis. Expressed in m/s^2.
     * @param dt         time interval to compute prediction expressed in seconds.
     * @param result     instance where updated position is stored.
     * @param jacobianR  jacobian wrt position. Must be 3x3.
     * @param jacobianDR jacobian wrt position adjustment. Must be 3x3.
     * @param jacobianV  jacobian wrt speed. Must be 3c3.
     * @param jacobianA  jacobian wrt acceleration. Must be 3x3.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static void predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double drx, final double dry, final double drz,
            final double vx, final double vy, final double vz,
            final double ax, final double ay, final double az, final double dt,
            final InhomogeneousPoint3D result, final Matrix jacobianR, final Matrix jacobianDR,
            final Matrix jacobianV, final Matrix jacobianA) {
        checkJacobianSize(jacobianR, Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH,
                JACOBIAN_WRT_R_MUST_BE_3X3);
        checkJacobianSize(jacobianDR, Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH,
                "jacobian wrt dr must be 3x3");
        checkJacobianSize(jacobianV, SPEED_COMPONENTS,
                JACOBIAN_WRT_SPEED_MUST_BE_3X3);
        checkJacobianSize(jacobianA, ACCELERATION_COMPONENTS,
                JACOBIAN_WRT_ACCELERATION_MUST_BE_3X3);

        setScaledIdentity(jacobianR, 1.0);
        setScaledIdentity(jacobianDR, 1.0);
        // identity multiplied by dt
        setScaledIdentity(jacobianV, dt);

        if (ax == 0.0 && ay == 0.0 && az == 0.0) {
            result.setCoordinates(
                    r.getInhomX() + drx + vx * dt,
                    r.getInhomY() + dry + vy * dt,
                    r.getInhomZ() + drz + vz * dt);

            if (jacobianA != null) {
                jacobianA.initialize(0.0);
            }
        } else {
            result.setCoordinates(
                    r.getInhomX() + drx + vx * dt + DISPLACEMENT_FACTOR * ax * dt * dt,
                    r.getInhomY() + dry + vy * dt + DISPLACEMENT_FACTOR * ay * dt * dt,
                    r.getInhomZ() + drz + vz * dt + DISPLACEMENT_FACTOR * az * dt * dt);

            // identity multiplied by 0.5*dt^2
            setScaledIdentity(jacobianA, DISPLACEMENT_FACTOR * dt * dt);
        }
    }

    /**
     * Predicts the updated position by using provided position variation,
     * current speed and current acceleration.
     *
     * @param r      current position. Expressed in meters.
     * @param drx    adjustment of position in x-axis. Expressed in meters.
     * @param dry    adjustment of position in y-axis. Expressed in meters.
     * @param drz    adjustment of position in z-axis. Expressed in meters.
     * @param vx     velocity in x-axis. Expressed in m/s.
     * @param vy     velocity in y-axis. Expressed in m/s.
     * @param vz     velocity in z-axis. Expressed in m/s.
     * @param ax     acceleration in x-axis. Expressed in m/s^2.
     * @param ay     acceleration in y-axis. Expressed in m/s^2.
     * @param az     acceleration in z-axis. Expressed in m/s^2.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated position is stored.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static void predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double drx, final double dry, final double drz,
            final double vx, final double vy, final double vz,
            final double ax, final double ay, final double az, final double dt, final InhomogeneousPoint3D result) {
        predictWithPositionAdjustment(r, drx, dry, drz, vx, vy, vz, ax, ay, az, dt, result,
                null, null, null, null);
    }

    /**
     * Predicts the updated position by using provided position variation,
     * current speed and current acceleration.
     *
     * @param r          current position. Expressed in meters.
     * @param dr         adjustment of position (x, y, z). Must have length 3.
     * @param v          array containing 3 components of velocity. Expressed in m/s.
     *                   Must have length 3.
     * @param a          array containing 3 components of acceleration. Expressed in
     *                   m/s^2. Must have length 3.
     * @param dt         time interval to compute prediction expressed in seconds.
     * @param result     instance where updated position is stored.
     * @param jacobianR  jacobian wrt position. Must be 3x3.
     * @param jacobianDR jacobian wrt position adjustment. Must be 3x3.
     * @param jacobianV  jacobian wrt speed. Must be 3x3.
     * @param jacobianA  jacobian wrt acceleration. Must be 3x3.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size or dr, v or a do not have length 3.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static void predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double[] dr, final double[] v, final double[] a,
            final double dt, final InhomogeneousPoint3D result, final Matrix jacobianR,
            final Matrix jacobianDR, final Matrix jacobianV, final Matrix jacobianA) {
        if (dr.length != Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH) {
            throw new IllegalArgumentException("dr must have length 3");
        }
        if (v.length != SPEED_COMPONENTS) {
            throw new IllegalArgumentException(V_MUST_HAVE_LENGTH_3);
        }
        if (a.length != ACCELERATION_COMPONENTS) {
            throw new IllegalArgumentException("a must have length 3");
        }
        predictWithPositionAdjustment(r, dr[0], dr[1], dr[2], v[0], v[1], v[2], a[0], a[1], a[2], dt, result,
                jacobianR, jacobianDR, jacobianV, jacobianA);
    }

    /**
     * Predicts the updated position.
     *
     * @param r      point containing current position in 3D. Expressed in meters.
     * @param dr     adjustment of position (x, y, z). Must have length 3.
     * @param v      array containing 3 components of velocity. Expressed in m/s.
     *               Must have length 3.
     * @param a      array containing 3 components of acceleration. Expressed in
     *               m/s^2. Must have length 3.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated position is stored.
     * @throws IllegalArgumentException if dr, v or a do not have length 3.
     */
    public static void predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double[] dr, final double[] v, final double[] a, final double dt,
            final InhomogeneousPoint3D result) {
        predictWithPositionAdjustment(r, dr, v, a, dt, result, null, null, null,
                null);
    }

    /**
     * Predicts the updated position by using provided position variation,
     * current speed and current acceleration.
     *
     * @param r          current position. Expressed in meters.
     * @param drx        adjustment of position in x-axis. Expressed in meters.
     * @param dry        adjustment of position in y-axis. Expressed in meters.
     * @param drz        adjustment of position in z-axis. Expressed in meters.
     * @param vx         velocity in x-axis. Expressed in m/s.
     * @param vy         velocity in y-axis. Expressed in m/s.
     * @param vz         velocity in z-axis. Expressed in m/s.
     * @param ax         acceleration in x-axis. Expressed in m/s^2.
     * @param ay         acceleration in y-axis. Expressed in m/s^2.
     * @param az         acceleration in z-axis. Expressed in m/s^2.
     * @param dt         time interval to compute prediction expressed in seconds.
     * @param jacobianR  jacobian wrt position. Must be 3x3.
     * @param jacobianDR jacobian wrt position adjustment. Must be 3x3.
     * @param jacobianV  jacobian wrt speed. Must be 3c3.
     * @param jacobianA  jacobian wrt acceleration. Must be 3x3.
     * @return a new updated position.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static InhomogeneousPoint3D predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double drx, final double dry, final double drz,
            final double vx, final double vy, final double vz,
            final double ax, final double ay, final double az,
            final double dt, final Matrix jacobianR, final Matrix jacobianDR, final Matrix jacobianV,
            final Matrix jacobianA) {
        final var result = new InhomogeneousPoint3D();
        predictWithPositionAdjustment(r, drx, dry, drz, vx, vy, vz, ax, ay, az, dt, result,
                jacobianR, jacobianDR, jacobianV, jacobianA);
        return result;
    }

    /**
     * Predicts the updated position by using provided position variation,
     * current speed and current acceleration.
     *
     * @param r   current position. Expressed in meters.
     * @param drx adjustment of position in x-axis. Expressed in meters.
     * @param dry adjustment of position in y-axis. Expressed in meters.
     * @param drz adjustment of position in z-axis. Expressed in meters.
     * @param vx  velocity in x-axis. Expressed in m/s.
     * @param vy  velocity in y-axis. Expressed in m/s.
     * @param vz  velocity in z-axis. Expressed in m/s.
     * @param ax  acceleration in x-axis. Expressed in m/s^2.
     * @param ay  acceleration in y-axis. Expressed in m/s^2.
     * @param az  acceleration in z-axis. Expressed in m/s^2.
     * @param dt  time interval to compute prediction expressed in seconds.
     * @return a new updated position.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static InhomogeneousPoint3D predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double drx, final double dry, final double drz,
            final double vx, final double vy, final double vz, final double ax, final double ay, final double az,
            final double dt) {
        final var result = new InhomogeneousPoint3D();
        predictWithPositionAdjustment(r, drx, dry, drz, vx, vy, vz, ax, ay, az, dt, result);
        return result;
    }

    /**
     * Predicts the updated position by using provided position variation,
     * current speed and current acceleration.
     *
     * @param r          current position. Expressed in meters.
     * @param dr         adjustment of position (x, y, z). Must have length 3.
     * @param v          array containing 3 components of velocity. Expressed in m/s.
     *                   Must have length 3.
     * @param a          array containing 3 components of acceleration. Expressed in
     *                   m/s^2. Must have length 3.
     * @param dt         time interval to compute prediction expressed in seconds.
     * @param jacobianR  jacobian wrt position. Must be 3x3.
     * @param jacobianDR jacobian wrt position adjustment. Must be 3x3.
     * @param jacobianV  jacobian wrt speed. Must be 3x3.
     * @param jacobianA  jacobian wrt acceleration. Must be 3x3.
     * @return a new updated position.
     * @throws IllegalArgumentException if any of provided jacobians does not
     *                                  have proper size or dr, v or a do not have length 3.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static InhomogeneousPoint3D predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double[] dr, final double[] v, final double[] a,
            final double dt, final Matrix jacobianR, final Matrix jacobianDR, final Matrix jacobianV,
            final Matrix jacobianA) {
        final var result = new InhomogeneousPoint3D();
        predictWithPositionAdjustment(r, dr, v, a, dt, result, jacobianR, jacobianDR, jacobianV, jacobianA);
        return result;
    }

    /**
     * Predicts the updated position.
     *
     * @param r  point containing current position in 3D. Expressed in meters.
     * @param dr adjustment of position (x, y, z). Must have length 3.
     * @param v  array containing 3 components of velocity. Expressed in m/s.
     *           Must have length 3.
     * @param a  array containing 3 components of acceleration. Expressed in
     *           m/s^2. Must have length 3.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new updated position.
     */
    public static InhomogeneousPoint3D predictWithPositionAdjustment(
            final InhomogeneousPoint3D r, final double[] dr, final double[] v, final double[] a, final double dt) {
        final var result = new InhomogeneousPoint3D();
        predictWithPositionAdjustment(r, dr, v, a, dt, result);
        return result;
    }

    /**
     * Checks that a jacobian, if provided, has 3 rows and the expected number of
     * columns.
     *
     * @param jacobian jacobian to be checked (might be null).
     * @param columns  expected number of columns.
     * @param message  message of the exception to be thrown.
     * @throws IllegalArgumentException if the jacobian does not have proper size.
     */
    private static void checkJacobianSize(final Matrix jacobian, final int columns, final String message) {
        if (jacobian != null && (jacobian.getRows() != Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH
                || jacobian.getColumns() != columns)) {
            throw new IllegalArgumentException(message);
        }
    }

    /**
     * Sets a jacobian, if provided, to the 3x3 identity multiplied by a scale.
     *
     * @param jacobian jacobian to be set (might be null).
     * @param scale    scale to multiply the identity by.
     */
    private static void setScaledIdentity(final Matrix jacobian, final double scale) {
        if (jacobian != null) {
            jacobian.initialize(0.0);
            jacobian.setElementAt(0, 0, scale);
            jacobian.setElementAt(1, 1, scale);
            jacobian.setElementAt(2, 2, scale);
        }
    }
}
