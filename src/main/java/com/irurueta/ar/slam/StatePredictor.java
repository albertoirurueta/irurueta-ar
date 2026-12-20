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

/**
 * Utility class to predict device state (position, orientation, linear
 * velocity, linear acceleration and angular velocity).
 */
@SuppressWarnings("DuplicatedCode")
public class StatePredictor {

    /**
     * Number of components on angular speed.
     */
    public static final int ANGULAR_SPEED_COMPONENTS = 3;

    /**
     * Number of components of speed.
     */
    public static final int SPEED_COMPONENTS = 3;

    /**
     * Number of components of acceleration.
     */
    public static final int ACCELERATION_COMPONENTS = 3;

    /**
     * Number of components of constant acceleration model state.
     */
    public static final int STATE_COMPONENTS = 16;

    /**
     * Number of components of constant acceleration model control signal.
     */
    public static final int CONTROL_COMPONENTS = 9;

    /**
     * Number of components of constant acceleration model state with position
     * adjustment.
     */
    public static final int STATE_WITH_POSITION_ADJUSTMENT_COMPONENTS = 16;

    /**
     * Number of components of constant acceleration model with position
     * adjustment control signal.
     */
    public static final int CONTROL_WITH_POSITION_ADJUSTMENT_COMPONENTS = 12;

    /**
     * Number of components of constant acceleration model state with rotation
     * adjustment.
     */
    public static final int STATE_WITH_ROTATION_ADJUSTMENT_COMPONENTS = 16;

    /**
     * Number of components of constant acceleration model with rotation
     * adjustment control signal.
     */
    public static final int CONTROL_WITH_ROTATION_ADJUSTMENT_COMPONENTS = 13;

    /**
     * Number of components of constant acceleration model with position and
     * rotation adjustment.
     */
    public static final int STATE_WITH_POSITION_AND_ROTATION_ADJUSTMENT_COMPONENTS = 16;

    /**
     * Number of components of constant acceleration model with position and
     * rotation adjustment control signal.
     */
    public static final int CONTROL_WITH_POSITION_AND_ROTATION_ADJUSTMENT_COMPONENTS = 16;

    /**
     * Error message: jacobian wrt u must be 16x13.
     */
    private static final String JACOBIAN_WRT_U_MUST_BE_16X13 = "jacobian wrt u must be 16x13";

    /**
     * Error message: jacobian wrt x must be 16x16.
     */
    private static final String JACOBIAN_WRT_X_MUST_BE_16X16 = "jacobian wrt x must be 16x16";

    /**
     * Error message: result must have length 16.
     */
    private static final String RESULT_MUST_HAVE_LENGTH_16 = "result must have length 16";

    /**
     * Error message: u must have length 13.
     */
    private static final String U_MUST_HAVE_LENGTH_13 = "u must have length 13";

    /**
     * Error message: x must have length 16.
     */
    private static final String X_MUST_HAVE_LENGTH_16 = "x must have length 16";

    /**
     * Expected sizes and messages for validation of predict sizes arguments.
     */
    private static final StatePredictorSupport.SizeSpec PREDICT_SIZES =
            new StatePredictorSupport.SizeSpec(
                STATE_COMPONENTS,
                CONTROL_COMPONENTS,
                null, null, null, null, null);

    /**
     * Kind of prediction of predict model.
     */
    private static final StatePredictorSupport.Model PREDICT_MODEL =
            new StatePredictorSupport.Model(true, false, false);

    /**
     * Expected sizes and messages for validation of position sizes arguments.
     */
    private static final StatePredictorSupport.SizeSpec POSITION_SIZES =
            new StatePredictorSupport.SizeSpec(
                STATE_WITH_POSITION_ADJUSTMENT_COMPONENTS,
                CONTROL_WITH_POSITION_ADJUSTMENT_COMPONENTS,
                null, null, null, null, null);

    /**
     * Kind of prediction of position model.
     */
    private static final StatePredictorSupport.Model POSITION_MODEL =
            new StatePredictorSupport.Model(true, true, false);

    /**
     * Expected sizes and messages for validation of rotation sizes arguments.
     */
    private static final StatePredictorSupport.SizeSpec ROTATION_SIZES =
            new StatePredictorSupport.SizeSpec(
                STATE_WITH_ROTATION_ADJUSTMENT_COMPONENTS,
                CONTROL_WITH_ROTATION_ADJUSTMENT_COMPONENTS,
                X_MUST_HAVE_LENGTH_16, U_MUST_HAVE_LENGTH_13,
                RESULT_MUST_HAVE_LENGTH_16, JACOBIAN_WRT_X_MUST_BE_16X16, JACOBIAN_WRT_U_MUST_BE_16X13);

    /**
     * Kind of prediction of rotation model.
     */
    private static final StatePredictorSupport.Model ROTATION_MODEL =
            new StatePredictorSupport.Model(true, false, true);

    /**
     * Expected sizes and messages for validation of position and rotation sizes arguments.
     */
    private static final StatePredictorSupport.SizeSpec POSITION_AND_ROTATION_SIZES =
            new StatePredictorSupport.SizeSpec(
                STATE_WITH_POSITION_AND_ROTATION_ADJUSTMENT_COMPONENTS,
                CONTROL_WITH_POSITION_AND_ROTATION_ADJUSTMENT_COMPONENTS,
                X_MUST_HAVE_LENGTH_16, U_MUST_HAVE_LENGTH_13,
                RESULT_MUST_HAVE_LENGTH_16, JACOBIAN_WRT_X_MUST_BE_16X16, JACOBIAN_WRT_U_MUST_BE_16X13);

    /**
     * Kind of prediction of position and rotation model.
     */
    private static final StatePredictorSupport.Model POSITION_AND_ROTATION_MODEL =
            new StatePredictorSupport.Model(true, true, true);

    /**
     * Constructor.
     */
    private StatePredictor() {
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: linear-velocity-change-x,
     *                  linear-velocity-change-y, linear-velocity-change-z,
     *                  linear-acceleration-change-x, linear-acceleration-change-y,
     *                  linear-acceleration-change-z, angular-velocity-change-x,
     *                  angular-velocity-change-y, angular-velocity-change-z. Must have length 9.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated system model will be stored. Must
     *                  have length 16.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x9.
     * @throws IllegalArgumentException if system state array, control array,
     *                                  result or jacobians do not have proper size.
     */
    public static void predict(
            final double[] x, final double[] u, final double dt, final double[] result, final Matrix jacobianX,
            final Matrix jacobianU) {
        StatePredictorSupport.checkSizes(x, u, result, jacobianX, jacobianU, PREDICT_SIZES);
        StatePredictorSupport.predict(PREDICT_MODEL, x, u, dt, result, jacobianX, jacobianU);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x      initial system state containing: position-x, position-y,
     *               position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *               linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *               linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *               angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *               length 16.
     * @param u      perturbations or control signals: linear-velocity-change-x,
     *               linear-velocity-change-y, linear-velocity-change-z,
     *               linear-acceleration-change-x, linear-acceleration-change-y,
     *               linear-acceleration-change-z, angular-velocity-change-x,
     *               angular-velocity-change-y, angular-velocity-change-z. Must have length 9.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated system model will be stored. Must
     *               have length 16.
     * @throws IllegalArgumentException if system state array, control array
     *                                  or result do not have proper size.
     */
    public static void predict(final double[] x, final double[] u, final double dt, final double[] result) {
        predict(x, u, dt, result, null, null);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: linear-velocity-change-x,
     *                  linear-velocity-change-y, linear-velocity-change-z,
     *                  linear-acceleration-change-x, linear-acceleration-change-y,
     *                  linear-acceleration-change-z, angular-velocity-change-x,
     *                  angular-velocity-change-y, angular-velocity-change-z. Must have length 9.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x9.
     * @return a new instance containing the updated system state.
     * @throws IllegalArgumentException if system state array, control array or
     *                                  jacobians do not have proper size.
     */
    public static double[] predict(
            final double[] x, final double[] u, final double dt, final Matrix jacobianX, final Matrix jacobianU) {
        final var result = new double[STATE_COMPONENTS];
        predict(x, u, dt, result, jacobianX, jacobianU);
        return result;
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x  initial system state containing: position-x, position-y,
     *           position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *           linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *           linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *           angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *           length 16.
     * @param u  perturbations or control signals: linear-velocity-change-x,
     *           linear-velocity-change-y, linear-velocity-change-z,
     *           linear-acceleration-change-x, linear-acceleration-change-y,
     *           linear-acceleration-change-z, angular-velocity-change-x,
     *           angular-velocity-change-y, angular-velocity-change-z. Must have length 9.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new instance containing the updated system state.
     * @throws IllegalArgumentException if system state array or control array
     *                                  do not have proper size.
     */
    public static double[] predict(final double[] x, final double[] u, final double dt) {
        final var result = new double[STATE_COMPONENTS];
        predict(x, u, dt, result);
        return result;
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: position-change-x,
     *                  position-change-y, position-change-z, linear-velocity-change-x,
     *                  linear-velocity-change-y, linear-velocity-change-z,
     *                  linear-acceleration-change-x, linear-acceleration-change-y,
     *                  linear-acceleration-change-z, angular-velocity-change-x,
     *                  angular-velocity-change-y, angular-velocity-change-z. Must have length
     *                  12.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated system model will be stored. Must
     *                  have length 16.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x12.
     * @throws IllegalArgumentException if system state array, control array,
     *                                  result array or jacobians do not have proper size.
     */
    public static void predictWithPositionAdjustment(
            final double[] x, final double[] u, final double dt, final double[] result, final Matrix jacobianX,
            final Matrix jacobianU) {
        StatePredictorSupport.checkSizes(x, u, result, jacobianX, jacobianU, POSITION_SIZES);
        StatePredictorSupport.predict(POSITION_MODEL, x, u, dt, result, jacobianX, jacobianU);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x      initial system state containing: position-x, position-y,
     *               position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *               linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *               linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *               angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *               length 16.
     * @param u      perturbations or control signals: position-change-x,
     *               position-change-y, position-change-z, linear-velocity-change-x,
     *               linear-velocity-change-y, linear-velocity-change-z,
     *               linear-acceleration-change-x, linear-acceleration-change-y,
     *               linear-acceleration-change-z, angular-velocity-change-x,
     *               angular-velocity-change-y, angular-velocity-change-z. Must have length
     *               12.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated system model will be stored. Must
     *               have length 16.
     * @throws IllegalArgumentException if system state array, control array or
     *                                  result array do not have proper size.
     */
    public static void predictWithPositionAdjustment(
            final double[] x, final double[] u, final double dt, final double[] result) {
        predictWithPositionAdjustment(x, u, dt, result, null, null);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: position-change-x,
     *                  position-change-y, position-change-z, linear-velocity-change-x,
     *                  linear-velocity-change-y, linear-velocity-change-z,
     *                  linear-acceleration-change-x, linear-acceleration-change-y,
     *                  linear-acceleration-change-z, angular-velocity-change-x,
     *                  angular-velocity-change-y, angular-velocity-change-z. Must have length
     *                  12.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x12.
     * @return a new array containing updated system model.
     * @throws IllegalArgumentException if system state array, control array
     *                                  or jacobians do not have proper size.
     */
    public static double[] predictWithPositionAdjustment(
            final double[] x, final double[] u, final double dt, final Matrix jacobianX, final Matrix jacobianU) {
        final var result = new double[STATE_WITH_POSITION_ADJUSTMENT_COMPONENTS];
        predictWithPositionAdjustment(x, u, dt, result, jacobianX, jacobianU);
        return result;
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x  initial system state containing: position-x, position-y,
     *           position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *           linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *           linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *           angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *           length 16.
     * @param u  perturbations or control signals: position-change-x,
     *           position-change-y, position-change-z, linear-velocity-change-x,
     *           linear-velocity-change-y, linear-velocity-change-z,
     *           linear-acceleration-change-x, linear-acceleration-change-y,
     *           linear-acceleration-change-z, angular-velocity-change-x,
     *           angular-velocity-change-y, angular-velocity-change-z. Must have length
     *           12.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new array containing updated system model.
     * @throws IllegalArgumentException if system state array or control array
     *                                  do not have proper size.
     */
    public static double[] predictWithPositionAdjustment(final double[] x, final double[] u, final double dt) {
        final var result = new double[STATE_WITH_POSITION_ADJUSTMENT_COMPONENTS];
        predictWithPositionAdjustment(x, u, dt, result);
        return result;
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: quaternion-change-a,
     *                  quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *                  linear-velocity-change-x, linear-velocity-change-y,
     *                  linear-velocity-change-z, linear-acceleration-change-x,
     *                  linear-acceleration-change-y, linear-acceleration-change-z,
     *                  angular-velocity-change-x, angular-velocity-change-y,
     *                  angular-velocity-change-z. Must have length 13.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated system model will be stored. Must
     *                  have length 16.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x13.
     * @throws IllegalArgumentException if system state array, control array,
     *                                  result array or jacobians do not have proper size.
     */
    public static void predictWithRotationAdjustment(
            final double[] x, final double[] u, final double dt, final double[] result, final Matrix jacobianX,
            final Matrix jacobianU) {
        StatePredictorSupport.checkSizes(x, u, result, jacobianX, jacobianU, ROTATION_SIZES);
        StatePredictorSupport.predict(ROTATION_MODEL, x, u, dt, result, jacobianX, jacobianU);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x      initial system state containing: position-x, position-y,
     *               position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *               linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *               linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *               angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *               length 16.
     * @param u      perturbations or control signals: quaternion-change-a,
     *               quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *               linear-velocity-change-x, linear-velocity-change-y,
     *               linear-velocity-change-z, linear-acceleration-change-x,
     *               linear-acceleration-change-y, linear-acceleration-change-z,
     *               angular-velocity-change-x, angular-velocity-change-y,
     *               angular-velocity-change-z. Must have length 13.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated system model will be stored. Must
     *               have length 16.
     * @throws IllegalArgumentException if system state array, control array or
     *                                  result array do not have proper size.
     */
    public static void predictWithRotationAdjustment(
            final double[] x, final double[] u, final double dt, final double[] result) {
        predictWithRotationAdjustment(x, u, dt, result, null, null);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: quaternion-change-a,
     *                  quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *                  linear-velocity-change-x, linear-velocity-change-y,
     *                  linear-velocity-change-z, linear-acceleration-change-x,
     *                  linear-acceleration-change-y, linear-acceleration-change-z,
     *                  angular-velocity-change-x, angular-velocity-change-y,
     *                  angular-velocity-change-z. Must have length 13.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x13.
     * @return a new array containing updated system model.
     * @throws IllegalArgumentException if system state array, control array or
     *                                  jacobians do not have proper size.
     */
    public static double[] predictWithRotationAdjustment(
            final double[] x, final double[] u, final double dt, final Matrix jacobianX, final Matrix jacobianU) {
        final var result = new double[STATE_WITH_ROTATION_ADJUSTMENT_COMPONENTS];
        predictWithRotationAdjustment(x, u, dt, result, jacobianX, jacobianU);
        return result;
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x  initial system state containing: position-x, position-y,
     *           position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *           linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *           linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *           angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *           length 16.
     * @param u  perturbations or control signals: quaternion-change-a,
     *           quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *           linear-velocity-change-x, linear-velocity-change-y,
     *           linear-velocity-change-z, linear-acceleration-change-x,
     *           linear-acceleration-change-y, linear-acceleration-change-z,
     *           angular-velocity-change-x, angular-velocity-change-y,
     *           angular-velocity-change-z. Must have length 13.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new array containing updated system model.
     * @throws IllegalArgumentException if system state array or control array
     *                                  do not have proper size.
     */
    public static double[] predictWithRotationAdjustment(final double[] x, final double[] u, final double dt) {
        final var result = new double[STATE_WITH_ROTATION_ADJUSTMENT_COMPONENTS];
        predictWithRotationAdjustment(x, u, dt, result);
        return result;
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: position-change-x,
     *                  position-change-y, position-change-z, quaternion-change-a,
     *                  quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *                  linear-velocity-change-x, linear-velocity-change-y,
     *                  linear-velocity-change-z, linear-acceleration-change-x,
     *                  linear-acceleration-change-y, linear-acceleration-change-z,
     *                  angular-velocity-change-x, angular-velocity-change-y,
     *                  angular-velocity-change-z. Must have length 16.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    instance where updated system model will be stored. Must
     *                  have length 16.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x16.
     * @throws IllegalArgumentException if system state array, control array,
     *                                  result array or jacobians do not have proper size.
     */
    public static void predictWithPositionAndRotationAdjustment(
            final double[] x, final double[] u, final double dt, final double[] result, final Matrix jacobianX,
            final Matrix jacobianU) {
        StatePredictorSupport.checkSizes(x, u, result, jacobianX, jacobianU, POSITION_AND_ROTATION_SIZES);
        StatePredictorSupport.predict(POSITION_AND_ROTATION_MODEL, x, u, dt, result, jacobianX, jacobianU);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x      initial system state containing: position-x, position-y,
     *               position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *               linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *               linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *               angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *               length 16.
     * @param u      perturbations or control signals: position-change-x,
     *               position-change-y, position-change-z, quaternion-change-a,
     *               quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *               linear-velocity-change-x, linear-velocity-change-y,
     *               linear-velocity-change-z, linear-acceleration-change-x,
     *               linear-acceleration-change-y, linear-acceleration-change-z,
     *               angular-velocity-change-x, angular-velocity-change-y,
     *               angular-velocity-change-z. Must have length 16.
     * @param dt     time interval to compute prediction expressed in seconds.
     * @param result instance where updated system model will be stored. Must
     *               have length 16.
     * @throws IllegalArgumentException if system state array, control array or
     *                                  result array do not have proper size.
     */
    public static void predictWithPositionAndRotationAdjustment(
            final double[] x, final double[] u, final double dt, final double[] result) {
        predictWithPositionAndRotationAdjustment(x, u, dt, result, null, null);
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x         initial system state containing: position-x, position-y,
     *                  position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *                  linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *                  linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *                  angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *                  length 16.
     * @param u         perturbations or control signals: position-change-x,
     *                  position-change-y, position-change-z, quaternion-change-a,
     *                  quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *                  linear-velocity-change-x, linear-velocity-change-y,
     *                  linear-velocity-change-z, linear-acceleration-change-x,
     *                  linear-acceleration-change-y, linear-acceleration-change-z,
     *                  angular-velocity-change-x, angular-velocity-change-y,
     *                  angular-velocity-change-z. Must have length 16.
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param jacobianX jacobian wrt system state. Must be 16x16.
     * @param jacobianU jacobian wrt control. must be 16x16.
     * @return a new array containing updated system model.
     * @throws IllegalArgumentException if system state array, control array or
     *                                  jacobians do not have proper size.
     */
    public static double[] predictWithPositionAndRotationAdjustment(
            final double[] x, final double[] u, final double dt, final Matrix jacobianX, final Matrix jacobianU) {
        final var result = new double[STATE_WITH_POSITION_AND_ROTATION_ADJUSTMENT_COMPONENTS];
        predictWithPositionAndRotationAdjustment(x, u, dt, result, jacobianX, jacobianU);
        return result;
    }

    /**
     * Updates the system model (position, orientation, linear velocity,
     * linear acceleration and angular velocity) assuming a constant
     * acceleration model when no acceleration or velocity control signal is
     * present.
     *
     * @param x  initial system state containing: position-x, position-y,
     *           position-z, quaternion-a, quaternion-b, quaternion-c, quaternion-d,
     *           linear-velocity-x, linear-velocity-y, linear-velocity-z,
     *           linear-acceleration-x, linear-acceleration-y, linear-acceleration-z,
     *           angular-velocity-x, angular-velocity-y, angular-velocity-z. Must have
     *           length 16.
     * @param u  perturbations or control signals: position-change-x,
     *           position-change-y, position-change-z, quaternion-change-a,
     *           quaternion-change-b, quaternion-change-c, quaternion-change-d,
     *           linear-velocity-change-x, linear-velocity-change-y,
     *           linear-velocity-change-z, linear-acceleration-change-x,
     *           linear-acceleration-change-y, linear-acceleration-change-z,
     *           angular-velocity-change-x, angular-velocity-change-y,
     *           angular-velocity-change-z. Must have length 16.
     * @param dt time interval to compute prediction expressed in seconds.
     * @return a new array containing updated system model.
     * @throws IllegalArgumentException if system state array, or control array
     *                                  do not have proper size.
     */
    public static double[] predictWithPositionAndRotationAdjustment(
            final double[] x, final double[] u, final double dt) {
        final var result = new double[STATE_WITH_POSITION_AND_ROTATION_ADJUSTMENT_COMPONENTS];
        predictWithPositionAndRotationAdjustment(x, u, dt, result);
        return result;
    }
}
