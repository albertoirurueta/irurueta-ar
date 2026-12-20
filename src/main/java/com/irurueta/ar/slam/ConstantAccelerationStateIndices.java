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
 * Indices of the constant acceleration model, whose state has 16 components:
 * position, orientation quaternion, linear velocity, linear acceleration and
 * angular velocity.
 * Control signals have 9 components (changes of linear velocity, linear
 * acceleration and angular velocity), or 13 components when they also contain a
 * change of orientation (which is placed in front of them).
 */
final class ConstantAccelerationStateIndices extends StateIndices {

    /**
     * Index of the x component of the linear acceleration state.
     */
    static final int ACCELERATION_X_INDEX = VELOCITY_Z_INDEX + 1;

    /**
     * Index of the y component of the linear acceleration state.
     */
    static final int ACCELERATION_Y_INDEX = ACCELERATION_X_INDEX + 1;

    /**
     * Index of the z component of the linear acceleration state.
     */
    static final int ACCELERATION_Z_INDEX = ACCELERATION_Y_INDEX + 1;

    /**
     * Index of the x component of the angular speed state.
     */
    static final int ANGULAR_SPEED_X_INDEX = ACCELERATION_Z_INDEX + 1;

    /**
     * Index of the y component of the angular speed state.
     */
    static final int ANGULAR_SPEED_Y_INDEX = ANGULAR_SPEED_X_INDEX + 1;

    /**
     * Index of the z component of the angular speed state.
     */
    static final int ANGULAR_SPEED_Z_INDEX = ANGULAR_SPEED_Y_INDEX + 1;

    /**
     * Index of the x component of the change of linear acceleration in the control signals.
     */
    static final int CONTROL_ACCELERATION_X_INDEX = CONTROL_VELOCITY_Z_INDEX + 1;

    /**
     * Index of the y component of the change of linear acceleration in the control signals.
     */
    static final int CONTROL_ACCELERATION_Y_INDEX = CONTROL_ACCELERATION_X_INDEX + 1;

    /**
     * Index of the z component of the change of linear acceleration in the control signals.
     */
    static final int CONTROL_ACCELERATION_Z_INDEX = CONTROL_ACCELERATION_Y_INDEX + 1;

    /**
     * Index of the x component of the change of angular speed in the control signals.
     */
    static final int CONTROL_ANGULAR_SPEED_X_INDEX = CONTROL_ACCELERATION_Z_INDEX + 1;

    /**
     * Index of the y component of the change of angular speed in the control signals.
     */
    static final int CONTROL_ANGULAR_SPEED_Y_INDEX = CONTROL_ANGULAR_SPEED_X_INDEX + 1;

    /**
     * Index of the z component of the change of angular speed in the control signals.
     */
    static final int CONTROL_ANGULAR_SPEED_Z_INDEX = CONTROL_ANGULAR_SPEED_Y_INDEX + 1;

    /**
     * Index of the x component of the change of linear acceleration in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_ACCELERATION_X_INDEX = ORIENTED_CONTROL_VELOCITY_Z_INDEX + 1;

    /**
     * Index of the y component of the change of linear acceleration in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_ACCELERATION_Y_INDEX = ORIENTED_CONTROL_ACCELERATION_X_INDEX + 1;

    /**
     * Index of the z component of the change of linear acceleration in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_ACCELERATION_Z_INDEX = ORIENTED_CONTROL_ACCELERATION_Y_INDEX + 1;

    /**
     * Index of the x component of the change of angular speed in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_ANGULAR_SPEED_X_INDEX = ORIENTED_CONTROL_ACCELERATION_Z_INDEX + 1;

    /**
     * Index of the y component of the change of angular speed in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_ANGULAR_SPEED_Y_INDEX = ORIENTED_CONTROL_ANGULAR_SPEED_X_INDEX + 1;

    /**
     * Index of the z component of the change of angular speed in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_ANGULAR_SPEED_Z_INDEX = ORIENTED_CONTROL_ANGULAR_SPEED_Y_INDEX + 1;

    /**
     * Constructor.
     */
    private ConstantAccelerationStateIndices() {
    }
}
