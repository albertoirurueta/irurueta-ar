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
 * Indices of the components shared by every state layout used by SLAM: position
 * (3 components), orientation quaternion (4 components) and linear velocity (3
 * components), in this order.
 */
abstract class StateIndices {

    /**
     * Index of the x component of the position.
     */
    static final int POSITION_X_INDEX = 0;

    /**
     * Index of the y component of the position.
     */
    static final int POSITION_Y_INDEX = POSITION_X_INDEX + 1;

    /**
     * Index of the z component of the position.
     */
    static final int POSITION_Z_INDEX = POSITION_Y_INDEX + 1;

    /**
     * Index of the a component of the orientation quaternion.
     */
    static final int QUATERNION_A_INDEX = POSITION_Z_INDEX + 1;

    /**
     * Index of the b component of the orientation quaternion.
     */
    static final int QUATERNION_B_INDEX = QUATERNION_A_INDEX + 1;

    /**
     * Index of the c component of the orientation quaternion.
     */
    static final int QUATERNION_C_INDEX = QUATERNION_B_INDEX + 1;

    /**
     * Index of the d component of the orientation quaternion.
     */
    static final int QUATERNION_D_INDEX = QUATERNION_C_INDEX + 1;

    /**
     * Index of the x component of the linear velocity.
     */
    static final int VELOCITY_X_INDEX = QUATERNION_D_INDEX + 1;

    /**
     * Index of the y component of the linear velocity.
     */
    static final int VELOCITY_Y_INDEX = VELOCITY_X_INDEX + 1;

    /**
     * Index of the z component of the linear velocity.
     */
    static final int VELOCITY_Z_INDEX = VELOCITY_Y_INDEX + 1;

    /**
     * Index of the x component of the change of linear velocity in the control signals.
     */
    static final int CONTROL_VELOCITY_X_INDEX = 0;

    /**
     * Index of the y component of the change of linear velocity in the control signals.
     */
    static final int CONTROL_VELOCITY_Y_INDEX = CONTROL_VELOCITY_X_INDEX + 1;

    /**
     * Index of the z component of the change of linear velocity in the control signals.
     */
    static final int CONTROL_VELOCITY_Z_INDEX = CONTROL_VELOCITY_Y_INDEX + 1;

    /**
     * Index of the a component of the change of orientation in the control signals that contain it.
     */
    static final int ORIENTED_CONTROL_QUATERNION_A_INDEX = 0;

    /**
     * Index of the b component of the change of orientation in the control signals that contain it.
     */
    static final int ORIENTED_CONTROL_QUATERNION_B_INDEX = ORIENTED_CONTROL_QUATERNION_A_INDEX + 1;

    /**
     * Index of the c component of the change of orientation in the control signals that contain it.
     */
    static final int ORIENTED_CONTROL_QUATERNION_C_INDEX = ORIENTED_CONTROL_QUATERNION_B_INDEX + 1;

    /**
     * Index of the d component of the change of orientation in the control signals that contain it.
     */
    static final int ORIENTED_CONTROL_QUATERNION_D_INDEX = ORIENTED_CONTROL_QUATERNION_C_INDEX + 1;

    /**
     * Index of the x component of the change of linear velocity in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_VELOCITY_X_INDEX = ORIENTED_CONTROL_QUATERNION_D_INDEX + 1;

    /**
     * Index of the y component of the change of linear velocity in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_VELOCITY_Y_INDEX = ORIENTED_CONTROL_VELOCITY_X_INDEX + 1;

    /**
     * Index of the z component of the change of linear velocity in the control signals that contain a change of orientation.
     */
    static final int ORIENTED_CONTROL_VELOCITY_Z_INDEX = ORIENTED_CONTROL_VELOCITY_Y_INDEX + 1;
}
