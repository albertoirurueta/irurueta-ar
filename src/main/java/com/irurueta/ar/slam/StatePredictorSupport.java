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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;

/**
 * Shared implementation of {@link StatePredictor} and
 * {@link ConstantVelocityModelStatePredictor}.
 * Both predictors use the same state layout: position (3 components),
 * orientation quaternion (4 components), linear velocity (3 components), an
 * optional linear acceleration (3 components, constant acceleration model only)
 * and angular velocity (3 components). Control signals are laid out as an
 * optional position change (3 components), an optional rotation change (4
 * components) followed by the changes of linear velocity, optional linear
 * acceleration and angular velocity.
 */
final class StatePredictorSupport {

    /**
     * Index where linear velocity starts on the state.
     */
    private static final int VELOCITY_INDEX = StateIndices.VELOCITY_X_INDEX;

    /**
     * Index where linear acceleration starts on the state (constant acceleration
     * model only).
     */
    private static final int ACCELERATION_INDEX = ConstantAccelerationStateIndices.ACCELERATION_X_INDEX;

    /**
     * Index where angular velocity starts on the state of the constant
     * acceleration model.
     */
    private static final int ANGULAR_SPEED_INDEX_WITH_ACCELERATION =
            ConstantAccelerationStateIndices.ANGULAR_SPEED_X_INDEX;

    /**
     * Index where angular velocity starts on the state of the constant velocity
     * model.
     */
    private static final int ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION =
            ConstantVelocityStateIndices.ANGULAR_SPEED_X_INDEX;

    /**
     * Number of components of a position.
     */
    private static final int POSITION_COMPONENTS = Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;

    /**
     * Number of components of a velocity, acceleration or angular speed.
     */
    private static final int VECTOR_COMPONENTS = Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;

    /**
     * Constructor.
     */
    private StatePredictorSupport() {
    }

    /**
     * Checks that provided arrays and matrices have the expected sizes.
     *
     * @param x               initial system state.
     * @param u               control signals.
     * @param result          array where result will be stored.
     * @param jacobianX       jacobian wrt state (might be null).
     * @param jacobianU       jacobian wrt control (might be null).
     * @param spec      expected sizes and messages of thrown exceptions.
     * @throws IllegalArgumentException if any size is not valid.
     */
    static void checkSizes(
            final double[] x, final double[] u, final double[] result, final Matrix jacobianX,
            final Matrix jacobianU, final SizeSpec spec) {
        final var stateComponents = spec.stateComponents();
        final var controlLength = spec.controlLength();
        if (x.length != stateComponents) {
            throw new IllegalArgumentException(spec.x());
        }
        if (u.length != controlLength) {
            throw new IllegalArgumentException(spec.u());
        }
        if (result.length != stateComponents) {
            throw new IllegalArgumentException(spec.result());
        }
        if (jacobianX != null && (jacobianX.getRows() != stateComponents
                || jacobianX.getColumns() != stateComponents)) {
            throw new IllegalArgumentException(spec.jacobianX());
        }
        if (jacobianU != null && (jacobianU.getRows() != stateComponents
                || jacobianU.getColumns() != controlLength)) {
            throw new IllegalArgumentException(spec.jacobianU());
        }
    }

    /**
     * Predicts the system state.
     *
     * @param model     kind of prediction to be made.
     * @param x         initial system state (size has already been checked).
     * @param u         control signals (size has already been checked).
     * @param dt        time interval to compute prediction expressed in seconds.
     * @param result    array where result will be stored.
     * @param jacobianX jacobian wrt state (might be null).
     * @param jacobianU jacobian wrt control (might be null).
     */
    static void predict(
            final Model model, final double[] x, final double[] u, final double dt, final double[] result,
            final Matrix jacobianX, final Matrix jacobianU) {
        final var accelerated = model.accelerated();
        final var positionAdjustment = model.positionAdjustment();
        final var rotationAdjustment = model.rotationAdjustment();
        final var stateComponents = result.length;

        // position
        final var r = new InhomogeneousPoint3D(
                x[StateIndices.POSITION_X_INDEX], x[StateIndices.POSITION_Y_INDEX], x[StateIndices.POSITION_Z_INDEX]);

        // orientation
        var q = new Quaternion(
                x[StateIndices.QUATERNION_A_INDEX], x[StateIndices.QUATERNION_B_INDEX],
                x[StateIndices.QUATERNION_C_INDEX], x[StateIndices.QUATERNION_D_INDEX]);

        // linear velocity
        final var v = Arrays3.copy(x, VELOCITY_INDEX);

        // linear acceleration (zero when not used)
        final var a = accelerated ? Arrays3.copy(x, ACCELERATION_INDEX) : new double[VECTOR_COMPONENTS];

        // angular velocity
        final var w = Arrays3.copy(x, accelerated
                ? ANGULAR_SPEED_INDEX_WITH_ACCELERATION : ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION);

        // control signals
        var offset = 0;
        double[] dr = null;
        if (positionAdjustment) {
            dr = Arrays3.copy(u, offset);
            offset += POSITION_COMPONENTS;
        }
        Quaternion dq = null;
        if (rotationAdjustment) {
            dq = new Quaternion(u[offset], u[offset + 1], u[offset + 2], u[offset + Quaternion.N_PARAMS - 1]);
            offset += Quaternion.N_PARAMS;
        }
        final var uv = Arrays3.copy(u, offset);
        offset += VECTOR_COMPONENTS;
        final var ua = accelerated ? Arrays3.copy(u, offset) : new double[VECTOR_COMPONENTS];
        if (accelerated) {
            offset += VECTOR_COMPONENTS;
        }
        final var uw = Arrays3.copy(u, offset);

        try {
            // update velocity
            final var vv = new Matrix(VECTOR_COMPONENTS, VECTOR_COMPONENTS);
            final var va = new Matrix(VECTOR_COMPONENTS, VECTOR_COMPONENTS);
            final var newV = accelerated
                    ? VelocityPredictor.predict(v[0], v[1], v[2], a[0], a[1], a[2], dt, vv, va) : null;

            // update position
            Matrix rr = null;
            Matrix rv = null;
            Matrix ra = null;
            if (jacobianX != null) {
                rr = new Matrix(POSITION_COMPONENTS, POSITION_COMPONENTS);
                rv = new Matrix(POSITION_COMPONENTS, VECTOR_COMPONENTS);
                if (accelerated) {
                    ra = new Matrix(POSITION_COMPONENTS, VECTOR_COMPONENTS);
                }
            }
            predictPosition(model, r, dr, v, a, dt, new PositionJacobians(rr, rv, ra));

            // update orientation
            Matrix qq = null;
            Matrix qdq = null;
            Matrix qw = null;
            if (jacobianX != null) {
                qq = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
                qw = new Matrix(Quaternion.N_PARAMS, VECTOR_COMPONENTS);
            }
            if (rotationAdjustment) {
                if (jacobianU != null) {
                    qdq = new Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS);
                }
                q = QuaternionPredictor.predictWithRotationAdjustment(q, dq, w[0], w[1], w[2], dt, qq, qdq, qw);
            } else {
                q = QuaternionPredictor.predict(q, w[0], w[1], w[2], dt, true, qq, qw);
            }

            // set updated linear velocity
            if (accelerated) {
                v[0] = newV[0];
                v[1] = newV[1];
                v[2] = newV[2];
            }

            // apply control signals
            for (var i = 0; i < VECTOR_COMPONENTS; i++) {
                v[i] += uv[i];
                a[i] += ua[i];
                w[i] += uw[i];
            }

            // set new state
            result[StateIndices.POSITION_X_INDEX] = r.getInhomX();
            result[StateIndices.POSITION_Y_INDEX] = r.getInhomY();
            result[StateIndices.POSITION_Z_INDEX] = r.getInhomZ();

            result[StateIndices.QUATERNION_A_INDEX] = q.getA();
            result[StateIndices.QUATERNION_B_INDEX] = q.getB();
            result[StateIndices.QUATERNION_C_INDEX] = q.getC();
            result[StateIndices.QUATERNION_D_INDEX] = q.getD();

            System.arraycopy(v, 0, result, VELOCITY_INDEX, VECTOR_COMPONENTS);
            if (accelerated) {
                System.arraycopy(a, 0, result, ACCELERATION_INDEX, VECTOR_COMPONENTS);
            }
            System.arraycopy(w, 0, result, accelerated
                    ? ANGULAR_SPEED_INDEX_WITH_ACCELERATION : ANGULAR_SPEED_INDEX_WITHOUT_ACCELERATION,
                    VECTOR_COMPONENTS);

            // jacobians
            if (jacobianX != null) {
                // [Rr   0   Rv  Ra  0  ]
                // [0    Qq  0   0   Qw ]
                // [0    0   Vv  Va  0  ]
                // [0    0   0   eye 0  ]
                // [0    0   0   0   eye]
                // (without the Ra, Vv and Va blocks and the acceleration
                // columns for the constant velocity model)
                jacobianX.initialize(0.0);
                jacobianX.setSubmatrix(StateIndices.POSITION_X_INDEX, StateIndices.POSITION_X_INDEX,
                        StateIndices.POSITION_Z_INDEX, StateIndices.POSITION_Z_INDEX, rr);

                jacobianX.setSubmatrix(StateIndices.QUATERNION_A_INDEX, StateIndices.QUATERNION_A_INDEX,
                        StateIndices.QUATERNION_D_INDEX, StateIndices.QUATERNION_D_INDEX, qq);

                jacobianX.setSubmatrix(StateIndices.POSITION_X_INDEX, StateIndices.VELOCITY_X_INDEX,
                        StateIndices.POSITION_Z_INDEX, StateIndices.VELOCITY_Z_INDEX, rv);

                if (accelerated) {
                    jacobianX.setSubmatrix(StateIndices.VELOCITY_X_INDEX, StateIndices.VELOCITY_X_INDEX,
                            StateIndices.VELOCITY_Z_INDEX, StateIndices.VELOCITY_Z_INDEX, vv);

                    jacobianX.setSubmatrix(StateIndices.POSITION_X_INDEX,
                            ConstantAccelerationStateIndices.ACCELERATION_X_INDEX, StateIndices.POSITION_Z_INDEX,
                            ConstantAccelerationStateIndices.ACCELERATION_Z_INDEX, ra);

                    jacobianX.setSubmatrix(StateIndices.VELOCITY_X_INDEX,
                            ConstantAccelerationStateIndices.ACCELERATION_X_INDEX, StateIndices.VELOCITY_Z_INDEX,
                            ConstantAccelerationStateIndices.ACCELERATION_Z_INDEX, va);

                    jacobianX.setSubmatrix(StateIndices.QUATERNION_A_INDEX,
                            ConstantAccelerationStateIndices.ANGULAR_SPEED_X_INDEX, StateIndices.QUATERNION_D_INDEX,
                            ConstantAccelerationStateIndices.ANGULAR_SPEED_Z_INDEX, qw);

                    for (var i = ACCELERATION_INDEX; i < stateComponents; i++) {
                        jacobianX.setElementAt(i, i, 1.0);
                    }
                } else {
                    for (var i = VELOCITY_INDEX; i < stateComponents; i++) {
                        jacobianX.setElementAt(i, i, 1.0);
                    }

                    jacobianX.setSubmatrix(StateIndices.QUATERNION_A_INDEX,
                            ConstantVelocityStateIndices.ANGULAR_SPEED_X_INDEX, StateIndices.QUATERNION_D_INDEX,
                            ConstantVelocityStateIndices.ANGULAR_SPEED_Z_INDEX, qw);
                }
            }

            if (jacobianU != null) {
                buildJacobianU(model, jacobianU, qdq, stateComponents);
            }
        } catch (final WrongSizeException ignored) {
            // never thrown
        }
    }

    /**
     * Updates position.
     *
     * @param model kind of prediction to be made.
     * @param r     position to be updated.
     * @param dr    position change (only when position is adjusted).
     * @param v     linear velocity.
     * @param a     linear acceleration (zero for constant velocity model).
     * @param dt    time interval expressed in seconds.
     * @param jac   jacobians of position (their matrices might be null).
     * @throws WrongSizeException never thrown.
     */
    private static void predictPosition(
            final Model model, final InhomogeneousPoint3D r, final double[] dr, final double[] v, final double[] a,
            final double dt, final PositionJacobians jac) throws WrongSizeException {
        final var rr = jac.rr();
        final var rv = jac.rv();
        final var ra = jac.ra();
        if (model.accelerated()) {
            if (model.positionAdjustment()) {
                PositionPredictor.predictWithPositionAdjustment(r, dr[0], dr[1], dr[2], v[0], v[1], v[2], a[0], a[1],
                        a[2], dt, r, rr, null, rv, ra);
            } else {
                PositionPredictor.predict(r, v[0], v[1], v[2], a[0], a[1], a[2], dt, r, rr, rv, ra);
            }
        } else if (model.positionAdjustment()) {
            PositionPredictor.predictWithPositionAdjustment(r, dr[0], dr[1], dr[2], v[0], v[1], v[2], 0.0, 0.0, 0.0,
                    dt, r, rr, null, rv, null);
        } else {
            PositionPredictor.predict(r, v[0], v[1], v[2], dt, r, rr, rv, null);
        }
    }

    /**
     * Builds the jacobian wrt control signals.
     *
     * @param model           kind of prediction to be made.
     * @param jacobianU       jacobian to be built.
     * @param qdq             jacobian of orientation wrt rotation change (only
     *                        when rotation is adjusted).
     * @param stateComponents number of components of the state.
     * @throws WrongSizeException never thrown.
     */
    private static void buildJacobianU(
            final Model model, final Matrix jacobianU, final Matrix qdq, final int stateComponents)
            throws WrongSizeException {
        jacobianU.initialize(0.0);

        var column = 0;
        if (model.positionAdjustment()) {
            // variation of position
            for (var i = 0; i < POSITION_COMPONENTS; i++) {
                jacobianU.setElementAt(i, i, 1.0);
            }
            column += POSITION_COMPONENTS;
        }
        if (model.rotationAdjustment()) {
            // variation of rotation
            jacobianU.setSubmatrix(StateIndices.QUATERNION_A_INDEX, column, StateIndices.QUATERNION_D_INDEX,
                    column + Quaternion.N_PARAMS - 1, qdq);
            column += Quaternion.N_PARAMS;
        }

        // variation of linear speed, acceleration (if any) and angular speed
        for (int i = VELOCITY_INDEX; i < stateComponents; i++, column++) {
            jacobianU.setElementAt(i, column, 1.0);
        }
    }

    /**
     * Expected sizes and messages of the exceptions thrown when sizes are not
     * valid, which are {@code null} when no message is provided.
     *
     * @param stateComponents expected length of state and result.
     * @param controlLength   expected length of control signals.
     * @param x         message when state has a wrong length.
     * @param u         message when control has a wrong length.
     * @param result    message when result has a wrong length.
     * @param jacobianX message when jacobian wrt state has a wrong size.
     * @param jacobianU message when jacobian wrt control has a wrong size.
     */
    record SizeSpec(
            int stateComponents, int controlLength, String x, String u, String result, String jacobianX,
            String jacobianU) {
    }

    /**
     * Kind of prediction to be made.
     *
     * @param accelerated        true for the constant acceleration model, false
     *                           for the constant velocity model.
     * @param positionAdjustment true if control signals contain a position
     *                           change.
     * @param rotationAdjustment true if control signals contain a rotation
     *                           change.
     */
    record Model(boolean accelerated, boolean positionAdjustment, boolean rotationAdjustment) {
    }

    /**
     * Jacobians of position.
     *
     * @param rr jacobian of position wrt position (might be null).
     * @param rv jacobian of position wrt velocity (might be null).
     * @param ra jacobian of position wrt acceleration (might be null).
     */
    record PositionJacobians(Matrix rr, Matrix rv, Matrix ra) {
    }

    /**
     * Helper to copy triplets of an array.
     */
    private static final class Arrays3 {

        /**
         * Constructor.
         */
        private Arrays3() {
        }

        /**
         * Copies three consecutive values of an array.
         *
         * @param array source array.
         * @param start position of the first value to be copied.
         * @return a new array containing the copied values.
         */
        static double[] copy(final double[] array, final int start) {
            return new double[]{array[start], array[start + 1], array[start + 2]};
        }
    }
}
