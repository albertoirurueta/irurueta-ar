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

package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.geometry.BaseQuadric;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.robust.WeightSelection;
import com.irurueta.sorting.SortingException;

import java.util.List;

/**
 * Implementation of a Dual Absolute Quadric estimator using a weighted solution
 * for provided pinhole cameras.
 * This implementation assumes that:
 * - cameras are arbitrary (usually the initial camera is the identity and must
 * be discarded) as it creates a numerical degeneracy.
 * - all provided cameras have the same intrinsic parameters
 * - it is assumed that skewness is zero, the principal point is at the center
 * of the image plane (zero), and both horizontal and vertical focal planes are
 * equal.
 */
@SuppressWarnings("DuplicatedCode")
public class WeightedDualAbsoluteQuadricEstimator extends DualAbsoluteQuadricEstimator {

    /**
     * Default number of cameras (i.e. correspondences) to be weighted and taken
     * into account.
     */
    public static final int DEFAULT_MAX_CAMERAS = 50;

    /**
     * Indicates if weights are sorted by default so that largest weighted
     * cameras are used first.
     */
    public static final boolean DEFAULT_SORT_WEIGHTS = true;

    /**
     * Maximum number of cameras (i.e. correspondences) to be weighted and taken
     * into account.
     */
    private int maxCameras;

    /**
     * Indicates if weights are sorted by default so that largest weighted
     * cameras are used first.
     */
    private boolean sortWeights;

    /**
     * Array containing weights for all cameras.
     */
    private double[] weights;

    /**
     * Constructor.
     */
    public WeightedDualAbsoluteQuadricEstimator() {
        super();
        maxCameras = DEFAULT_MAX_CAMERAS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
        weights = null;
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    public WeightedDualAbsoluteQuadricEstimator(final DualAbsoluteQuadricEstimatorListener listener) {
        super(listener);
        maxCameras = DEFAULT_MAX_CAMERAS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
        weights = null;
    }

    /**
     * Constructor.
     *
     * @param cameras list of cameras used to estimate the Dual Absolute Quadric
     *                (DAQ).
     * @throws IllegalArgumentException if list of cameras is null.
     */
    public WeightedDualAbsoluteQuadricEstimator(final List<PinholeCamera> cameras) {
        super(cameras);
        maxCameras = DEFAULT_MAX_CAMERAS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
        weights = null;
    }

    /**
     * Constructor.
     *
     * @param cameras  list of cameras used to estimate the Dual Absolute Quadric
     *                 (DAQ).
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if list of cameras is null.
     */
    public WeightedDualAbsoluteQuadricEstimator(
            final List<PinholeCamera> cameras, final DualAbsoluteQuadricEstimatorListener listener) {
        super(cameras, listener);
        maxCameras = DEFAULT_MAX_CAMERAS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
        weights = null;
    }

    /**
     * Constructor.
     *
     * @param cameras list of cameras used to estimate the Dual Absolute Quadric
     *                (DAQ).
     * @param weights array containing a weight amount for each corresponding
     *                camera. The larger the value of a weight, the most significant the
     *                corresponding camera data will be.
     * @throws IllegalArgumentException if provided lists of cameras and weights
     *                                  don't have the same size or enough cameras.
     */
    public WeightedDualAbsoluteQuadricEstimator(
            final List<PinholeCamera> cameras, final double[] weights) {
        super(cameras);
        maxCameras = DEFAULT_MAX_CAMERAS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
        try {
            setWeights(weights);
        } catch (final LockedException ignored) {
            // never thrown
        }
    }

    /**
     * Constructor.
     *
     * @param cameras  list of cameras used to estimate the Dual Absolute Quadric
     *                 (DAQ).
     * @param weights  array containing a weight amount for each corresponding
     *                 camera. The largest the value of a weight, the most significant the
     *                 corresponding camera data will be.
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if provided lists of cameras and weights
     *                                  don't have the same size or enough cameras.
     */
    public WeightedDualAbsoluteQuadricEstimator(
            final List<PinholeCamera> cameras, final double[] weights,
            final DualAbsoluteQuadricEstimatorListener listener) {
        super(cameras, listener);
        maxCameras = DEFAULT_MAX_CAMERAS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
        try {
            setWeights(weights);
        } catch (final LockedException ignored) {
            // never thrown
        }
    }

    /**
     * Indicates whether provided cameras and weights are valid or not.
     * Cameras and weights must have the same length to be valid and their
     * length must be greater than 1.
     *
     * @param cameras list of cameras to check.
     * @param weights array of weights to check.
     * @return true if cameras and weights are valid, false otherwise.
     */
    public static boolean areValidCamerasAndWeights(final List<PinholeCamera> cameras, final double[] weights) {
        return cameras != null && weights != null && cameras.size() == weights.length;
    }

    /**
     * Returns array containing a weight amount for each corresponding camera.
     * The largest the value of a weight, the more significant the corresponding
     * camera data will be.
     *
     * @return weights for each corresponding camera.
     */
    public double[] getWeights() {
        return weights;
    }

    /**
     * Sets array of camera weight for each corresponding camera.
     * The largest the value of a weight, the more significant the corresponding
     * camera data will be.
     *
     * @param weights weights for each corresponding camera.
     * @throws IllegalArgumentException if provided lists of cameras and weights
     *                                  don't have the same size or enough cameras.
     * @throws LockedException          if estimator is locked.
     */
    public final void setWeights(final double[] weights) throws LockedException {
        if (!areValidCamerasAndWeights(cameras, weights)) {
            throw new IllegalArgumentException("cameras and weights must have the same length");
        }
        if (isLocked()) {
            throw new LockedException();
        }

        this.weights = weights;
    }

    /**
     * Sets list of cameras and corresponding newWeights.
     *
     * @param cameras list of cameras used to estimate the Dual Absolute Quadric
     *                (DAQ).
     * @param newWeights array containing a weight amount for each corresponding
     *                camera. The largest the value of a weight, the most significant the
     *                corresponding camera data will be.
     * @throws IllegalArgumentException if provided lists of cameras and newWeights
     *                                  don't have the same size or enough cameras.
     * @throws LockedException          if estimator is locked.
     */
    public void setCamerasAndWeights(final List<PinholeCamera> cameras, final double[] newWeights)
            throws LockedException {
        if (!areValidCamerasAndWeights(cameras, newWeights)) {
            throw new IllegalArgumentException("cameras and newWeights must have the same length");
        }
        if (isLocked()) {
            throw new LockedException();
        }

        this.cameras = cameras;
        this.weights = newWeights;
    }

    /**
     * Indicates whether weights have already been provided or not.
     *
     * @return true if weights have been provided, false otherwise.
     */
    public boolean areWeightsAvailable() {
        return weights != null;
    }

    /**
     * Gets the maximum number of cameras (i.e. correspondences) to be weighted
     * and taken into account.
     *
     * @return maximum number of cameras.
     */
    public int getMaxCameras() {
        return maxCameras;
    }

    /**
     * Sets the maximum number of cameras (i.e. correspondences) to be weighted
     * and taken into account.
     *
     * @param maxCameras maximum number of cameras.
     * @throws IllegalArgumentException if provided value is less than 2.
     * @throws LockedException          if estimator is locked.
     */
    public void setMaxCameras(final int maxCameras) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.maxCameras = maxCameras;
    }

    /**
     * Indicates if weights are sorted by default so that largest weighted
     * cameras are used first.
     *
     * @return true if weights are sorted by default, false otherwise.
     */
    public boolean isSortWeightsEnabled() {
        return sortWeights;
    }

    /**
     * Specifies whether weights are sorted by default so that largest weighted
     * cameras are used first.
     *
     * @param newSortWeights true if weights are sorted by default, false
     *                    otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setSortWeightsEnabled(final boolean newSortWeights) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.sortWeights = newSortWeights;
    }

    /**
     * Indicates if this estimator is ready to start the estimation.
     *
     * @return true if estimator is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && areWeightsAvailable() && maxCameras >= getMinNumberOfRequiredCameras();
    }

    /**
     * Estimates the Dual Absolute Quadric using provided cameras.
     *
     * @param result instance where estimated Dual Absolute Quadric (DAQ) will
     *               be stored.
     * @throws LockedException                       if estimator is locked.
     * @throws NotReadyException                     if no valid input data has already been
     *                                               provided.
     * @throws DualAbsoluteQuadricEstimatorException if an error occurs during
     *                                               estimation, usually because input data is not valid or
     *                                               numerically unstable.
     */
    @Override
    public void estimate(final DualAbsoluteQuadric result) throws LockedException, NotReadyException,
            DualAbsoluteQuadricEstimatorException {
        DualAbsoluteQuadricEquations.estimate(this, result, this::estimateKind);
    }

    /**
     * Returns type of Dual Absolute Quadric estimator.
     *
     * @return type of DAQ estimator.
     */
    @Override
    public DualAbsoluteQuadricEstimatorType getType() {
        return DualAbsoluteQuadricEstimatorType.WEIGHTED_DUAL_ABSOLUTE_QUADRIC_ESTIMATOR;
    }

    /**
     * Indicates whether current constraints are enough to start the estimation.
     * In order to obtain a linear solution for the DAQ estimation, we need at
     * least the principal point at origin constraint.
     *
     * @return true if constraints are valid, false otherwise.
     */
    @Override
    public boolean areValidConstraints() {
        return super.areValidConstraints() && isZeroSkewness() && isFocalDistanceAspectRatioKnown();
    }

    /**
     * Estimates the Dual Absolute Quadric (DAQ) for a combination of constraints.
     *
     * @param views  cameras used in the estimation.
     * @param result instance where estimated DAQ will be stored.
     * @param kind   combination of constraints.
     * @throws DualAbsoluteQuadricEstimatorException if an error occurs during estimation.
     */
    private void estimateKind(final List<PinholeCamera> views, final DualAbsoluteQuadric result,
                              final DualAbsoluteQuadricEquations.Kind kind)
            throws DualAbsoluteQuadricEstimatorException {
        try {
            final var nCams = Math.min(views.size(), maxCameras);
            final var selection = WeightSelection.selectWeights(weights, sortWeights, nCams);
            final var selected = selection.getSelected();

            final var equationsPerCamera = kind.getEquationsPerCamera();
            final var a = new Matrix(BaseQuadric.N_PARAMS, BaseQuadric.N_PARAMS);
            final var row = new Matrix(equationsPerCamera, BaseQuadric.N_PARAMS);
            final var transRow = new Matrix(BaseQuadric.N_PARAMS, equationsPerCamera);
            final var tmp = new Matrix(BaseQuadric.N_PARAMS, BaseQuadric.N_PARAMS);

            // the equations are stored in row only when the aspect ratio of the focal distances is known, otherwise
            // they are stored in a (this behaviour is kept for backwards compatibility)
            final var target = kind == DualAbsoluteQuadricEquations.Kind
                    .ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO ? row : a;
            final var equations = new DualAbsoluteQuadricEquations(this, kind);

            var cameraCounter = 0;
            var previousNorm = 1.0;
            for (final var camera : views) {
                if (selected[cameraCounter]) {
                    equations.fill(camera, target, 0);

                    final var weight = weights[cameraCounter];
                    for (var i = 0; i < equationsPerCamera; i++) {
                        applyWeight(row, i, weight);
                    }

                    // transRow = row'
                    row.transpose(transRow);
                    transRow.multiply(row, tmp);
                    tmp.multiplyByScalar(1.0 / previousNorm);

                    // a += 1.0 / previousNorm * tmp
                    a.add(tmp);

                    // normalize
                    previousNorm = Utils.normF(a);
                    a.multiplyByScalar(1.0 / previousNorm);
                }

                cameraCounter++;
            }

            final var decomposer = new SingularValueDecomposer(a);
            enforceRank3IfNeeded(decomposer, result);

        } catch (final AlgebraException | SortingException | NumericalException e) {
            throw new DualAbsoluteQuadricEstimatorException(e);
        }
    }

    /**
     * Apply provided weight to matrix at provided row.
     *
     * @param a      matrix to apply weight to.
     * @param row    row within matrix to apply weight.
     * @param weight weight to be applied.
     */
    private void applyWeight(final Matrix a, final int row, final double weight) {
        final var cols = a.getColumns();
        for (var i = 0; i < cols; i++) {
            a.setElementAt(row, i, a.getElementAt(row, i) * weight);
        }
    }
}
