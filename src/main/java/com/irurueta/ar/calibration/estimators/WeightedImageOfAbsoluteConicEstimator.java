/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.ar.calibration.ImageOfAbsoluteConic;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.WeightSelection;
import com.irurueta.sorting.SortingException;

import java.util.List;

/**
 * This class implements an Image of Absolute Conic (IAC) estimator using a
 * weighted algorithm and correspondences.
 * Weights can be used so that homographies assumed to have a better quality
 * (i.e. more precisely estimated) are considered to be more relevant.
 * Aside from enabling constraints whenever possible to obtain more stable and
 * accurate results, its is discouraged to use a large number of homographies,
 * even if they are correctly weighted, since as the number of homographies
 * increase so do the rounding errors.
 */
@SuppressWarnings("DuplicatedCode")
public class WeightedImageOfAbsoluteConicEstimator extends ImageOfAbsoluteConicEstimator {

    /**
     * Default number of homographies to be weighted and taken into account.
     */
    public static final int DEFAULT_MAX_HOMOGRAPHIES = 50;

    /**
     * Indicates if weights are sorted by default so that largest weighted
     * correspondences are used first.
     */
    public static final boolean DEFAULT_SORT_WEIGHTS = true;

    /**
     * Maximum number of homographies (i.e. correspondences) to be weighted and
     * taken into account.
     */
    private int maxHomographies;

    /**
     * Indicates if weights are sorted by default so that largest weighted
     * correspondences are used first.
     */
    private boolean sortWeights;

    /**
     * Array containing weights for all homographies.
     */
    private double[] weights;

    /**
     * Constructor.
     */
    public WeightedImageOfAbsoluteConicEstimator() {
        super();
        maxHomographies = DEFAULT_MAX_HOMOGRAPHIES;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    public WeightedImageOfAbsoluteConicEstimator(final ImageOfAbsoluteConicEstimatorListener listener) {
        super(listener);
        maxHomographies = DEFAULT_MAX_HOMOGRAPHIES;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }

    /**
     * Constructor.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @param weights      array containing a weight amount for each homography.
     *                     The larger the value of a weight, the most significant the correspondence
     *                     will be.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default constraints during IAC estimation.
     */
    public WeightedImageOfAbsoluteConicEstimator(final List<Transformation2D> homographies, final double[] weights) {
        super();
        internalSetHomographiesAndWeights(homographies, weights);
        maxHomographies = DEFAULT_MAX_HOMOGRAPHIES;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }

    /**
     * Constructor.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @param weights      array containing a weight amount for each homography.
     *                     The larger the value of a weight, the most significant the correspondence
     *                     will be.
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default constraints during IAC estimation.
     */
    public WeightedImageOfAbsoluteConicEstimator(final List<Transformation2D> homographies, final double[] weights,
                                                 final ImageOfAbsoluteConicEstimatorListener listener) {
        super(listener);
        internalSetHomographiesAndWeights(homographies, weights);
        maxHomographies = DEFAULT_MAX_HOMOGRAPHIES;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }

    /**
     * Sets list of homographies to estimate IAC.
     * This method override always throws an IllegalArgumentException because
     * it is expected to provide both homographies and their weights.
     *
     * @param homographies list of homographies to estimate IAC.
     * @throws IllegalArgumentException always thrown in this implementation.
     */
    @Override
    public void setHomographies(final List<Transformation2D> homographies) {
        throw new IllegalArgumentException();
    }

    /**
     * Sets list of homographies to estimate IAC along with their corresponding
     * newWeights.
     *
     * @param homographies list of homographies to estimate IAC.
     * @param newWeights      array containing a weight amount for each homography.
     *                     The larger the value of a weight, the most significant the correspondence
     *                     will be.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default constraints during IAC estimation.
     */
    public void setHomographiesAndWeights(
            final List<Transformation2D> homographies, final double[] newWeights) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetHomographiesAndWeights(homographies, newWeights);
    }

    /**
     * Returns array containing a weight amount for each homography.
     * The larger the value of a weight, the most significant the correspondence
     * will be.
     *
     * @return array containing weights for each correspondence.
     */
    public double[] getWeights() {
        return weights;
    }

    /**
     * Returns boolean indicating whether weights have been provided and are
     * available for retrieval.
     *
     * @return true if weights are available, false otherwise.
     */
    public boolean areWeightsAvailable() {
        return weights != null;
    }

    /**
     * Returns maximum number of homographies to be weighted and taken into
     * account.
     *
     * @return maximum number of homographies to be weighted.
     */
    public int getMaxHomographies() {
        return maxHomographies;
    }

    /**
     * Sets maximum number of homographies to be weighted and taken into
     * account.
     * This method must be called after enforcing constraints, because the
     * minimum number of required homographies will be checked based on current
     * settings.
     *
     * @param maxHomographies maximum number of homographies to be weighted.
     * @throws IllegalArgumentException if provided value is less than the
     *                                  minimum allowed number of homographies.
     * @throws LockedException          if this instance is locked.
     */
    public void setMaxHomographies(final int maxHomographies) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxHomographies < getMinNumberOfRequiredHomographies()) {
            throw new IllegalArgumentException();
        }

        this.maxHomographies = maxHomographies;
    }

    /**
     * Indicates if weights are sorted by so that largest weighted homographies
     * are used first.
     *
     * @return true if weights are sorted, false otherwise.
     */
    public boolean isSortWeightsEnabled() {
        return sortWeights;
    }

    /**
     * Specifies whether weights are sorted by so that largest weighted
     * homographies are used first.
     *
     * @param newSortWeights true if weights are sorted, false otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setSortWeightsEnabled(final boolean newSortWeights) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.sortWeights = newSortWeights;
    }

    /**
     * Indicates if this estimator is ready to start the estimation.
     * Estimator will be ready once both list of homographies and weights are
     * available and enough homobraphies have been provided
     *
     * @return true if estimator is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return super.isReady() && areWeightsAvailable() && homographies.size() == weights.length;
    }

    /**
     * Estimates Image of Absolute Conic (IAC).
     *
     * @return estimated IAC.
     * @throws LockedException                        if estimator is locked.
     * @throws NotReadyException                      if input has not yet been provided.
     * @throws ImageOfAbsoluteConicEstimatorException if an error occurs during
     *                                                estimation, usually because repeated homographies are
     *                                                provided, or homographies corresponding to degenerate
     *                                                camera movements such as pure parallel translations
     *                                                where no additional data is really provided. Indeed,
     *                                                if provided homographies belong to the group of affine
     *                                                transformations (or other groups contained within such
     *                                                as metric or Euclidean ones), this exception will
     *                                                raise because camera movements will be degenerate. To
     *                                                avoid this exception, homographies must be purely
     *                                                projective.
     */
    @Override
    public ImageOfAbsoluteConic estimate() throws LockedException, NotReadyException,
            ImageOfAbsoluteConicEstimatorException {
        return ImageOfAbsoluteConicSolver.estimate(this, constraints -> {
            try {
                final var selection = WeightSelection.selectWeights(weights, sortWeights, maxHomographies);
                return new ImageOfAbsoluteConicSolver(homographies, selection.getSelected(), weights, true,
                        focalDistanceAspectRatio, selection.getNumSelected()).solve(constraints);
            } catch (final SortingException e) {
                throw new ImageOfAbsoluteConicEstimatorException(e);
            }
        });
    }

    /**
     * Returns type of IAC estimator.
     *
     * @return type of IAC estimator.
     */
    @Override
    public ImageOfAbsoluteConicEstimatorType getType() {
        return ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR;
    }

    /**
     * Sets list of homographies to estimate IAC.
     * This method does not check whether estimator is locked.
     *
     * @param homographies list of homographies to estimate IAC.
     * @param newWeights      array containing a weight amount for each homography.
     *                     The larger the value of a weight, the more significant the correspondence
     *                     will be.
     * @throws IllegalArgumentException if provided list of homographies does not
     *                                  contain enough elements to estimate the IAC using current settings.
     */
    private void internalSetHomographiesAndWeights(final List<Transformation2D> homographies,
            final double[] newWeights) {
        if (newWeights == null || homographies == null || newWeights.length != homographies.size()) {
            throw new IllegalArgumentException();
        }
        internalSetHomographies(homographies);
        this.weights = newWeights;
    }

}
