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

import com.irurueta.algebra.Matrix;
import com.irurueta.ar.calibration.ImageOfAbsoluteConic;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.Arrays;
import java.util.List;

/**
 * This class defines the interface for an estimator of the Image of Absolute
 * Conic (IAC). The IAC is directly related to pinhole camera intrinsic
 * parameters, implementations of this estimator can be used for camera
 * calibration purposes.
 * Depending on the constraints imposed on the intrinsic parameters of the
 * camera, some parameters of the IAC will be known in advance and fewer
 * equations will be needed.
 * If no constraints are imposed, then at least 5 equations will be needed to
 * estimate the DIAC, and hence 3 homographies will be required (2 equations can
 * be obtained for each homography). 2*n &lt;= 5 ==&lt; n &lt;= 5/2 ==&lt; n &lt;= 2.5 ==&lt;
 * n &lt;= 3
 * If skewness is assumed to be known and zero, then one less homography is
 * required, hence only 2 homographies will be needed.
 * 2*n + 1 &lt;= 5 ==&lt; n &lt;= 4 / 2 ==&lt; n &lt;= 2
 * If also principal point is assumed to be known and located at image center
 * (origin of coordinates), then 2 fewer equations are needed, and hence only
 * 1 homography is needed:
 * 2n + 1 + 2 &lt;= 5 ==&lt; n &lt;= 2 / 2 ==&lt; n &lt;= 1
 * By enabling constraints, results are guaranteed to be more stable (estimation
 * fails fewer times with an exception) and more accurate, so whenever possible
 * constraints should be enabled. The principal point at origin introduces more
 * stability and accuracy than the skewness constraint, but if possible both
 * should be enabled. By default, both constraints are enable.
 */
public abstract class ImageOfAbsoluteConicEstimator extends IntrinsicConstraintsSettings {

    /**
     * Default estimator type.
     */
    public static final ImageOfAbsoluteConicEstimatorType DEFAULT_ESTIMATOR_TYPE =
            ImageOfAbsoluteConicEstimatorType.LMSE_IAC_ESTIMATOR;

    /**
     * Minimum number of required equations to solve the IAC linear system of
     * equations.
     */
    protected static final int MIN_REQUIRED_EQUATIONS = 5;

    /**
     * Number of rows and columns of the covariance of the elements of a homography.
     */
    private static final int HOMOGRAPHY_COVARIANCE_SIZE = 9;

    /**
     * Listener to be notified of events such as when estimation starts, ends or
     * estimation progress changes.
     */
    protected ImageOfAbsoluteConicEstimatorListener listener;

    /**
     * List of homographies (2D transformations) used to estimate the image
     * of absolute conic (IAC), which can be used to obtain pinhole camera
     * intrinsic parameters.
     */
    protected List<Transformation2D> homographies;

    /**
     * Covariances of the elements of the homographies.
     */
    private List<Matrix> covariances;

    /**
     * Covariance of the intrinsic parameters of the last estimation, or null if it could not be computed.
     */
    private Matrix intrinsicParametersCovariance;

    /**
     * Constructor.
     */
    protected ImageOfAbsoluteConicEstimator() {

        listener = null;
        homographies = null;
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    protected ImageOfAbsoluteConicEstimator(final ImageOfAbsoluteConicEstimatorListener listener) {
        this();
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default settings. Hence, at least 1 homography must be provided.
     */
    protected ImageOfAbsoluteConicEstimator(final List<Transformation2D> homographies) {
        this();
        internalSetHomographies(homographies);
    }

    /**
     * Constructor.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default settings. Hence, at least 1 homography must be provided.
     */
    protected ImageOfAbsoluteConicEstimator(
            final List<Transformation2D> homographies, final ImageOfAbsoluteConicEstimatorListener listener) {
        this(listener);
        internalSetHomographies(homographies);
    }

    /**
     * Returns listener to be notified of events such as when estimation starts,
     * ends or estimation progress changes.
     *
     * @return listener to be notified of events.
     */
    public ImageOfAbsoluteConicEstimatorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or estimation progress changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if estimator is locked.
     */
    public void setListener(final ImageOfAbsoluteConicEstimatorListener listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Gets list of homographies to estimate IAC.
     *
     * @return list of homographies to estimate IAC.
     */
    public List<Transformation2D> getHomographies() {
        return homographies;
    }

    /**
     * Sets list of homographies to estimate IAC.
     *
     * @param homographies list of homographies to estimate IAC.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if provided list of homographies does not
     *                                  contain enough elements to estimate the IAC using current settings.
     */
    public void setHomographies(final List<Transformation2D> homographies) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetHomographies(homographies);
    }

    /**
     * Gets the covariances of the elements of the homographies.
     *
     * @return covariances of the homographies, or null if not provided.
     */
    public List<Matrix> getCovariances() {
        return covariances;
    }

    /**
     * Sets the covariances of the elements of the homographies, which are used to compute the covariance of the
     * estimated intrinsic parameters.
     * <p>
     * The list is parallel to the list of homographies. Each covariance is a 9 x 9 matrix referred to the elements
     * of the 3 x 3 matrix of its homography, and the rows and columns of the covariance follow the row order of that
     * matrix (m11, m12, m13, m21, ...). Elements are taken as they are when the estimation starts (hence, in the
     * same scale). The homographies are considered to be independent from each other.
     * <p>
     * If the list is null, has a length different to the one of the homographies or contains null elements, no
     * covariance of the intrinsic parameters is computed. The estimated IAC does not depend on the covariances.
     *
     * @param covariances covariances of the homographies, or null.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if a non-null covariance is not 9 x 9.
     */
    public void setCovariances(final List<Matrix> covariances) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        IntrinsicCovariancePropagation.checkCovariances(covariances, HOMOGRAPHY_COVARIANCE_SIZE);
        this.covariances = covariances;
    }

    /**
     * Gets the covariance of the intrinsic parameters obtained from the IAC of the last estimation, propagated to
     * first order from the covariances of the homographies.
     * <p>
     * It is a 5 x 5 matrix referred to the horizontal focal length, the vertical focal length, the horizontal
     * principal point, the vertical principal point and the skewness, in that order. Parameters fixed by the
     * constraints have zero covariance and, when the aspect ratio is known (and skewness is zero), the vertical focal
     * length varies as the aspect ratio times the horizontal one.
     *
     * @return covariance of the intrinsic parameters, or null if no estimation has been made, the covariances of the
     * homographies are not enough or it could not be computed.
     */
    public Matrix getIntrinsicParametersCovariance() {
        return intrinsicParametersCovariance;
    }

    /**
     * Returns minimum number of required homographies needed to estimate the
     * Image of Absolute Conic (IAC).
     * If no constraints are imposed, then at least 3 homographies are required.
     * For each constraint imposed, one less equation will be required,  hence
     * if skewness is assumed to be known (by using its typical value of zero),
     * then only 4 equations will be needed (2 homographies).
     * If also the horizontal and vertical coordinates of the principal point
     * are assumed to be known (by being placed at the 2D origin of coordinates,
     * which is a typical value), then only 2 equations will be needed
     * (1 homography).
     *
     * @return minimum number of required homographies required to estimate the
     * IAC
     */
    public int getMinNumberOfRequiredHomographies() {
        var numEquations = MIN_REQUIRED_EQUATIONS;
        if (zeroSkewness) {
            if (focalDistanceAspectRatioKnown) {
                numEquations--;
            }
            numEquations--;
        }
        if (principalPointAtOrigin) {
            numEquations -= 2;
        }

        return (numEquations / 2) + (numEquations % 2);
    }

    /**
     * Returns value indicating whether required data has been provided so that
     * IAC estimation can start.
     * If true, estimator is ready to compute the IAC, otherwise more data needs
     * to be provided.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public boolean isReady() {
        return homographies != null && homographies.size() >= getMinNumberOfRequiredHomographies();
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
    public abstract ImageOfAbsoluteConic estimate() throws LockedException, NotReadyException,
            ImageOfAbsoluteConicEstimatorException;

    /**
     * Returns type of IAC estimator.
     *
     * @return type of IAC estimator.
     */
    public abstract ImageOfAbsoluteConicEstimatorType getType();

    /**
     * Creates an instance of an IAC estimator using provided default type.
     *
     * @return an instance of an IAC estimator.
     */
    public static ImageOfAbsoluteConicEstimator create() {
        return create(DEFAULT_ESTIMATOR_TYPE);
    }

    /**
     * Creates an instance of an IAC estimator using provided listener and
     * default type.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     * @return an instance of an IAC estimator.
     */
    public static ImageOfAbsoluteConicEstimator create(final ImageOfAbsoluteConicEstimatorListener listener) {
        return create(listener, DEFAULT_ESTIMATOR_TYPE);
    }

    /**
     * Creates an instance of an IAC estimator using provided homographies.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @return an instance of an IAC estimator.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default IAC estimation constraints.
     */
    public static ImageOfAbsoluteConicEstimator create(final List<Transformation2D> homographies) {
        return create(homographies, DEFAULT_ESTIMATOR_TYPE);
    }

    /**
     * Creates an instance of an IAC estimator using provided homographies and
     * listener.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or estimation progress changes.
     * @return an instance of an IAC estimator.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default IAC estimation constraints.
     */
    public static ImageOfAbsoluteConicEstimator create(
            final List<Transformation2D> homographies, final ImageOfAbsoluteConicEstimatorListener listener) {
        return create(homographies, listener, DEFAULT_ESTIMATOR_TYPE);
    }


    /**
     * Creates an instance of an IAC estimator using provided type.
     *
     * @param type type of IAC estimator to create.
     * @return an instance of an IAC estimator.
     */
    public static ImageOfAbsoluteConicEstimator create(final ImageOfAbsoluteConicEstimatorType type) {
        return type == ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR
                ? new WeightedImageOfAbsoluteConicEstimator() : new LMSEImageOfAbsoluteConicEstimator();
    }

    /**
     * Creates an instance of an IAC estimator using provided listener and
     * type.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     * @param type     type of IAC estimator to create.
     * @return an instance of an IAC estimator.
     */
    public static ImageOfAbsoluteConicEstimator create(
            final ImageOfAbsoluteConicEstimatorListener listener, final ImageOfAbsoluteConicEstimatorType type) {
        return type == ImageOfAbsoluteConicEstimatorType.WEIGHTED_IAC_ESTIMATOR
                ? new WeightedImageOfAbsoluteConicEstimator(listener)
                : new LMSEImageOfAbsoluteConicEstimator(listener);
    }

    /**
     * Creates an instance of an IAC estimator using provided homographies
     * and type.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @param type         type of IAC estimator to create.
     * @return an instance of an IAC estimator.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default IAC estimation constraints.
     */
    public static ImageOfAbsoluteConicEstimator create(
            final List<Transformation2D> homographies, final ImageOfAbsoluteConicEstimatorType type) {
        return switch (type) {
            case WEIGHTED_IAC_ESTIMATOR -> {
                final var weights = new double[homographies.size()];
                Arrays.fill(weights, 1.0);
                yield new WeightedImageOfAbsoluteConicEstimator(homographies, weights);
            }
            default -> new LMSEImageOfAbsoluteConicEstimator(homographies);
        };
    }

    /**
     * Creates an instance of an IAC estimator using provided homographies,
     * listener and type.
     *
     * @param homographies list of homographies (2D transformations) used to
     *                     estimate the image of absolute conic (IAC), which can be used to obtain
     *                     pinhole camera intrinsic parameters.
     * @param listener     listener to be notified of events such as when estimation
     *                     starts, ends or estimation progress changes.
     * @param type         type of IAC estimator to create.
     * @return an instance of an IAC estimator.
     * @throws IllegalArgumentException if not enough homographies are provided
     *                                  for default IAC estimation constraints.
     */
    public static ImageOfAbsoluteConicEstimator create(
            final List<Transformation2D> homographies, final ImageOfAbsoluteConicEstimatorListener listener,
            final ImageOfAbsoluteConicEstimatorType type) {
        return switch (type) {
            case WEIGHTED_IAC_ESTIMATOR -> {
                final var weights = new double[homographies.size()];
                Arrays.fill(weights, 1.0);
                yield new WeightedImageOfAbsoluteConicEstimator(homographies, weights, listener);
            }
            default -> new LMSEImageOfAbsoluteConicEstimator(homographies, listener);
        };
    }

    /**
     * Sets list of newHomographies to estimate IAC.
     * This method does not check whether estimator is locked.
     *
     * @param newHomographies list of newHomographies to estimate IAC.
     * @throws IllegalArgumentException if provided list of newHomographies does not
     *                                  contain enough elements to estimate the DIAC using current settings.
     */
    protected final void internalSetHomographies(final List<Transformation2D> newHomographies) {
        if (newHomographies == null || newHomographies.size() < getMinNumberOfRequiredHomographies()) {
            throw new IllegalArgumentException();
        }
        this.homographies = newHomographies;
    }

    /**
     * Sets the covariance of the intrinsic parameters of the current estimation.
     *
     * @param covariance covariance of the intrinsic parameters, or null.
     */
    final void setIntrinsicParametersCovariance(final Matrix covariance) {
        intrinsicParametersCovariance = covariance;
    }
}
