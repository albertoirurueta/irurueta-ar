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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;

/**
 * Base class holding the settings shared by the robust estimators of this package: listener, locking and the
 * parameters of the robust algorithms (progress delta, confidence, maximum number of iterations and seed).
 * This class is package-private and only exists to avoid duplicating code among the public robust estimators, whose
 * public and protected members are inherited from it.
 * Instances are not thread-safe: they are meant to be confined to a single thread, so the settings of this
 * class are not published to other threads and must not be changed while an estimation is running elsewhere.
 *
 * @param <L> type of listener notified of the events of the estimator.
 */
abstract class RobustEstimatorBase<L> {
    // CPD-OFF: this class is repeated in the packages of the other robust estimators (calibration.estimators,
    // epipolar.estimators and sfm), since a package-private base cannot be shared across packages and a shared base
    // would have to be public API

    /**
     * Default amount of progress variation before notifying a change in
     * estimation progress. By default, this is set to 5%.
     */
    public static final float DEFAULT_PROGRESS_DELTA = 0.05f;

    /**
     * Minimum allowed value for progress delta.
     */
    public static final float MIN_PROGRESS_DELTA = 0.0f;

    /**
     * Maximum allowed value for progress delta.
     */
    public static final float MAX_PROGRESS_DELTA = 1.0f;

    /**
     * Constant defining default confidence of the estimated result, which is
     * 99%. This means that with a probability of 99% estimation will be
     * accurate because chosen sub-samples will be inliers.
     */
    public static final double DEFAULT_CONFIDENCE = 0.99;

    /**
     * Default maximum allowed number of iterations.
     */
    public static final int DEFAULT_MAX_ITERATIONS = 5000;

    /**
     * Minimum allowed confidence value.
     */
    public static final double MIN_CONFIDENCE = 0.0;

    /**
     * Maximum allowed confidence value.
     */
    public static final double MAX_CONFIDENCE = 1.0;

    /**
     * Minimum allowed number of iterations.
     */
    public static final int MIN_ITERATIONS = 1;

    /**
     * Listener to be notified of events such as when estimation starts, ends or
     * its progress significantly changes.
     */
    protected L listener;

    /**
     * Indicates if this estimator is locked because an estimation is being
     * computed.
     */
    protected volatile boolean locked;

    /**
     * Amount of progress variation before notifying a progress change during
     * estimation.
     */
    protected float progressDelta;

    /**
     * Amount of confidence expressed as a value between 0.0 and 1.0 (which is
     * equivalent to 100%). The amount of confidence indicates the probability
     * that the estimated result is correct. Usually this value will be close
     * to 1.0, but not exactly 1.0.
     */
    protected double confidence;

    /**
     * Maximum allowed number of iterations. When the maximum number of
     * iterations is exceeded, result will not be available, however an
     * approximate result will be available for retrieval.
     */
    protected int maxIterations;

    /**
     * Seed of the random sampling of the robust algorithms, or null (default) for unseeded sampling.
     * A non-null seed is applied again at the start of every estimation, so the same seed and data always give
     * the same result.
     */
    protected Long seed;

    /**
     * Constructor.
     */
    protected RobustEstimatorBase() {
        progressDelta = DEFAULT_PROGRESS_DELTA;
        confidence = DEFAULT_CONFIDENCE;
        maxIterations = DEFAULT_MAX_ITERATIONS;
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when
     *                 estimation starts, ends or its progress significantly changes.
     */
    protected RobustEstimatorBase(final L listener) {
        this();
        this.listener = listener;
    }

    /**
     * Returns reference to listener to be notified of events such as when
     * estimation starts, ends or its progress significantly changes.
     *
     * @return listener to be notified of events.
     */
    public L getListener() {
        return listener;
    }

    /**
     * Sets listener to be notified of events such as when estimation starts,
     * ends or its progress significantly changes.
     *
     * @param listener listener to be notified of events.
     * @throws LockedException if robust estimator is locked.
     */
    public void setListener(final L listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.listener = listener;
    }

    /**
     * Indicates whether listener has been provided and is available for
     * retrieval.
     *
     * @return true if available, false otherwise.
     */
    public boolean isListenerAvailable() {
        return listener != null;
    }

    /**
     * Indicates if this instance is locked because estimation is being
     * computed.
     *
     * @return true if locked, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Returns amount of progress variation before notifying a progress change
     * during estimation.
     *
     * @return amount of progress variation before notifying a progress change
     * during estimation.
     */
    public float getProgressDelta() {
        return progressDelta;
    }

    /**
     * Sets amount of progress variation before notifying a progress change
     * during estimation.
     *
     * @param progressDelta amount of progress variation before notifying a
     *                      progress change during estimation.
     * @throws IllegalArgumentException if progress delta is less than zero or
     *                                  greater than 1.
     * @throws LockedException          if this estimator is locked because an estimation
     *                                  is being computed.
     */
    public void setProgressDelta(final float progressDelta) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (progressDelta < MIN_PROGRESS_DELTA || progressDelta > MAX_PROGRESS_DELTA) {
            throw new IllegalArgumentException();
        }
        this.progressDelta = progressDelta;
    }

    /**
     * Returns amount of confidence expressed as a value between 0.0 and 1.0
     * (which is equivalent to 100%). The amount of confidence indicates the
     * probability that the estimated result is correct. Usually this value will
     * be close to 1.0, but not exactly 1.0.
     *
     * @return amount of confidence as a value between 0.0 and 1.0.
     */
    public double getConfidence() {
        return confidence;
    }

    /**
     * Sets amount of confidence expressed as a value between 0.0 and 1.0 (which
     * is equivalent to 100%). The amount of confidence indicates the
     * probability that the estimated result is correct. Usually this value will
     * be close to 1.0, but not exactly 1.0.
     *
     * @param confidence confidence to be set as a value between 0.0 and 1.0.
     * @throws IllegalArgumentException if provided value is not between 0.0 and
     *                                  1.0.
     * @throws LockedException          if this estimator is locked because an estimator
     *                                  is being computed.
     */
    public void setConfidence(final double confidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (confidence < MIN_CONFIDENCE || confidence > MAX_CONFIDENCE) {
            throw new IllegalArgumentException();
        }
        this.confidence = confidence;
    }

    /**
     * Returns maximum allowed number of iterations. If maximum allowed number
     * of iterations is achieved without converging to a result when calling
     * estimate(), a RobustEstimatorException will be raised.
     *
     * @return maximum allowed number of iterations.
     */
    public int getMaxIterations() {
        return maxIterations;
    }

    /**
     * Sets maximum allowed number of iterations. When the maximum number of
     * iterations is exceeded, result will not be available, however an
     * approximate result will be available for retrieval.
     *
     * @param maxIterations maximum allowed number of iterations to be set.
     * @throws IllegalArgumentException if provided value is less than 1.
     * @throws LockedException          if this estimator is locked because an estimation
     *                                  is being computed.
     */
    public void setMaxIterations(final int maxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxIterations < MIN_ITERATIONS) {
            throw new IllegalArgumentException();
        }
        this.maxIterations = maxIterations;
    }

    /**
     * Returns the seed of the random sampling of the robust algorithms.
     * A null value (default) means unseeded sampling. A non-null seed is applied again at the start of every
     * estimation, so the same seed and data always give the same result.
     *
     * @return seed or null if sampling is not seeded.
     */
    public Long getSeed() {
        return seed;
    }

    /**
     * Sets the seed of the random sampling of the robust algorithms.
     * A null value (default) means unseeded sampling. A non-null seed is applied again at the start of every
     * estimation, so the same seed and data always give the same result.
     *
     * @param seed seed to be set or null to disable seeding.
     * @throws LockedException if this estimator is locked because an estimation is being computed.
     */
    public void setSeed(final Long seed) throws LockedException {
        checkNotLocked();
        this.seed = seed;
    }

    /**
     * Indicates whether required data has been provided so that estimation can start.
     *
     * @return true if estimator is ready, false otherwise.
     */
    public abstract boolean isReady();

    /**
     * Checks that this estimator is not locked, so that its settings can be changed.
     *
     * @throws LockedException if this estimator is locked because an estimation is being computed.
     */
    final void checkNotLocked() throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
    }

    /**
     * Checks that this estimator is not locked and that provided threshold is greater than the minimum allowed
     * value, so that the threshold can be set.
     *
     * @param threshold    threshold to be checked.
     * @param minThreshold minimum value (exclusive) that the threshold must exceed.
     * @return provided threshold.
     * @throws LockedException          if this estimator is locked because an estimation is being computed.
     * @throws IllegalArgumentException if provided value is not greater than the minimum allowed value.
     */
    final double checkThreshold(final double threshold, final double minThreshold) throws LockedException {
        checkNotLocked();
        if (threshold <= minThreshold) {
            throw new IllegalArgumentException();
        }
        return threshold;
    }

    /**
     * Runs an estimation while this instance is locked, translating the exceptions of the underlying robust
     * estimators.
     *
     * @param estimation estimation to be run.
     * @param <R>        type of the estimated result.
     * @return estimated result.
     * @throws LockedException          if this estimator is already locked because an estimation is in progress.
     * @throws NotReadyException        if provided input data is not enough to start the estimation.
     * @throws RobustEstimatorException if estimation fails for any reason (i.e. numerical instability, no solution
     *                                  available, etc).
     */
    final <R> R estimateLocked(final Estimation<R> estimation)
            throws LockedException, NotReadyException, RobustEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        try {
            locked = true;
            return estimation.estimate();
        } catch (final com.irurueta.numerical.LockedException e) {
            throw new LockedException(e);
        } catch (final com.irurueta.numerical.NotReadyException e) {
            throw new NotReadyException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Estimation run by a robust estimator while it is locked.
     *
     * @param <R> type of the estimated result.
     */
    @FunctionalInterface
    interface Estimation<R> {
        /**
         * Runs the estimation using the underlying robust estimator.
         *
         * @return estimated result.
         * @throws com.irurueta.numerical.LockedException        if the underlying estimator is locked.
         * @throws com.irurueta.numerical.NotReadyException      if the underlying estimator is not ready.
         * @throws RobustEstimatorException if estimation fails for any reason.
         */
        R estimate() throws com.irurueta.numerical.LockedException, com.irurueta.numerical.NotReadyException,
                RobustEstimatorException;
    }
    // CPD-ON
}
