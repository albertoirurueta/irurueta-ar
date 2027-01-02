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

import com.irurueta.geometry.estimators.LockedException;

import java.util.concurrent.TimeUnit;

/**
 * Base class of a bundle adjustment, which refines all cameras and 3D points together by minimizing the distance
 * between 2D samples and the projections of the points.
 * <p>
 * This class handles the configuration, the listener, locking, progress notification, cancellation and the time limit of
 * an adjustment, which once exceeded cancels it. Subclasses
 * implement the adjustment itself in {@link #doAdjust(BundleAdjusterInput)}.
 */
public abstract class BundleAdjuster {

    /**
     * Progress of an adjustment that has finished.
     */
    private static final float COMPLETED_PROGRESS = 1.0f;

    /**
     * Configuration of the adjustment.
     */
    private BundleAdjusterConfiguration configuration;

    /**
     * Listener to be notified of events. It can be null.
     */
    private BundleAdjusterListener listener;

    /**
     * Indicates whether an adjustment is running.
     */
    private volatile boolean locked;

    /**
     * Indicates whether cancellation of the running adjustment has been requested.
     */
    private volatile boolean cancelled;

    /**
     * Last progress notified during the running adjustment.
     */
    private volatile float lastProgress;

    /**
     * Maximum duration of an adjustment expressed in milliseconds, or {@link Integer#MAX_VALUE} for no limit.
     */
    private volatile int maxMilliseconds = Integer.MAX_VALUE;

    /**
     * Indicates whether the running adjustment has a time limit.
     */
    private volatile boolean timeLimited;

    /**
     * Value of {@link System#nanoTime()} at which the running adjustment exceeds its time limit. Only meaningful when
     * {@link #timeLimited} is true.
     */
    private volatile long deadline;

    /**
     * Constructor with default configuration and no listener.
     */
    protected BundleAdjuster() {
        this(BundleAdjusterConfiguration.make(), null);
    }

    /**
     * Constructor with configuration and no listener.
     *
     * @param configuration configuration of the adjustment.
     * @throws IllegalArgumentException if configuration is null.
     */
    protected BundleAdjuster(final BundleAdjusterConfiguration configuration) {
        this(configuration, null);
    }

    /**
     * Constructor with listener and default configuration.
     *
     * @param listener listener to be notified of events, or null.
     */
    protected BundleAdjuster(final BundleAdjusterListener listener) {
        this(BundleAdjusterConfiguration.make(), listener);
    }

    /**
     * Constructor with configuration and listener.
     *
     * @param configuration configuration of the adjustment.
     * @param listener      listener to be notified of events, or null.
     * @throws IllegalArgumentException if configuration is null.
     */
    protected BundleAdjuster(final BundleAdjusterConfiguration configuration, final BundleAdjusterListener listener) {
        this.configuration = requireConfiguration(configuration);
        this.listener = listener;
    }

    /**
     * Gets the configuration of the adjustment.
     *
     * @return configuration.
     */
    public BundleAdjusterConfiguration getConfiguration() {
        return configuration;
    }

    /**
     * Sets the configuration of the adjustment.
     *
     * @param configuration configuration.
     * @throws LockedException          if an adjustment is running.
     * @throws IllegalArgumentException if configuration is null.
     */
    public void setConfiguration(final BundleAdjusterConfiguration configuration) throws LockedException {
        checkNotLocked();
        this.configuration = requireConfiguration(configuration);
    }

    /**
     * Gets the listener to be notified of events.
     *
     * @return listener, or null if there is none.
     */
    public BundleAdjusterListener getListener() {
        return listener;
    }

    /**
     * Sets the listener to be notified of events.
     *
     * @param listener listener, or null to remove it.
     * @throws LockedException if an adjustment is running.
     */
    public void setListener(final BundleAdjusterListener listener) throws LockedException {
        checkNotLocked();
        this.listener = listener;
    }

    /**
     * Indicates whether an adjustment is running.
     *
     * @return true if it is running, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Requests cancellation of the running adjustment, which then fails with a
     * {@link CancelledReconstructionException}. It can be called from the listener or from another thread. It has no
     * effect if no adjustment is running, or once the adjustment has notified its completion.
     */
    public void cancel() {
        if (locked) {
            cancelled = true;
        }
    }

    /**
     * Adjusts the cameras and 3D points of the input. The input is not modified.
     *
     * @param input cameras, points and samples to adjust.
     * @return result of the adjustment.
     * @throws LockedException                  if an adjustment is already running.
     * @throws IllegalArgumentException         if input is null or not valid.
     * @throws CancelledReconstructionException if the adjustment is cancelled or exceeds its time limit.
     * @throws ReconstructionException          if the adjustment fails.
     */
    public final BundleAdjusterResult adjust(final BundleAdjusterInput input)
            throws LockedException, ReconstructionException {
        checkNotLocked();
        if (input == null) {
            throw new IllegalArgumentException("input must not be null");
        }

        // the flag is cleared before locking, so that a cancellation requested once locked is never lost
        cancelled = false;
        lastProgress = 0.0f;
        timeLimited = maxMilliseconds != Integer.MAX_VALUE;
        deadline = System.nanoTime() + TimeUnit.MILLISECONDS.toNanos(maxMilliseconds);
        locked = true;
        try {
            if (listener != null) {
                listener.onAdjustStart(this);
            }

            final var result = doAdjust(input);
            checkCancelled();
            notifyProgress(COMPLETED_PROGRESS);

            if (listener != null) {
                listener.onAdjustEnd(this);
            }
            return result;
        } finally {
            locked = false;
        }
    }

    /**
     * Does the adjustment. It is called by {@link #adjust(BundleAdjusterInput)} while this instance is locked.
     * <p>
     * Implementations should call {@link #checkCancelled()} regularly and can report their progress with
     * {@link #notifyProgress(float)}.
     *
     * @param input cameras, points and samples to adjust. Never null.
     * @return result of the adjustment.
     * @throws ReconstructionException if the adjustment fails or is cancelled.
     */
    protected abstract BundleAdjusterResult doAdjust(BundleAdjusterInput input) throws ReconstructionException;

    /**
     * Notifies the progress of the running adjustment to the listener. Values that do not increase the last notified
     * progress are ignored.
     *
     * @param progress progress of the adjustment, between 0.0 and 1.0.
     */
    protected final void notifyProgress(final float progress) {
        if (progress > lastProgress) {
            lastProgress = progress;
            if (listener != null) {
                listener.onAdjustProgressChange(this, progress);
            }
        }
    }

    /**
     * Checks whether cancellation of the running adjustment has been requested or its time limit has been exceeded.
     *
     * @throws CancelledReconstructionException if cancellation has been requested or the time limit has been exceeded.
     */
    protected final void checkCancelled() throws CancelledReconstructionException {
        if (isCancelled()) {
            throw new CancelledReconstructionException();
        }
    }

    /**
     * Sets the maximum duration of the following adjustments, measured from the moment the instance is locked. An
     * adjustment exceeding it is cancelled the next time cancellation is checked. It does not change the limit of an
     * adjustment already running.
     *
     * @param maxMilliseconds maximum duration expressed in milliseconds, or {@link Integer#MAX_VALUE} for no limit.
     */
    void setMaxMilliseconds(final int maxMilliseconds) {
        this.maxMilliseconds = maxMilliseconds;
    }

    /**
     * Indicates whether cancellation of the running adjustment has been requested or its time limit has been exceeded.
     *
     * @return true if it must stop.
     */
    final boolean isCancelled() {
        return cancelled || isTimeExceeded();
    }

    /**
     * Checks that a configuration has been provided.
     *
     * @param configuration configuration to check.
     * @return provided configuration.
     * @throws IllegalArgumentException if configuration is null.
     */
    private static BundleAdjusterConfiguration requireConfiguration(final BundleAdjusterConfiguration configuration) {
        if (configuration == null) {
            throw new IllegalArgumentException("configuration must not be null");
        }
        return configuration;
    }

    /**
     * Indicates whether the running adjustment has exceeded its time limit.
     *
     * @return true if it has been exceeded, false if it has not, there is no limit or no adjustment is running.
     */
    private boolean isTimeExceeded() {
        // times are compared by difference because System.nanoTime() can overflow
        return locked && timeLimited && System.nanoTime() - deadline >= 0;
    }

    /**
     * Checks that no adjustment is running.
     *
     * @throws LockedException if an adjustment is running.
     */
    private void checkNotLocked() throws LockedException {
        if (locked) {
            throw new LockedException();
        }
    }
}
