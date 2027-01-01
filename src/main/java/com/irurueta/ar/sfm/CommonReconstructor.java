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

import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Base class containing the state shared by all sparse re-constructors: their configuration, their listener and
 * the flags and counters that describe the progress of the reconstruction.
 * This class is package-private and only exists to avoid duplicating code among the public re-constructors, whose
 * public and protected members are inherited from it.
 *
 * @param <C> type of configuration.
 * @param <L> type of listener.
 */
abstract class CommonReconstructor<C, L> {

    /**
     * Configuration for this re-constructor.
     */
    protected C configuration;

    /**
     * Listener in charge of handling events such as when reconstruction starts,
     * ends, when certain data is needed or when estimation of data has been
     * computed.
     */
    protected L listener;

    /**
     * Indicates whether reconstruction has failed or not.
     */
    protected volatile boolean failed;

    /**
     * Indicates whether reconstruction is running or not.
     */
    protected volatile boolean running;

    /**
     * Indicates whether reconstruction has been cancelled or not.
     */
    private volatile boolean cancelled;

    /**
     * Counter of number of processed views.
     */
    private final AtomicInteger viewCount = new AtomicInteger();

    /**
     * Indicates whether reconstruction has finished or not.
     */
    private volatile boolean finished;

    /**
     * Why the process failed, if it has.
     */
    private ReconstructionFailureReason failureReason;

    /**
     * Exception that made the process fail, if any.
     */
    private RuntimeException failureCause;

    /**
     * Last exception thrown by the listener, if any.
     */
    private RuntimeException listenerFailure;

    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not provided.
     */
    protected CommonReconstructor(final C configuration, final L listener) {
        if (configuration == null || listener == null) {
            throw new NullPointerException();
        }
        this.configuration = configuration;
        this.listener = listener;
    }

    /**
     * Gets configuration for this re-constructor.
     *
     * @return configuration for this re-constructor.
     */
    public C getConfiguration() {
        return configuration;
    }

    /**
     * Gets listener in charge of handling events such as when reconstruction starts,
     * ends, when certain data is needed or when estimation of data has been computed.
     *
     * @return listener in charge of handling events.
     */
    public L getListener() {
        return listener;
    }

    /**
     * Indicates whether reconstruction is running or not.
     *
     * @return true if reconstruction is running, false if reconstruction has stopped
     * for any reason.
     */
    public boolean isRunning() {
        return running;
    }

    /**
     * Indicates whether reconstruction has been cancelled or not.
     *
     * @return true if reconstruction has been cancelled, false otherwise.
     */
    public boolean isCancelled() {
        return cancelled;
    }

    /**
     * Indicates whether reconstruction has failed or not.
     *
     * @return true if reconstruction has failed, false otherwise.
     */
    public boolean hasFailed() {
        return failed;
    }

    /**
     * Indicates whether the reconstruction has finished.
     *
     * @return true if reconstruction has finished, false otherwise.
     */
    public boolean isFinished() {
        return finished;
    }

    /**
     * Gets why the process failed.
     *
     * @return reason of the failure, or null if the process has not failed.
     */
    public ReconstructionFailureReason getFailureReason() {
        return failureReason;
    }

    /**
     * Gets the exception that made the process fail.
     *
     * @return the runtime exception that made the process fail, which is a {@link ReconstructionStepException} wrapping
     * the original one if that was a checked exception, or null if the process has not failed or failed without an
     * exception.
     */
    public RuntimeException getFailureCause() {
        return failureCause;
    }

    /**
     * Gets counter of number of processed views.
     *
     * @return number of processed views.
     */
    public int getViewCount() {
        return viewCount.get();
    }

    /**
     * Cancels reconstruction.
     * If reconstruction has already been cancelled, calling this method has no effect.
     */
    public void cancel() {
        if (cancelled) {
            // already cancelled
            return;
        }

        cancelled = true;
    }

    /**
     * Sets whether reconstruction has finished.
     *
     * @param finished true if reconstruction has finished, false otherwise.
     */
    void setFinished(final boolean finished) {
        this.finished = finished;
    }

    /**
     * Increments the counter of number of processed views.
     *
     * @param views number of views that have just been processed.
     */
    void addProcessedViews(final int views) {
        viewCount.addAndGet(views);
    }

    /**
     * Resets the state of the reconstruction, so that it can be started from the beginning without cancelling
     * current one.
     */
    void resetState() {
        cancelled = failed = false;
        viewCount.set(0);
        running = false;
        finished = false;
        failureReason = null;
        failureCause = listenerFailure = null;
    }

    /**
     * Calls the listener, remembering the exception that it throws, so that a failure caused by it can be told apart.
     *
     * @param call call to the listener.
     */
    void notifyListener(final Runnable call) {
        requestListener(() -> {
            call.run();
            return null;
        });
    }

    /**
     * Calls a method of the listener that returns a value, remembering the exception that it throws, so that a failure
     * caused by it can be told apart.
     *
     * @param call call to the listener.
     * @param <T>  type of the value.
     * @return value returned by the listener.
     */
    <T> T requestListener(final Supplier<T> call) {
        try {
            return call.get();
        } catch (final RuntimeException e) {
            listenerFailure = e;
            throw e;
        }
    }

    /**
     * Keeps why the process fails. This must be called before {@link #failed} is set, so that another thread that sees
     * the failure also sees its reason and cause.
     *
     * @param reason why the process fails.
     * @param cause  exception that made it fail, which is wrapped if it is a checked one. Can be null.
     */
    void setFailure(final ReconstructionFailureReason reason, final Exception cause) {
        failureReason = reason;
        failureCause = ReconstructionStepException.unchecked(cause);
    }

    /**
     * Keeps the exception that makes the process fail, obtaining the reason from where it comes from.
     * This must be called before {@link #failed} is set.
     *
     * @param exception     exception that made the process fail.
     * @param defaultReason reason used when the exception comes neither from the storage nor from the listener.
     */
    void setFailure(final RuntimeException exception, final ReconstructionFailureReason defaultReason) {
        // a failure of the storage that goes through a callback is still a failure of the storage
        final ReconstructionFailureReason reason;
        if (exception == getStorageFailure()) {
            reason = ReconstructionFailureReason.STORAGE_EXCEPTION;
        } else if (exception == listenerFailure) {
            reason = ReconstructionFailureReason.LISTENER_EXCEPTION;
        } else if (exception instanceof ReconstructionStorageException) {
            reason = ReconstructionFailureReason.STORAGE_EXCEPTION;
        } else {
            reason = defaultReason;
        }
        setFailure(reason, exception);
    }

    /**
     * Gets the failure of the storage of the re-constructor. Re-constructors having a storage override this.
     *
     * @return the failure of the storage, or null if it has not failed or there is no storage.
     */
    RuntimeException getStorageFailure() {
        return null;
    }

    /**
     * Runs a post-processing step, keeping why it fails.
     *
     * @param step the step, which returns false if it fails. It can set a more specific reason before returning.
     * @return the value returned by the step, or false if it throws an exception.
     */
    boolean runPostProcessing(final BooleanSupplier step) {
        try {
            final var result = step.getAsBoolean();
            if (!result && failureReason == null) {
                setFailure(ReconstructionFailureReason.POST_PROCESSING_FAILED, null);
            }
            return result;
        } catch (final RuntimeException e) {
            setFailure(e, ReconstructionFailureReason.POST_PROCESSING_FAILED);
            return false;
        }
    }

    /**
     * Classifies a failure of a post-processing step that depends on a scale.
     *
     * @param scale scale used by the step.
     * @return {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE} if the scale is not a finite positive number,
     * {@link ReconstructionFailureReason#POST_PROCESSING_FAILED} otherwise.
     */
    static ReconstructionFailureReason getScaleFailureReason(final double scale) {
        return Double.isFinite(scale) && scale > 0.0
                ? ReconstructionFailureReason.POST_PROCESSING_FAILED
                : ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE;
    }
}
