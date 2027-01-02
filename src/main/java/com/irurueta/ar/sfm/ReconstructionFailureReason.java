/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

/**
 * Reason why a re-constructor fails or rejects a view.
 * <p>
 * A failure is terminal: the process ends and no more views are processed until the re-constructor is reset. A
 * rejection only discards the samples of a view, or of a pair of views, and the process goes on.
 */
public enum ReconstructionFailureReason {
    /**
     * A view does not have enough samples.
     * <p>
     * Used for a rejection, never for a failure.
     */
    NOT_ENOUGH_SAMPLES,

    /**
     * Sample ids of a view are missing or duplicated, or the matches cannot be used.
     * <p>
     * Used for a rejection, never for a failure.
     */
    INVALID_SAMPLES_OR_MATCHES,

    /**
     * There are not enough matches, or not enough usable matches, between views.
     * <p>
     * Used for a rejection, never for a failure.
     */
    NOT_ENOUGH_MATCHES,

    /**
     * No fundamental matrix can be estimated from the matches of the initial views, or of a pair of views.
     * <p>
     * It is also the reason when the configuration allows neither general nor planar scenes, whatever the number of
     * samples and matches.
     * <p>
     * Used for a rejection, never for a failure. If it happens while estimating the camera of an additional view,
     * {@link #ADDITIONAL_CAMERA_ESTIMATION_FAILED} is used instead.
     */
    FUNDAMENTAL_MATRIX_ESTIMATION_FAILED,

    /**
     * Intrinsic parameters needed to estimate the cameras of a pair of views are not provided.
     * <p>
     * Used for a failure, never for a rejection.
     */
    MISSING_INTRINSIC_PARAMETERS,

    /**
     * The cameras of the initial views, or of a pair of views, cannot be estimated.
     * <p>
     * Used for a rejection of the second view in the re-constructors processing a sequence of views
     * ({@link SparseReconstructor} and {@link KnownBaselineSparseReconstructor}), and for a failure in the ones
     * processing pairs of views.
     */
    INITIAL_CAMERAS_ESTIMATION_FAILED,

    /**
     * The camera of an additional view cannot be estimated, which includes failures to estimate the fundamental matrix
     * or the intrinsic parameters needed for it.
     * <p>
     * Used for a rejection, never for a failure.
     */
    ADDITIONAL_CAMERA_ESTIMATION_FAILED,

    /**
     * An additional view does not reach the minimum quality set in the configuration, such as the number or ratio of
     * inliers of its camera, its reprojection error or the number of its points.
     * <p>
     * Used for a rejection, never for a failure.
     */
    QUALITY_BELOW_MINIMUM,

    /**
     * The triangulation angles of the initial views are too small to obtain reliable points, for example because there
     * is only a rotation between them.
     * <p>
     * Used for a rejection, never for a failure.
     */
    PARALLAX_TOO_LOW,

    /**
     * An accepted view is withdrawn because bundle adjustments keep failing after adding it.
     * <p>
     * Used for a rejection, never for a failure.
     */
    ADJUSTMENT_FAILED,

    /**
     * The processing done after estimating cameras and points, such as obtaining their actual scale, does not succeed.
     * <p>
     * Used for a failure, never for a rejection.
     */
    POST_PROCESSING_FAILED,

    /**
     * Post-processing does not succeed and the obtained scale, or baseline, is not a finite positive number.
     * <p>
     * Used for a failure, never for a rejection.
     */
    INVALID_SCALE_OR_BASELINE,

    /**
     * A listener of the re-constructor throws an exception.
     * <p>
     * Used for a failure, never for a rejection.
     */
    LISTENER_EXCEPTION,

    /**
     * A storage cannot store or retrieve data.
     * <p>
     * Used for a failure, never for a rejection.
     */
    STORAGE_EXCEPTION,

    /**
     * A limit of the process is reached.
     * <p>
     * Reserved for a failure. No re-constructor produces it yet.
     */
    LIMIT_REACHED,

    /**
     * Any other problem, such as an unexpected exception raised by a step of the process.
     * <p>
     * Used for a failure, never for a rejection.
     */
    OTHER
}
