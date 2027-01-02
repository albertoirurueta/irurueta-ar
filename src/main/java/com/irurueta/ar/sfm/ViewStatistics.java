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
 * Statistics of a view processed by a re-constructor, either accepted or rejected.
 * <p>
 * The first view has no camera when it is processed, so it has no inliers, a zero inlier ratio, no points and a
 * {@code NaN} median reprojection error. The same values are given for any view that is rejected before its camera is
 * estimated, and for a second view whose initial cameras cannot be used. The second view is measured with the initial
 * cameras, and an additional view with its own camera. An additional view rejected for not reaching a minimum of the
 * configuration gives the values that were measured, although nothing of it is kept.
 *
 * @param viewId                  id of the view. For a rejected view, it is the id that it would have had, which the
 *                                next accepted view gets.
 * @param accepted                true if the view is accepted, false if it is rejected or withdrawn.
 * @param samples                 number of samples of the view, both tracked and new.
 * @param matches                 number of matches given for the view. Zero for the first view, and for a view rejected
 *                                before matches are requested.
 * @param inliers                 number of inliers of the camera of the view. For the second view, they are its inlier
 *                                samples having a point. For an additional view, they are the samples whose
 *                                reprojection error with its final camera is at most
 *                                {@link BaseSparseReconstructorConfiguration#getAdditionalCamerasThreshold()}.
 * @param inlierRatio             proportion, from 0 to 1, of inliers among the correspondences used to estimate the
 *                                camera: the matches between the first two views for the second view, and the samples
 *                                matched with a reconstructed point for an additional view. Zero when there are none.
 * @param medianReprojectionError median reprojection error of the inliers, in pixels, or {@code NaN} when there are no
 *                                inliers.
 * @param activeInlierPoints      number of inlier reconstructed points that the view creates or updates.
 */
public record ViewStatistics(
        int viewId, boolean accepted, int samples, int matches, int inliers, double inlierRatio,
        double medianReprojectionError, int activeInlierPoints) {

    /**
     * Checks the values of the statistics.
     *
     * @throws IllegalArgumentException if the view id or any number of elements is negative, if the inlier ratio is not
     *                                  between 0 and 1, or if the median reprojection error is negative.
     */
    public ViewStatistics {
        if (viewId < 0) {
            throw new IllegalArgumentException("viewId must not be negative");
        }
        if (samples < 0 || matches < 0 || inliers < 0 || activeInlierPoints < 0) {
            throw new IllegalArgumentException("numbers of elements must not be negative");
        }
        // written so that NaN is also rejected
        if (!(inlierRatio >= 0.0 && inlierRatio <= 1.0)) {
            throw new IllegalArgumentException("inlierRatio must be between 0 and 1");
        }
        if (medianReprojectionError < 0.0) {
            throw new IllegalArgumentException("medianReprojectionError must not be negative");
        }
    }
}
