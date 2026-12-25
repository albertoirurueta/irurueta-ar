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

import com.irurueta.sorting.Sorter;

/**
 * Finds the outlier samples of a {@link BundleAdjustmentProblem} after each of its adjustments. One instance has to be
 * used for all the adjustments of a problem, because it remembers which views and points have taken part in any of
 * them.
 * <p>
 * The distance between a sample and the projection of its point is computed with the current state, so that a view or a
 * point left out of the last adjustment is examined with the value of the last one it took part in. That keeps the
 * selection from oscillating. A sample is an outlier if its distance is over the outlier factor of the configuration
 * times the median of the distances of the samples of the last adjustment, and also over
 * {@value #MIN_OUTLIER_DISTANCE} pixels, so that rounding errors are not outliers when there is no noise. Samples whose
 * view or point has never taken part in an adjustment are never outliers, since their values have not been adjusted.
 */
final class OutlierSelector {

    /**
     * Distance, in pixels, that a sample has to exceed to be an outlier, whatever the median is.
     */
    static final double MIN_OUTLIER_DISTANCE = 1e-6;

    /**
     * Problem whose samples are examined.
     */
    private final BundleAdjustmentProblem problem;

    /**
     * Indicates which views have taken part in some adjustment.
     */
    private final boolean[] adjustedViews;

    /**
     * Indicates which points have taken part in some adjustment.
     */
    private final boolean[] adjustedPoints;

    /**
     * Constructor.
     *
     * @param problem problem whose samples are examined.
     */
    OutlierSelector(final BundleAdjustmentProblem problem) {
        this.problem = problem;
        adjustedViews = new boolean[problem.getNumberOfViews()];
        adjustedPoints = new boolean[problem.getNumberOfPoints()];
    }

    /**
     * Finds the outliers with the current state of the problem. It has to be called once after each adjustment.
     *
     * @param selection elements that have taken part in the last adjustment.
     * @return a new array with one element for each sample of the problem, which is true for outliers. It can be given
     * to {@link ParticipationSelector#select(boolean[])} to exclude them from the next adjustment.
     * @throws IllegalArgumentException if the selection does not have enough data, since there is no adjustment then.
     */
    boolean[] select(final ParticipationSelector.Selection selection) {
        if (!selection.isEnoughData()) {
            throw new IllegalArgumentException("there is no adjustment without enough data");
        }

        for (var view = 0; view < adjustedViews.length; view++) {
            adjustedViews[view] |= selection.isViewUsed(view);
        }
        for (var point = 0; point < adjustedPoints.length; point++) {
            adjustedPoints[point] |= selection.isPointUsed(point);
        }

        final var distances = new double[problem.getNumberOfSamples()];
        final var used = new double[distances.length];
        var numberOfUsed = 0;
        for (var sample = 0; sample < distances.length; sample++) {
            distances[sample] = problem.currentDistance(sample);
            if (selection.isSampleUsed(sample)) {
                used[numberOfUsed] = distances[sample];
                numberOfUsed++;
            }
        }

        final var median = Sorter.<Double>create().median(used, 0, numberOfUsed);
        final var threshold = Math.max(problem.getConfiguration().getOutlierFactor() * median, MIN_OUTLIER_DISTANCE);

        final var outliers = new boolean[distances.length];
        for (var sample = 0; sample < outliers.length; sample++) {
            outliers[sample] = adjustedViews[problem.getSampleView(sample)]
                    && adjustedPoints[problem.getSamplePoint(sample)] && distances[sample] > threshold;
        }
        return outliers;
    }
}
