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

import com.irurueta.ar.calibration.ImageOfAbsoluteConic;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;

import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;

/**
 * Listener of the robust estimators of numerical library used to estimate an image of absolute conic (IAC).
 * A single implementation serves RANSAC, LMedS, MSAC, PROSAC and PROMedS, since the listener of PROMedS and MSAC
 * algorithms extend the listeners of the rest of algorithms. Properties that are not needed by an algorithm (i.e.
 * the threshold of LMedS or the quality scores of RANSAC) are ignored by it.
 * Events are forwarded to the listener of the public estimator, which is reported as their source.
 */
class ImageOfAbsoluteConicInnerListener implements PROMedSRobustEstimatorListener<ImageOfAbsoluteConic>,
        MSACRobustEstimatorListener<ImageOfAbsoluteConic> {

    /**
     * Public estimator that is notified of events and holds the data to be estimated.
     */
    private final ImageOfAbsoluteConicRobustEstimator estimator;

    /**
     * Threshold to determine whether homographies are inliers or not.
     */
    private final double threshold;

    /**
     * Quality scores corresponding to each homography.
     */
    private final double[] qualityScores;

    /**
     * Subset of homographies picked on each iteration.
     */
    private final List<Transformation2D> subsetHomographies = new ArrayList<>();

    /**
     * Indices of the homographies used to compute each solution. Solutions are compared by identity, since the
     * robust estimators return one of the instances that have been added as solutions.
     */
    private final Map<ImageOfAbsoluteConic, int[]> subsets = new IdentityHashMap<>();

    /**
     * Constructor.
     *
     * @param estimator     public estimator that is notified of events and holds the data to be estimated.
     * @param threshold     threshold to determine whether homographies are inliers or not.
     * @param qualityScores quality scores corresponding to each homography. This is only used by PROSAC and PROMedS
     *                      and can be null for other algorithms.
     */
    ImageOfAbsoluteConicInnerListener(
            final ImageOfAbsoluteConicRobustEstimator estimator, final double threshold,
            final double[] qualityScores) {
        this.estimator = estimator;
        this.threshold = threshold;
        this.qualityScores = qualityScores;
    }

    @Override
    public double getThreshold() {
        return threshold;
    }

    @Override
    public int getTotalSamples() {
        return estimator.homographies.size();
    }

    @Override
    public int getSubsetSize() {
        return estimator.iacEstimator.getMinNumberOfRequiredHomographies();
    }

    @Override
    public void estimatePreliminarSolutions(final int[] samplesIndices, final List<ImageOfAbsoluteConic> solutions) {
        subsetHomographies.clear();
        for (final var samplesIndex : samplesIndices) {
            subsetHomographies.add(estimator.homographies.get(samplesIndex));
        }

        try {
            estimator.iacEstimator.setLMSESolutionAllowed(false);
            estimator.iacEstimator.setHomographies(subsetHomographies);

            final var iac = estimator.iacEstimator.estimate();
            solutions.add(iac);
            subsets.put(iac, samplesIndices.clone());
        } catch (final LockedException | NotReadyException | ImageOfAbsoluteConicEstimatorException
                | RuntimeException ignored) {
            // if anything fails, no solution is added
        }
    }

    @Override
    public double computeResidual(final ImageOfAbsoluteConic currentEstimation, final int i) {
        return estimator.residual(currentEstimation, estimator.homographies.get(i));
    }

    @Override
    public boolean isReady() {
        return estimator.isReady();
    }

    @Override
    public void onEstimateStart(final RobustEstimator<ImageOfAbsoluteConic> robustEstimator) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateStart(estimator);
        }
    }

    @Override
    public void onEstimateEnd(final RobustEstimator<ImageOfAbsoluteConic> robustEstimator) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateEnd(estimator);
        }
    }

    @Override
    public void onEstimateNextIteration(
            final RobustEstimator<ImageOfAbsoluteConic> robustEstimator, final int iteration) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateNextIteration(estimator, iteration);
        }
    }

    @Override
    public void onEstimateProgressChange(
            final RobustEstimator<ImageOfAbsoluteConic> robustEstimator, final float progress) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateProgressChange(estimator, progress);
        }
    }

    @Override
    public double[] getQualityScores() {
        return qualityScores;
    }

    /**
     * Gets the indices of the homographies used to compute a solution.
     *
     * @param solution a solution added by this listener.
     * @return indices of the subset of homographies of the solution, or null if the solution was not added by this
     * listener.
     */
    int[] getSubset(final ImageOfAbsoluteConic solution) {
        return subsets.get(solution);
    }
}
