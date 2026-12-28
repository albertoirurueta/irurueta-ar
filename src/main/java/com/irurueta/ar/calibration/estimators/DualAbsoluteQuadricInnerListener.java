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

import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.geometry.PinholeCamera;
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
 * Listener of the robust estimators of numerical library used to estimate a dual absolute quadric (DAQ).
 * A single implementation serves RANSAC, LMedS, MSAC, PROSAC and PROMedS, since the listener of PROMedS and MSAC
 * algorithms extend the listeners of the rest of algorithms. Properties that are not needed by an algorithm (i.e.
 * the threshold of LMedS or the quality scores of RANSAC) are ignored by it.
 * Events are forwarded to the listener of the public estimator, which is reported as their source.
 */
class DualAbsoluteQuadricInnerListener implements PROMedSRobustEstimatorListener<DualAbsoluteQuadric>,
        MSACRobustEstimatorListener<DualAbsoluteQuadric> {

    /**
     * Public estimator that is notified of events and holds the data to be estimated.
     */
    private final DualAbsoluteQuadricRobustEstimator estimator;

    /**
     * Threshold to determine whether cameras are inliers or not.
     */
    private final double threshold;

    /**
     * Quality scores corresponding to each camera.
     */
    private final double[] qualityScores;

    /**
     * Subset of cameras picked on each iteration.
     */
    private final List<PinholeCamera> subsetCameras = new ArrayList<>();

    /**
     * Indices of the cameras of the subset that produced each preliminary solution. Solutions are compared by
     * identity.
     */
    private final Map<DualAbsoluteQuadric, int[]> subsets = new IdentityHashMap<>();

    /**
     * Constructor.
     *
     * @param estimator     public estimator that is notified of events and holds the data to be estimated.
     * @param threshold     threshold to determine whether cameras are inliers or not.
     * @param qualityScores quality scores corresponding to each camera. This is only used by PROSAC and PROMedS and
     *                      can be null for other algorithms.
     */
    DualAbsoluteQuadricInnerListener(
            final DualAbsoluteQuadricRobustEstimator estimator, final double threshold, final double[] qualityScores) {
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
        return estimator.cameras.size();
    }

    @Override
    public int getSubsetSize() {
        return estimator.daqEstimator.getMinNumberOfRequiredCameras();
    }

    @Override
    public void estimatePreliminarSolutions(final int[] samplesIndices, final List<DualAbsoluteQuadric> solutions) {
        subsetCameras.clear();
        for (final var samplesIndex : samplesIndices) {
            subsetCameras.add(estimator.cameras.get(samplesIndex));
        }

        try {
            estimator.daqEstimator.setLMSESolutionAllowed(false);
            estimator.daqEstimator.setCameras(subsetCameras);

            final var daq = estimator.daqEstimator.estimate();
            solutions.add(daq);
            subsets.put(daq, samplesIndices.clone());
        } catch (final LockedException | NotReadyException | DualAbsoluteQuadricEstimatorException
                | RuntimeException ignored) {
            // if anything fails, no solution is added
        }
    }

    @Override
    public double computeResidual(final DualAbsoluteQuadric currentEstimation, final int i) {
        return estimator.residual(currentEstimation, estimator.cameras.get(i));
    }

    @Override
    public boolean isReady() {
        return estimator.isReady();
    }

    @Override
    public void onEstimateStart(final RobustEstimator<DualAbsoluteQuadric> robustEstimator) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateStart(estimator);
        }
    }

    @Override
    public void onEstimateEnd(final RobustEstimator<DualAbsoluteQuadric> robustEstimator) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateEnd(estimator);
        }
    }

    @Override
    public void onEstimateNextIteration(
            final RobustEstimator<DualAbsoluteQuadric> robustEstimator, final int iteration) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateNextIteration(estimator, iteration);
        }
    }

    @Override
    public void onEstimateProgressChange(
            final RobustEstimator<DualAbsoluteQuadric> robustEstimator, final float progress) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateProgressChange(estimator, progress);
        }
    }

    @Override
    public double[] getQualityScores() {
        return qualityScores;
    }

    /**
     * Gets the indices of the cameras of the subset that produced a solution.
     *
     * @param solution a preliminary solution of this listener.
     * @return indices of the cameras of its subset, or null if the solution was not produced by this listener.
     */
    int[] subsetOf(final DualAbsoluteQuadric solution) {
        return subsets.get(solution);
    }
}
