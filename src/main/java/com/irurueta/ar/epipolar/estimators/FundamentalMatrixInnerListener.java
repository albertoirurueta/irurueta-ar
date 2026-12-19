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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.Point2D;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;

import java.util.ArrayList;
import java.util.List;

/**
 * Listener of the robust estimators of numerical library used to estimate a fundamental matrix.
 * A single implementation serves RANSAC, LMedS, MSAC, PROSAC and PROMedS, since the listener of PROMedS and MSAC
 * algorithms extend the listeners of the rest of algorithms. Properties that are not needed by an algorithm (i.e.
 * the threshold of LMedS or the quality scores of RANSAC) are ignored by it.
 * Events are forwarded to the listener of the public estimator, which is reported as their source.
 */
class FundamentalMatrixInnerListener implements PROMedSRobustEstimatorListener<FundamentalMatrix>,
        MSACRobustEstimatorListener<FundamentalMatrix> {

    /**
     * Public estimator that is notified of events and holds the data to be estimated.
     */
    private final FundamentalMatrixRobustEstimator estimator;

    /**
     * Threshold to determine whether matched points are inliers or not.
     */
    private final double threshold;

    /**
     * Quality scores corresponding to each pair of matched points.
     */
    private final double[] qualityScores;

    /**
     * Subset of left points.
     */
    private final List<Point2D> subsetLeftPoints = new ArrayList<>();

    /**
     * Subset of right points.
     */
    private final List<Point2D> subsetRightPoints = new ArrayList<>();

    /**
     * Constructor.
     *
     * @param estimator     public estimator that is notified of events and holds the data to be estimated.
     * @param threshold     threshold to determine whether matched points are inliers or not.
     * @param qualityScores quality scores corresponding to each pair of matched points. This is only used by PROSAC
     *                      and PROMedS and can be null for other algorithms.
     */
    FundamentalMatrixInnerListener(
            final FundamentalMatrixRobustEstimator estimator, final double threshold, final double[] qualityScores) {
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
        return estimator.leftPoints.size();
    }

    @Override
    public int getSubsetSize() {
        return estimator.getMinRequiredPoints();
    }

    @Override
    public void estimatePreliminarSolutions(final int[] samplesIndices, final List<FundamentalMatrix> solutions) {
        subsetLeftPoints.clear();
        subsetRightPoints.clear();
        for (final var samplesIndex : samplesIndices) {
            subsetLeftPoints.add(estimator.leftPoints.get(samplesIndex));
            subsetRightPoints.add(estimator.rightPoints.get(samplesIndex));
        }

        estimator.nonRobustEstimate(solutions, subsetLeftPoints, subsetRightPoints);
    }

    @Override
    public double computeResidual(final FundamentalMatrix currentEstimation, final int i) {
        final var leftPoint = estimator.leftPoints.get(i);
        final var rightPoint = estimator.rightPoints.get(i);
        return estimator.residual(currentEstimation, leftPoint, rightPoint);
    }

    @Override
    public boolean isReady() {
        return estimator.isReady();
    }

    @Override
    public void onEstimateStart(final RobustEstimator<FundamentalMatrix> robustEstimator) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateStart(estimator);
        }
    }

    @Override
    public void onEstimateEnd(final RobustEstimator<FundamentalMatrix> robustEstimator) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateEnd(estimator);
        }
    }

    @Override
    public void onEstimateNextIteration(
            final RobustEstimator<FundamentalMatrix> robustEstimator, final int iteration) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateNextIteration(estimator, iteration);
        }
    }

    @Override
    public void onEstimateProgressChange(
            final RobustEstimator<FundamentalMatrix> robustEstimator, final float progress) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateProgressChange(estimator, progress);
        }
    }

    @Override
    public double[] getQualityScores() {
        return qualityScores;
    }
}
