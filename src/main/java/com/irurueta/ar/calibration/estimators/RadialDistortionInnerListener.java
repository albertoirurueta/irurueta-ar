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

import com.irurueta.ar.calibration.RadialDistortion;
import com.irurueta.geometry.CoordinatesType;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;

import java.util.ArrayList;
import java.util.List;
import java.util.logging.Level;
import java.util.logging.Logger;

/**
 * Listener of the robust estimators of numerical library used to estimate a radial distortion.
 * A single implementation serves RANSAC, LMedS, MSAC, PROSAC and PROMedS, since the listener of PROMedS and MSAC
 * algorithms extend the listeners of the rest of algorithms. Properties that are not needed by an algorithm (i.e.
 * the threshold of LMedS or the quality scores of RANSAC) are ignored by it.
 * Events are forwarded to the listener of the public estimator, which is reported as their source.
 */
class RadialDistortionInnerListener implements PROMedSRobustEstimatorListener<RadialDistortion>,
        MSACRobustEstimatorListener<RadialDistortion> {

    /**
     * Public estimator that is notified of events and holds the data to be estimated.
     */
    private final RadialDistortionRobustEstimator estimator;

    /**
     * Threshold to determine whether points are inliers or not.
     */
    private final double threshold;

    /**
     * Quality scores corresponding to each point.
     */
    private final double[] qualityScores;

    /**
     * Point to be reused when computing residuals.
     */
    private final Point2D testPoint = Point2D.create(CoordinatesType.INHOMOGENEOUS_COORDINATES);

    /**
     * Non-robust radial distortion estimator.
     */
    private final LMSERadialDistortionEstimator radialDistortionEstimator = new LMSERadialDistortionEstimator();

    /**
     * Subset of distorted (i.e. measured) points.
     */
    private final List<Point2D> subsetDistorted = new ArrayList<>();

    /**
     * Subset of undistorted (i.e. ideal) points.
     */
    private final List<Point2D> subsetUndistorted = new ArrayList<>();

    /**
     * Constructor.
     *
     * @param estimator     public estimator that is notified of events and holds the data to be estimated.
     * @param threshold     threshold to determine whether points are inliers or not.
     * @param qualityScores quality scores corresponding to each point. This is only used by PROSAC and PROMedS and
     *                      can be null for other algorithms.
     */
    RadialDistortionInnerListener(
            final RadialDistortionRobustEstimator estimator, final double threshold, final double[] qualityScores) {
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
        return estimator.distortedPoints.size();
    }

    @Override
    public int getSubsetSize() {
        return RadialDistortionRobustEstimator.MIN_NUMBER_OF_POINTS;
    }

    @Override
    public void estimatePreliminarSolutions(final int[] samplesIndices, final List<RadialDistortion> solutions) {
        subsetDistorted.clear();
        subsetDistorted.add(estimator.distortedPoints.get(samplesIndices[0]));
        subsetDistorted.add(estimator.distortedPoints.get(samplesIndices[1]));

        subsetUndistorted.clear();
        subsetUndistorted.add(estimator.undistortedPoints.get(samplesIndices[0]));
        subsetUndistorted.add(estimator.undistortedPoints.get(samplesIndices[1]));

        try {
            radialDistortionEstimator.setPoints(estimator.distortedPoints, estimator.undistortedPoints);
            radialDistortionEstimator.setPoints(subsetDistorted, subsetUndistorted);

            final var distortion = radialDistortionEstimator.estimate();
            solutions.add(distortion);
        } catch (final LockedException | NotReadyException | RadialDistortionEstimatorException
                | RuntimeException ignored) {
            // if anything fails, no solution is added
        }
    }

    @Override
    public double computeResidual(final RadialDistortion currentEstimation, final int i) {
        final var distortedPoint = estimator.distortedPoints.get(i);
        final var undistortedPoint = estimator.undistortedPoints.get(i);

        currentEstimation.distort(undistortedPoint, testPoint);

        return testPoint.distanceTo(distortedPoint);
    }

    @Override
    public boolean isReady() {
        return estimator.isReady();
    }

    @Override
    public void onEstimateStart(final RobustEstimator<RadialDistortion> robustEstimator) {
        try {
            radialDistortionEstimator.setLMSESolutionAllowed(false);
            radialDistortionEstimator.setIntrinsic(estimator.getIntrinsic());
        } catch (final Exception e) {
            Logger.getLogger(estimator.getClass().getName()).log(Level.WARNING,
                    "Could not set intrinsic parameters on radial distortion estimator", e);
        }

        if (estimator.listener != null) {
            estimator.listener.onEstimateStart(estimator);
        }
    }

    @Override
    public void onEstimateEnd(final RobustEstimator<RadialDistortion> robustEstimator) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateEnd(estimator);
        }
    }

    @Override
    public void onEstimateNextIteration(final RobustEstimator<RadialDistortion> robustEstimator, final int iteration) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateNextIteration(estimator, iteration);
        }
    }

    @Override
    public void onEstimateProgressChange(
            final RobustEstimator<RadialDistortion> robustEstimator, final float progress) {
        if (estimator.listener != null) {
            estimator.listener.onEstimateProgressChange(estimator, progress);
        }
    }

    @Override
    public double[] getQualityScores() {
        return qualityScores;
    }
}
