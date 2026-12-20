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

import com.irurueta.geometry.CoordinatesType;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.MSACRobustEstimatorListener;
import com.irurueta.numerical.robust.PROMedSRobustEstimatorListener;
import com.irurueta.numerical.robust.RobustEstimator;

import java.util.ArrayList;
import java.util.List;

/**
 * Listener of the robust estimators of numerical library used to triangulate a single 3D point.
 * A single implementation serves RANSAC, LMedS, MSAC, PROSAC and PROMedS, since the listener of PROMedS and MSAC
 * algorithms extend the listeners of the rest of algorithms. Properties that are not needed by an algorithm (i.e.
 * the threshold of LMedS or the quality scores of RANSAC) are ignored by it.
 * Events are forwarded to the listener of the public triangulator, which is reported as their source.
 */
class RobustSinglePoint3DTriangulatorInnerListener implements PROMedSRobustEstimatorListener<Point3D>,
        MSACRobustEstimatorListener<Point3D> {

    /**
     * Public triangulator that is notified of events and holds the data to be triangulated.
     */
    private final RobustSinglePoint3DTriangulator triangulator;

    /**
     * Threshold to determine whether views are inliers or not.
     */
    private final double threshold;

    /**
     * Quality scores corresponding to each view.
     */
    private final double[] qualityScores;

    /**
     * Point to be reused when computing residuals.
     */
    private final Point2D testPoint = Point2D.create(CoordinatesType.HOMOGENEOUS_COORDINATES);

    /**
     * Non-robust 3D point triangulator.
     */
    private final SinglePoint3DTriangulator nonRobustTriangulator;

    /**
     * Subset of 2D points.
     */
    private final List<Point2D> subsetPoints = new ArrayList<>();

    /**
     * Subset of cameras.
     */
    private final List<PinholeCamera> subsetCameras = new ArrayList<>();

    /**
     * Constructor.
     *
     * @param triangulator  public triangulator that is notified of events and holds the data to be triangulated.
     * @param threshold     threshold to determine whether views are inliers or not.
     * @param qualityScores quality scores corresponding to each view. This is only used by PROSAC and PROMedS and
     *                      can be null for other algorithms.
     */
    RobustSinglePoint3DTriangulatorInnerListener(
            final RobustSinglePoint3DTriangulator triangulator, final double threshold,
            final double[] qualityScores) {
        this.triangulator = triangulator;
        this.threshold = threshold;
        this.qualityScores = qualityScores;
        nonRobustTriangulator = SinglePoint3DTriangulator.create(
                triangulator.useHomogeneousSolution ? Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR
                        : Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);
    }

    @Override
    public double getThreshold() {
        return threshold;
    }

    @Override
    public int getTotalSamples() {
        return triangulator.points2D.size();
    }

    @Override
    public int getSubsetSize() {
        return RobustSinglePoint3DTriangulator.MIN_REQUIRED_VIEWS;
    }

    @Override
    public void estimatePreliminarSolutions(final int[] samplesIndices, final List<Point3D> solutions) {
        subsetPoints.clear();
        subsetPoints.add(triangulator.points2D.get(samplesIndices[0]));
        subsetPoints.add(triangulator.points2D.get(samplesIndices[1]));

        subsetCameras.clear();
        subsetCameras.add(triangulator.cameras.get(samplesIndices[0]));
        subsetCameras.add(triangulator.cameras.get(samplesIndices[1]));

        try {
            nonRobustTriangulator.setPointsAndCameras(subsetPoints, subsetCameras);
            final var triangulated = nonRobustTriangulator.triangulate();
            solutions.add(triangulated);
        } catch (final LockedException | NotReadyException | Point3DTriangulationException | RuntimeException ignored) {
            // if anything fails, no solution is added
        }
    }

    @Override
    public double computeResidual(final Point3D currentEstimation, final int i) {
        final var point2D = triangulator.points2D.get(i);
        final var camera = triangulator.cameras.get(i);

        // project estimated point with camera
        camera.project(currentEstimation, testPoint);

        // return distance of projected point respect to the original one
        // as a residual
        return testPoint.distanceTo(point2D);
    }

    @Override
    public boolean isReady() {
        return triangulator.isReady();
    }

    @Override
    public void onEstimateStart(final RobustEstimator<Point3D> robustEstimator) {
        if (triangulator.listener != null) {
            triangulator.listener.onTriangulateStart(triangulator);
        }
    }

    @Override
    public void onEstimateEnd(final RobustEstimator<Point3D> robustEstimator) {
        if (triangulator.listener != null) {
            triangulator.listener.onTriangulateEnd(triangulator);
        }
    }

    @Override
    public void onEstimateNextIteration(final RobustEstimator<Point3D> robustEstimator, final int iteration) {
        if (triangulator.listener != null) {
            triangulator.listener.onTriangulateNextIteration(triangulator, iteration);
        }
    }

    @Override
    public void onEstimateProgressChange(final RobustEstimator<Point3D> robustEstimator, final float progress) {
        if (triangulator.listener != null) {
            triangulator.listener.onTriangulateProgressChange(triangulator, progress);
        }
    }

    @Override
    public double[] getQualityScores() {
        return qualityScores;
    }
}
