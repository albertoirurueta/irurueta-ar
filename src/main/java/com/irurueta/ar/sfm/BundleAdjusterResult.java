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

import com.irurueta.algebra.Matrix;

import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/**
 * Result of a bundle adjustment of cameras and 3D points.
 * <p>
 * Instances are immutable in the sense that their lists and sets cannot be modified. The cameras, points and samples
 * contained in them are mutable beans, which are not copied by this class.
 * <p>
 * <b>Errors.</b> The initial and final errors are root mean squares per coordinate, expressed in pixels, of the
 * differences between the 2D samples and the projections of their points, over the samples used by the last adjustment.
 * If {@code du(i)} and {@code dv(i)} are the horizontal and vertical differences of sample {@code i}, and {@code w(i)}
 * its weight, then the error is {@code sqrt(sum(w(i) * (du(i)^2 + dv(i)^2)) / (2 * sum(w(i))))}. The weight of a sample
 * is its quality score if quality scores are used, and 1 otherwise. The initial error is obtained with the initial
 * values of cameras and points, and the final error with the returned ones. Both are {@link Double#NaN} when there is
 * not enough data to run any adjustment.
 * <p>
 * <b>Undetermined elements.</b> Cameras and points that do not take part in the last adjustment are undetermined, and
 * keep their initial values. Points held by the caller are never reported as undetermined, nor are cameras held by the
 * caller when intrinsic parameters are fixed.
 * <p>
 * <b>Covariances.</b> Covariances are stored in the returned cameras and points. Each one is the inverse of the normal
 * matrix of the adjustment multiplied by the residual variance. The covariance of a point is a 3 x 3 matrix of its
 * inhomogeneous coordinates. The rows and columns of the covariance of a camera follow this order:
 * <ol>
 * <li>3 rotation increments: the rotation vector {@code d}, in radians, of the rotation {@code exp(d) R}, where
 * {@code R} is the rotation of the camera. Hence, they are rotations around the x, y and z axes of the camera
 * frame.</li>
 * <li>3 coordinates of the camera centre.</li>
 * <li>Only when intrinsic parameters are refined: horizontal focal length, vertical focal length, horizontal principal
 * point, vertical principal point and skewness.</li>
 * </ol>
 * Undetermined and held elements have no covariance, except for a held camera whose intrinsic parameters are refined,
 * which has one with zeros in its pose.
 * <p>
 * When the configuration requests the joint covariance of some points, it is returned by
 * {@link #getJointCovariance()}, whether the covariances of cameras and points are kept or not. It is a 3N x 3N matrix
 * for N requested points, whose rows and columns follow the order {@code x1, y1, z1, x2, ...} of the requested ids, and
 * it includes the residual variance.
 */
public final class BundleAdjusterResult {

    /**
     * Adjusted cameras, in the same order as the input.
     */
    private final List<EstimatedCamera> cameras;

    /**
     * Adjusted points, in the same order as the input.
     */
    private final List<ReconstructedPoint3D> points;

    /**
     * Input samples left out of the last adjustment as outliers.
     */
    private final List<Sample2D> outliers;

    /**
     * View ids of the cameras that could not be determined.
     */
    private final Set<Integer> undeterminedViewIds;

    /**
     * Positions of the points that could not be determined.
     */
    private final Set<Integer> undeterminedPoints;

    /**
     * Scalar values describing how the adjustment went.
     */
    private final Summary summary;

    /**
     * Joint covariance of the requested points, or null if it was not requested or is not available.
     */
    private final Matrix jointCovariance;

    /**
     * Constructor. Collections are copied, and their elements are not.
     * <p>
     * It allows callers implementing their own adjuster to create its results, which have no joint covariance.
     *
     * @param cameras             adjusted cameras, in the same order as the input.
     * @param points              adjusted points, in the same order as the input.
     * @param outliers            input samples left out of the last adjustment as outliers.
     * @param undeterminedViewIds view ids of the cameras that could not be determined.
     * @param undeterminedPoints  positions of the points that could not be determined.
     * @param converged           true if the adjustment converged.
     * @param initialError        root mean square error per coordinate, in pixels, of the initial values.
     * @param finalError          root mean square error per coordinate, in pixels, of the returned values.
     * @param numberOfPasses      number of passes over the samples done by the solver.
     * @param covarianceAvailable true if covariances of cameras and points are available.
     * @throws NullPointerException if any collection, or any element of the lists, is null.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public BundleAdjusterResult(
            final List<EstimatedCamera> cameras, final List<ReconstructedPoint3D> points,
            final List<Sample2D> outliers, final Set<Integer> undeterminedViewIds,
            final Set<Integer> undeterminedPoints, final boolean converged, final double initialError,
            final double finalError, final int numberOfPasses, final boolean covarianceAvailable) {
        this(cameras, points, outliers, undeterminedViewIds, undeterminedPoints, converged, initialError,
                finalError, numberOfPasses, covarianceAvailable, null);
    }

    /**
     * Constructor. Collections are copied, and their elements and the joint covariance are not.
     * <p>
     * It allows callers implementing their own adjuster to create its results with a joint covariance.
     *
     * @param cameras             adjusted cameras, in the same order as the input.
     * @param points              adjusted points, in the same order as the input.
     * @param outliers            input samples left out of the last adjustment as outliers.
     * @param undeterminedViewIds view ids of the cameras that could not be determined.
     * @param undeterminedPoints  positions of the points that could not be determined.
     * @param converged           true if the adjustment converged.
     * @param initialError        root mean square error per coordinate, in pixels, of the initial values.
     * @param finalError          root mean square error per coordinate, in pixels, of the returned values.
     * @param numberOfPasses      number of passes over the samples done by the solver.
     * @param covarianceAvailable true if covariances of cameras and points are available.
     * @param jointCovariance     joint covariance of the requested points, or null if it was not requested or is not
     *                            available.
     * @throws NullPointerException if any collection, or any element of the lists, is null.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public BundleAdjusterResult(
            final List<EstimatedCamera> cameras, final List<ReconstructedPoint3D> points,
            final List<Sample2D> outliers, final Set<Integer> undeterminedViewIds,
            final Set<Integer> undeterminedPoints, final boolean converged, final double initialError,
            final double finalError, final int numberOfPasses, final boolean covarianceAvailable,
            final Matrix jointCovariance) {
        this(cameras, points, outliers, undeterminedViewIds, undeterminedPoints,
                new Summary(converged, initialError, finalError, numberOfPasses, covarianceAvailable),
                jointCovariance);
    }

    /**
     * Constructor. Collections are copied, and their elements and the joint covariance are not.
     *
     * @param cameras             adjusted cameras, in the same order as the input.
     * @param points              adjusted points, in the same order as the input.
     * @param outliers            input samples left out of the last adjustment as outliers.
     * @param undeterminedViewIds view ids of the cameras that could not be determined.
     * @param undeterminedPoints  positions of the points that could not be determined.
     * @param summary             scalar values describing how the adjustment went.
     * @param jointCovariance     joint covariance of the requested points, or null.
     * @throws NullPointerException if any collection, or any element of the lists, is null.
     */
    BundleAdjusterResult(
            final List<EstimatedCamera> cameras, final List<ReconstructedPoint3D> points,
            final List<Sample2D> outliers, final Set<Integer> undeterminedViewIds,
            final Set<Integer> undeterminedPoints, final Summary summary, final Matrix jointCovariance) {
        this.cameras = List.copyOf(cameras);
        this.points = List.copyOf(points);
        this.outliers = List.copyOf(outliers);
        this.undeterminedViewIds = Collections.unmodifiableSet(new LinkedHashSet<>(undeterminedViewIds));
        this.undeterminedPoints = Collections.unmodifiableSet(new LinkedHashSet<>(undeterminedPoints));
        this.summary = summary;
        this.jointCovariance = jointCovariance;
    }

    /**
     * Gets the adjusted cameras, in the same order as the input. Cameras that could not be determined keep their initial
     * values.
     *
     * @return unmodifiable list of cameras.
     */
    public List<EstimatedCamera> getCameras() {
        return cameras;
    }

    /**
     * Gets the adjusted points, in the same order as the input. Points that could not be determined keep their initial
     * values.
     *
     * @return unmodifiable list of points.
     */
    public List<ReconstructedPoint3D> getPoints() {
        return points;
    }

    /**
     * Indicates whether the adjustment converged.
     *
     * @return true if it converged, false otherwise.
     */
    public boolean isConverged() {
        return summary.converged();
    }

    /**
     * Gets the root mean square error per coordinate, in pixels, of the initial cameras and points over the samples used
     * by the last adjustment, weighted if quality scores are used.
     *
     * @return initial error.
     */
    public double getInitialError() {
        return summary.initialError();
    }

    /**
     * Gets the root mean square error per coordinate, in pixels, of the returned cameras and points over the samples used
     * by the last adjustment, weighted if quality scores are used.
     *
     * @return final error.
     */
    public double getFinalError() {
        return summary.finalError();
    }

    /**
     * Gets the number of passes over the samples done by the solver to adjust cameras and points, without the ones
     * only needed to compute covariances.
     *
     * @return number of passes.
     */
    public int getNumberOfPasses() {
        return summary.numberOfPasses();
    }

    /**
     * Indicates whether covariances of the adjusted cameras and points are available.
     *
     * @return true if covariances are available, false otherwise.
     */
    public boolean isCovarianceAvailable() {
        return summary.covarianceAvailable();
    }

    /**
     * Gets the joint covariance of the points whose ids are set with
     * {@link BundleAdjusterConfiguration#setJointCovariancePointIds(List)}, as described in this class.
     *
     * @return a 3N x 3N matrix for N requested points, or null if it was not requested or is not available, which
     * happens when the adjustment does not converge, a requested point is undetermined or it cannot be computed.
     */
    public Matrix getJointCovariance() {
        return jointCovariance;
    }

    /**
     * Gets the input samples left out of the last adjustment as outliers.
     *
     * @return unmodifiable list of outliers, empty if there are none.
     */
    public List<Sample2D> getOutliers() {
        return outliers;
    }

    /**
     * Gets the view ids of the cameras that could not be determined.
     *
     * @return unmodifiable set of view ids, empty if all cameras were determined.
     */
    public Set<Integer> getUndeterminedViewIds() {
        return undeterminedViewIds;
    }

    /**
     * Gets the positions, within the input and {@link #getPoints()}, of the points that could not be determined.
     *
     * @return unmodifiable set of positions, empty if all points were determined.
     */
    public Set<Integer> getUndeterminedPoints() {
        return undeterminedPoints;
    }

    /**
     * Scalar values describing how an adjustment went.
     *
     * @param converged           true if the adjustment converged.
     * @param initialError        root mean square error per coordinate of the initial values.
     * @param finalError          root mean square error per coordinate of the returned values.
     * @param numberOfPasses      number of passes over the samples done by the solver.
     * @param covarianceAvailable true if covariances are available.
     */
    record Summary(boolean converged, double initialError, double finalError, int numberOfPasses,
                   boolean covarianceAvailable) {
    }
}
