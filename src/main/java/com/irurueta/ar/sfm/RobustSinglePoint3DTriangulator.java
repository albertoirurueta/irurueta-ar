/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.List;

/**
 * Abstract class for algorithms to robustly triangulate 3D points from matched
 * 2D points and their corresponding cameras on several views.
 * Robust estimators can be used to estimate a more precise triangulation when
 * there are more than 2 views where points have been matched.
 * Instances are not thread-safe: they are meant to be confined to a single thread.
 */
public abstract class RobustSinglePoint3DTriangulator
        extends RobustEstimatorBase<RobustSinglePoint3DTriangulatorListener> {

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.PROMEDS;

    /**
     * Minimum required number of views to triangulate 3D points.
     */
    public static final int MIN_REQUIRED_VIEWS = 2;

    /**
     * Indicates whether by default a solution to an homogeneous system of
     * equations should be found.
     */
    public static final boolean DEFAULT_USE_HOMOGENEOUS_SOLUTION = true;

    /**
     * Matched 2D points. Each point in the list is assumed to be projected by
     * the corresponding camera in the list.
     */
    protected List<Point2D> points2D;

    /**
     * List of cameras associated to the matched 2D point on the same position
     * as the camera on the list.
     */
    protected List<PinholeCamera> cameras;

    /**
     * Indicates whether a solution to an homogeneous system of equations should
     * be found. Typically, this should be true, since even points and cameras
     * at infinity can be used. If points are close and geometry is
     * well-defined, false can be used to solve an inhomogeneous system of equations
     * and obtain a slightly better accuracy.
     */
    protected boolean useHomogeneousSolution;

    /**
     * Constructor.
     */
    protected RobustSinglePoint3DTriangulator() {
        useHomogeneousSolution = DEFAULT_USE_HOMOGENEOUS_SOLUTION;
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     */
    protected RobustSinglePoint3DTriangulator(
            final RobustSinglePoint3DTriangulatorListener listener) {
        this();
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param points  Matched 2D points. Each point in the list is assumed to be
     *                projected by the corresponding camera in the list.
     * @param cameras List of cameras associated to the matched 2D point on the
     *                same position as the camera on the list.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  length or their length is less than 2 views, which is the minimum
     *                                  required to compute triangulation.
     */
    protected RobustSinglePoint3DTriangulator(final List<Point2D> points, final List<PinholeCamera> cameras) {
        this();
        internalSetPointsAndCameras(points, cameras);
    }

    /**
     * Constructor.
     *
     * @param points   Matched 2D points. Each point in the list is assumed to be
     *                 projected by the corresponding camera in the list.
     * @param cameras  List of cameras associated to the matched 2D point on the
     *                 same position as the camera on the list.
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or its progress significantly changes.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  length or their length is less than 2 views, which is the minimum
     *                                  required to compute triangulation.
     */
    protected RobustSinglePoint3DTriangulator(final List<Point2D> points,
                                              final List<PinholeCamera> cameras,
                                              final RobustSinglePoint3DTriangulatorListener listener) {
        this(points, cameras);
        this.listener = listener;
    }

    /**
     * Indicates whether a solution to an homogeneous system of equations should
     * be found. Typically, this should be true, since even points and cameras
     * at infinity can be used. If points are close and geometry is
     * well-defined, false can be used to solve an inhomogeneous system of equations
     * and obtain a slightly better accuracy.
     *
     * @return true if an homogeneous solution must be found (default value),
     * false otherwise.
     */
    public boolean isUseHomogeneousSolution() {
        return useHomogeneousSolution;
    }

    /**
     * Sets boolean indicating whether a solution to an homogeneous system of
     * equations should be found. Typically, this should be true, since even
     * points and cameras at infinity can be used. If points are close and
     * geometry is well-defined, false can be used to solve an inhomogeneous
     * system of equations and obtain a slightly better accuracy.
     *
     * @param useHomogeneousSolution true if an homogeneous solution will be
     *                               found, false if an inhomogeneous solution will be found instead.
     * @throws LockedException if this instance is locked.
     */
    public void setUseHomogeneousSolution(final boolean useHomogeneousSolution) throws LockedException {
        checkNotLocked();
        this.useHomogeneousSolution = useHomogeneousSolution;
    }

    /**
     * Sets list of matched 2D points for each view and their corresponding
     * newCameras used to project them.
     *
     * @param newPoints2D list of matched 2D points on each view. Each point in the
     *                 list is assumed to be projected by the corresponding camera in the list.
     * @param newCameras  newCameras for each view where 2D points are represented.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  length or their length is less than 2 views, which is the minimum
     *                                  required to compute triangulation.
     */
    public void setPointsAndCameras(final List<Point2D> newPoints2D, final List<PinholeCamera> newCameras)
            throws LockedException {
        checkNotLocked();
        internalSetPointsAndCameras(newPoints2D, newCameras);
    }

    /**
     * Returns list of matched 2D points on each view. Each point in the list is
     * assumed to be projected by the corresponding camera.
     *
     * @return list of matched 2D points on each view.
     */
    public List<Point2D> getPoints2D() {
        return points2D;
    }

    /**
     * Returns cameras for each view where 2D points are represented.
     *
     * @return cameras for each view where 2D points are represented.
     */
    public List<PinholeCamera> getCameras() {
        return cameras;
    }

    /**
     * Returns quality scores corresponding to each view.
     * The larger the score value the better the quality of the view measure.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @return quality scores corresponding to each view.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each view.
     * The larger the score value the better the quality of the view sample.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each view.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than MIN_REQUIRED_VIEWS (i.e. 2 views).
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }


    /**
     * Indicates whether this instance is ready to start the triangulation.
     * An instance is ready when both lists of 2D points and cameras are
     * provided, both lists have the same length and at least data for 2 views
     * is provided.
     *
     * @return true if this instance is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return SinglePoint3DTriangulator.areValidPointsAndCameras(points2D, cameras);
    }

    /**
     * Triangulates provided matched 2D points being projected by each
     * corresponding camera into a single 3D point.
     * At least 2 matched 2D points and their corresponding 2 cameras are
     * required to compute triangulation. If more views are provided, an
     * averaged solution can be found.
     *
     * @return computed triangulated 3D point.
     * @throws LockedException          if this instance is locked.
     * @throws NotReadyException        if lists of points and cameras don't have the
     *                                  same length or less than 2 views are provided.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract Point3D triangulate() throws LockedException, NotReadyException, RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    public abstract RobustEstimatorMethod getMethod();

    /**
     * Creates a robust single 3D point triangulator using provided robust
     * method.
     *
     * @param method method of a robust estimator algorithm to estimate the best
     *               triangulation.
     * @return an instance of a robust single 3D point triangulator.
     */
    public static RobustSinglePoint3DTriangulator create(final RobustEstimatorMethod method) {
        return switch (method) {
            case RANSAC -> new RANSACRobustSinglePoint3DTriangulator();
            case LMEDS -> new LMedSRobustSinglePoint3DTriangulator();
            case MSAC -> new MSACRobustSinglePoint3DTriangulator();
            case PROSAC -> new PROSACRobustSinglePoint3DTriangulator();
            default -> new PROMedSRobustSinglePoint3DTriangulator();
        };
    }

    /**
     * Creates a robust single 3D point triangulator using provided points,
     * cameras and robust method.
     *
     * @param points  matched 2D points. Each point in the list is assumed to
     *                be projected by the corresponding camera in the list.
     * @param cameras list of cameras associated to the matched 2D point on the
     *                same position as the camera on the list.
     * @param method  method of a robust estimator algorithm to estimate the best
     *                triangulation.
     * @return an instance of a robust single 3D point triangulator.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  length or their length is less than 2 views, which is the minimum
     *                                  required to compute triangulation.
     */
    public static RobustSinglePoint3DTriangulator create(
            final List<Point2D> points, final List<PinholeCamera> cameras, final RobustEstimatorMethod method) {
        return switch (method) {
            case RANSAC -> new RANSACRobustSinglePoint3DTriangulator(points, cameras);
            case LMEDS -> new LMedSRobustSinglePoint3DTriangulator(points, cameras);
            case MSAC -> new MSACRobustSinglePoint3DTriangulator(points, cameras);
            case PROSAC -> new PROSACRobustSinglePoint3DTriangulator(points, cameras);
            default -> new PROMedSRobustSinglePoint3DTriangulator(points, cameras);
        };
    }

    /**
     * Creates a robust single 3D point triangulator using provided points,
     * cameras and robust method.
     *
     * @param points        matched 2D points. Each point in the list is assumed to
     *                      be projected by the corresponding camera in the list.
     * @param cameras       list of cameras associated to the matched 2D point on the
     *                      same position as the camera on the list.
     * @param qualityScores quality scores corresponding to each point.
     * @param method        method of a robust estimator algorithm to estimate the best
     *                      triangulation.
     * @return an instance of a robust single 3D point triangulator.
     * @throws IllegalArgumentException if provided lists or quality scores
     *                                  don't have the same length or their length is less than 2 views,
     *                                  which is the minimum required to compute triangulation.
     */
    public static RobustSinglePoint3DTriangulator create(
            final List<Point2D> points, final List<PinholeCamera> cameras, final double[] qualityScores,
            final RobustEstimatorMethod method) {
        return switch (method) {
            case RANSAC -> new RANSACRobustSinglePoint3DTriangulator(points, cameras);
            case LMEDS -> new LMedSRobustSinglePoint3DTriangulator(points, cameras);
            case MSAC -> new MSACRobustSinglePoint3DTriangulator(points, cameras);
            case PROSAC -> new PROSACRobustSinglePoint3DTriangulator(points, cameras, qualityScores);
            default -> new PROMedSRobustSinglePoint3DTriangulator(points, cameras, qualityScores);
        };
    }

    /**
     * Creates a robust single 3D point triangulator using default robust
     * method.
     *
     * @return an instance of a robust single 3D point triangulator.
     */
    public static RobustSinglePoint3DTriangulator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a robust single 3D point triangulator using provided points,
     * cameras and default robust method.
     *
     * @param points  matched 2D points. Each point in the list is assumed to
     *                be projected by the corresponding camera in the list.
     * @param cameras list of cameras associated to the matched 2D point on the
     *                same position as the camera on the list.
     * @return an instance of a robust single 3D point triangulator.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  length or their length is less than 2 views, which is the minimum
     *                                  required to compute triangulation.
     */
    public static RobustSinglePoint3DTriangulator create(
            final List<Point2D> points, final List<PinholeCamera> cameras) {
        return create(points, cameras, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a robust single 3D point triangulator using provided points,
     * cameras and default robust method.
     *
     * @param points        matched 2D points. Each point in the list is assumed to
     *                      be projected by the corresponding camera in the list.
     * @param cameras       list of cameras associated to the matched 2D point on the
     *                      same position as the camera on the list.
     * @param qualityScores quality scores corresponding to each point.
     * @return an instance of a robust single 3D point triangulator.
     * @throws IllegalArgumentException if provided lists or quality scores
     *                                  don't have the same length or their length is less than 2 views,
     *                                  which is the minimum required to compute triangulation.
     */
    public static RobustSinglePoint3DTriangulator create(
            final List<Point2D> points, final List<PinholeCamera> cameras, final double[] qualityScores) {
        return create(points, cameras, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Internal method to sets list of matched 2D points for each view and their
     * corresponding newCameras used to project them.
     * This method does not check whether instance is locked.
     *
     * @param newPoints2D list of matched 2D points on each view. Each point in the
     *                 list is assumed to be projected by the corresponding camera in the list.
     * @param newCameras  newCameras for each view where 2D points are represented.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  length or their length is less than 2 views, which is the minimum
     *                                  required to compute triangulation.
     */
    private void internalSetPointsAndCameras(
            final List<Point2D> newPoints2D, final List<PinholeCamera> newCameras) {

        if (!SinglePoint3DTriangulator.areValidPointsAndCameras(newPoints2D, newCameras)) {
            throw new IllegalArgumentException();
        }

        this.points2D = newPoints2D;
        this.cameras = newCameras;
    }
}
