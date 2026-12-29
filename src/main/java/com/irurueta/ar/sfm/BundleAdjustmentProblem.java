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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * Validated copy of the input of a bundle adjustment, keeping both the initial and the current values of
 * cameras and points.
 * <p>
 * Views are identified by their position in the list of cameras, and points by their position in the input, counted
 * along all groups. Only samples of positive weight are kept, and they are numbered consecutively, so that the samples
 * of a point are contiguous. The weight of a sample is its quality score if quality scores are used, and 1 otherwise.
 * <p>
 * Coordinates of points and samples are copied into inhomogeneous points of {@code irurueta-geometry}, and accessors
 * return copies of them.
 * <p>
 * The problem works in one of two modes, which give the same values:
 * <ul>
 * <li>In memory, all the groups of the input are read once, when the problem is created, and their points and samples
 * are kept.</li>
 * <li>By blocks, only the input points and the samples of one group are kept, and the accessors by sample, as well as
 * {@link #getSourcePoint(int)}, read the group of the requested element when it is another one. Going through samples
 * or points in increasing order reads each group once. The coordinates of the points and the position of the first
 * sample of each point are always kept.</li>
 * </ul>
 * The input is validated when the problem is created. A group that later does not have the same number of points and
 * samples is rejected with an {@link IllegalArgumentException}. If a group cannot be read again, accessors throw an
 * {@link UncheckedReconstructionException} with the exception of the input.
 * <p>
 * This class does not decide which elements take part in an adjustment. It is not thread safe, and the input objects
 * are not modified.
 */
final class BundleAdjustmentProblem {

    /**
     * Minimum number of views of an adjustment.
     */
    static final int MIN_VIEWS = 2;

    /**
     * Minimum number of views when each one has its own refined intrinsic parameters.
     */
    static final int MIN_VIEWS_PER_VIEW_INTRINSICS = 8;

    /**
     * Minimum number of samples of a point that is not held.
     */
    static final int MIN_SAMPLES_PER_POINT = 2;

    /**
     * Minimum number of samples of a held point.
     */
    static final int MIN_SAMPLES_PER_HELD_POINT = 1;

    /**
     * Minimum number of samples of different points of a view.
     */
    static final int MIN_SAMPLES_PER_VIEW = 6;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Number of coordinates of a 2D sample.
     */
    private static final int SAMPLE_SIZE = 2;

    /**
     * Two positions closer than this distance, relative to their distance to the origin (or absolute if they are closer
     * than 1 to it), are the same one.
     */
    private static final double SAME_POSITION_TOLERANCE = 1e-9;

    /**
     * Start of the messages of the errors of a group of the input.
     */
    private static final String GROUP = "group ";

    /**
     * Configuration of the adjustment.
     */
    private final BundleAdjusterConfiguration configuration;

    /**
     * Input of the problem, which is only read again by blocks.
     */
    private final BundleAdjusterInput input;

    /**
     * Indicates whether only the data of one group is kept.
     */
    private final boolean byBlocks;

    /**
     * Views, in the order of the input cameras.
     */
    private final AdjustedView[] views;

    /**
     * Indicates which views are held by the caller.
     */
    private final boolean[] heldViews;

    /**
     * Position of each view id.
     */
    private final Map<Integer, Integer> viewPositions;

    /**
     * Position of the first point of each group, followed by the number of points.
     */
    private final int[] groupFirstPoints;

    /**
     * Position of the first sample of each group, followed by the number of samples.
     */
    private final int[] groupFirstSamples;

    /**
     * Number of samples of each group that the input declares, including those of null weight.
     */
    private final int[] groupSizes;

    /**
     * Input points that are loaded, which are never modified.
     */
    private final ReconstructedPoint3D[] sourcePoints;

    /**
     * Indicates which points are held by the caller.
     */
    private final boolean[] heldPoints;

    /**
     * Position of each point whose joint covariance is requested, by id. A point has no position until it is read.
     */
    private final Map<String, Integer> jointCovariancePositions = new HashMap<>();

    /**
     * Positions of the points whose joint covariance is requested, in the order requested.
     */
    private final int[] jointCovariancePoints;

    /**
     * Initial inhomogeneous coordinates of all points.
     */
    private final InhomogeneousPoint3D[] initialPoints;

    /**
     * Current inhomogeneous coordinates of all points.
     */
    private final InhomogeneousPoint3D[] points;

    /**
     * Position of the first sample of each point, followed by the number of samples.
     */
    private final int[] pointStarts;

    /**
     * Input samples that are loaded, which are never modified.
     */
    private final Sample2D[] samples;

    /**
     * View of each loaded sample.
     */
    private final int[] sampleViews;

    /**
     * Point of each loaded sample.
     */
    private final int[] samplePoints;

    /**
     * Coordinates of the loaded samples.
     */
    private final InhomogeneousPoint2D[] observations;

    /**
     * Weight of each loaded sample.
     */
    private final double[] weights;

    /**
     * Reused point for a projection.
     */
    private final InhomogeneousPoint2D projection = new InhomogeneousPoint2D();

    /**
     * Reused point for the camera centre of a view.
     */
    private final InhomogeneousPoint3D centreBuffer = new InhomogeneousPoint3D();

    /**
     * Origin of coordinates, which is never modified.
     */
    private final InhomogeneousPoint3D worldOrigin = new InhomogeneousPoint3D();

    /**
     * Number of samples of positive weight.
     */
    private int numberOfSamples;

    /**
     * Position of the first loaded point.
     */
    private int loadedFirstPoint;

    /**
     * Position following the one of the last loaded point.
     */
    private int loadedEndPoint;

    /**
     * Position of the first loaded sample.
     */
    private int loadedFirstSample;

    /**
     * Position following the one of the last loaded sample.
     */
    private int loadedEndSample;

    /**
     * Reads and validates an input, keeping all its data in memory.
     *
     * @param input         cameras, points and samples to adjust.
     * @param configuration configuration of the adjustment.
     * @throws IllegalArgumentException if the input or the configuration are not valid for an adjustment.
     * @throws ReconstructionException  if the input cannot be read.
     */
    BundleAdjustmentProblem(final BundleAdjusterInput input, final BundleAdjusterConfiguration configuration)
            throws ReconstructionException {
        this(input, configuration, false);
    }

    /**
     * Reads and validates an input.
     *
     * @param input         cameras, points and samples to adjust.
     * @param configuration configuration of the adjustment.
     * @param byBlocks      true to keep only the data of one group, which requires the input to be read again when the
     *                      data of another group is needed, false to keep all the data.
     * @throws IllegalArgumentException if the input or the configuration are not valid for an adjustment.
     * @throws ReconstructionException  if the input cannot be read.
     */
    BundleAdjustmentProblem(final BundleAdjusterInput input, final BundleAdjusterConfiguration configuration,
                            final boolean byBlocks) throws ReconstructionException {
        this.input = input;
        this.configuration = configuration;
        this.byBlocks = byBlocks;
        if (configuration.isSkewnessRefined()
                && configuration.getIntrinsicsMode() != BundleAdjusterIntrinsicsMode.SHARED) {
            throw new IllegalArgumentException("skewness can only be refined with shared intrinsics");
        }

        final var cameras = input.getCameras();
        checkNumberOfViews(cameras);
        views = new AdjustedView[cameras.size()];
        heldViews = new boolean[views.length];
        viewPositions = readViews(cameras);

        final var numberOfGroups = input.getNumberOfGroups();
        groupFirstPoints = new int[numberOfGroups + 1];
        groupFirstSamples = new int[numberOfGroups + 1];
        groupSizes = new int[numberOfGroups];
        var pointCapacity = 0;
        var sampleCapacity = 0;
        for (var group = 0; group < numberOfGroups; group++) {
            final var groupPoints = input.getNumberOfPoints(group);
            groupSizes[group] = input.getNumberOfSamples(group);
            groupFirstPoints[group + 1] = groupFirstPoints[group] + groupPoints;
            pointCapacity = byBlocks ? Math.max(pointCapacity, groupPoints) : pointCapacity + groupPoints;
            sampleCapacity = byBlocks
                    ? Math.max(sampleCapacity, groupSizes[group]) : sampleCapacity + groupSizes[group];
        }
        final var numberOfPoints = groupFirstPoints[numberOfGroups];
        if (numberOfPoints == 0) {
            throw new IllegalArgumentException("there are no points");
        }

        sourcePoints = new ReconstructedPoint3D[pointCapacity];
        heldPoints = readHeldPoints(numberOfPoints);
        initialPoints = new InhomogeneousPoint3D[numberOfPoints];
        points = new InhomogeneousPoint3D[numberOfPoints];
        pointStarts = new int[numberOfPoints + 1];
        samples = new Sample2D[sampleCapacity];
        sampleViews = new int[sampleCapacity];
        samplePoints = new int[sampleCapacity];
        observations = new InhomogeneousPoint2D[sampleCapacity];
        weights = new double[sampleCapacity];
        configuration.getJointCovariancePointIds().forEach(id -> jointCovariancePositions.put(id, null));
        readGroups();
        jointCovariancePoints = findJointCovariancePoints();

        try {
            checkEnoughCoordinates();
        } catch (final UncheckedReconstructionException e) {
            throw e.getCause();
        }
    }

    /**
     * Gets the configuration of the adjustment.
     *
     * @return configuration.
     */
    BundleAdjusterConfiguration getConfiguration() {
        return configuration;
    }

    /**
     * Gets the number of views.
     *
     * @return number of views.
     */
    int getNumberOfViews() {
        return views.length;
    }

    /**
     * Gets a view, which holds the current state of a camera.
     *
     * @param view position of the view.
     * @return the view.
     */
    AdjustedView getView(final int view) {
        return views[view];
    }

    /**
     * Indicates whether a view is held by the caller.
     *
     * @param view position of the view.
     * @return true if it is held.
     */
    boolean isViewHeld(final int view) {
        return heldViews[view];
    }

    /**
     * Gets the number of points.
     *
     * @return number of points.
     */
    int getNumberOfPoints() {
        return heldPoints.length;
    }

    /**
     * Gets the points whose joint covariance is requested by the configuration.
     *
     * @return a new array with their positions, in the order requested, which is empty if nothing is requested. A
     * position is repeated if its id is.
     */
    int[] getJointCovariancePoints() {
        return jointCovariancePoints.clone();
    }

    /**
     * Gets an input point, to copy the data that an adjustment does not change. It must not be modified.
     *
     * @param point position of the point.
     * @return the input point.
     * @throws IllegalArgumentException       if the group of the point has to be read and has changed.
     * @throws UncheckedReconstructionException if the group of the point has to be read and it cannot.
     */
    ReconstructedPoint3D getSourcePoint(final int point) {
        if (point < loadedFirstPoint || point >= loadedEndPoint) {
            loadGroup(findGroup(groupFirstPoints, Objects.checkIndex(point, heldPoints.length)));
        }
        return sourcePoints[point - loadedFirstPoint];
    }

    /**
     * Indicates whether a point is held by the caller.
     *
     * @param point position of the point.
     * @return true if it is held.
     */
    boolean isPointHeld(final int point) {
        return heldPoints[point];
    }

    /**
     * Indicates whether a point cannot be determined because its coordinates are not finite, as happens with a point at
     * infinity.
     *
     * @param point position of the point.
     * @return true if it cannot be determined.
     */
    boolean isUndetermined(final int point) {
        return initialPoints[point].isAtInfinity();
    }

    /**
     * Gets the initial coordinates of a point.
     *
     * @param point position of the point.
     * @return a copy of the initial coordinates.
     */
    Point3D getInitialPoint(final int point) {
        return new InhomogeneousPoint3D(initialPoints[point]);
    }

    /**
     * Gets the current coordinates of a point.
     *
     * @param point position of the point.
     * @return a copy of the current coordinates.
     */
    Point3D getPoint(final int point) {
        return new InhomogeneousPoint3D(points[point]);
    }

    /**
     * Replaces the current coordinates of a point.
     *
     * @param point       position of the point.
     * @param coordinates new coordinates. They are copied.
     */
    void setPoint(final int point, final Point3D coordinates) {
        points[point].setInhomogeneousCoordinates(
                coordinates.getInhomX(), coordinates.getInhomY(), coordinates.getInhomZ());
    }

    /**
     * Restores the initial values of all cameras and points.
     */
    void reset() {
        Arrays.stream(views).forEach(AdjustedView::reset);
        for (var point = 0; point < points.length; point++) {
            setPoint(point, initialPoints[point]);
        }
    }

    /**
     * Gets the distance between the initial camera centres of two views.
     *
     * @param first  position of a view.
     * @param second position of another view.
     * @return distance between their initial centres.
     */
    double initialCentreDistance(final int first, final int second) {
        return centreDistance(first, second, true);
    }

    /**
     * Gets the distance between the current camera centres of two views.
     *
     * @param first  position of a view.
     * @param second position of another view.
     * @return distance between their current centres.
     */
    double currentCentreDistance(final int first, final int second) {
        return centreDistance(first, second, false);
    }

    /**
     * Scales the current camera centres and points around the current camera centre of a view, which keeps every
     * projection among the scaled elements. Views and points held by the caller are never moved.
     *
     * @param reference  position of the view whose centre does not move.
     * @param factor     factor applied to the distances to that centre.
     * @param keptViews  indicates which other views are not moved.
     * @param keptPoints indicates which other points are not moved.
     */
    void scaleAround(final int reference, final double factor, final boolean[] keptViews, final boolean[] keptPoints) {
        final var around = views[reference].getCenter();
        for (var view = 0; view < views.length; view++) {
            if (view != reference && !heldViews[view] && !keptViews[view]) {
                views[view].scaleCenter(around, factor);
            }
        }
        for (var point = 0; point < points.length; point++) {
            if (!heldPoints[point] && !keptPoints[point]) {
                for (var i = 0; i < POINT_SIZE; i++) {
                    final var origin = around.getInhomogeneousCoordinate(i);
                    final var coordinate = points[point].getInhomogeneousCoordinate(i);
                    points[point].setInhomogeneousCoordinate(i, origin + factor * (coordinate - origin));
                }
            }
        }
    }

    /**
     * Indicates whether only the data of one group is kept.
     *
     * @return true if the problem works by blocks.
     */
    boolean isByBlocks() {
        return byBlocks;
    }

    /**
     * Gets the number of groups of the input.
     *
     * @return number of groups.
     */
    int getNumberOfGroups() {
        return groupSizes.length;
    }

    /**
     * Gets the position of the first point of a group.
     *
     * @param group position of the group.
     * @return position of its first point.
     */
    int getGroupFirstPoint(final int group) {
        return groupFirstPoints[group];
    }

    /**
     * Gets the number of samples of positive weight.
     *
     * @return number of samples.
     */
    int getNumberOfSamples() {
        return numberOfSamples;
    }

    /**
     * Gets the position of the first sample of a point.
     *
     * @param point position of the point.
     * @return position of its first sample.
     */
    int getFirstSample(final int point) {
        return pointStarts[point];
    }

    /**
     * Gets the position following the one of the last sample of a point. It is equal to the position of the first
     * sample if the point has no samples.
     *
     * @param point position of the point.
     * @return end, exclusive, of the samples of the point.
     */
    int getEndSample(final int point) {
        return pointStarts[point + 1];
    }

    /**
     * Gets an input sample. It must not be modified.
     *
     * @param sample position of the sample.
     * @return the input sample.
     * @throws IllegalArgumentException       if the group of the sample has to be read and has changed.
     * @throws UncheckedReconstructionException if the group of the sample has to be read and it cannot.
     */
    Sample2D getSample(final int sample) {
        final var index = load(sample);
        return samples[index];
    }

    /**
     * Gets the view of a sample.
     *
     * @param sample position of the sample.
     * @return position of its view.
     * @throws IllegalArgumentException       if the group of the sample has to be read and has changed.
     * @throws UncheckedReconstructionException if the group of the sample has to be read and it cannot.
     */
    int getSampleView(final int sample) {
        final var index = load(sample);
        return sampleViews[index];
    }

    /**
     * Gets the point of a sample.
     *
     * @param sample position of the sample.
     * @return position of its point.
     * @throws IllegalArgumentException       if the group of the sample has to be read and has changed.
     * @throws UncheckedReconstructionException if the group of the sample has to be read and it cannot.
     */
    int getSamplePoint(final int sample) {
        final var index = load(sample);
        return samplePoints[index];
    }

    /**
     * Gets the coordinates of a sample.
     *
     * @param sample position of the sample.
     * @return a copy of its coordinates.
     * @throws IllegalArgumentException       if the group of the sample has to be read and has changed.
     * @throws UncheckedReconstructionException if the group of the sample has to be read and it cannot.
     */
    Point2D getObservation(final int sample) {
        final var index = load(sample);
        return new InhomogeneousPoint2D(observations[index]);
    }

    /**
     * Gets the weight of a sample.
     *
     * @param sample position of the sample.
     * @return its weight, greater than 0.
     * @throws IllegalArgumentException       if the group of the sample has to be read and has changed.
     * @throws UncheckedReconstructionException if the group of the sample has to be read and it cannot.
     */
    double getWeight(final int sample) {
        final var index = load(sample);
        return weights[index];
    }

    /**
     * Gets the distance, in pixels, between a sample and the projection of its point with the initial values.
     *
     * @param sample position of the sample.
     * @return the distance, or positive infinity if the projection is not finite.
     */
    double initialDistance(final int sample) {
        return Math.sqrt(squaredDistance(sample, true));
    }

    /**
     * Gets the distance, in pixels, between a sample and the projection of its point with the current values.
     *
     * @param sample position of the sample.
     * @return the distance, or positive infinity if the projection is not finite.
     */
    double currentDistance(final int sample) {
        return Math.sqrt(squaredDistance(sample, false));
    }

    /**
     * Gets the weighted sum of squared distances of some samples with the initial values.
     *
     * @param selected indicates which samples are added, with one element for each sample.
     * @return the weighted sum of squared distances.
     */
    double initialSumOfSquares(final boolean[] selected) {
        return sumOfSquares(selected, true);
    }

    /**
     * Gets the weighted sum of squared distances of some samples with the current values.
     *
     * @param selected indicates which samples are added, with one element for each sample.
     * @return the weighted sum of squared distances.
     */
    double currentSumOfSquares(final boolean[] selected) {
        return sumOfSquares(selected, false);
    }

    /**
     * Gets the root mean square error per coordinate of some samples with the initial values, as defined by
     * {@link BundleAdjusterResult}.
     *
     * @param selected indicates which samples are used, with one element for each sample.
     * @return the error, or 0 if no sample is selected.
     */
    double initialError(final boolean[] selected) {
        return error(selected, true);
    }

    /**
     * Gets the root mean square error per coordinate of some samples with the current values, as defined by
     * {@link BundleAdjusterResult}.
     *
     * @param selected indicates which samples are used, with one element for each sample.
     * @return the error, or 0 if no sample is selected.
     */
    double currentError(final boolean[] selected) {
        return error(selected, false);
    }

    /**
     * Gets the initial values of the intrinsic parameters shared by all views: the ones of the configuration if it has
     * them, or otherwise the average of the initial ones of the views that take part.
     *
     * @param takingPart indicates which views take part, with one element for each view.
     * @return new intrinsic parameters, not shared with the configuration or the views.
     * @throws IllegalArgumentException if they are not in the configuration and no view takes part.
     */
    PinholeCameraIntrinsicParameters initialSharedIntrinsics(final boolean[] takingPart) {
        final var given = configuration.getInitialIntrinsics();
        if (given != null) {
            return new PinholeCameraIntrinsicParameters(given);
        }

        var horizontalFocalLength = 0.0;
        var verticalFocalLength = 0.0;
        var horizontalPrincipalPoint = 0.0;
        var verticalPrincipalPoint = 0.0;
        var skewness = 0.0;
        var count = 0;
        for (var view = 0; view < views.length; view++) {
            if (takingPart[view]) {
                final var intrinsics = views[view].getInitialIntrinsics();
                horizontalFocalLength += intrinsics.getHorizontalFocalLength();
                verticalFocalLength += intrinsics.getVerticalFocalLength();
                horizontalPrincipalPoint += intrinsics.getHorizontalPrincipalPoint();
                verticalPrincipalPoint += intrinsics.getVerticalPrincipalPoint();
                skewness += intrinsics.getSkewness();
                count++;
            }
        }
        if (count == 0) {
            throw new IllegalArgumentException("at least one view must take part");
        }
        return new PinholeCameraIntrinsicParameters(horizontalFocalLength / count, verticalFocalLength / count,
                horizontalPrincipalPoint / count, verticalPrincipalPoint / count, skewness / count);
    }

    /**
     * Makes a view start from the shared intrinsic parameters. A skewness that is not refined is not shared, and the
     * view keeps its own one, unless the configuration provides the initial intrinsic parameters.
     *
     * @param view   position of the view.
     * @param shared shared intrinsic parameters. They are not modified.
     */
    void setSharedIntrinsics(final int view, final PinholeCameraIntrinsicParameters shared) {
        final var intrinsics = new PinholeCameraIntrinsicParameters(shared);
        if (!configuration.isSkewnessRefined() && configuration.getInitialIntrinsics() == null) {
            intrinsics.setSkewness(views[view].getIntrinsics().getSkewness());
        }
        views[view].setIntrinsics(intrinsics);
    }

    /**
     * Indicates whether two views have the same current camera centre.
     *
     * @param first  position of a view.
     * @param second position of another view.
     * @return true if both centres are the same one.
     */
    boolean isSameCentre(final int first, final int second) {
        return isCentre(first, views[second].getCenter());
    }

    /**
     * Indicates whether the current coordinates of a point are the current camera centre of a view.
     *
     * @param view  position of the view.
     * @param point position of the point.
     * @return true if the point is at the centre.
     */
    boolean isPointAtCentre(final int view, final int point) {
        return isCentre(view, points[point]);
    }

    /**
     * Indicates whether some held elements fix the scale, which happens with two held cameras with different centres,
     * or with a held camera and a held point away from its centre.
     *
     * @param viewsHeld  indicates which views are held, with one element for each view.
     * @param pointsHeld indicates which points are held, with one element for each point.
     * @return true if the scale is fixed.
     */
    boolean fixesScale(final boolean[] viewsHeld, final boolean[] pointsHeld) {
        var first = 0;
        while (first < viewsHeld.length && !viewsHeld[first]) {
            first++;
        }
        if (first == viewsHeld.length) {
            return false;
        }

        // any held camera with a different centre differs from the first held one
        for (var view = first + 1; view < viewsHeld.length; view++) {
            if (viewsHeld[view] && !isSameCentre(first, view)) {
                return true;
            }
        }
        for (var point = 0; point < pointsHeld.length; point++) {
            if (pointsHeld[point] && !isPointAtCentre(first, point)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Gets the number of intrinsic parameters shared by all views.
     *
     * @return 4, or 5 with skewness, when intrinsic parameters are shared, and 0 otherwise.
     */
    int getNumberOfSharedIntrinsics() {
        if (configuration.getIntrinsicsMode() != BundleAdjusterIntrinsicsMode.SHARED) {
            return 0;
        }
        return configuration.isSkewnessRefined()
                ? AdjustedView.NUM_INTRINSICS : AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS;
    }

    /**
     * Gets the number of intrinsic parameters that each view has on its own.
     *
     * @return 4 when intrinsic parameters are refined per view, and 0 otherwise.
     */
    int getNumberOfViewIntrinsics() {
        return configuration.getIntrinsicsMode() == BundleAdjusterIntrinsicsMode.PER_VIEW
                ? AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS : 0;
    }

    /**
     * Counts the parameters of an adjustment, as the solver does.
     *
     * @param freeViews   number of views with a free pose.
     * @param sphereViews number of views whose centre moves on a sphere.
     * @param allViews    number of views taking part, including the held ones.
     * @param allPoints   number of points taking part, including the held ones.
     * @return number of parameters.
     */
    int countParameters(final int freeViews, final int sphereViews, final int allViews, final int allPoints) {
        return AdjustedView.NUM_FREE_POSE_PARAMETERS * freeViews
                + AdjustedView.NUM_SPHERE_POSE_PARAMETERS * sphereViews
                + getNumberOfSharedIntrinsics()
                + getNumberOfViewIntrinsics() * allViews
                + POINT_SIZE * allPoints;
    }

    /**
     * Checks the number of views.
     *
     * @param cameras input cameras.
     * @throws IllegalArgumentException if there are not enough cameras.
     */
    private void checkNumberOfViews(final List<EstimatedCamera> cameras) {
        if (cameras == null || cameras.size() < MIN_VIEWS) {
            throw new IllegalArgumentException("at least 2 views are required");
        }
        if (configuration.getIntrinsicsMode() == BundleAdjusterIntrinsicsMode.PER_VIEW
                && cameras.size() < MIN_VIEWS_PER_VIEW_INTRINSICS) {
            throw new IllegalArgumentException("at least 8 views are required to refine intrinsics per view");
        }
    }

    /**
     * Reads the cameras.
     *
     * @param cameras input cameras.
     * @return position of each view id.
     * @throws IllegalArgumentException if a camera is not valid, a view id is repeated, or a held view is unknown.
     */
    private Map<Integer, Integer> readViews(final List<EstimatedCamera> cameras) {
        final var positions = new HashMap<Integer, Integer>();
        var view = 0;
        for (final var camera : cameras) {
            views[view] = new AdjustedView(camera);
            if (positions.put(views[view].getViewId(), view) != null) {
                throw new IllegalArgumentException("repeated view id: " + views[view].getViewId());
            }
            view++;
        }

        for (final var viewId : configuration.getHeldViewIds()) {
            final var position = positions.get(viewId);
            if (position == null) {
                throw new IllegalArgumentException("unknown held view: " + viewId);
            }
            heldViews[position] = true;
        }
        return positions;
    }

    /**
     * Gets which points are held by the caller.
     *
     * @param numberOfPoints number of points.
     * @return indicates which points are held.
     * @throws IllegalArgumentException if a held point is unknown.
     */
    private boolean[] readHeldPoints(final int numberOfPoints) {
        final var result = new boolean[numberOfPoints];
        for (final var point : configuration.getHeldPoints()) {
            if (point >= numberOfPoints) {
                throw new IllegalArgumentException("unknown held point: " + point);
            }
            result[point] = true;
        }
        return result;
    }

    /**
     * Gets the positions of the points whose joint covariance is requested, once all points have been read.
     *
     * @return the positions, in the order requested.
     * @throws IllegalArgumentException if an id is unknown or its point is held.
     */
    private int[] findJointCovariancePoints() {
        final var ids = configuration.getJointCovariancePointIds();
        final var result = new int[ids.size()];
        for (var i = 0; i < result.length; i++) {
            final var id = ids.get(i);
            final var position = jointCovariancePositions.get(id);
            if (position == null) {
                throw new IllegalArgumentException("unknown point of joint covariance: " + id);
            }
            if (heldPoints[position]) {
                throw new IllegalArgumentException("joint covariance of a held point: " + id);
            }
            result[i] = position;
        }
        return result;
    }

    /**
     * Reads the points and samples of all groups for the first time.
     *
     * @throws IllegalArgumentException if a group, a point or a sample is not valid.
     * @throws ReconstructionException  if a group cannot be read.
     */
    private void readGroups() throws ReconstructionException {
        var point = 0;
        for (var group = 0; group < groupSizes.length; group++) {
            final var data = readGroup(group);
            groupFirstSamples[group] = numberOfSamples;
            if (byBlocks) {
                loadedFirstPoint = point;
                loadedFirstSample = numberOfSamples;
            }

            for (var i = 0; i < data.points().size(); i++) {
                readPoint(point, data.points().get(i));
                for (final var sample : data.samples().get(i)) {
                    if (readSample(numberOfSamples, point, sample)) {
                        numberOfSamples++;
                    }
                }
                point++;
                pointStarts[point] = numberOfSamples;
            }
        }
        groupFirstSamples[groupSizes.length] = numberOfSamples;
        loadedEndPoint = point;
        loadedEndSample = numberOfSamples;
    }

    /**
     * Reads a group of the input, and checks that it has the declared number of points and samples.
     *
     * @param group position of the group.
     * @return the data of the group.
     * @throws IllegalArgumentException if the group does not have the declared sizes.
     * @throws ReconstructionException  if the group cannot be read.
     */
    private BundleAdjusterPointGroup readGroup(final int group) throws ReconstructionException {
        final var data = input.read(group);
        if (data == null || data.points().size() != groupFirstPoints[group + 1] - groupFirstPoints[group]
                || data.samples().stream().mapToInt(List::size).sum() != groupSizes[group]) {
            throw new IllegalArgumentException(
                    GROUP + group + " does not have the declared number of points and samples");
        }
        return data;
    }

    /**
     * Loads the points and samples of a group again, replacing those of the group that was loaded.
     *
     * @param group position of the group.
     * @throws IllegalArgumentException       if the group is not valid or has changed.
     * @throws UncheckedReconstructionException if the group cannot be read.
     */
    private void loadGroup(final int group) {
        // nothing is loaded until the whole group has been read
        loadedFirstPoint = 0;
        loadedEndPoint = 0;
        loadedFirstSample = 0;
        loadedEndSample = 0;

        final BundleAdjusterPointGroup data;
        try {
            data = readGroup(group);
        } catch (final ReconstructionException e) {
            throw new UncheckedReconstructionException(e);
        }

        final var firstPoint = groupFirstPoints[group];
        final var firstSample = groupFirstSamples[group];
        loadedFirstSample = firstSample;
        for (var i = 0; i < data.points().size(); i++) {
            final var point = firstPoint + i;
            sourcePoints[i] = data.points().get(i);
            var next = pointStarts[point];
            for (final var sample : data.samples().get(i)) {
                // there is room for all the declared samples, even if more than before have positive weight
                if (readSample(next, point, sample)) {
                    next++;
                }
            }
            if (next != pointStarts[point + 1]) {
                throw new IllegalArgumentException(GROUP + group + " has changed since it was first read");
            }
        }
        loadedFirstPoint = firstPoint;
        loadedEndPoint = groupFirstPoints[group + 1];
        loadedEndSample = groupFirstSamples[group + 1];
    }

    /**
     * Makes sure that a sample is loaded.
     *
     * @param sample position of the sample.
     * @return position of the sample in the arrays of the loaded samples.
     * @throws IllegalArgumentException       if the group of the sample has to be read and has changed.
     * @throws UncheckedReconstructionException if the group of the sample has to be read and it cannot.
     */
    private int load(final int sample) {
        if (sample < loadedFirstSample || sample >= loadedEndSample) {
            loadGroup(findGroup(groupFirstSamples, Objects.checkIndex(sample, numberOfSamples)));
        }
        return sample - loadedFirstSample;
    }

    /**
     * Reads a point for the first time.
     *
     * @param position position of the point.
     * @param source   input point.
     * @throws IllegalArgumentException if it has no coordinates, or a previous point has the same id and the joint
     *                                  covariance of that id is requested.
     */
    private void readPoint(final int position, final ReconstructedPoint3D source) {
        final var point = source.getPoint();
        if (point == null) {
            throw new IllegalArgumentException("point " + position + " has no coordinates");
        }

        final var id = source.getId();
        if (jointCovariancePositions.containsKey(id) && jointCovariancePositions.put(id, position) != null) {
            throw new IllegalArgumentException("several points have the id of joint covariance: " + id);
        }

        sourcePoints[position - loadedFirstPoint] = source;
        initialPoints[position] = new InhomogeneousPoint3D(point.getInhomX(), point.getInhomY(), point.getInhomZ());
        points[position] = new InhomogeneousPoint3D(initialPoints[position]);
    }

    /**
     * Reads a sample, which is kept only if its weight is positive.
     *
     * @param position position that the sample has if it is kept.
     * @param point    position of its point.
     * @param sample   input sample.
     * @return true if the sample has been kept.
     * @throws IllegalArgumentException if its view is unknown, or its coordinates or weight are not valid.
     */
    private boolean readSample(final int position, final int point, final Sample2D sample) {
        final var view = viewPositions.get(sample.getViewId());
        if (view == null) {
            throw new IllegalArgumentException("sample of an unknown view: " + sample.getViewId());
        }
        final var coordinates = sample.getPoint();
        if (coordinates == null || !Double.isFinite(coordinates.getInhomX())
                || !Double.isFinite(coordinates.getInhomY())) {
            throw new IllegalArgumentException("sample without finite coordinates");
        }
        final var weight = configuration.isQualityScoresUsed() ? sample.getQualityScore() : 1.0;
        if (!Double.isFinite(weight) || weight < 0.0) {
            throw new IllegalArgumentException("sample with a negative or non-finite weight: " + weight);
        }

        if (weight <= 0.0) {
            return false;
        }
        final var index = position - loadedFirstSample;
        samples[index] = sample;
        sampleViews[index] = view;
        samplePoints[index] = point;
        observations[index] = new InhomogeneousPoint2D(coordinates.getInhomX(), coordinates.getInhomY());
        weights[index] = weight;
        return true;
    }

    /**
     * Checks that there are more coordinates than parameters, counting only the points and the views that have enough
     * samples to take part, and the samples that join them. Views are held and moved on a sphere as the references of
     * an adjustment require. If fewer than 2 views have enough samples, all views and all samples of the counted points
     * are counted, since nothing can be adjusted anyway.
     *
     * @throws IllegalArgumentException if there are not more coordinates than parameters.
     */
    private void checkEnoughCoordinates() {
        final var countedPoints = new boolean[heldPoints.length];
        var numberOfPoints = 0;
        for (var point = 0; point < heldPoints.length; point++) {
            final var count = getEndSample(point) - getFirstSample(point);
            final var minimum = heldPoints[point] ? MIN_SAMPLES_PER_HELD_POINT : MIN_SAMPLES_PER_POINT;
            if (count >= minimum && !isUndetermined(point)) {
                countedPoints[point] = true;
                numberOfPoints++;
            }
        }

        final var countedViews = findViewsWithEnoughSamples(countedPoints);
        var numberOfViews = 0;
        for (final var counted : countedViews) {
            if (counted) {
                numberOfViews++;
            }
        }
        if (numberOfViews < MIN_VIEWS) {
            Arrays.fill(countedViews, true);
            numberOfViews = views.length;
        }

        var coordinates = 0;
        for (var sample = 0; sample < numberOfSamples; sample++) {
            if (countedViews[getSampleView(sample)] && countedPoints[getSamplePoint(sample)]) {
                coordinates += SAMPLE_SIZE;
            }
        }

        final var references = new boolean[views.length];
        var numberOfHeldViews = 0;
        var firstView = -1;
        for (var view = 0; view < views.length; view++) {
            if (countedViews[view]) {
                firstView = firstView < 0 ? view : firstView;
                references[view] = heldViews[view];
                if (heldViews[view]) {
                    numberOfHeldViews++;
                }
            }
        }
        if (numberOfHeldViews == 0) {
            references[firstView] = true;
            numberOfHeldViews = 1;
        }
        final var countedHeldPoints = new boolean[heldPoints.length];
        for (var point = 0; point < heldPoints.length; point++) {
            countedHeldPoints[point] = heldPoints[point] && countedPoints[point];
        }
        final var movingViews = numberOfViews - numberOfHeldViews;
        final var sphereViews = movingViews > 0 && !fixesScale(references, countedHeldPoints) ? 1 : 0;

        final var parameters = countParameters(movingViews - sphereViews, sphereViews, numberOfViews, numberOfPoints);
        if (coordinates <= parameters) {
            throw new IllegalArgumentException("there must be more coordinates than parameters, but there are "
                    + coordinates + " coordinates and " + parameters + " parameters");
        }
    }

    /**
     * Finds the views that have samples of enough different points to take part: 6, or 1 for a view held by the
     * caller whose own intrinsic parameters are not refined.
     *
     * @param countedPoints indicates which points have enough samples.
     * @return a new array indicating which views have enough samples.
     */
    private boolean[] findViewsWithEnoughSamples(final boolean[] countedPoints) {
        final var counts = new int[views.length];
        final var lastPoints = new int[views.length];
        Arrays.fill(lastPoints, -1);
        // samples of a point are contiguous, so remembering the last one counted is enough to count different points
        for (var sample = 0; sample < numberOfSamples; sample++) {
            final var view = getSampleView(sample);
            final var point = getSamplePoint(sample);
            if (countedPoints[point] && lastPoints[view] != point) {
                lastPoints[view] = point;
                counts[view]++;
            }
        }

        final var result = new boolean[views.length];
        for (var view = 0; view < views.length; view++) {
            final var needsOne = heldViews[view] && getNumberOfViewIntrinsics() == 0;
            result[view] = counts[view] >= (needsOne ? 1 : MIN_SAMPLES_PER_VIEW);
        }
        return result;
    }

    /**
     * Gets the distance between the camera centres of two views.
     *
     * @param first   position of a view.
     * @param second  position of another view.
     * @param initial true to use the initial centres, false to use the current ones.
     * @return distance between both centres.
     */
    private double centreDistance(final int first, final int second, final boolean initial) {
        if (initial) {
            return views[first].getInitialCenter().distanceTo(views[second].getInitialCenter());
        }
        return views[first].getCenter().distanceTo(views[second].getCenter());
    }

    /**
     * Gets the weighted sum of squared distances of some samples.
     *
     * @param selected indicates which samples are added.
     * @param initial  true to use the initial values, false to use the current ones.
     * @return the weighted sum of squared distances.
     */
    private double sumOfSquares(final boolean[] selected, final boolean initial) {
        var sum = 0.0;
        for (var sample = 0; sample < numberOfSamples; sample++) {
            if (selected[sample]) {
                sum += getWeight(sample) * squaredDistance(sample, initial);
            }
        }
        return sum;
    }

    /**
     * Gets the root mean square error per coordinate of some samples.
     *
     * @param selected indicates which samples are used.
     * @param initial  true to use the initial values, false to use the current ones.
     * @return the error, or 0 if no sample is selected.
     */
    private double error(final boolean[] selected, final boolean initial) {
        var sumOfWeights = 0.0;
        var sum = 0.0;
        // both sums are computed at once, so that samples are gone through only once
        for (var sample = 0; sample < numberOfSamples; sample++) {
            if (selected[sample]) {
                final var weight = getWeight(sample);
                sumOfWeights += weight;
                sum += weight * squaredDistance(sample, initial);
            }
        }
        if (sumOfWeights == 0.0) {
            return 0.0;
        }
        return Math.sqrt(sum / (SAMPLE_SIZE * sumOfWeights));
    }

    /**
     * Gets the squared distance between a sample and the projection of its point.
     *
     * @param sample  position of the sample.
     * @param initial true to use the initial values, false to use the current ones.
     * @return the squared distance, or positive infinity if the projection is not finite.
     */
    private double squaredDistance(final int sample, final boolean initial) {
        final var index = load(sample);
        final var view = views[sampleViews[index]];
        final boolean finite;
        if (initial) {
            finite = view.projectInitial(initialPoints[samplePoints[index]], projection);
        } else {
            finite = view.project(points[samplePoints[index]], projection);
        }
        if (!finite) {
            return Double.POSITIVE_INFINITY;
        }

        return projection.sqrDistanceTo(observations[index]);
    }

    /**
     * Indicates whether a position is the current camera centre of a view.
     *
     * @param view     position of the view.
     * @param position position to compare with.
     * @return true if both are the same one.
     */
    private boolean isCentre(final int view, final Point3D position) {
        views[view].getCenter(centreBuffer);
        final var scale = Math.max(1.0,
                Math.max(centreBuffer.distanceTo(worldOrigin), position.distanceTo(worldOrigin)));
        return centreBuffer.distanceTo(position) <= SAME_POSITION_TOLERANCE * scale;
    }

    /**
     * Finds the group of an element.
     *
     * @param starts   position of the first element of each group, followed by the number of elements.
     * @param position position of the element, which must exist.
     * @return position of the last group that does not start after the element.
     */
    private static int findGroup(final int[] starts, final int position) {
        var low = 0;
        var high = starts.length - 2;
        while (low < high) {
            final var middle = (low + high + 1) >>> 1;
            if (starts[middle] <= position) {
                low = middle;
            } else {
                high = middle - 1;
            }
        }
        return low;
    }

    /**
     * A {@link ReconstructionException} of the input found while reading it from a method that cannot throw it.
     */
    static final class UncheckedReconstructionException extends RuntimeException {

        /**
         * Exception of the input.
         */
        private final ReconstructionException exception;

        /**
         * Constructor.
         *
         * @param exception exception of the input.
         */
        private UncheckedReconstructionException(final ReconstructionException exception) {
            super(exception);
            this.exception = exception;
        }

        /**
         * Gets the exception of the input.
         *
         * @return the exception of the input.
         */
        @Override
        public synchronized ReconstructionException getCause() {
            return exception;
        }
    }
}
