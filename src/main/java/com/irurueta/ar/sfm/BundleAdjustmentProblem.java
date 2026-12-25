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

import com.irurueta.geometry.PinholeCameraIntrinsicParameters;

import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Validated copy, in arrays, of the input of a bundle adjustment, keeping both the initial and the current values of
 * cameras and points.
 * <p>
 * Views are identified by their position in the list of cameras, and points by their position in the input, counted
 * along all groups. Only samples of positive weight are kept, and they are numbered consecutively, so that the samples
 * of a point are contiguous. The weight of a sample is its quality score if quality scores are used, and 1 otherwise.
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
     * Configuration of the adjustment.
     */
    private final BundleAdjusterConfiguration configuration;

    /**
     * Views, in the order of the input cameras.
     */
    private final AdjustedView[] views;

    /**
     * Initial intrinsic parameters of all views, 5 for each one.
     */
    private final double[] initialIntrinsics;

    /**
     * Indicates which views are held by the caller.
     */
    private final boolean[] heldViews;

    /**
     * Input points, which are never modified.
     */
    private final ReconstructedPoint3D[] sourcePoints;

    /**
     * Indicates which points are held by the caller.
     */
    private final boolean[] heldPoints;

    /**
     * Initial inhomogeneous coordinates of all points.
     */
    private final double[] initialPoints;

    /**
     * Current inhomogeneous coordinates of all points.
     */
    private final double[] points;

    /**
     * Position of the first sample of each point, followed by the number of samples.
     */
    private final int[] pointStarts;

    /**
     * Input samples, which are never modified.
     */
    private final Sample2D[] samples;

    /**
     * View of each sample.
     */
    private final int[] sampleViews;

    /**
     * Point of each sample.
     */
    private final int[] samplePoints;

    /**
     * Coordinates of all samples.
     */
    private final double[] observations;

    /**
     * Weight of each sample.
     */
    private final double[] weights;

    /**
     * Reused coordinates of a point.
     */
    private final double[] pointBuffer = new double[POINT_SIZE];

    /**
     * Reused coordinates of a projection.
     */
    private final double[] projection = new double[SAMPLE_SIZE];

    /**
     * Number of samples of positive weight.
     */
    private int numberOfSamples;

    /**
     * Reads and validates an input.
     *
     * @param input         cameras, points and samples to adjust.
     * @param configuration configuration of the adjustment.
     * @throws IllegalArgumentException if the input or the configuration are not valid for an adjustment.
     * @throws ReconstructionException  if the input cannot be read.
     */
    BundleAdjustmentProblem(final BundleAdjusterInput input, final BundleAdjusterConfiguration configuration)
            throws ReconstructionException {
        this.configuration = configuration;
        if (configuration.isSkewnessRefined()
                && configuration.getIntrinsicsMode() != BundleAdjusterIntrinsicsMode.SHARED) {
            throw new IllegalArgumentException("skewness can only be refined with shared intrinsics");
        }

        final var cameras = input.getCameras();
        checkNumberOfViews(cameras);
        views = new AdjustedView[cameras.size()];
        initialIntrinsics = new double[AdjustedView.NUM_INTRINSICS * views.length];
        heldViews = new boolean[views.length];
        final var viewPositions = readViews(cameras);

        final var numberOfGroups = input.getNumberOfGroups();
        var numberOfPoints = 0;
        var capacity = 0;
        for (var group = 0; group < numberOfGroups; group++) {
            numberOfPoints += input.getNumberOfPoints(group);
            capacity += input.getNumberOfSamples(group);
        }
        if (numberOfPoints == 0) {
            throw new IllegalArgumentException("there are no points");
        }

        sourcePoints = new ReconstructedPoint3D[numberOfPoints];
        heldPoints = readHeldPoints(numberOfPoints);
        initialPoints = new double[POINT_SIZE * numberOfPoints];
        points = new double[POINT_SIZE * numberOfPoints];
        pointStarts = new int[numberOfPoints + 1];
        samples = new Sample2D[capacity];
        sampleViews = new int[capacity];
        samplePoints = new int[capacity];
        observations = new double[SAMPLE_SIZE * capacity];
        weights = new double[capacity];
        readGroups(input, viewPositions);

        checkEnoughCoordinates();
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
        return sourcePoints.length;
    }

    /**
     * Gets an input point, to copy the data that an adjustment does not change. It must not be modified.
     *
     * @param point position of the point.
     * @return the input point.
     */
    ReconstructedPoint3D getSourcePoint(final int point) {
        return sourcePoints[point];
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
        final var offset = POINT_SIZE * point;
        return !Double.isFinite(initialPoints[offset]) || !Double.isFinite(initialPoints[offset + 1])
                || !Double.isFinite(initialPoints[offset + 2]);
    }

    /**
     * Gets the initial inhomogeneous coordinates of a point.
     *
     * @param point  position of the point.
     * @param result array of length 3 where coordinates are stored.
     */
    void getInitialPoint(final int point, final double[] result) {
        System.arraycopy(initialPoints, POINT_SIZE * point, result, 0, POINT_SIZE);
    }

    /**
     * Gets the current inhomogeneous coordinates of a point.
     *
     * @param point  position of the point.
     * @param result array of length 3 where coordinates are stored.
     */
    void getPoint(final int point, final double[] result) {
        System.arraycopy(points, POINT_SIZE * point, result, 0, POINT_SIZE);
    }

    /**
     * Replaces the current inhomogeneous coordinates of a point.
     *
     * @param point       position of the point.
     * @param coordinates array of length 3 with the new coordinates.
     */
    void setPoint(final int point, final double[] coordinates) {
        System.arraycopy(coordinates, 0, points, POINT_SIZE * point, POINT_SIZE);
    }

    /**
     * Restores the initial values of all cameras and points.
     */
    void reset() {
        Arrays.stream(views).forEach(AdjustedView::reset);
        System.arraycopy(initialPoints, 0, points, 0, points.length);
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
        final var around = new double[POINT_SIZE];
        views[reference].getCenter(around);
        for (var view = 0; view < views.length; view++) {
            if (view != reference && !heldViews[view] && !keptViews[view]) {
                views[view].scaleCenter(around, factor);
            }
        }
        for (var point = 0; point < sourcePoints.length; point++) {
            if (!heldPoints[point] && !keptPoints[point]) {
                for (var i = 0; i < POINT_SIZE; i++) {
                    final var offset = POINT_SIZE * point + i;
                    points[offset] = around[i] + factor * (points[offset] - around[i]);
                }
            }
        }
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
     */
    Sample2D getSample(final int sample) {
        return samples[sample];
    }

    /**
     * Gets the view of a sample.
     *
     * @param sample position of the sample.
     * @return position of its view.
     */
    int getSampleView(final int sample) {
        return sampleViews[sample];
    }

    /**
     * Gets the point of a sample.
     *
     * @param sample position of the sample.
     * @return position of its point.
     */
    int getSamplePoint(final int sample) {
        return samplePoints[sample];
    }

    /**
     * Gets the coordinates of a sample.
     *
     * @param sample position of the sample.
     * @param result array of length 2 where coordinates are stored.
     */
    void getObservation(final int sample, final double[] result) {
        System.arraycopy(observations, SAMPLE_SIZE * sample, result, 0, SAMPLE_SIZE);
    }

    /**
     * Gets the weight of a sample.
     *
     * @param sample position of the sample.
     * @return its weight, greater than 0.
     */
    double getWeight(final int sample) {
        return weights[sample];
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
     * @param result     array of length 5 where horizontal and vertical focal length, horizontal and vertical principal
     *                   point and skewness are stored.
     * @throws IllegalArgumentException if they are not in the configuration and no view takes part.
     */
    void initialSharedIntrinsics(final boolean[] takingPart, final double[] result) {
        final var given = configuration.getInitialIntrinsics();
        if (given != null) {
            copy(given, result);
            return;
        }

        Arrays.fill(result, 0, AdjustedView.NUM_INTRINSICS, 0.0);
        var count = 0;
        for (var view = 0; view < views.length; view++) {
            if (takingPart[view]) {
                for (var i = 0; i < AdjustedView.NUM_INTRINSICS; i++) {
                    result[i] += initialIntrinsics[AdjustedView.NUM_INTRINSICS * view + i];
                }
                count++;
            }
        }
        if (count == 0) {
            throw new IllegalArgumentException("at least one view must take part");
        }
        for (var i = 0; i < AdjustedView.NUM_INTRINSICS; i++) {
            result[i] /= count;
        }
    }

    /**
     * Makes a view start from the shared intrinsic parameters. A skewness that is not refined is not shared, and the
     * view keeps its own one, unless the configuration provides the initial intrinsic parameters.
     *
     * @param view   position of the view.
     * @param shared array of length 5 with the shared intrinsic parameters.
     */
    void setSharedIntrinsics(final int view, final double[] shared) {
        final var intrinsics = shared.clone();
        if (!configuration.isSkewnessRefined() && configuration.getInitialIntrinsics() == null) {
            final var own = new double[AdjustedView.NUM_INTRINSICS];
            views[view].getIntrinsics(own);
            intrinsics[AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS] =
                    own[AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS];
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
        final var centre = new double[POINT_SIZE];
        views[second].getCenter(centre);
        return isCentre(first, centre);
    }

    /**
     * Indicates whether the current coordinates of a point are the current camera centre of a view.
     *
     * @param view  position of the view.
     * @param point position of the point.
     * @return true if the point is at the centre.
     */
    boolean isPointAtCentre(final int view, final int point) {
        getPoint(point, pointBuffer);
        return isCentre(view, pointBuffer);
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
            final var intrinsics = new double[AdjustedView.NUM_INTRINSICS];
            views[view].getIntrinsics(intrinsics);
            System.arraycopy(intrinsics, 0, initialIntrinsics, AdjustedView.NUM_INTRINSICS * view,
                    AdjustedView.NUM_INTRINSICS);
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
     * Reads the points and samples of all groups.
     *
     * @param input         input to read.
     * @param viewPositions position of each view id.
     * @throws IllegalArgumentException if a group, a point or a sample is not valid.
     * @throws ReconstructionException  if a group cannot be read.
     */
    private void readGroups(final BundleAdjusterInput input, final Map<Integer, Integer> viewPositions)
            throws ReconstructionException {
        final var numberOfGroups = input.getNumberOfGroups();
        var point = 0;
        for (var group = 0; group < numberOfGroups; group++) {
            final var data = input.read(group);
            if (data == null || data.points().size() != input.getNumberOfPoints(group)
                    || data.samples().stream().mapToInt(List::size).sum() != input.getNumberOfSamples(group)) {
                throw new IllegalArgumentException(
                        "group " + group + " does not have the declared number of points and samples");
            }

            for (var i = 0; i < data.points().size(); i++) {
                readPoint(point, data.points().get(i));
                for (final var sample : data.samples().get(i)) {
                    readSample(point, sample, viewPositions);
                }
                point++;
                pointStarts[point] = numberOfSamples;
            }
        }
    }

    /**
     * Reads a point.
     *
     * @param position position of the point.
     * @param source   input point.
     * @throws IllegalArgumentException if it has no coordinates.
     */
    private void readPoint(final int position, final ReconstructedPoint3D source) {
        final var point = source.getPoint();
        if (point == null) {
            throw new IllegalArgumentException("point " + position + " has no coordinates");
        }

        sourcePoints[position] = source;
        final var offset = POINT_SIZE * position;
        initialPoints[offset] = point.getInhomX();
        initialPoints[offset + 1] = point.getInhomY();
        initialPoints[offset + 2] = point.getInhomZ();
        System.arraycopy(initialPoints, offset, points, offset, POINT_SIZE);
    }

    /**
     * Reads a sample, which is kept only if its weight is positive.
     *
     * @param point         position of its point.
     * @param sample        input sample.
     * @param viewPositions position of each view id.
     * @throws IllegalArgumentException if its view is unknown, or its coordinates or weight are not valid.
     */
    private void readSample(final int point, final Sample2D sample, final Map<Integer, Integer> viewPositions) {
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

        if (weight > 0.0) {
            samples[numberOfSamples] = sample;
            sampleViews[numberOfSamples] = view;
            samplePoints[numberOfSamples] = point;
            observations[SAMPLE_SIZE * numberOfSamples] = coordinates.getInhomX();
            observations[SAMPLE_SIZE * numberOfSamples + 1] = coordinates.getInhomY();
            weights[numberOfSamples] = weight;
            numberOfSamples++;
        }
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
        final var countedPoints = new boolean[sourcePoints.length];
        var numberOfPoints = 0;
        for (var point = 0; point < sourcePoints.length; point++) {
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
            if (countedViews[sampleViews[sample]] && countedPoints[samplePoints[sample]]) {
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
            final var view = sampleViews[sample];
            final var point = samplePoints[sample];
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
        final var firstCentre = new double[POINT_SIZE];
        final var secondCentre = new double[POINT_SIZE];
        if (initial) {
            views[first].getInitialCenter(firstCentre);
            views[second].getInitialCenter(secondCentre);
        } else {
            views[first].getCenter(firstCentre);
            views[second].getCenter(secondCentre);
        }

        var squaredDistance = 0.0;
        for (var i = 0; i < POINT_SIZE; i++) {
            final var difference = firstCentre[i] - secondCentre[i];
            squaredDistance += difference * difference;
        }
        return Math.sqrt(squaredDistance);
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
                sum += weights[sample] * squaredDistance(sample, initial);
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
        for (var sample = 0; sample < numberOfSamples; sample++) {
            if (selected[sample]) {
                sumOfWeights += weights[sample];
            }
        }
        if (sumOfWeights == 0.0) {
            return 0.0;
        }
        return Math.sqrt(sumOfSquares(selected, initial) / (SAMPLE_SIZE * sumOfWeights));
    }

    /**
     * Gets the squared distance between a sample and the projection of its point.
     *
     * @param sample  position of the sample.
     * @param initial true to use the initial values, false to use the current ones.
     * @return the squared distance, or positive infinity if the projection is not finite.
     */
    private double squaredDistance(final int sample, final boolean initial) {
        final var view = views[sampleViews[sample]];
        final boolean finite;
        if (initial) {
            getInitialPoint(samplePoints[sample], pointBuffer);
            finite = view.projectInitial(pointBuffer, projection);
        } else {
            getPoint(samplePoints[sample], pointBuffer);
            finite = view.project(pointBuffer, projection);
        }
        if (!finite) {
            return Double.POSITIVE_INFINITY;
        }

        final var du = projection[0] - observations[SAMPLE_SIZE * sample];
        final var dv = projection[1] - observations[SAMPLE_SIZE * sample + 1];
        return du * du + dv * dv;
    }

    /**
     * Indicates whether a position is the current camera centre of a view.
     *
     * @param view     position of the view.
     * @param position inhomogeneous coordinates to compare with.
     * @return true if both are the same one.
     */
    private boolean isCentre(final int view, final double[] position) {
        final var centre = new double[POINT_SIZE];
        views[view].getCenter(centre);

        var squaredDistance = 0.0;
        var squaredCentreNorm = 0.0;
        var squaredPositionNorm = 0.0;
        for (var i = 0; i < POINT_SIZE; i++) {
            final var difference = centre[i] - position[i];
            squaredDistance += difference * difference;
            squaredCentreNorm += centre[i] * centre[i];
            squaredPositionNorm += position[i] * position[i];
        }
        final var scale = Math.max(1.0, Math.sqrt(Math.max(squaredCentreNorm, squaredPositionNorm)));
        return Math.sqrt(squaredDistance) <= SAME_POSITION_TOLERANCE * scale;
    }

    /**
     * Copies intrinsic parameters into an array.
     *
     * @param intrinsics parameters to copy.
     * @param result     array of length 5 where they are stored.
     */
    private static void copy(final PinholeCameraIntrinsicParameters intrinsics, final double[] result) {
        final var values = new double[]{intrinsics.getHorizontalFocalLength(), intrinsics.getVerticalFocalLength(),
                intrinsics.getHorizontalPrincipalPoint(), intrinsics.getVerticalPrincipalPoint(),
                intrinsics.getSkewness()};
        System.arraycopy(values, 0, result, 0, values.length);
    }
}
