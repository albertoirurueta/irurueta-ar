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

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;

import java.util.Arrays;

/**
 * Chooses the views, points and samples of a {@link BundleAdjustmentProblem} that can take part in an adjustment, and
 * the references that keep its position, orientation and scale. The current state of cameras and points is used.
 * <p>
 * A sample is usable if it is not excluded and the projection of its point is finite. Elements are removed until
 * nothing changes: a view needs {@value #MIN_SAMPLES_PER_VIEW} usable samples of different points that take part, and a
 * point needs 2 usable samples in views that take part whose rays, from the camera centres to the point, are not on the
 * same line (the angle between both lines is over {@value #MIN_PARALLAX} radians). Held elements need less data: a held
 * point needs 1 usable sample and no parallax, and a view held by the caller needs 1 usable sample unless its own
 * intrinsic parameters are refined.
 * <p>
 * Views and points connected through shared points form a group. The reference group is the one of the first held
 * view that takes part, or else of the first held point, or else of the first view. Any other group only takes part if
 * it has a held view and another held element that fixes its scale (a second held view with a different centre, or a
 * held point away from the centre of the held view), since nothing else would keep its scale.
 * <p>
 * The first held view of the reference group, or its first view if none is held, has its pose held. If the held
 * elements of the reference group do not fix its scale, the next view of that group (in input order, starting again
 * after the last one) whose centre is not the one of that reference keeps its distance to it. That distance is the one
 * between their initial centres: if a later adjustment needs another pair of views, the current centres and points are
 * first scaled around the reference so that the new pair has its initial distance.
 */
final class ParticipationSelector {

    /**
     * Minimum number of samples of different points of a view.
     */
    static final int MIN_SAMPLES_PER_VIEW = BundleAdjustmentProblem.MIN_SAMPLES_PER_VIEW;

    /**
     * Minimum angle, in radians, between two of the rays of a point that is not held.
     */
    static final double MIN_PARALLAX = 1e-3;

    /**
     * Relative difference between two distances below which they have the same scale.
     */
    private static final double SAME_SCALE_TOLERANCE = 1e-12;

    /**
     * Value used when there is no view or point.
     */
    private static final int NONE = -1;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Number of coordinates of a 2D sample.
     */
    private static final int SAMPLE_SIZE = 2;

    /**
     * Problem whose elements are selected.
     */
    private final BundleAdjustmentProblem problem;

    /**
     * Reused point for the camera centre of a view.
     */
    private final InhomogeneousPoint3D centre = new InhomogeneousPoint3D();

    /**
     * Constructor.
     *
     * @param problem problem whose elements are selected.
     */
    ParticipationSelector(final BundleAdjustmentProblem problem) {
        this.problem = problem;
    }

    /**
     * Selects the elements that take part in an adjustment. If there is enough data, all views of the problem are also
     * configured with the common parameters of the solver: first the shared intrinsic parameters, and then, for each
     * view that takes part, its pose parameters followed by its own intrinsic parameters. Views that do not take part
     * are held and have no parameters. If there is not enough data, views are not modified.
     * <p>
     * There is not enough data if fewer than 2 views take part (which also covers having no points), if no view can
     * keep the scale, if fewer than 8 views take part with intrinsic parameters per view, or if there are not more
     * coordinates than parameters.
     *
     * @param excludedSamples indicates which samples are excluded, with one element for each sample of the problem.
     * @return the selection.
     * @throws IllegalArgumentException if the array is null or does not have one element for each sample.
     */
    Selection select(final boolean[] excludedSamples) {
        if (excludedSamples == null || excludedSamples.length != problem.getNumberOfSamples()) {
            throw new IllegalArgumentException("there must be one element for each sample");
        }

        final var usable = findUsableSamples(excludedSamples);
        final var views = new boolean[problem.getNumberOfViews()];
        Arrays.fill(views, true);
        final var points = new boolean[problem.getNumberOfPoints()];
        for (var point = 0; point < points.length; point++) {
            points[point] = !problem.isUndetermined(point);
        }

        removeUnderDetermined(usable, views, points);
        final var inReference = removeDisconnected(usable, views, points);

        return chooseReferences(usable, views, points, inReference);
    }

    /**
     * Finds the samples that are not excluded and have a finite projection.
     *
     * @param excludedSamples indicates which samples are excluded.
     * @return indicates which samples are usable.
     */
    private boolean[] findUsableSamples(final boolean[] excludedSamples) {
        final var result = new boolean[excludedSamples.length];
        for (var sample = 0; sample < result.length; sample++) {
            result[sample] = !excludedSamples[sample] && Double.isFinite(problem.currentDistance(sample));
        }
        return result;
    }

    /**
     * Removes points and views without enough data until nothing changes.
     *
     * @param usable indicates which samples are usable.
     * @param views  indicates which views take part, and is updated.
     * @param points indicates which points take part, and is updated.
     */
    private void removeUnderDetermined(final boolean[] usable, final boolean[] views, final boolean[] points) {
        boolean changed;
        do {
            final var removedPoints = removePoints(usable, views, points);
            final var removedViews = removeViews(usable, views, points);
            changed = removedPoints || removedViews;
        } while (changed);
    }

    /**
     * Removes the points without enough data.
     *
     * @param usable indicates which samples are usable.
     * @param views  indicates which views take part.
     * @param points indicates which points take part, and is updated.
     * @return true if some point has been removed.
     */
    private boolean removePoints(final boolean[] usable, final boolean[] views, final boolean[] points) {
        var removed = false;
        for (var point = 0; point < points.length; point++) {
            if (points[point] && !isDetermined(point, usable, views)) {
                points[point] = false;
                removed = true;
            }
        }
        return removed;
    }

    /**
     * Indicates whether a point has enough data.
     *
     * @param point  position of the point.
     * @param usable indicates which samples are usable.
     * @param views  indicates which views take part.
     * @return true if it has enough data.
     */
    private boolean isDetermined(final int point, final boolean[] usable, final boolean[] views) {
        final var end = problem.getEndSample(point);
        var count = 0;
        for (var sample = problem.getFirstSample(point); sample < end; sample++) {
            if (usable[sample] && views[problem.getSampleView(sample)]) {
                count++;
            }
        }
        if (problem.isPointHeld(point)) {
            return count >= BundleAdjustmentProblem.MIN_SAMPLES_PER_HELD_POINT;
        }
        return count >= BundleAdjustmentProblem.MIN_SAMPLES_PER_POINT && hasParallax(point, usable, views);
    }

    /**
     * Indicates whether two rays of a point are not on the same line.
     *
     * @param point  position of the point.
     * @param usable indicates which samples are usable.
     * @param views  indicates which views take part.
     * @return true if the point has enough parallax.
     */
    private boolean hasParallax(final int point, final boolean[] usable, final boolean[] views) {
        final var first = problem.getFirstSample(point);
        final var end = problem.getEndSample(point);
        final var coordinates = problem.getPoint(point);
        final var ray = new double[POINT_SIZE];
        final var other = new double[POINT_SIZE];
        for (var sample = first + 1; sample < end; sample++) {
            if (!computeRay(sample, coordinates, usable, views, ray)) {
                continue;
            }
            for (var previous = first; previous < sample; previous++) {
                if (computeRay(previous, coordinates, usable, views, other) && angle(ray, other) > MIN_PARALLAX) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Computes the ray from the camera centre of a sample to its point.
     *
     * @param sample      position of the sample.
     * @param coordinates coordinates of the point.
     * @param usable      indicates which samples are usable.
     * @param views       indicates which views take part.
     * @param ray         array of length 3 where the ray is stored.
     * @return false if the sample cannot be used or the camera centre is the point itself.
     */
    private boolean computeRay(
            final int sample, final Point3D coordinates, final boolean[] usable, final boolean[] views,
            final double[] ray) {
        final var view = problem.getSampleView(sample);
        if (!usable[sample] || !views[view] || problem.isPointAtCentre(view, problem.getSamplePoint(sample))) {
            return false;
        }

        problem.getView(view).getCenter(centre);
        for (var i = 0; i < POINT_SIZE; i++) {
            ray[i] = coordinates.getInhomogeneousCoordinate(i) - centre.getInhomogeneousCoordinate(i);
        }
        return true;
    }

    /**
     * Removes the views without enough data.
     *
     * @param usable indicates which samples are usable.
     * @param views  indicates which views take part, and is updated.
     * @param points indicates which points take part.
     * @return true if some view has been removed.
     */
    private boolean removeViews(final boolean[] usable, final boolean[] views, final boolean[] points) {
        final var counts = new int[views.length];
        final var lastPoints = new int[views.length];
        Arrays.fill(lastPoints, NONE);
        // samples of a point are contiguous, so remembering the last one counted is enough to count different points
        for (var sample = 0; sample < usable.length; sample++) {
            final var view = problem.getSampleView(sample);
            final var point = problem.getSamplePoint(sample);
            if (usable[sample] && points[point] && lastPoints[view] != point) {
                lastPoints[view] = point;
                counts[view]++;
            }
        }

        var removed = false;
        for (var view = 0; view < views.length; view++) {
            final var needsOne = problem.isViewHeld(view) && problem.getNumberOfViewIntrinsics() == 0;
            final var minimum = needsOne ? 1 : MIN_SAMPLES_PER_VIEW;
            if (views[view] && counts[view] < minimum) {
                views[view] = false;
                removed = true;
            }
        }
        return removed;
    }

    /**
     * Removes the views and points of the groups that cannot take part. A group is a set of views and points connected
     * through shared points. The reference group always takes part, and any other group only does if its own held
     * elements fix its scale.
     *
     * @param usable indicates which samples are usable.
     * @param views  indicates which views take part, and is updated.
     * @param points indicates which points take part, and is updated.
     * @return which views, followed by which points, belong to the reference group.
     */
    private boolean[] removeDisconnected(final boolean[] usable, final boolean[] views, final boolean[] points) {
        // nodes are the views followed by the points
        final var parents = new int[views.length + points.length];
        Arrays.setAll(parents, i -> i);
        for (var sample = 0; sample < usable.length; sample++) {
            final var view = problem.getSampleView(sample);
            final var point = problem.getSamplePoint(sample);
            if (usable[sample] && views[view] && points[point]) {
                union(parents, view, views.length + point);
            }
        }

        final var inReference = new boolean[parents.length];
        final var reference = findReferenceNode(views, points);
        if (reference == NONE) {
            // no view takes part, hence neither does any point
            return inReference;
        }

        final var referenceRoot = find(parents, reference);
        final var keptRoots = new boolean[parents.length];
        keptRoots[referenceRoot] = true;
        final var examinedRoots = new boolean[parents.length];
        examinedRoots[referenceRoot] = true;
        for (var view = 0; view < views.length; view++) {
            final var root = find(parents, view);
            if (views[view] && problem.isViewHeld(view) && !examinedRoots[root]) {
                examinedRoots[root] = true;
                keptRoots[root] = fixesOwnScale(parents, root, views, points);
            }
        }

        for (var node = 0; node < parents.length; node++) {
            final var root = find(parents, node);
            inReference[node] = root == referenceRoot;
            if (node < views.length) {
                views[node] = views[node] && keptRoots[root];
            } else {
                points[node - views.length] = points[node - views.length] && keptRoots[root];
            }
        }
        return inReference;
    }

    /**
     * Finds the element whose group is the reference: the first held view that takes part, or else the first held
     * point that takes part, or else the first view that takes part.
     *
     * @param views  indicates which views take part.
     * @param points indicates which points take part.
     * @return node of the element, or {@link #NONE} if no view takes part.
     */
    private int findReferenceNode(final boolean[] views, final boolean[] points) {
        for (var view = 0; view < views.length; view++) {
            if (views[view] && problem.isViewHeld(view)) {
                return view;
            }
        }
        for (var point = 0; point < points.length; point++) {
            if (points[point] && problem.isPointHeld(point)) {
                return views.length + point;
            }
        }
        return firstTrue(views);
    }

    /**
     * Indicates whether the held elements of a group fix its position, orientation and scale by themselves.
     *
     * @param parents union-find forest of views followed by points.
     * @param root    root of the group.
     * @param views   indicates which views take part.
     * @param points  indicates which points take part.
     * @return true if the group has a held view and another held element that fixes the scale with it.
     */
    private boolean fixesOwnScale(
            final int[] parents, final int root, final boolean[] views, final boolean[] points) {
        final var viewsHeld = new boolean[views.length];
        for (var view = 0; view < views.length; view++) {
            viewsHeld[view] = views[view] && problem.isViewHeld(view) && find(parents, view) == root;
        }
        final var pointsHeld = new boolean[points.length];
        for (var point = 0; point < points.length; point++) {
            pointsHeld[point] = points[point] && problem.isPointHeld(point)
                    && find(parents, views.length + point) == root;
        }
        return problem.fixesScale(viewsHeld, pointsHeld);
    }

    /**
     * Chooses the references, checks that there is enough data and, if so, configures the views.
     *
     * @param usable      indicates which samples are usable.
     * @param views       indicates which views take part.
     * @param points      indicates which points take part.
     * @param inReference indicates which views, followed by which points, belong to the reference group.
     * @return the selection.
     */
    private Selection chooseReferences(
            final boolean[] usable, final boolean[] views, final boolean[] points, final boolean[] inReference) {
        final var samples = new boolean[usable.length];
        var numberOfSamples = 0;
        for (var sample = 0; sample < samples.length; sample++) {
            samples[sample] = usable[sample] && views[problem.getSampleView(sample)]
                    && points[problem.getSamplePoint(sample)];
            if (samples[sample]) {
                numberOfSamples++;
            }
        }

        final var viewsHeld = new boolean[views.length];
        for (var view = 0; view < views.length; view++) {
            viewsHeld[view] = views[view] && problem.isViewHeld(view);
        }
        final var pointsHeld = new boolean[points.length];
        for (var point = 0; point < points.length; point++) {
            pointsHeld[point] = points[point] && problem.isPointHeld(point);
        }

        final var numberOfViews = count(views);
        if (numberOfViews < BundleAdjustmentProblem.MIN_VIEWS
                || problem.getNumberOfViewIntrinsics() > 0
                && numberOfViews < BundleAdjustmentProblem.MIN_VIEWS_PER_VIEW_INTRINSICS) {
            return new Selection(views, points, samples);
        }

        // the scale of the reference group is fixed by its own held elements, or else by a view on the sphere
        final var referenceViews = new boolean[views.length];
        final var referenceViewsHeld = new boolean[views.length];
        for (var view = 0; view < views.length; view++) {
            referenceViews[view] = views[view] && inReference[view];
            referenceViewsHeld[view] = viewsHeld[view] && inReference[view];
        }
        final var referencePointsHeld = new boolean[points.length];
        for (var point = 0; point < points.length; point++) {
            referencePointsHeld[point] = pointsHeld[point] && inReference[views.length + point];
        }

        var reference = firstTrue(referenceViewsHeld);
        if (reference == NONE) {
            reference = firstTrue(referenceViews);
            viewsHeld[reference] = true;
            referenceViewsHeld[reference] = true;
        }

        var sphereView = NONE;
        if (!problem.fixesScale(referenceViewsHeld, referencePointsHeld)) {
            sphereView = findSphereView(reference, referenceViews, viewsHeld);
            if (sphereView == NONE) {
                return new Selection(views, points, samples);
            }
        }

        final var sphereViews = sphereView == NONE ? 0 : 1;
        final var freeViews = numberOfViews - count(viewsHeld) - sphereViews;
        final var numberOfPoints = count(points);
        final var parameters = problem.countParameters(freeViews, sphereViews, numberOfViews, numberOfPoints);
        final var commonParameters = parameters - POINT_SIZE * numberOfPoints;
        // without common parameters the solver needs a held dummy one, which counts as a parameter
        final var solverParameters = commonParameters == 0 ? parameters + 1 : parameters;
        if (SAMPLE_SIZE * numberOfSamples <= solverParameters) {
            return new Selection(views, points, samples);
        }

        if (sphereView != NONE) {
            restoreInitialScale(reference, sphereView, views, points, inReference);
        }
        configureViews(views, viewsHeld, reference, sphereView);
        return new Selection(views, points, samples, reference, sphereView, commonParameters);
    }

    /**
     * Makes the distance between the reference view and the view on the sphere the one of their initial centres. It
     * only differs when one of them has replaced, after some adjustment, the view that kept the scale before. The
     * current centres and points are then scaled around the centre of the reference view, which keeps every projection,
     * except the elements of the other groups that take part, whose scale is fixed by their own held elements.
     *
     * @param reference   position of the reference view.
     * @param sphereView  position of the view on the sphere.
     * @param views       indicates which views take part.
     * @param points      indicates which points take part.
     * @param inReference indicates which views, followed by which points, belong to the reference group.
     */
    private void restoreInitialScale(
            final int reference, final int sphereView, final boolean[] views, final boolean[] points,
            final boolean[] inReference) {
        final var initial = problem.initialCentreDistance(reference, sphereView);
        final var current = problem.currentCentreDistance(reference, sphereView);
        final var factor = initial / current;
        if (!Double.isFinite(factor) || factor <= 0.0 || Math.abs(factor - 1.0) <= SAME_SCALE_TOLERANCE) {
            return;
        }

        final var keptViews = new boolean[views.length];
        for (var view = 0; view < views.length; view++) {
            keptViews[view] = views[view] && !inReference[view];
        }
        final var keptPoints = new boolean[points.length];
        for (var point = 0; point < points.length; point++) {
            keptPoints[point] = points[point] && !inReference[views.length + point];
        }
        problem.scaleAround(reference, factor, keptViews, keptPoints);
    }

    /**
     * Finds the view that keeps its distance to the reference.
     *
     * @param reference position of the reference view.
     * @param views     indicates which views take part.
     * @param viewsHeld indicates which views are held.
     * @return position of the view, or {@link #NONE} if there is none.
     */
    private int findSphereView(final int reference, final boolean[] views, final boolean[] viewsHeld) {
        for (var i = 1; i < views.length; i++) {
            final var view = (reference + i) % views.length;
            if (views[view] && !viewsHeld[view] && !problem.isSameCentre(reference, view)) {
                return view;
            }
        }
        return NONE;
    }

    /**
     * Configures the pose and intrinsic parameters of all views.
     *
     * @param views      indicates which views take part.
     * @param viewsHeld  indicates which views are held.
     * @param reference  position of the reference view.
     * @param sphereView position of the view on the sphere, or {@link #NONE}.
     */
    private void configureViews(
            final boolean[] views, final boolean[] viewsHeld, final int reference, final int sphereView) {
        final var shared = problem.getNumberOfSharedIntrinsics();
        final var own = problem.getNumberOfViewIntrinsics();
        final var referenceCentre = problem.getView(reference).getCenter();

        var position = shared;
        for (var i = 0; i < views.length; i++) {
            final var view = problem.getView(i);
            if (!views[i]) {
                view.setHeld();
                view.setIntrinsicsParameters(0, 0);
                continue;
            }

            if (i == sphereView) {
                view.setOnSphere(position, referenceCentre);
                position += AdjustedView.NUM_SPHERE_POSE_PARAMETERS;
            } else if (viewsHeld[i]) {
                view.setHeld();
            } else {
                view.setFree(position);
                position += AdjustedView.NUM_FREE_POSE_PARAMETERS;
            }

            if (shared > 0) {
                view.setIntrinsicsParameters(0, shared);
            } else {
                view.setIntrinsicsParameters(position, own);
                position += own;
            }
        }
    }

    /**
     * Computes the angle between the lines of two vectors.
     *
     * @param first  a non-null vector.
     * @param second another non-null vector.
     * @return angle between 0 and pi / 2.
     */
    private static double angle(final double[] first, final double[] second) {
        final var x = first[1] * second[2] - first[2] * second[1];
        final var y = first[2] * second[0] - first[0] * second[2];
        final var z = first[0] * second[1] - first[1] * second[0];
        final var dot = first[0] * second[0] + first[1] * second[1] + first[2] * second[2];
        return Math.atan2(Math.sqrt(x * x + y * y + z * z), Math.abs(dot));
    }

    /**
     * Finds the root of the set of a node, halving the path to it.
     *
     * @param parents union-find forest.
     * @param node    a node.
     * @return the root of its set.
     */
    private static int find(final int[] parents, final int node) {
        var current = node;
        while (parents[current] != current) {
            parents[current] = parents[parents[current]];
            current = parents[current];
        }
        return current;
    }

    /**
     * Joins the sets of two nodes.
     *
     * @param parents union-find forest.
     * @param first   a node.
     * @param second  another node.
     */
    private static void union(final int[] parents, final int first, final int second) {
        parents[find(parents, first)] = find(parents, second);
    }

    /**
     * Finds the first true value.
     *
     * @param values values.
     * @return its position, or {@link #NONE} if there is none.
     */
    private static int firstTrue(final boolean[] values) {
        for (var i = 0; i < values.length; i++) {
            if (values[i]) {
                return i;
            }
        }
        return NONE;
    }

    /**
     * Counts the true values.
     *
     * @param values values.
     * @return number of true values.
     */
    private static int count(final boolean[] values) {
        var result = 0;
        for (final var value : values) {
            if (value) {
                result++;
            }
        }
        return result;
    }

    /**
     * Elements that take part in an adjustment. Instances are immutable.
     */
    static final class Selection {

        /**
         * Indicates which views take part.
         */
        private final boolean[] views;

        /**
         * Indicates which points take part.
         */
        private final boolean[] points;

        /**
         * Indicates which samples take part.
         */
        private final boolean[] samples;

        /**
         * Position of the view whose pose is held as reference.
         */
        private final int referenceView;

        /**
         * Position of the view on the sphere.
         */
        private final int sphereView;

        /**
         * Number of common parameters of the solver.
         */
        private final int numberOfCommonParameters;

        /**
         * Indicates whether there is enough data.
         */
        private final boolean enoughData;

        /**
         * Constructor of a selection without enough data.
         *
         * @param views   indicates which views have enough data.
         * @param points  indicates which points have enough data.
         * @param samples indicates which samples have enough data.
         */
        private Selection(final boolean[] views, final boolean[] points, final boolean[] samples) {
            this.views = views.clone();
            this.points = points.clone();
            this.samples = samples.clone();
            referenceView = NONE;
            sphereView = NONE;
            numberOfCommonParameters = 0;
            enoughData = false;
        }

        /**
         * Constructor of a selection with enough data.
         *
         * @param views                    indicates which views take part.
         * @param points                   indicates which points take part.
         * @param samples                  indicates which samples take part.
         * @param referenceView            position of the reference view.
         * @param sphereView               position of the view on the sphere, or -1.
         * @param numberOfCommonParameters number of common parameters.
         */
        private Selection(
                final boolean[] views, final boolean[] points, final boolean[] samples, final int referenceView,
                final int sphereView, final int numberOfCommonParameters) {
            this.views = views.clone();
            this.points = points.clone();
            this.samples = samples.clone();
            this.referenceView = referenceView;
            this.sphereView = sphereView;
            this.numberOfCommonParameters = numberOfCommonParameters;
            enoughData = true;
        }

        /**
         * Indicates whether there is enough data for an adjustment.
         *
         * @return true if there is enough data.
         */
        boolean isEnoughData() {
            return enoughData;
        }

        /**
         * Indicates whether a view takes part.
         *
         * @param view position of the view.
         * @return true if it takes part.
         */
        boolean isViewUsed(final int view) {
            return views[view];
        }

        /**
         * Indicates whether a point takes part.
         *
         * @param point position of the point.
         * @return true if it takes part.
         */
        boolean isPointUsed(final int point) {
            return points[point];
        }

        /**
         * Indicates whether a sample takes part.
         *
         * @param sample position of the sample.
         * @return true if it takes part.
         */
        boolean isSampleUsed(final int sample) {
            return samples[sample];
        }

        /**
         * Gets which views take part.
         *
         * @return a new array with one element for each view.
         */
        boolean[] getUsedViews() {
            return views.clone();
        }

        /**
         * Gets which samples take part.
         *
         * @return a new array with one element for each sample.
         */
        boolean[] getUsedSamples() {
            return samples.clone();
        }

        /**
         * Gets the view whose pose is held to keep position and orientation. Other views held by the caller are held
         * too.
         *
         * @return position of the view, or -1 if there is not enough data.
         */
        int getReferenceView() {
            return referenceView;
        }

        /**
         * Gets the view that keeps its distance to the reference view.
         *
         * @return position of the view, or -1 if held elements fix the scale or there is not enough data.
         */
        int getSphereView() {
            return sphereView;
        }

        /**
         * Gets the number of common parameters of the solver.
         *
         * @return number of common parameters, which is 0 if only points are refined or there is not enough data.
         */
        int getNumberOfCommonParameters() {
            return numberOfCommonParameters;
        }
    }
}
