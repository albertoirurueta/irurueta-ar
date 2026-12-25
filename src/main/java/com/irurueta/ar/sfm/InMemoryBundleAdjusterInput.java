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

import java.util.ArrayList;
import java.util.Collection;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Objects;

/**
 * A {@link BundleAdjusterInput} whose data is all in memory, in a single group.
 * <p>
 * Points keep the order of the collection they are given in, and the samples of each point keep their relative order.
 * The point of a sample is found by instance: {@link Sample2D#getReconstructedPoint()} must be one of the given points,
 * not merely an equivalent one. Ids of cameras, points and samples are not used, so they can be {@code null} or
 * repeated.
 * <p>
 * The collections are copied, but the cameras, points and samples themselves are not.
 */
public final class InMemoryBundleAdjusterInput implements BundleAdjusterInput {

    /**
     * Number of groups, as all the data is in memory.
     */
    private static final int NUMBER_OF_GROUPS = 1;

    /**
     * Cameras of all views.
     */
    private final List<EstimatedCamera> cameras;

    /**
     * The only group, which contains all points.
     */
    private final BundleAdjusterPointGroup pointGroup;

    /**
     * Number of samples of all points.
     */
    private final int numberOfSamples;

    /**
     * Constructor.
     *
     * @param cameras cameras of all views.
     * @param points  points to be refined.
     * @param samples 2D samples of the points, each referring to the instance of its point.
     * @throws IllegalArgumentException if a collection or an element is {@code null}, if a point instance is repeated,
     *                                  or if the point of a sample is {@code null} or is not one of the given points.
     */
    public InMemoryBundleAdjusterInput(final Collection<EstimatedCamera> cameras,
                                       final Collection<ReconstructedPoint3D> points,
                                       final Collection<Sample2D> samples) {
        requireNonNullElements(cameras, "cameras");
        requireNonNullElements(points, "points");
        requireNonNullElements(samples, "samples");

        final var positions = new IdentityHashMap<ReconstructedPoint3D, Integer>();
        final var samplesByPoint = new ArrayList<List<Sample2D>>(points.size());
        for (final var point : points) {
            if (positions.put(point, samplesByPoint.size()) != null) {
                throw new IllegalArgumentException("points cannot contain the same instance twice");
            }
            samplesByPoint.add(new ArrayList<>());
        }

        for (final var sample : samples) {
            final var position = positions.get(sample.getReconstructedPoint());
            if (position == null) {
                throw new IllegalArgumentException("the point of every sample must be one of the points");
            }
            samplesByPoint.get(position).add(sample);
        }

        this.cameras = List.copyOf(cameras);
        pointGroup = new BundleAdjusterPointGroup(List.copyOf(points), samplesByPoint);
        numberOfSamples = samples.size();
    }

    /**
     * Gets the cameras of all views.
     *
     * @return the cameras, in a list that cannot be modified.
     */
    @Override
    public List<EstimatedCamera> getCameras() {
        return cameras;
    }

    /**
     * Gets the number of groups.
     *
     * @return always 1.
     */
    @Override
    public int getNumberOfGroups() {
        return NUMBER_OF_GROUPS;
    }

    /**
     * Gets the number of points.
     *
     * @param group position of the group, which must be 0.
     * @return the number of points.
     * @throws IllegalArgumentException if the group does not exist.
     */
    @Override
    public int getNumberOfPoints(final int group) {
        checkGroup(group);
        return pointGroup.points().size();
    }

    /**
     * Gets the number of samples of all points.
     *
     * @param group position of the group, which must be 0.
     * @return the number of samples.
     * @throws IllegalArgumentException if the group does not exist.
     */
    @Override
    public int getNumberOfSamples(final int group) {
        checkGroup(group);
        return numberOfSamples;
    }

    /**
     * Gets all the points and their samples.
     *
     * @param group position of the group, which must be 0.
     * @return the only group.
     * @throws IllegalArgumentException if the group does not exist.
     */
    @Override
    public BundleAdjusterPointGroup read(final int group) {
        checkGroup(group);
        return pointGroup;
    }

    /**
     * Checks that a collection given to the constructor and all its elements are present.
     *
     * @param collection collection to check.
     * @param name       name of the collection, used in the message of the exception.
     * @throws IllegalArgumentException if the collection or an element is {@code null}.
     */
    private static void requireNonNullElements(final Collection<?> collection, final String name) {
        if (collection == null || collection.stream().anyMatch(Objects::isNull)) {
            throw new IllegalArgumentException(name + " and their elements are required");
        }
    }

    /**
     * Checks that a group exists.
     *
     * @param group position of the group.
     * @throws IllegalArgumentException if the group does not exist.
     */
    private static void checkGroup(final int group) {
        if (group < 0 || group >= NUMBER_OF_GROUPS) {
            throw new IllegalArgumentException("there is only group 0");
        }
    }
}
