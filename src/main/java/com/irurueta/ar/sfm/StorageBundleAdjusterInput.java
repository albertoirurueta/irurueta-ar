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

import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.stream.IntStream;

/**
 * A {@link BundleAdjusterInput} that reads its data from the storage of a reconstruction, so that only the points and
 * samples of one group need to be in memory at a time.
 * <p>
 * Cameras are those of the given views, in the same order. Points are the given ones, in the same order, split into
 * groups of the size given by {@link GuardedReconstructionStorage#getPointsPerBlock(int)} for the number of views of the
 * storage when this input is created. The samples of a point are its inlier samples belonging to the given views.
 * <p>
 * Every given view must have a camera and every given point must be stored, and the storage must not change while this
 * input is being used.
 * <p>
 * Once the reconstruction is cancelled, no more groups can be read. The cameras can still be obtained, so that a
 * cancellation requested before the adjuster was locked, which the adjuster does not know about, is reported when it
 * reads the first group.
 */
final class StorageBundleAdjusterInput implements BundleAdjusterInput {

    /**
     * Storage of the reconstruction.
     */
    private final GuardedReconstructionStorage storage;

    /**
     * Ids of the views taking part.
     */
    private final List<Integer> viewIds;

    /**
     * Ids of the views taking part, to find whether a sample belongs to one of them.
     */
    private final Set<Integer> viewIdSet;

    /**
     * Ids of the points taking part.
     */
    private final List<String> pointIds;

    /**
     * Indicates whether the reconstruction has been cancelled.
     */
    private final BooleanSupplier cancellation;

    /**
     * Maximum number of points of a group.
     */
    private final int pointsPerGroup;

    /**
     * Number of samples of each group.
     */
    private final int[] numbersOfSamples;

    /**
     * Constructor. The samples of all the points are read by groups, to count them.
     *
     * @param storage      storage of the reconstruction.
     * @param viewIds      ids of the views whose cameras and samples take part, without repetitions.
     * @param pointIds     ids of the points that take part, without repetitions.
     * @param cancellation returns true once the reconstruction has been cancelled.
     * @throws NullPointerException           if an argument or an id is null.
     * @throws IllegalArgumentException       if a view id is repeated.
     * @throws ReconstructionStorageException if the storage fails.
     */
    StorageBundleAdjusterInput(final GuardedReconstructionStorage storage, final List<Integer> viewIds,
                               final List<String> pointIds, final BooleanSupplier cancellation) {
        this.storage = storage;
        this.viewIds = List.copyOf(viewIds);
        viewIdSet = Set.of(viewIds.toArray(Integer[]::new));
        this.pointIds = List.copyOf(pointIds);
        this.cancellation = cancellation;
        pointsPerGroup = storage.getPointsPerBlock(storage.getViewIds().size());
        numbersOfSamples = IntStream.range(0, getNumberOfGroups())
                .map(group -> readSamples(group).stream().mapToInt(List::size).sum())
                .toArray();
    }

    /**
     * Gets the cameras of the views taking part, reading them from the storage.
     * <p>
     * The cameras are given even if the reconstruction has been cancelled, because this method cannot report a
     * cancellation, and {@link #read(int)} does it.
     *
     * @return the cameras, in the order of the view ids.
     * @throws ReconstructionStorageException if the storage fails.
     */
    @Override
    public List<EstimatedCamera> getCameras() {
        return viewIds.stream().map(storage::getCamera).toList();
    }

    /**
     * Gets the number of groups.
     *
     * @return the number of groups, 0 if there are no points.
     */
    @Override
    public int getNumberOfGroups() {
        return (pointIds.size() + pointsPerGroup - 1) / pointsPerGroup;
    }

    /**
     * Gets the number of points of a group.
     *
     * @param group position of the group, from 0 to {@link #getNumberOfGroups()} - 1.
     * @return the number of points of the group.
     * @throws IndexOutOfBoundsException if the group does not exist.
     */
    @Override
    public int getNumberOfPoints(final int group) {
        return groupPointIds(group).size();
    }

    /**
     * Gets the number of samples of all the points of a group, as counted when this instance was created.
     *
     * @param group position of the group, from 0 to {@link #getNumberOfGroups()} - 1.
     * @return the number of samples of the group.
     * @throws IndexOutOfBoundsException if the group does not exist.
     */
    @Override
    public int getNumberOfSamples(final int group) {
        return numbersOfSamples[group];
    }

    /**
     * Reads a group from the storage.
     *
     * @param group position of the group, from 0 to {@link #getNumberOfGroups()} - 1.
     * @return the points of the group and their samples.
     * @throws CancelledReconstructionException if the reconstruction has been cancelled.
     * @throws IndexOutOfBoundsException        if the group does not exist.
     * @throws ReconstructionStorageException   if the storage fails.
     */
    @Override
    public BundleAdjusterPointGroup read(final int group) throws CancelledReconstructionException {
        if (cancellation.getAsBoolean()) {
            throw new CancelledReconstructionException();
        }

        return new BundleAdjusterPointGroup(storage.getPoints(groupPointIds(group)), readSamples(group));
    }

    /**
     * Gets the ids of the points of a group.
     *
     * @param group position of the group.
     * @return the ids of the points.
     * @throws IndexOutOfBoundsException if the group does not exist.
     */
    private List<String> groupPointIds(final int group) {
        final var start = Objects.checkIndex(group, getNumberOfGroups()) * pointsPerGroup;
        return pointIds.subList(start, start + Math.min(pointsPerGroup, pointIds.size() - start));
    }

    /**
     * Reads the samples of the points of a group that take part.
     *
     * @param group position of the group.
     * @return for each point of the group, its inlier samples belonging to the views taking part.
     * @throws ReconstructionStorageException if the storage fails.
     */
    private List<List<Sample2D>> readSamples(final int group) {
        return storage.getPointSamples(groupPointIds(group)).stream()
                .map(samples -> samples.stream()
                        .filter(sample -> sample.isInlier() && viewIdSet.contains(sample.getViewId()))
                        .toList())
                .toList();
    }
}
