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

/**
 * Data to be refined by a bundle adjustment: the cameras, and the 3D points together with the 2D samples where they
 * have been observed.
 * <p>
 * Points and samples are read by groups of points, so that only one group needs to be in memory at a time, as required
 * by {@link com.irurueta.numerical.fitting.BlockLevenbergMarquardtGroupReader}. Cameras are all available at once.
 * <p>
 * Implementations must honour the following:
 * <ul>
 * <li>Groups contain consecutive points, in order: the first group has the first points, the second group the following
 * ones, and so on. A point is identified by its position in this sequence.</li>
 * <li>All the samples of a point belong to the group of the point.</li>
 * <li>A group always gives the same data, however many times it is read.</li>
 * <li>A group is not used after asking for the next one, so implementations can reuse the same buffers for all
 * groups.</li>
 * </ul>
 */
public interface BundleAdjusterInput {

    /**
     * Gets the cameras of all views.
     *
     * @return the cameras, never {@code null}.
     */
    List<EstimatedCamera> getCameras();

    /**
     * Gets the number of groups.
     *
     * @return the number of groups.
     */
    int getNumberOfGroups();

    /**
     * Gets the number of points of a group. It is known without reading the group.
     *
     * @param group position of the group, from 0 to {@link #getNumberOfGroups()} - 1.
     * @return the number of points of the group.
     */
    int getNumberOfPoints(int group);

    /**
     * Gets the number of samples of all the points of a group. It is known without reading the group.
     *
     * @param group position of the group, from 0 to {@link #getNumberOfGroups()} - 1.
     * @return the number of samples of the group.
     */
    int getNumberOfSamples(int group);

    /**
     * Reads a group. It can be called several times for each group, and it must always give the same data.
     *
     * @param group position of the group, from 0 to {@link #getNumberOfGroups()} - 1.
     * @return the points of the group and their samples, never {@code null}.
     * @throws ReconstructionException if the group cannot be read.
     */
    BundleAdjusterPointGroup read(int group) throws ReconstructionException;
}
