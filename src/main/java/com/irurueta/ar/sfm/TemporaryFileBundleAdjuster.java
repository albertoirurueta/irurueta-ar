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

/**
 * Bundle adjustment of cameras and 3D points that reads the points and samples of the input in blocks, for data that is
 * kept in temporary files and does not fit in memory, such as the one of a {@link TemporaryFileReconstructionStorage}.
 * <p>
 * It gives the same cameras, points and errors as {@link InMemoryBundleAdjuster}, and behaves like it in every other
 * respect, including the configuration, the listener, cancellation and the elements that are left undetermined. Only
 * the number of passes over the samples can differ.
 * <p>
 * The blocks are the groups of the {@link BundleAdjusterInput}, so their size is the one of those groups, and only one
 * of them is loaded at a time. This adjuster creates no files: the groups are read again from the input on each pass of
 * the solver over the samples, and also on each pass made to validate the input, to decide which elements take part, to
 * find outliers, to compute errors and to create the result. An input with a single group, such as
 * {@link InMemoryBundleAdjusterInput}, gives no advantage, because all its data is loaded at once.
 * <p>
 * Memory still grows with the size of the data, since the following is kept: all the cameras; for every point, its
 * initial and current coordinates, the parameters of the solver, a few marks, its copy in the result and, if
 * covariances are kept, its covariance; for every sample, a few numbers and marks; and the samples reported as
 * outliers. When the joint covariance of N points is requested, the covariance of each of them and its covariance with
 * the parameters of the cameras are also kept, together with the 3N x 3N result. The
 * equations, coordinates and objects of the samples are only kept for the group that is loaded.
 */
public class TemporaryFileBundleAdjuster extends BundleAdjuster {

    /**
     * Constructor with default configuration and no listener.
     */
    public TemporaryFileBundleAdjuster() {
        super();
    }

    /**
     * Constructor with configuration and no listener.
     *
     * @param configuration configuration of the adjustment.
     * @throws IllegalArgumentException if configuration is null.
     */
    public TemporaryFileBundleAdjuster(final BundleAdjusterConfiguration configuration) {
        super(configuration);
    }

    /**
     * Constructor with listener and default configuration.
     *
     * @param listener listener to be notified of events, or null.
     */
    public TemporaryFileBundleAdjuster(final BundleAdjusterListener listener) {
        super(listener);
    }

    /**
     * Constructor with configuration and listener.
     *
     * @param configuration configuration of the adjustment.
     * @param listener      listener to be notified of events, or null.
     * @throws IllegalArgumentException if configuration is null.
     */
    public TemporaryFileBundleAdjuster(
            final BundleAdjusterConfiguration configuration, final BundleAdjusterListener listener) {
        super(configuration, listener);
    }

    /**
     * Does the adjustment.
     *
     * @param input cameras, points and samples to adjust.
     * @return result of the adjustment.
     * @throws IllegalArgumentException if the input is not valid for the configuration, or a group of it has changed
     *                                  since it was first read.
     * @throws ReconstructionException  if the input cannot be read or the adjustment is cancelled.
     */
    @Override
    protected BundleAdjusterResult doAdjust(final BundleAdjusterInput input) throws ReconstructionException {
        final var problem = new BundleAdjustmentProblem(input, getConfiguration(), true);
        checkCancelled();
        return new BundleAdjustment(problem, this::notifyProgress, this::isCancelled).run();
    }
}
