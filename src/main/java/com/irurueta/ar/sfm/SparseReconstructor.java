/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
 * Class in charge of estimating cameras and 3D reconstruction points from
 * sparse image point correspondences.
 */
public class SparseReconstructor extends
        BaseSparseReconstructor<SparseReconstructorConfiguration, SparseReconstructor, SparseReconstructorListener> {

    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not
     *                              provided.
     */
    public SparseReconstructor(final SparseReconstructorConfiguration configuration,
                               final SparseReconstructorListener listener) {
        super(configuration, listener);
    }

    /**
     * Constructor using a given storage and the adjuster that suits it.
     * <p>
     * A {@link TemporaryFileBundleAdjuster}, which reads points and samples by blocks, is used when
     * {@link PointStorage#getMaxPointsInMemory()} or {@link SampleStorage#getMaxSamplesInMemory()} of the storage is not
     * {@link Integer#MAX_VALUE}, and an {@link InMemoryBundleAdjuster} otherwise.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @param storage       storage of cameras, points and samples, which is emptied when the process is started or
     *                      reset. Closing it is up to the caller.
     * @throws NullPointerException           if any argument is not provided.
     * @throws ReconstructionStorageException if the storage fails.
     */
    public SparseReconstructor(
            final SparseReconstructorConfiguration configuration,
            final SparseReconstructorListener listener,
            final ReconstructionStorage storage) {
        super(configuration, listener, storage);
    }

    /**
     * Constructor using a given storage and adjuster.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @param storage       storage of cameras, points and samples, which is emptied when the process is started or
     *                      reset. Closing it is up to the caller.
     * @param adjuster      adjuster of cameras and points, used by the local and final adjustments.
     * @throws NullPointerException if any argument is not provided.
     */
    public SparseReconstructor(
            final SparseReconstructorConfiguration configuration,
            final SparseReconstructorListener listener,
            final ReconstructionStorage storage, final BundleAdjuster adjuster) {
        super(configuration, listener, storage, adjuster);
    }

    /**
     * Constructor with default configuration.
     *
     * @param listener listener in charge of handling events.
     * @throws NullPointerException if listener is not provided.
     */
    public SparseReconstructor(final SparseReconstructorListener listener) {
        this(new SparseReconstructorConfiguration(), listener);
    }

    /**
     * Called when processing one frame is successfully finished, and after an adjustment changes the reconstruction.
     * This can be done to estimate scale on those implementations where scale can be measured or is already known.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed, false otherwise.
     * @return true if post-processing succeeded, false otherwise.
     */
    @Override
    protected boolean postProcessOne(final boolean isInitialPairOfViews) {
        // no need for post-processing when computing metric reconstruction
        previousEuclideanEstimatedCamera = previousMetricEstimatedCamera;
        currentEuclideanEstimatedCamera = currentMetricEstimatedCamera;
        activeEuclideanReconstructedPoints = activeMetricReconstructedPoints;
        currentScale = DEFAULT_SCALE;
        return true;
    }
}
