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
 * Bundle adjustment of cameras and 3D points that keeps all the data of the input in memory.
 * <p>
 * The reprojection error of all samples is minimized with a block Levenberg-Marquardt solver, where each point is a
 * block and the parameters of the cameras are common to all blocks. Position and orientation are kept by holding the
 * pose of a reference camera, and scale by keeping the distance from it to the centre of a second camera, unless the
 * elements held by the caller already fix them.
 * <p>
 * Cameras and points that do not have enough data are left out, keep their initial values and are reported as
 * undetermined. When outliers are left out, the adjustment is repeated while the set of outliers changes, up to the
 * maximum number of repetitions of the configuration. Each repetition starts from the result of the previous one.
 * <p>
 * Refining intrinsic parameters needs cameras seeing the scene from different enough directions. In particular, when
 * the principal axes of all cameras meet at one point, {@link BundleAdjusterIntrinsicsMode#PER_VIEW} cannot determine
 * them: the adjustment can converge with a null error to wrong focal lengths.
 * <p>
 * When the joint covariance of some points is requested, the covariances of those points with the parameters of the
 * cameras are also kept while it is computed, and the result has a 3N x 3N matrix for N requested points.
 * <p>
 * If the adjustment does not converge, the result has the adjusted values only if their error is not higher than the
 * error of the initial ones.
 */
public class InMemoryBundleAdjuster extends BundleAdjuster {

    /**
     * Constructor with default configuration and no listener.
     */
    public InMemoryBundleAdjuster() {
        super();
    }

    /**
     * Constructor with configuration and no listener.
     *
     * @param configuration configuration of the adjustment.
     * @throws IllegalArgumentException if configuration is null.
     */
    public InMemoryBundleAdjuster(final BundleAdjusterConfiguration configuration) {
        super(configuration);
    }

    /**
     * Constructor with listener and default configuration.
     *
     * @param listener listener to be notified of events, or null.
     */
    public InMemoryBundleAdjuster(final BundleAdjusterListener listener) {
        super(listener);
    }

    /**
     * Constructor with configuration and listener.
     *
     * @param configuration configuration of the adjustment.
     * @param listener      listener to be notified of events, or null.
     * @throws IllegalArgumentException if configuration is null.
     */
    public InMemoryBundleAdjuster(
            final BundleAdjusterConfiguration configuration, final BundleAdjusterListener listener) {
        super(configuration, listener);
    }

    /**
     * Does the adjustment.
     *
     * @param input cameras, points and samples to adjust.
     * @return result of the adjustment.
     * @throws IllegalArgumentException if the input is not valid for the configuration.
     * @throws ReconstructionException  if the input cannot be read or the adjustment is cancelled.
     */
    @Override
    protected BundleAdjusterResult doAdjust(final BundleAdjusterInput input) throws ReconstructionException {
        final var problem = new BundleAdjustmentProblem(input, getConfiguration());
        checkCancelled();
        return new BundleAdjustment(problem, this::notifyProgress, this::isCancelled).run();
    }
}
