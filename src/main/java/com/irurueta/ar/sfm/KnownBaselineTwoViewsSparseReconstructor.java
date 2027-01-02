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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.MetricTransformation3D;
import com.irurueta.geometry.NotAvailableException;

/**
 * Class in charge of estimating cameras and 3D reconstructed points from sparse
 * image point correspondences in two views and known camera baseline (camera
 * separation), so that both cameras and reconstructed points are obtained with
 * exact scale.
 * <p>
 * The process fails if cameras and points cannot be given that scale. The reason is
 * {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE} if the configured baseline, the estimated one or the
 * resulting scale is not finite and greater than zero, in which case cameras and points are not scaled, and
 * {@link ReconstructionFailureReason#POST_PROCESSING_FAILED} otherwise.
 * <p>
 * Cameras and points are notified to the listener before being scaled, and then scaled in place.
 */
public class KnownBaselineTwoViewsSparseReconstructor extends
        BaseTwoViewsSparseReconstructor<KnownBaselineTwoViewsSparseReconstructorConfiguration,
                KnownBaselineTwoViewsSparseReconstructor, KnownBaselineTwoViewsSparseReconstructorListener> {
    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not
     *                              provided.
     */
    public KnownBaselineTwoViewsSparseReconstructor(
            final KnownBaselineTwoViewsSparseReconstructorConfiguration configuration,
            final KnownBaselineTwoViewsSparseReconstructorListener listener) {
        super(configuration, listener);
    }

    /**
     * Constructor with default configuration.
     *
     * @param listener listener in charge of handling events.
     * @throws NullPointerException if listener is not provided.
     */
    public KnownBaselineTwoViewsSparseReconstructor(final KnownBaselineTwoViewsSparseReconstructorListener listener) {
        this(new KnownBaselineTwoViewsSparseReconstructorConfiguration(), listener);
    }

    /**
     * Called when processing one frame is successfully finished. This can be done to estimate scale on
     * those implementations where scale can be measured or is already known.
     * <p>
     * This method does not notify failures: when it returns false, the re-constructor fails with the reason and cause
     * kept by this method and notifies the listener. Subclasses overriding it must not notify failures either.
     * <p>
     * The configured baseline, the estimated one and the resulting scale must be finite and greater than zero.
     * Otherwise the reason is {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE}, without a cause, and
     * cameras and points are not scaled. Any other failure has reason
     * {@link ReconstructionFailureReason#POST_PROCESSING_FAILED}.
     *
     * @return true if post-processing succeeded, false otherwise.
     */
    @Override
    protected boolean postProcessOne() {
        try {
            // reconstruction succeeded, so we update scale of cameras and
            // reconstructed points
            final var baseline = configuration.getBaseline();

            final var camera1 = estimatedCamera1.getCamera();
            final var camera2 = estimatedCamera2.getCamera();

            camera1.decompose();
            camera2.decompose();

            final var center1 = camera1.getCameraCenter();
            final var center2 = camera2.getCameraCenter();

            final var estimatedBaseline = center1.distanceTo(center2);

            final var scale = baseline / estimatedBaseline;
            if (!isFiniteAndPositive(baseline) || !isFiniteAndPositive(estimatedBaseline)
                    || !isFiniteAndPositive(scale)) {
                setFailure(ReconstructionFailureReason.INVALID_SCALE_OR_BASELINE, null);
                return false;
            }

            final var scaleTransformation = new MetricTransformation3D(scale);

            EuclideanReconstruction.transformInPlace(estimatedCamera1, estimatedCamera2, reconstructedPoints,
                    scaleTransformation);

            return true;
        } catch (final AlgebraException | CameraException | NotAvailableException | RuntimeException e) {
            setFailure(ReconstructionFailureReason.POST_PROCESSING_FAILED, e);
            return false;
        }
    }

    /**
     * Indicates whether a baseline or a scale can be used to give its units to the reconstruction.
     *
     * @param value baseline or scale.
     * @return true if the value is finite and greater than zero, false otherwise.
     */
    private static boolean isFiniteAndPositive(final double value) {
        return Double.isFinite(value) && value > 0.0;
    }
}
