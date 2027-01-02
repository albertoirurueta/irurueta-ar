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
 * image point correspondences from multiple views and known initial camera baseline
 * (camera separation), so that cameras and reconstructed points are obtained with
 * exact scale.
 * <p>
 * The process fails if cameras and points cannot be given that scale, with reason
 * {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE} or
 * {@link ReconstructionFailureReason#POST_PROCESSING_FAILED}.
 */
public class KnownBaselineSparseReconstructor extends
        BaseSparseReconstructor<KnownBaselineSparseReconstructorConfiguration, KnownBaselineSparseReconstructor,
                KnownBaselineSparseReconstructorListener> {
    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not
     *                              provided.
     */
    public KnownBaselineSparseReconstructor(
            final KnownBaselineSparseReconstructorConfiguration configuration,
            final KnownBaselineSparseReconstructorListener listener) {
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
    public KnownBaselineSparseReconstructor(
            final KnownBaselineSparseReconstructorConfiguration configuration,
            final KnownBaselineSparseReconstructorListener listener,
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
    public KnownBaselineSparseReconstructor(
            final KnownBaselineSparseReconstructorConfiguration configuration,
            final KnownBaselineSparseReconstructorListener listener,
            final ReconstructionStorage storage, final BundleAdjuster adjuster) {
        super(configuration, listener, storage, adjuster);
    }

    /**
     * Constructor with default configuration.
     *
     * @param listener listener in charge of handling events.
     * @throws NullPointerException if listener is not provided.
     */
    public KnownBaselineSparseReconstructor(final KnownBaselineSparseReconstructorListener listener) {
        this(new KnownBaselineSparseReconstructorConfiguration(), listener);
    }

    /**
     * Gets the relative error of the scale of the reconstruction, which is the standard deviation of the baseline
     * divided by the absolute value of the baseline, both taken from the configuration.
     * <p>
     * Covariances of cameras and points do not include this error. It can be taken into account by passing it to
     * {@link ReconstructedPoint3D#getAccuracy(double, double)} and
     * {@link EstimatedCamera#getCenterAccuracy(double, double)}.
     *
     * @return relative error of the scale, or zero if the standard deviation of the baseline is zero.
     */
    public double getRelativeScaleError() {
        final var standardDeviation = configuration.getBaselineStandardDeviation();
        return standardDeviation == 0.0 ? 0.0 : standardDeviation / Math.abs(configuration.getBaseline());
    }

    /**
     * Called when processing one frame is successfully finished, and after an adjustment changes the reconstruction.
     * This can be done to estimate scale on those implementations where scale can be measured or is already known.
     *
     * <p>
     * If it fails, the reason of the failure of the process is
     * {@link ReconstructionFailureReason#INVALID_SCALE_OR_BASELINE} when the current scale is not a finite positive
     * number, or {@link ReconstructionFailureReason#POST_PROCESSING_FAILED} otherwise, and its cause is the exception
     * that made the step fail.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed, false otherwise.
     * @return true if post-processing succeeded, false otherwise.
     */
    @Override
    protected boolean postProcessOne(final boolean isInitialPairOfViews) {
        try {
            final var metricCamera1 = previousMetricEstimatedCamera.getCamera();
            final var metricCamera2 = currentMetricEstimatedCamera.getCamera();

            metricCamera1.decompose();
            metricCamera2.decompose();

            final double scale;
            if (isInitialPairOfViews) {
                // reconstruction succeeded, so we update scale of cameras and
                // reconstructed points
                final var baseline = configuration.getBaseline();

                final var center1 = metricCamera1.getCameraCenter();
                final var center2 = metricCamera2.getCameraCenter();

                final var estimatedBaseline = center1.distanceTo(center2);

                scale = currentScale = baseline / estimatedBaseline;
            } else {
                scale = currentScale;
            }

            final var scaleTransformation = new MetricTransformation3D(scale);

            // update scale of cameras
            final var euclideanCamera1 = scaleTransformation.transformAndReturnNew(metricCamera1);
            final var euclideanCamera2 = scaleTransformation.transformAndReturnNew(metricCamera2);

            previousEuclideanEstimatedCamera = EuclideanReconstruction.createCamera(previousMetricEstimatedCamera,
                    euclideanCamera1, scale);
            currentEuclideanEstimatedCamera = EuclideanReconstruction.createCamera(currentMetricEstimatedCamera,
                    euclideanCamera2, scale);

            // update scale of reconstructed points
            activeEuclideanReconstructedPoints = EuclideanReconstruction.createPoints(
                    activeMetricReconstructedPoints, scaleTransformation, scale);

            return true;
        } catch (final CameraException | NotAvailableException | AlgebraException | RuntimeException e) {
            // an initial scale that is not a finite positive number explains the failure
            setFailure(getScaleFailureReason(currentScale), e);
            return false;
        }
    }
}
