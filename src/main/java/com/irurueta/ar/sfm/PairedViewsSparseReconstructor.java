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

import com.irurueta.geometry.MetricTransformation3D;
import com.irurueta.geometry.Point3D;

/**
 * Class in charge of estimating pairs of cameras and 3D reconstruction points from
 * sparse image point correspondences.
 */
public class PairedViewsSparseReconstructor extends BasePairedViewsSparseReconstructor<
        PairedViewsSparseReconstructorConfiguration, PairedViewsSparseReconstructor,
        PairedViewsSparseReconstructorListener> {

    /**
     * Constructor.
     *
     * @param configuration configuration for this re-constructor.
     * @param listener      listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not provided.
     */
    public PairedViewsSparseReconstructor(
            final PairedViewsSparseReconstructorConfiguration configuration,
            final PairedViewsSparseReconstructorListener listener) {
        super(configuration, listener);
    }

    /**
     * Constructor with default configuration.
     *
     * @param listener listener in charge of handling events.
     * @throws NullPointerException if listener or configuration is not provided.
     */
    public PairedViewsSparseReconstructor(final PairedViewsSparseReconstructorListener listener) {
        this(new PairedViewsSparseReconstructorConfiguration(), listener);
    }

    /**
     * Transforms metric cameras on current pair of views so that they are referred to
     * last kept location and rotation.
     * <p>
     * This method does not notify failures: when it returns false or throws an exception, the re-constructor fails and
     * notifies the listener. Subclasses overriding it must not notify failures either.
     *
     * @param isInitialPairOfViews true if initial pair of views is being processed, false otherwise.
     * @return true if cameras were successfully transformed.
     */
    @Override
    protected boolean transformPairOfCamerasAndPoints(final boolean isInitialPairOfViews) {
        final var previousMetricCamera = previousMetricEstimatedCamera.getCamera();
        final var currentMetricCamera = currentMetricEstimatedCamera.getCamera();
        if (previousMetricCamera == null || currentMetricCamera == null) {
            return false;
        }

        currentScale = requestListener(() -> listener.onBaselineRequested(this, previousViewId, currentViewId,
                previousMetricEstimatedCamera, currentMetricEstimatedCamera));

        final var scaleTransformation = new MetricTransformation3D(currentScale);

        if (isInitialPairOfViews) {
            // the first pair of views does not require setting translation and rotation
            referenceEuclideanTransformation = scaleTransformation;
        } else {
            // additional pairs also need to translate and rotate
            final var invRot = lastEuclideanCameraRotation.inverseRotationAndReturnNew();
            final var translation = new double[Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH];
            translation[0] = lastEuclideanCameraCenter.getInhomX();
            translation[1] = lastEuclideanCameraCenter.getInhomY();
            translation[2] = lastEuclideanCameraCenter.getInhomZ();
            referenceEuclideanTransformation = scaleTransformation.combineAndReturnNew(
                    new MetricTransformation3D(invRot, translation, 1.0));
            referenceEuclideanTransformation.setRotation(invRot);
            referenceEuclideanTransformation.setTranslation(lastEuclideanCameraCenter);
        }

        if (!upgradeToEuclidean(currentScale)) {
            return false;
        }

        return super.transformPairOfCamerasAndPoints(isInitialPairOfViews);
    }
}
