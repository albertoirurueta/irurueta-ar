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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.estimators.PinholeCameraEstimator;

import java.util.function.ObjDoubleConsumer;

/**
 * Values of the intrinsic parameters suggested for additional cameras, with the definitions of the refiner of
 * pinhole cameras of {@code irurueta-geometry}: {@code WEIGHT * (value - suggested)^2} is added to the sum of squared
 * reprojection errors for the skewness, both focal lengths, the aspect ratio (vertical over horizontal focal length)
 * and both coordinates of the principal point.
 *
 * @param skewness             suggested skewness, or null if it is not suggested.
 * @param horizontalFocalLength suggested horizontal focal length, or null if it is not suggested.
 * @param verticalFocalLength  suggested vertical focal length, or null if it is not suggested.
 * @param aspectRatio          suggested aspect ratio, or null if it is not suggested.
 * @param principalPointX      suggested horizontal principal point, or null if the principal point is not suggested.
 * @param principalPointY      suggested vertical principal point, or null if the principal point is not suggested.
 */
record SuggestedIntrinsics(
        Double skewness, Double horizontalFocalLength, Double verticalFocalLength, Double aspectRatio,
        Double principalPointX, Double principalPointY) {

    /**
     * Weight of the squared residual of each suggested value. It is the largest weight that the robust estimators of
     * cameras reach by increasing it in steps.
     */
    static final double WEIGHT = PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT;

    /**
     * Position of the horizontal focal length within a gradient.
     */
    private static final int FX = 0;

    /**
     * Position of the vertical focal length within a gradient.
     */
    private static final int FY = 1;

    /**
     * Position of the horizontal principal point within a gradient.
     */
    private static final int PX = 2;

    /**
     * Position of the vertical principal point within a gradient.
     */
    private static final int PY = 3;

    /**
     * Position of the skewness within a gradient.
     */
    private static final int SKEW = 4;

    /**
     * Gets the values that the configuration suggests for additional cameras. As the refiner does, a suggested
     * principal point without a value is taken to be at the origin.
     *
     * @param configuration configuration of the re-constructor.
     * @return the suggested values.
     */
    static SuggestedIntrinsics of(final BaseSparseReconstructorConfiguration<?> configuration) {
        InhomogeneousPoint2D principalPoint = null;
        if (configuration.isAdditionalCamerasSuggestPrincipalPointEnabled()) {
            principalPoint = configuration.getAdditionalCamerasSuggestedPrincipalPointValue();
            if (principalPoint == null) {
                principalPoint = new InhomogeneousPoint2D();
            }
        }

        return new SuggestedIntrinsics(
                configuration.isAdditionalCamerasSuggestSkewnessValueEnabled()
                        ? configuration.getAdditionalCamerasSuggestedSkewnessValue() : null,
                configuration.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled()
                        ? configuration.getAdditionalCamerasSuggestedHorizontalFocalLengthValue() : null,
                configuration.isAdditionalCamerasSuggestVerticalFocalLengthEnabled()
                        ? configuration.getAdditionalCamerasSuggestedVerticalFocalLengthValue() : null,
                configuration.isAdditionalCamerasSuggestAspectRatioEnabled()
                        ? configuration.getAdditionalCamerasSuggestedAspectRatioValue() : null,
                principalPoint != null ? principalPoint.getInhomX() : null,
                principalPoint != null ? principalPoint.getInhomY() : null);
    }

    /**
     * Indicates whether no value is suggested.
     *
     * @return true if no value is suggested, false otherwise.
     */
    boolean isEmpty() {
        return skewness == null && horizontalFocalLength == null && verticalFocalLength == null && aspectRatio == null
                && principalPointX == null && principalPointY == null;
    }

    /**
     * Computes the residual of each suggested value, which is the value of the camera minus the suggested one, and its
     * derivatives respect to the intrinsic parameters. Neither of them includes the weight.
     *
     * @param intrinsics intrinsic parameters of the camera.
     * @param consumer   receives, for each suggested value, a new array with the derivatives of the residual respect to
     *                   the horizontal focal length, vertical focal length, horizontal principal point, vertical
     *                   principal point and skewness, and the residual.
     */
    void forEachResidual(
            final PinholeCameraIntrinsicParameters intrinsics, final ObjDoubleConsumer<double[]> consumer) {
        final var fx = intrinsics.getHorizontalFocalLength();
        final var fy = intrinsics.getVerticalFocalLength();
        if (skewness != null) {
            consumer.accept(gradient(SKEW), intrinsics.getSkewness() - skewness);
        }
        if (horizontalFocalLength != null) {
            consumer.accept(gradient(FX), fx - horizontalFocalLength);
        }
        if (verticalFocalLength != null) {
            consumer.accept(gradient(FY), fy - verticalFocalLength);
        }
        if (aspectRatio != null) {
            final var gradient = new double[AdjustedView.NUM_INTRINSICS];
            gradient[FX] = -fy / (fx * fx);
            gradient[FY] = 1.0 / fx;
            consumer.accept(gradient, fy / fx - aspectRatio);
        }
        if (principalPointX != null) {
            consumer.accept(gradient(PX), intrinsics.getHorizontalPrincipalPoint() - principalPointX);
        }
        if (principalPointY != null) {
            consumer.accept(gradient(PY), intrinsics.getVerticalPrincipalPoint() - principalPointY);
        }
    }

    /**
     * Creates the derivatives of the residual of an intrinsic parameter.
     *
     * @param position position of the parameter.
     * @return a new array which is one at the position and zero elsewhere.
     */
    private static double[] gradient(final int position) {
        final var result = new double[AdjustedView.NUM_INTRINSICS];
        result[position] = 1.0;
        return result;
    }
}
