/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;
import com.irurueta.sorting.Sorter;

import java.util.Arrays;
import java.util.List;

/**
 * Validates the initial pair of cameras of a reconstruction, which is useless if the cameras or the points cannot be
 * computed, or if the views have not enough parallax, as happens when there is only a rotation between them.
 */
final class InitialPairValidation {

    /**
     * Smallest median triangulation angle that is ever accepted, in radians, whatever the configured minimum is. Below
     * it, depths of points cannot be told apart from numerical errors.
     */
    private static final double MIN_ANGLE = Math.toRadians(1e-4);

    /**
     * Constructor.
     */
    private InitialPairValidation() {
    }

    /**
     * Validates an initial pair of cameras and their points. The triangulation angle of a point is the angle between
     * the rays going from the centres of both cameras to that point. Only finite points are taken into account. Neither
     * the cameras nor the points are modified.
     *
     * @param estimation   estimated pair of cameras.
     * @param points       points reconstructed with both cameras.
     * @param minimumAngle minimum median triangulation angle, in radians. A smaller value than 0.0001 degrees has no
     *                     effect.
     * @return outcome holding the median triangulation angle in radians. It fails with
     * {@link ReconstructionFailureReason#INITIAL_CAMERAS_ESTIMATION_FAILED} if a camera is not finite or has no finite
     * centre, or if no point is finite, and with {@link ReconstructionFailureReason#PARALLAX_TOO_LOW} if the median
     * angle is below the minimum.
     */
    static StepOutcome<Double> validate(final InitialCamerasEstimation.Result estimation, final List<Point3D> points,
                                        final double minimumAngle) {
        try {
            final var center1 = finiteCenter(estimation.previousCamera().getCamera());
            final var center2 = finiteCenter(estimation.currentCamera().getCamera());
            if (center1 == null || center2 == null) {
                return StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, null);
            }

            final var angles = points.stream()
                    .filter(InitialPairValidation::isFinite)
                    .mapToDouble(point -> angle(center1, center2, point))
                    .toArray();
            if (angles.length == 0) {
                return StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, null);
            }

            final var median = Sorter.<Double>create().median(angles);
            if (median < Math.max(MIN_ANGLE, minimumAngle)) {
                return StepOutcome.failure(ReconstructionFailureReason.PARALLAX_TOO_LOW, null);
            }
            return StepOutcome.success(median);
        } catch (final CameraException | NotAvailableException e) {
            return StepOutcome.failure(ReconstructionFailureReason.INITIAL_CAMERAS_ESTIMATION_FAILED, e);
        }
    }

    /**
     * Computes the centre of a camera. A copy of the camera is decomposed, so that the provided one is not modified.
     *
     * @param camera camera.
     * @return centre of the camera, or null if the camera is not finite or its centre is at infinity.
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the centre is not available after decomposing the camera.
     */
    private static Point3D finiteCenter(final PinholeCamera camera) throws CameraException, NotAvailableException {
        // decomposing a matrix having values that are not finite is not reliable
        if (!Arrays.stream(camera.getInternalMatrix().getBuffer()).allMatch(Double::isFinite)) {
            return null;
        }

        final var copy = camera.copy();
        copy.decompose(false, true);
        final var center = copy.getCameraCenter();

        // a centre at infinity can have huge but finite inhomogeneous coordinates
        return !center.isAtInfinity() && isFinite(center) ? center : null;
    }

    /**
     * Indicates whether all inhomogeneous coordinates of a point are finite.
     *
     * @param point point to be checked.
     * @return true if the point is finite, false otherwise.
     */
    private static boolean isFinite(final Point3D point) {
        return Double.isFinite(point.getInhomX()) && Double.isFinite(point.getInhomY())
                && Double.isFinite(point.getInhomZ());
    }

    /**
     * Computes the angle between the rays going from two camera centres to a point. The arc tangent of the norms of the
     * cross and dot products is used because, unlike the arc cosine, it is accurate for tiny angles.
     *
     * @param center1 centre of the first camera.
     * @param center2 centre of the second camera.
     * @param point   point seen by both cameras.
     * @return angle in radians, which is zero if the point is at one of the centres.
     */
    private static double angle(final Point3D center1, final Point3D center2, final Point3D point) {
        final var ray1 = direction(center1, point);
        final var ray2 = direction(center2, point);

        final var crossX = ray1[1] * ray2[2] - ray1[2] * ray2[1];
        final var crossY = ray1[2] * ray2[0] - ray1[0] * ray2[2];
        final var crossZ = ray1[0] * ray2[1] - ray1[1] * ray2[0];
        final var dot = ray1[0] * ray2[0] + ray1[1] * ray2[1] + ray1[2] * ray2[2];

        return Math.atan2(Math.hypot(Math.hypot(crossX, crossY), crossZ), dot);
    }

    /**
     * Computes the direction of the ray going from a camera centre to a point. It has unit length, so that the products
     * of far away points do not overflow.
     *
     * @param center centre of a camera.
     * @param point  point.
     * @return coordinates of the direction, which are zero if both points are the same.
     */
    private static double[] direction(final Point3D center, final Point3D point) {
        final var x = point.getInhomX() - center.getInhomX();
        final var y = point.getInhomY() - center.getInhomY();
        final var z = point.getInhomZ() - center.getInhomZ();
        final var norm = Math.hypot(Math.hypot(x, y), z);

        return norm > 0.0
                ? new double[]{x / norm, y / norm, z / norm}
                : new double[Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH];
    }
}
