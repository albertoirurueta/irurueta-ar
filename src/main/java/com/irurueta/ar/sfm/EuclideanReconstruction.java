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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.geometry.MetricTransformation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;

import java.util.ArrayList;
import java.util.List;

/**
 * Upgrades cameras and reconstructed points from a metric stratum (i.e. up to scale) to a Euclidean one (i.e. with
 * actual scale).
 * This class gathers the code that is common to all re-constructors, which only differ on how the scale is
 * obtained.
 */
final class EuclideanReconstruction {

    /**
     * Position of the first coordinate of the camera centre within a camera covariance matrix, which follows the
     * three rotation increments.
     */
    private static final int CENTRE_START = 3;

    /**
     * Position following the last coordinate of the camera centre within a camera covariance matrix.
     */
    private static final int CENTRE_END = 6;

    /**
     * Constructor.
     */
    private EuclideanReconstruction() {
    }

    /**
     * Creates an estimated Euclidean camera from a metric estimated one.
     * The camera covariance is expressed respect to 3 rotation increments, the 3 coordinates of the camera centre and,
     * optionally, the intrinsic parameters. Only the centre changes with the scale, so its rows and columns are
     * multiplied by the scale, while the remaining elements are preserved.
     *
     * @param metricCamera    metric estimated camera.
     * @param euclideanCamera camera in the Euclidean stratum.
     * @param scale           scale used to scale the covariance.
     * @return estimated Euclidean camera.
     */
    static EstimatedCamera createCamera(final EstimatedCamera metricCamera, final PinholeCamera euclideanCamera,
                                        final double scale) {
        final var result = new EstimatedCamera();
        result.setId(metricCamera.getId());
        result.setCamera(euclideanCamera);
        result.setViewId(metricCamera.getViewId());
        result.setQualityScore(metricCamera.getQualityScore());
        if (metricCamera.getCovariance() != null) {
            result.setCovariance(scaleCameraCovariance(metricCamera.getCovariance(), scale));
        }
        return result;
    }

    /**
     * Creates a reconstructed Euclidean point from a metric one.
     *
     * @param metricPoint    metric reconstructed point.
     * @param euclideanPoint point in the Euclidean stratum.
     * @param scale          scale used to scale the covariance, which is multiplied by its square.
     * @return reconstructed Euclidean point.
     */
    static ReconstructedPoint3D createPoint(final ReconstructedPoint3D metricPoint, final Point3D euclideanPoint,
                                            final double scale) {
        final var result = new ReconstructedPoint3D();
        result.setId(metricPoint.getId());
        result.setPoint(euclideanPoint);
        result.setInlier(metricPoint.isInlier());
        result.setQualityScore(metricPoint.getQualityScore());
        if (metricPoint.getCovariance() != null) {
            result.setCovariance(metricPoint.getCovariance().multiplyByScalarAndReturnNew(scale * scale));
        }
        result.setColorData(metricPoint.getColorData());
        return result;
    }

    /**
     * Creates the reconstructed Euclidean points of provided metric ones.
     *
     * @param metricPoints   metric reconstructed points.
     * @param transformation transformation applied to all points.
     * @param scale          scale used to scale the covariances.
     * @return reconstructed Euclidean points.
     * @throws AlgebraException if points cannot be transformed.
     */
    static List<ReconstructedPoint3D> createPoints(
            final List<ReconstructedPoint3D> metricPoints, final MetricTransformation3D transformation,
            final double scale) throws AlgebraException {
        final var numPoints = metricPoints.size();
        final var metricReconstructedPoints3D = new ArrayList<Point3D>();
        for (final var reconstructedPoint : metricPoints) {
            metricReconstructedPoints3D.add(reconstructedPoint.getPoint());
        }

        final var euclideanReconstructedPoints3D = transformation.transformPointsAndReturnNew(
                metricReconstructedPoints3D);

        // set scaled points into result
        final var result = new ArrayList<ReconstructedPoint3D>();
        for (var i = 0; i < numPoints; i++) {
            result.add(createPoint(metricPoints.get(i), euclideanReconstructedPoints3D.get(i), scale));
        }
        return result;
    }

    /**
     * Scales in place the cameras and reconstructed points of a pair of views.
     *
     * @param camera1        estimated first camera, which is updated.
     * @param camera2        estimated second camera, which is updated.
     * @param points         reconstructed points, which are updated.
     * @param transformation transformation applied to cameras and points.
     * @throws AlgebraException if cameras or points cannot be transformed.
     */
    static void transformInPlace(final EstimatedCamera camera1, final EstimatedCamera camera2,
                                 final List<ReconstructedPoint3D> points, final MetricTransformation3D transformation)
            throws AlgebraException {
        final var pinholeCamera1 = camera1.getCamera();
        final var pinholeCamera2 = camera2.getCamera();

        // update scale of cameras
        transformation.transform(pinholeCamera1);
        transformation.transform(pinholeCamera2);

        camera1.setCamera(pinholeCamera1);
        camera2.setCamera(pinholeCamera2);

        // update scale of reconstructed points
        final var numPoints = points.size();
        final var reconstructedPoints3D = new ArrayList<Point3D>();
        for (final var reconstructedPoint : points) {
            reconstructedPoints3D.add(reconstructedPoint.getPoint());
        }

        transformation.transformAndOverwritePoints(reconstructedPoints3D);

        // set scaled points into result
        for (var i = 0; i < numPoints; i++) {
            points.get(i).setPoint(reconstructedPoints3D.get(i));
        }
    }

    /**
     * Scales the camera centre within a camera covariance matrix. Elements relating two coordinates of the centre are
     * multiplied by the squared scale, and elements relating a coordinate of the centre with any other parameter are
     * multiplied by the scale.
     *
     * @param covariance camera covariance, which is not modified.
     * @param scale      scale applied to the camera centre.
     * @return a new scaled covariance matrix.
     */
    private static Matrix scaleCameraCovariance(final Matrix covariance, final double scale) {
        final var result = covariance.multiplyByScalarAndReturnNew(1.0);
        final var size = result.getRows();
        for (var i = CENTRE_START; i < CENTRE_END; i++) {
            for (var j = 0; j < size; j++) {
                result.setElementAt(i, j, result.getElementAt(i, j) * scale);
                result.setElementAt(j, i, result.getElementAt(j, i) * scale);
            }
        }
        return result;
    }
}
