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
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;

/**
 * Tests for {@link EuclideanReconstruction}.
 */
class EuclideanReconstructionTest {

    /**
     * Scale applied to the reconstruction.
     */
    private static final double SCALE = 3.0;

    /**
     * Size of the covariance of a camera whose pose only has been estimated.
     */
    private static final int POSE_SIZE = 6;

    /**
     * Size of the covariance of a camera whose pose and intrinsic parameters have been estimated.
     */
    private static final int POSE_AND_INTRINSICS_SIZE = 11;

    /**
     * Size of the covariance of a point.
     */
    private static final int POINT_SIZE = 3;

    /**
     * Position of the first coordinate of the camera centre within a camera covariance.
     */
    private static final int CENTRE_START = 3;

    /**
     * Position following the last coordinate of the camera centre within a camera covariance.
     */
    private static final int CENTRE_END = 6;

    /**
     * Identifier of the camera or point.
     */
    private static final String ID = "id";

    /**
     * Identifier of the view of the camera.
     */
    private static final int VIEW_ID = 2;

    /**
     * Quality score of the camera or point.
     */
    private static final double QUALITY_SCORE = 0.5;

    /**
     * Coordinate of the point.
     */
    private static final double COORDINATE = 1.0;

    /**
     * Maximum error allowed.
     */
    private static final double ERROR = 1e-10;

    /**
     * A pose covariance has its centre rows and columns multiplied by the scale.
     */
    @Test
    void createCamera_whenPoseCovariance_scalesCentreRowsAndColumns() throws AlgebraException {
        final var covariance = covariance(POSE_SIZE);
        final var metricCamera = metricCamera(covariance);

        final var result = EuclideanReconstruction.createCamera(metricCamera, new PinholeCamera(), SCALE);

        assertScaledCameraCovariance(covariance(POSE_SIZE), result.getCovariance());
    }

    /**
     * A covariance containing intrinsic parameters only has its centre rows and columns multiplied by the scale.
     */
    @Test
    void createCamera_whenPoseAndIntrinsicsCovariance_scalesCentreRowsAndColumns() throws AlgebraException {
        final var metricCamera = metricCamera(covariance(POSE_AND_INTRINSICS_SIZE));

        final var result = EuclideanReconstruction.createCamera(metricCamera, new PinholeCamera(), SCALE);

        assertScaledCameraCovariance(covariance(POSE_AND_INTRINSICS_SIZE), result.getCovariance());
    }

    /**
     * A camera without covariance produces a camera without covariance and the same data.
     */
    @Test
    void createCamera_whenNoCovariance_returnsCameraWithoutCovariance() {
        final var metricCamera = metricCamera(null);
        final var euclideanCamera = new PinholeCamera();

        final var result = EuclideanReconstruction.createCamera(metricCamera, euclideanCamera, SCALE);

        assertNull(result.getCovariance());
        assertSame(euclideanCamera, result.getCamera());
        assertEquals(ID, result.getId());
        assertEquals(VIEW_ID, result.getViewId());
        assertEquals(QUALITY_SCORE, result.getQualityScore(), 0.0);
    }

    /**
     * The covariance of the metric camera is left as it was.
     */
    @Test
    void createCamera_whenCovariance_doesNotModifyInput() throws AlgebraException {
        final var covariance = covariance(POSE_AND_INTRINSICS_SIZE);
        final var metricCamera = metricCamera(covariance);

        EuclideanReconstruction.createCamera(metricCamera, new PinholeCamera(), SCALE);

        assertSame(covariance, metricCamera.getCovariance());
        assertArrayEquals(covariance(POSE_AND_INTRINSICS_SIZE).getBuffer(), covariance.getBuffer(), 0.0);
    }

    /**
     * A point covariance is multiplied by the squared scale, and the metric one is left as it was.
     */
    @Test
    void createPoint_whenCovariance_multipliesBySquaredScale() throws AlgebraException {
        final var covariance = covariance(POINT_SIZE);
        final var metricPoint = metricPoint(covariance);
        final var euclideanPoint = Point3D.create();

        final var result = EuclideanReconstruction.createPoint(metricPoint, euclideanPoint, SCALE);

        assertSame(euclideanPoint, result.getPoint());
        assertScaledPointCovariance(result.getCovariance());
        assertArrayEquals(covariance(POINT_SIZE).getBuffer(), covariance.getBuffer(), 0.0);
    }

    /**
     * A point without covariance produces a point without covariance.
     */
    @Test
    void createPoint_whenNoCovariance_returnsPointWithoutCovariance() {
        final var result = EuclideanReconstruction.createPoint(metricPoint(null), Point3D.create(), SCALE);

        assertNull(result.getCovariance());
        assertEquals(ID, result.getId());
    }

    /**
     * Transformed points have their covariance multiplied by the squared scale.
     */
    @Test
    void createPoints_whenCovariance_multipliesBySquaredScale() throws AlgebraException {
        final var metricPoint = metricPoint(covariance(POINT_SIZE));

        final var result = EuclideanReconstruction.createPoints(List.of(metricPoint),
                new MetricTransformation3D(SCALE), SCALE);

        assertEquals(1, result.size());
        final var point = result.getFirst();
        assertEquals(SCALE * COORDINATE, point.getPoint().getInhomX(), ERROR);
        assertScaledPointCovariance(point.getCovariance());
    }

    /**
     * Creates a metric estimated camera.
     *
     * @param covariance covariance of the camera, which can be null.
     * @return the camera.
     */
    private static EstimatedCamera metricCamera(final Matrix covariance) {
        final var camera = new EstimatedCamera();
        camera.setId(ID);
        camera.setViewId(VIEW_ID);
        camera.setQualityScore(QUALITY_SCORE);
        camera.setCovariance(covariance);
        return camera;
    }

    /**
     * Creates a metric reconstructed point.
     *
     * @param covariance covariance of the point, which can be null.
     * @return the point.
     */
    private static ReconstructedPoint3D metricPoint(final Matrix covariance) {
        final var point = new ReconstructedPoint3D();
        point.setId(ID);
        point.setPoint(Point3D.create());
        point.getPoint().setInhomogeneousCoordinates(COORDINATE, COORDINATE, COORDINATE);
        point.setCovariance(covariance);
        return point;
    }

    /**
     * Creates a square matrix whose elements are all different.
     *
     * @param size number of rows and columns.
     * @return the matrix.
     * @throws AlgebraException if the matrix cannot be created.
     */
    private static Matrix covariance(final int size) throws AlgebraException {
        final var result = new Matrix(size, size);
        for (var i = 0; i < size; i++) {
            for (var j = 0; j < size; j++) {
                result.setElementAt(i, j, 1.0 + i * size + j);
            }
        }
        return result;
    }

    /**
     * Checks that a camera covariance has been scaled by blocks.
     *
     * @param original covariance before scaling.
     * @param scaled   scaled covariance.
     */
    private static void assertScaledCameraCovariance(final Matrix original, final Matrix scaled) {
        assertNotNull(scaled);
        assertEquals(original.getRows(), scaled.getRows());
        assertEquals(original.getColumns(), scaled.getColumns());
        for (var i = 0; i < original.getRows(); i++) {
            for (var j = 0; j < original.getColumns(); j++) {
                final var expected = original.getElementAt(i, j) * factor(i) * factor(j);
                assertEquals(expected, scaled.getElementAt(i, j), ERROR);
            }
        }
    }

    /**
     * Gets the factor by which a parameter of a camera changes with the scale.
     *
     * @param position position of the parameter within the covariance.
     * @return the scale for the coordinates of the centre, one otherwise.
     */
    private static double factor(final int position) {
        return position >= CENTRE_START && position < CENTRE_END ? SCALE : 1.0;
    }

    /**
     * Checks that a point covariance has been multiplied by the squared scale.
     *
     * @param scaled scaled covariance.
     * @throws AlgebraException if the expected covariance cannot be created.
     */
    private static void assertScaledPointCovariance(final Matrix scaled) throws AlgebraException {
        assertNotNull(scaled);
        final var expected = covariance(POINT_SIZE).multiplyByScalarAndReturnNew(SCALE * SCALE);
        assertArrayEquals(expected.getBuffer(), scaled.getBuffer(), ERROR);
    }
}
