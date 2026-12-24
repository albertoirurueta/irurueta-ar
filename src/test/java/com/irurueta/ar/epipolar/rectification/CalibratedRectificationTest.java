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
package com.irurueta.ar.epipolar.rectification;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Rotation3D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.mockito.Mockito.mock;

/**
 * Tests for {@link CalibratedRectification}.
 */
class CalibratedRectificationTest {

    /**
     * Width of the rectified images.
     */
    private static final int WIDTH = 640;

    /**
     * Height of the rectified images.
     */
    private static final int HEIGHT = 480;

    /**
     * Focal length of the cameras, in pixels.
     */
    private static final double FOCAL_LENGTH = 600.0;

    /**
     * Baseline between both cameras.
     */
    private static final double BASELINE = 0.1;

    /**
     * Depth of the test point.
     */
    private static final double DEPTH = 5.0;

    /**
     * Horizontal coordinate of the test point.
     */
    private static final double POINT_X = 0.3;

    /**
     * Vertical coordinate of the test point.
     */
    private static final double POINT_Y = -0.2;

    /**
     * Allowed error.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Zero disparity with negative sign.
     */
    private static final double NEGATIVE_ZERO = -0.0;

    /**
     * The disparity of a point at a known depth converts back to that depth.
     *
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    @Test
    void disparityToDepth_whenPointAtKnownDepth_returnsDepth() throws AlgebraException, CameraException {
        final var rectification = createRectification(BASELINE);
        final var point = new InhomogeneousPoint3D(POINT_X, POINT_Y, DEPTH);

        final var disparity = disparity(rectification, point);

        assertEquals(DEPTH, rectification.disparityToDepth(disparity), ABSOLUTE_ERROR);
    }

    /**
     * With the right camera at the left of the left one, the depth is still positive.
     *
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    @Test
    void disparityToDepth_whenBaselineIsNegative_returnsPositiveDepth() throws AlgebraException, CameraException {
        final var rectification = createRectification(-BASELINE);
        final var point = new InhomogeneousPoint3D(POINT_X, POINT_Y, DEPTH);

        final var disparity = disparity(rectification, point);

        assertEquals(DEPTH, rectification.disparityToDepth(disparity), ABSOLUTE_ERROR);
    }

    /**
     * A null disparity corresponds to a point at infinity, whatever the sign of the baseline.
     *
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    @Test
    void disparityToDepth_whenDisparityIsZero_returnsInfinity() throws AlgebraException, CameraException {
        final var rectification = createRectification(-BASELINE);

        assertEquals(Double.POSITIVE_INFINITY, rectification.disparityToDepth(0.0));
        assertEquals(Double.POSITIVE_INFINITY, rectification.disparityToDepth(NEGATIVE_ZERO));
    }

    /**
     * The baseline provided to the constructor is returned with its sign.
     *
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    @Test
    void getBaseline_whenNegative_returnsSignedValue() throws AlgebraException, CameraException {
        assertEquals(-BASELINE, createRectification(-BASELINE).getBaseline());
    }

    /**
     * The method is always the calibrated one.
     *
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    @Test
    void getMethod_whenCalled_returnsCalibrated() throws AlgebraException, CameraException {
        assertEquals(RectifierMethod.CALIBRATED, createRectification(BASELINE).getMethod());
    }

    /**
     * The left camera is returned as a copy with the same matrix.
     *
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    @Test
    void getLeftCamera_whenCalled_returnsCopy() throws AlgebraException, CameraException {
        final var rectification = createRectification(BASELINE);

        final var camera = rectification.getLeftCamera();

        assertNotSame(camera, rectification.getLeftCamera());
        assertEquals(createCamera(0.0).getInternalMatrix(), camera.getInternalMatrix());
    }

    /**
     * The right camera is returned as a copy with the same matrix.
     *
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    @Test
    void getRightCamera_whenCalled_returnsCopy() throws AlgebraException, CameraException {
        final var rectification = createRectification(BASELINE);

        final var camera = rectification.getRightCamera();

        assertNotSame(camera, rectification.getRightCamera());
        assertEquals(createCamera(BASELINE).getInternalMatrix(), camera.getInternalMatrix());
    }

    /**
     * Creates a camera without rotation located on the horizontal axis.
     *
     * @param centerX horizontal coordinate of the camera center.
     * @return a new camera.
     * @throws AlgebraException never thrown.
     */
    private static PinholeCamera createCamera(final double centerX) throws AlgebraException {
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, WIDTH / 2.0,
                HEIGHT / 2.0, 0.0);
        return new PinholeCamera(intrinsic, Rotation3D.create(), new InhomogeneousPoint3D(centerX, 0.0, 0.0));
    }

    /**
     * Creates a calibrated rectification with a given baseline.
     *
     * @param baseline signed baseline.
     * @return a new rectification.
     * @throws AlgebraException never thrown.
     * @throws CameraException  never thrown.
     */
    private static CalibratedRectification createRectification(final double baseline)
            throws AlgebraException, CameraException {
        return new CalibratedRectification(mock(HomographyRectificationMapping.class),
                mock(HomographyRectificationMapping.class), WIDTH, HEIGHT, createCamera(0.0), createCamera(baseline),
                baseline);
    }

    /**
     * Computes the disparity of a point projected with the rectified cameras.
     *
     * @param rectification rectification containing the cameras.
     * @param point         point to be projected.
     * @return the disparity.
     */
    private static double disparity(final CalibratedRectification rectification, final Point3D point) {
        final var left = rectification.getLeftCamera().project(point);
        final var right = rectification.getRightCamera().project(point);
        return left.getInhomX() - right.getInhomX();
    }
}
