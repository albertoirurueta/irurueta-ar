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
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.epipolar.EssentialMatrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.estimators.NotReadyException;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link AutomaticRectifier}.
 */
class AutomaticRectifierTest {

    /**
     * Width of the images.
     */
    private static final int WIDTH = 640;

    /**
     * Height of the images.
     */
    private static final int HEIGHT = 480;

    /**
     * Focal length of the cameras.
     */
    private static final double FOCAL_LENGTH = 600.0;

    /**
     * Seed of the random points, so that tests are repeatable.
     */
    private static final long SEED = 60L;

    /**
     * Number of matched points.
     */
    private static final int MATCHES = 100;

    /**
     * Allowed difference between the rows of a match of a planar rectification, in pixels.
     */
    private static final double PLANAR_ROW_ERROR = 1e-6;

    /**
     * Allowed difference between the rows of a match of a polar rectification, in pixels.
     */
    private static final double POLAR_ROW_ERROR = 0.5;

    /**
     * Largest horizontal and vertical coordinate of the random points.
     */
    private static final double MAX_LATERAL = 2.0;

    /**
     * Smallest depth of the random points.
     */
    private static final double MIN_DEPTH = 4.0;

    /**
     * Range of depths of the random points.
     */
    private static final double DEPTH_RANGE = 6.0;

    /**
     * Number of rows and columns of a fundamental matrix.
     */
    private static final int MATRIX_SIZE = 3;

    /**
     * The method of the rectifier is automatic.
     */
    @Test
    void getMethod_whenCalled_returnsAutomatic() {
        assertEquals(RectifierMethod.AUTOMATIC, new AutomaticRectifier().getMethod());
    }

    /**
     * Without data no rectification can be computed.
     */
    @Test
    void rectify_whenNotReady_throwsNotReadyException() {
        final var rectifier = new AutomaticRectifier();

        assertThrows(NotReadyException.class, rectifier::rectify);
    }

    /**
     * A forward moving camera has its epipoles inside the images, hence polar rectification is used.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipoleInsideImage_returnsPolar() throws Exception {
        final var cameras = forwardCameras();
        final var rectifier = createRectifier();
        rectifier.setFundamentalMatrix(fundamentalMatrix(cameras));

        final var result = rectifier.rectify();

        assertEquals(RectifierMethod.POLAR, result.getMethod());
        assertSameRows(result, cameras, POLAR_ROW_ERROR);
    }

    /**
     * With the epipoles outside the images, planar rectification is used.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipolesOutsideImages_returnsPlanar() throws Exception {
        final var cameras = sidewaysCameras();
        final var rectifier = createRectifier();
        rectifier.setFundamentalMatrix(fundamentalMatrix(cameras));

        final var result = rectifier.rectify();

        assertEquals(RectifierMethod.HARTLEY, result.getMethod());
        assertInstanceOf(PlanarRectification.class, result);
        assertSameRows(result, cameras, PLANAR_ROW_ERROR);
    }

    /**
     * With cameras, the calibrated planar method is used.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenCamerasKnown_returnsCalibrated() throws Exception {
        final var cameras = sidewaysCameras();
        final var rectifier = createRectifier();
        rectifier.setCameras(cameras.left(), cameras.right());

        final var result = rectifier.rectify();

        assertEquals(RectifierMethod.CALIBRATED, result.getMethod());
        assertInstanceOf(CalibratedRectification.class, result);
        assertSameRows(result, cameras, PLANAR_ROW_ERROR);
    }

    /**
     * With cameras whose epipoles are inside the images, polar rectification is used.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenCamerasWithEpipoleInsideImage_returnsPolar() throws Exception {
        final var cameras = forwardCameras();
        final var rectifier = createRectifier();
        rectifier.setCameras(cameras.left(), cameras.right());

        final var result = rectifier.rectify();

        assertEquals(RectifierMethod.POLAR, result.getMethod());
        assertSameRows(result, cameras, POLAR_ROW_ERROR);
    }

    /**
     * With an essential matrix, the planar method for uncalibrated views is used.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEssentialMatrixProvided_returnsHartley() throws Exception {
        final var cameras = sidewaysCameras();
        final var intrinsic = createIntrinsicParameters();
        final var rectifier = createRectifier();
        rectifier.setEssentialMatrix(new EssentialMatrix(new PinholeCamera(cameras.left()),
                new PinholeCamera(cameras.right())), intrinsic, intrinsic);

        final var result = rectifier.rectify();

        assertEquals(RectifierMethod.HARTLEY, result.getMethod());
        assertSameRows(result, cameras, PLANAR_ROW_ERROR);
    }

    /**
     * Polar rectification is used when both epipoles are outside the images but no planar rectification exists.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenNoPlanarRectificationExists_returnsPolar() throws Exception {
        // both epipoles are at (-1, 240), and lines are matched with a rotation of 90 degrees around the epipole
        final var epipole = new double[]{-1.0, HEIGHT / 2.0, 1.0};
        final var rotation = new Matrix(MATRIX_SIZE, MATRIX_SIZE);
        rotation.setElementAt(0, 1, -1.0);
        rotation.setElementAt(0, 2, epipole[0] + epipole[1]);
        rotation.setElementAt(1, 0, 1.0);
        rotation.setElementAt(1, 2, epipole[1] - epipole[0]);
        rotation.setElementAt(2, 2, 1.0);
        final var rectifier = createRectifier();
        rectifier.setFundamentalMatrix(new FundamentalMatrix(
                Utils.skewMatrix(epipole).multiplyAndReturnNew(rotation)));

        final var result = rectifier.rectify();

        assertEquals(RectifierMethod.POLAR, result.getMethod());
    }

    /**
     * Matched points are given to the method which is used.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMatchesProvided_usesThem() throws Exception {
        final var cameras = sidewaysCameras();
        final var leftPoints = points().stream().map(cameras.left()::project).toList();
        final var rightPoints = points().stream().map(cameras.right()::project).toList();
        final var rectifier = createRectifier();
        rectifier.setFundamentalMatrix(fundamentalMatrix(cameras));
        rectifier.setMatchedPoints(leftPoints, rightPoints);
        final var hartley = new HartleyRectifier();
        hartley.setFundamentalMatrix(fundamentalMatrix(cameras));
        hartley.setLeftImageSize(WIDTH, HEIGHT);
        hartley.setRightImageSize(WIDTH, HEIGHT);
        hartley.setMatchedPoints(leftPoints, rightPoints);
        final var expected = hartley.rectify();

        final var result = assertInstanceOf(PlanarRectification.class, rectifier.rectify());

        assertEquals(expected.getRightTransformation().asMatrix(), result.getRightTransformation().asMatrix());
    }

    /**
     * Checks that matches have the same row once rectified.
     *
     * @param result  rectification.
     * @param cameras pair of cameras.
     * @param error   allowed difference of rows.
     */
    private static void assertSameRows(final Rectification result, final Cameras cameras, final double error) {
        for (final var point : points()) {
            final var left = new InhomogeneousPoint2D();
            final var right = new InhomogeneousPoint2D();
            assertTrue(result.getLeftMapping().toRectified(cameras.left().project(point), left));
            assertTrue(result.getRightMapping().toRectified(cameras.right().project(point), right));
            assertEquals(left.getInhomY(), right.getInhomY(), error);
        }
    }

    /**
     * Creates the random points of the scene.
     *
     * @return the points.
     */
    private static List<Point3D> points() {
        final var random = new Random(SEED);
        final var result = new ArrayList<Point3D>();
        for (var i = 0; i < MATCHES; i++) {
            result.add(new InhomogeneousPoint3D(MAX_LATERAL * (2.0 * random.nextDouble() - 1.0),
                    MAX_LATERAL * (2.0 * random.nextDouble() - 1.0),
                    MIN_DEPTH + DEPTH_RANGE * random.nextDouble()));
        }
        return result;
    }

    /**
     * Creates a rectifier for images of the default size.
     *
     * @return a new rectifier.
     */
    private static AutomaticRectifier createRectifier() {
        final var result = new AutomaticRectifier();
        result.setLeftImageSize(WIDTH, HEIGHT);
        result.setRightImageSize(WIDTH, HEIGHT);
        return result;
    }

    /**
     * Creates the intrinsic parameters of the cameras.
     *
     * @return the intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters createIntrinsicParameters() {
        return new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, WIDTH / 2.0, HEIGHT / 2.0, 0.0);
    }

    /**
     * Creates cameras with a mostly horizontal baseline, whose epipoles are far outside the images.
     *
     * @return the cameras.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static Cameras sidewaysCameras() throws GeometryException, AlgebraException {
        final var intrinsic = createIntrinsicParameters();
        return new Cameras(
                new PinholeCamera(intrinsic, new Quaternion(), new InhomogeneousPoint3D(0.0, 0.0, 0.0)),
                new PinholeCamera(intrinsic, new Quaternion(0.02, -0.05, 0.03),
                        new InhomogeneousPoint3D(1.0, 0.1, 0.1)));
    }

    /**
     * Creates cameras of a forward motion, whose epipoles are at the center of the images.
     *
     * @return the cameras.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static Cameras forwardCameras() throws GeometryException, AlgebraException {
        final var intrinsic = createIntrinsicParameters();
        return new Cameras(
                new PinholeCamera(intrinsic, new Quaternion(), new InhomogeneousPoint3D(0.0, 0.0, 0.0)),
                new PinholeCamera(intrinsic, new Quaternion(), new InhomogeneousPoint3D(0.0, 0.0, 1.0)));
    }

    /**
     * Gets the fundamental matrix of a pair of cameras, without modifying them.
     *
     * @param cameras pair of cameras.
     * @return the fundamental matrix.
     * @throws Exception never thrown.
     */
    private static FundamentalMatrix fundamentalMatrix(final Cameras cameras) throws Exception {
        return new FundamentalMatrix(new PinholeCamera(cameras.left()), new PinholeCamera(cameras.right()));
    }

    /**
     * Pair of cameras.
     *
     * @param left  left camera.
     * @param right right camera.
     */
    private record Cameras(PinholeCamera left, PinholeCamera right) {
    }
}
