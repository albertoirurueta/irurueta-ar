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
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.NotReadyException;
import org.junit.jupiter.api.Test;

import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link CalibratedRectifier}.
 */
class CalibratedRectifierTest {

    /**
     * Width of the images.
     */
    private static final int WIDTH = 640;

    /**
     * Height of the images.
     */
    private static final int HEIGHT = 480;

    /**
     * Width of a larger right image.
     */
    private static final int LARGE_WIDTH = 800;

    /**
     * Height of a larger right image.
     */
    private static final int LARGE_HEIGHT = 600;

    /**
     * Focal length of the cameras, in pixels.
     */
    private static final double FOCAL_LENGTH = 600.0;

    /**
     * Focal length of a different right camera, in pixels.
     */
    private static final double OTHER_FOCAL_LENGTH = 700.0;

    /**
     * Horizontal principal point of a different right camera.
     */
    private static final double OTHER_PRINCIPAL_X = 390.0;

    /**
     * Vertical principal point of a different right camera.
     */
    private static final double OTHER_PRINCIPAL_Y = 310.0;

    /**
     * Baseline between both cameras.
     */
    private static final double BASELINE = 0.1;

    /**
     * Coordinate of cameras which are far from the origin, such as Earth-centered coordinates in meters.
     */
    private static final double FAR_CENTER = 6e6;

    /**
     * Allowed error for cameras which are far from the origin.
     */
    private static final double FAR_ERROR = 1e-5;

    /**
     * Relative rotation between both cameras, in degrees.
     */
    private static final double RELATIVE_ROTATION = 5.0;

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
     * Displacement of the right camera of a forward moving pair.
     */
    private static final double FORWARD_MOTION = 0.5;

    /**
     * Rotation of a camera whose image would be behind the rectified camera, in degrees.
     */
    private static final double BEHIND_ROTATION = -135.0;

    /**
     * Rotation of a camera looking backwards, in degrees.
     */
    private static final double BACKWARDS_ROTATION = 180.0;

    /**
     * Negative scale applied to a camera matrix.
     */
    private static final double NEGATIVE_SCALE = -2.0;

    /**
     * Allowed error of exact computations.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Allowed difference between the rows of a match, in pixels.
     */
    private static final double ROW_ERROR = 1e-6;

    /**
     * Number of matches to be checked.
     */
    private static final int MATCHES = 100;

    /**
     * Seed of the random points.
     */
    private static final long SEED = 60L;

    /**
     * Largest absolute horizontal and vertical coordinates of random points.
     */
    private static final double POINT_RANGE = 1.0;

    /**
     * Smallest depth of random points.
     */
    private static final double MIN_DEPTH = 4.0;

    /**
     * Range of depths of random points.
     */
    private static final double DEPTH_RANGE = 2.0;

    /**
     * A new instance is not ready and uses the calibrated method.
     */
    @Test
    void constructor_whenCalled_isNotReady() {
        final var rectifier = new CalibratedRectifier();

        assertFalse(rectifier.isReady());
        assertEquals(RectifierMethod.CALIBRATED, rectifier.getMethod());
    }

    /**
     * Without cameras the rectifier is not ready, even with another epipolar geometry.
     *
     * @throws Exception never thrown.
     */
    @Test
    void isReady_whenOnlyFundamentalMatrix_returnsFalse() throws Exception {
        final var rectifier = new CalibratedRectifier();
        rectifier.setFundamentalMatrix(new FundamentalMatrix(createCamera(0.0, 0.0, 0.0),
                createCamera(BASELINE, 0.0, 0.0)));
        rectifier.setLeftImageSize(WIDTH, HEIGHT);
        rectifier.setRightImageSize(WIDTH, HEIGHT);

        assertFalse(rectifier.isReady());
        assertThrows(NotReadyException.class, rectifier::rectify);
    }

    /**
     * With cameras but without image sizes the rectifier is not ready.
     *
     * @throws Exception never thrown.
     */
    @Test
    void isReady_whenImageSizesAreMissing_returnsFalse() throws Exception {
        final var rectifier = new CalibratedRectifier();
        rectifier.setCameras(createCamera(0.0, 0.0, 0.0), createCamera(BASELINE, 0.0, 0.0));

        assertFalse(rectifier.isReady());
    }

    /**
     * Rectified cameras share rotation and intrinsic parameters, keep their centers, and a disparity converts back to
     * the depth of the point.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenCamerasKnown_rectifiedCamerasShareRotationAndIntrinsics() throws Exception {
        final var left = createCamera(0.0, 0.0, -RELATIVE_ROTATION / 2.0);
        final var right = createCamera(BASELINE, 0.0, RELATIVE_ROTATION / 2.0);
        final var rectifier = createRectifier(left, right);
        assertTrue(rectifier.isReady());

        final var result = rectifier.rectify();

        final var rectifiedLeft = decompose(result.getLeftCamera());
        final var rectifiedRight = decompose(result.getRightCamera());
        assertTrue(rectifiedLeft.getCameraRotation().asInhomogeneousMatrix()
                .equals(rectifiedRight.getCameraRotation().asInhomogeneousMatrix(), ABSOLUTE_ERROR));
        assertTrue(rectifiedLeft.getIntrinsicParameters().getInternalMatrix()
                .equals(rectifiedRight.getIntrinsicParameters().getInternalMatrix(), ABSOLUTE_ERROR));
        assertTrue(rectifiedLeft.getCameraCenter().equals(new InhomogeneousPoint3D(0.0, 0.0, 0.0),
                ABSOLUTE_ERROR));
        assertTrue(rectifiedRight.getCameraCenter().equals(new InhomogeneousPoint3D(BASELINE, 0.0, 0.0),
                ABSOLUTE_ERROR));
        assertEquals(BASELINE, result.getBaseline(), ABSOLUTE_ERROR);

        // due to the symmetry of the rotations, the depth of the point is the same in the rectified cameras
        final var point = new InhomogeneousPoint3D(POINT_X, POINT_Y, DEPTH);
        final var leftPoint = new InhomogeneousPoint2D();
        final var rightPoint = new InhomogeneousPoint2D();
        assertTrue(result.getLeftMapping().toRectified(left.project(point), leftPoint));
        assertTrue(result.getRightMapping().toRectified(right.project(point), rightPoint));
        assertEquals(DEPTH, result.disparityToDepth(leftPoint.getInhomX() - rightPoint.getInhomX()),
                ABSOLUTE_ERROR);
    }

    /**
     * Matches of random points share the row, inside the rectified images, and transformations agree with projecting
     * through the rectified cameras.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenCamerasKnown_matchesShareRowAndAgreeWithRectifiedCameras() throws Exception {
        final var left = createCamera(0.0, 0.0, -RELATIVE_ROTATION);
        final var right = createCamera(BASELINE, BASELINE, RELATIVE_ROTATION);

        final var result = createRectifier(left, right).rectify();

        assertConsistent(left, right, result);
    }

    /**
     * With the right camera at the left of the left one, the baseline is negative and the depth positive.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenRightCameraIsAtTheLeft_returnsNegativeBaselineAndPositiveDepth() throws Exception {
        final var left = createCamera(0.0, 0.0, 0.0);
        final var right = createCamera(-BASELINE, 0.0, 0.0);

        final var result = createRectifier(left, right).rectify();

        assertEquals(-BASELINE, result.getBaseline(), ABSOLUTE_ERROR);
        final var point = new InhomogeneousPoint3D(POINT_X, POINT_Y, DEPTH);
        final var disparity = result.getLeftCamera().project(point).getInhomX()
                - result.getRightCamera().project(point).getInhomX();
        assertEquals(DEPTH, result.disparityToDepth(disparity), ABSOLUTE_ERROR);
        assertConsistent(left, right, result);
    }

    /**
     * The baseline, the depth and the rows are accurate when cameras are far from the origin, as in georeferenced
     * coordinates.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenCamerasAreFarFromOrigin_keepsAccuracy() throws Exception {
        final var angle = RELATIVE_ROTATION / 2.0;
        final var far = createRectifier(createCamera(FAR_CENTER, FAR_CENTER, -angle),
                createCamera(FAR_CENTER + BASELINE, FAR_CENTER, angle)).rectify();

        assertEquals(BASELINE, far.getBaseline(), FAR_ERROR);
        // the same cameras close to the origin are used to obtain accurate projections
        final var point = new InhomogeneousPoint3D(POINT_X, POINT_Y, DEPTH);
        final var left = map(far.getLeftMapping(), createCamera(0.0, 0.0, -angle), point);
        final var right = map(far.getRightMapping(), createCamera(BASELINE, 0.0, angle), point);
        assertEquals(left.getInhomY(), right.getInhomY(), FAR_ERROR);
        assertEquals(DEPTH, far.disparityToDepth(left.getInhomX() - right.getInhomX()), FAR_ERROR);
    }

    /**
     * With a vertical motion, matches still share the row.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMotionIsVertical_matchesShareRow() throws Exception {
        final var left = createCamera(0.0, 0.0, 0.0);
        final var right = createCamera(0.0, BASELINE, 0.0);

        final var result = createRectifier(left, right).rectify();

        assertConsistent(left, right, result);
    }

    /**
     * With different intrinsic parameters and image sizes, rectified cameras use the mean parameters and matches share
     * the row.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenIntrinsicParametersDiffer_usesMeanParameters() throws Exception {
        final var left = createCamera(0.0, 0.0, 0.0);
        final var right = new PinholeCamera(new PinholeCameraIntrinsicParameters(OTHER_FOCAL_LENGTH,
                OTHER_FOCAL_LENGTH, OTHER_PRINCIPAL_X, OTHER_PRINCIPAL_Y, 0.0), createRotation(RELATIVE_ROTATION),
                new InhomogeneousPoint3D(BASELINE, 0.0, 0.0));
        final var rectifier = createRectifier(left, right);
        rectifier.setRightImageSize(LARGE_WIDTH, LARGE_HEIGHT);

        final var result = rectifier.rectify();

        final var intrinsic = decompose(result.getLeftCamera()).getIntrinsicParameters();
        final var meanFocalLength = (FOCAL_LENGTH + OTHER_FOCAL_LENGTH) / 2.0;
        assertEquals(meanFocalLength, intrinsic.getHorizontalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(meanFocalLength, intrinsic.getVerticalFocalLength(), ABSOLUTE_ERROR);
        assertEquals(0.0, intrinsic.getSkewness(), ABSOLUTE_ERROR);
        assertConsistent(left, right, result);
    }

    /**
     * Camera matrices with a negative scale give the same rectification.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenCameraSignIsNegative_returnsSameRectification() throws Exception {
        final var left = createCamera(0.0, 0.0, 0.0);
        final var right = createCamera(BASELINE, 0.0, RELATIVE_ROTATION);

        final var expected = createRectifier(left, right).rectify();
        final var result = createRectifier(negate(left), negate(right)).rectify();

        assertEquals(expected.getWidth(), result.getWidth());
        assertEquals(expected.getHeight(), result.getHeight());
        assertEquals(expected.getBaseline(), result.getBaseline(), ABSOLUTE_ERROR);
        assertConsistent(left, right, result);
    }

    /**
     * A forward moving pair has its epipoles inside the images, hence planar rectification is not possible.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipoleInsideImage_throwsEpipoleInsideImageException() throws Exception {
        final var rectifier = createRectifier(createCamera(0.0, 0.0, 0.0),
                new PinholeCamera(createIntrinsicParameters(), createRotation(0.0),
                        new InhomogeneousPoint3D(0.0, 0.0, FORWARD_MOTION)));

        assertThrows(EpipoleInsideImageException.class, rectifier::rectify);
    }

    /**
     * When an image would be behind the rectified camera there is no planar rectification.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenImageWouldBeBehindCamera_throwsRectificationException() throws Exception {
        final var rectifier = createRectifier(createCamera(0.0, 0.0, BEHIND_ROTATION),
                createCamera(BASELINE, 0.0, 0.0));

        final var exception = assertThrows(RectificationException.class, rectifier::rectify);
        assertFalse(exception instanceof EpipoleInsideImageException);
    }

    /**
     * When the mean optical axis is null there is no planar rectification.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenOpticalAxesAreOpposite_throwsRectificationException() throws Exception {
        final var rectifier = createRectifier(createCamera(0.0, 0.0, 0.0),
                createCamera(BASELINE, 0.0, BACKWARDS_ROTATION));

        final var exception = assertThrows(RectificationException.class, rectifier::rectify);
        assertFalse(exception instanceof EpipoleInsideImageException);
    }

    /**
     * Creates the intrinsic parameters of the cameras.
     *
     * @return new intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters createIntrinsicParameters() {
        return new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, WIDTH / 2.0, HEIGHT / 2.0, 0.0);
    }

    /**
     * Creates a rotation around the vertical axis.
     *
     * @param degrees rotation angle, in degrees.
     * @return a new rotation.
     */
    private static MatrixRotation3D createRotation(final double degrees) {
        return new MatrixRotation3D(new double[]{0.0, 1.0, 0.0}, Math.toRadians(degrees));
    }

    /**
     * Creates a camera.
     *
     * @param centerX horizontal coordinate of the center.
     * @param centerY vertical coordinate of the center.
     * @param degrees rotation around the vertical axis, in degrees.
     * @return a new camera.
     */
    private static PinholeCamera createCamera(final double centerX, final double centerY, final double degrees) {
        return new PinholeCamera(createIntrinsicParameters(), createRotation(degrees),
                new InhomogeneousPoint3D(centerX, centerY, 0.0));
    }

    /**
     * Creates a camera whose matrix is a negative multiple of the one of another camera.
     *
     * @param camera camera to be copied.
     * @return a new camera.
     * @throws AlgebraException never thrown.
     */
    private static PinholeCamera negate(final PinholeCamera camera) throws AlgebraException {
        final Matrix matrix = camera.getInternalMatrix().multiplyByScalarAndReturnNew(NEGATIVE_SCALE);
        return new PinholeCamera(matrix);
    }

    /**
     * Creates a rectifier for a pair of cameras and images of the default size.
     *
     * @param left  left camera.
     * @param right right camera.
     * @return a new rectifier.
     * @throws InvalidPairOfCamerasException never thrown.
     */
    private static CalibratedRectifier createRectifier(final PinholeCamera left, final PinholeCamera right)
            throws InvalidPairOfCamerasException {
        final var result = new CalibratedRectifier();
        result.setCameras(left, right);
        result.setLeftImageSize(WIDTH, HEIGHT);
        result.setRightImageSize(WIDTH, HEIGHT);
        return result;
    }

    /**
     * Decomposes a camera, including its center.
     *
     * @param camera camera to be decomposed.
     * @return the provided camera.
     * @throws CameraException never thrown.
     */
    private static PinholeCamera decompose(final PinholeCamera camera) throws CameraException {
        camera.decompose(true, true);
        return camera;
    }

    /**
     * Checks that random points are mapped to the same row of both rectified images, to the same position given by the
     * rectified cameras.
     *
     * @param left   original left camera.
     * @param right  original right camera.
     * @param result rectification.
     * @throws NotAvailableException never thrown.
     */
    private static void assertConsistent(final PinholeCamera left, final PinholeCamera right,
                                         final CalibratedRectification result) throws NotAvailableException {
        final var random = new Random(SEED);
        final var rectifiedLeft = result.getLeftCamera();
        final var rectifiedRight = result.getRightCamera();
        for (var i = 0; i < MATCHES; i++) {
            final var point = new InhomogeneousPoint3D(POINT_RANGE * (2.0 * random.nextDouble() - 1.0),
                    POINT_RANGE * (2.0 * random.nextDouble() - 1.0),
                    MIN_DEPTH + DEPTH_RANGE * random.nextDouble());

            final var leftPoint = map(result.getLeftMapping(), left, point);
            final var rightPoint = map(result.getRightMapping(), right, point);

            assertEquals(leftPoint.getInhomY(), rightPoint.getInhomY(), ROW_ERROR);
            assertTrue(leftPoint.equals(rectifiedLeft.project(point), ROW_ERROR));
            assertTrue(rightPoint.equals(rectifiedRight.project(point), ROW_ERROR));
        }
    }

    /**
     * Projects a point with a camera and maps it to the rectified image.
     *
     * @param mapping mapping of the image.
     * @param camera  original camera.
     * @param point   point to be projected.
     * @return the rectified point.
     */
    private static Point2D map(final RectificationMapping mapping, final PinholeCamera camera, final Point3D point) {
        final var result = new InhomogeneousPoint2D();
        assertTrue(mapping.toRectified(camera.project(point), result));
        return result;
    }
}
