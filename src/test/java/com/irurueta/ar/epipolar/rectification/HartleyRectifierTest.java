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
import com.irurueta.ar.epipolar.EpipolarException;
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
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link HartleyRectifier}.
 */
class HartleyRectifierTest {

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
     * Seed of the random geometry, so that tests are repeatable.
     */
    private static final long SEED = 60L;

    /**
     * Number of random pairs of cameras.
     */
    private static final int CAMERA_PAIRS = 20;

    /**
     * Number of matched points.
     */
    private static final int MATCHES = 100;

    /**
     * Allowed difference between the rows of a match, in pixels.
     */
    private static final double ROW_ERROR = 1e-6;

    /**
     * Allowed difference between normalized fundamental matrices.
     */
    private static final double MATRIX_ERROR = 1e-9;

    /**
     * Number of rows and columns of a fundamental matrix.
     */
    private static final int MATRIX_SIZE = 3;

    /**
     * Largest rotation angle of the random cameras, in radians.
     */
    private static final double MAX_ANGLE = 0.08;

    /**
     * Largest vertical component of the random baselines.
     */
    private static final double MAX_VERTICAL_BASELINE = 0.3;

    /**
     * Largest depth component of the random baselines.
     */
    private static final double MAX_DEPTH_BASELINE = 0.2;

    /**
     * Smallest depth of the random points.
     */
    private static final double MIN_DEPTH = 4.0;

    /**
     * Largest depth of the random points.
     */
    private static final double MAX_DEPTH = 10.0;

    /**
     * Largest horizontal and vertical coordinate of the random points.
     */
    private static final double MAX_LATERAL = 5.0;

    /**
     * Largest depth of the random points of a thin scene, whose disparities barely depend on depth.
     */
    private static final double MAX_THIN_DEPTH = 4.1;

    /**
     * Rotation which makes cameras verge, in radians.
     */
    private static final double VERGENCE = -0.2;

    /**
     * Number of collinear matches.
     */
    private static final int COLLINEAR_MATCHES = 5;

    /**
     * Ratio between horizontal coordinate and depth of points which are projected into the same left column.
     */
    private static final double COLUMN_SLOPE = 0.05;

    /**
     * Largest horizontal displacement of those points from their common column.
     */
    private static final double COLUMN_SPREAD = 0.1;

    /**
     * The method is Hartley.
     */
    @Test
    void getMethod_whenCalled_returnsHartley() {
        assertEquals(RectifierMethod.HARTLEY, new HartleyRectifier().getMethod());
    }

    /**
     * Without data no rectification can be computed.
     */
    @Test
    void rectify_whenNotReady_throwsNotReadyException() {
        final var rectifier = new HartleyRectifier();

        assertThrows(NotReadyException.class, rectifier::rectify);
    }

    /**
     * Matches of two cameras whose epipoles are outside the images have the same row once rectified, and lie inside the
     * rectified images.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipolesOutsideImages_matchesShareRow() throws Exception {
        final var random = new Random(SEED);
        for (var t = 0; t < CAMERA_PAIRS; t++) {
            final var cameras = randomCameras(random);
            final var matches = matches(random, cameras, MATCHES);
            final var rectifier = createRectifier(fundamentalMatrix(cameras));

            final var result = rectifier.rectify();

            assertEquals(RectifierMethod.HARTLEY, result.getMethod());
            for (var i = 0; i < MATCHES; i++) {
                final var left = rectified(result.getLeftMapping(), matches.left().get(i));
                final var right = rectified(result.getRightMapping(), matches.right().get(i));
                assertEquals(left.getInhomY(), right.getInhomY(), ROW_ERROR);
                assertInside(result, left);
                assertInside(result, right);
            }
        }
    }

    /**
     * The fundamental matrix of the rectified images is the one of a horizontal translation.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipolesOutsideImages_rectifiedFundamentalMatrixIsHorizontalTranslation() throws Exception {
        final var random = new Random(SEED);
        final var expected = Utils.skewMatrix(new double[]{1.0, 0.0, 0.0});
        expected.multiplyByScalar(1.0 / Utils.normF(expected));
        for (var t = 0; t < CAMERA_PAIRS; t++) {
            final var fundamentalMatrix = fundamentalMatrix(randomCameras(random));
            final var rectifier = createRectifier(fundamentalMatrix);

            final var result = rectifier.rectify();

            final var leftInverse = Utils.inverse(result.getLeftTransformation().asMatrix());
            final var rightInverse = Utils.inverse(result.getRightTransformation().asMatrix());
            final var rectified = rightInverse.transposeAndReturnNew()
                    .multiplyAndReturnNew(fundamentalMatrix.getInternalMatrix())
                    .multiplyAndReturnNew(leftInverse);
            // the scale and sign are arbitrary
            final var sign = Math.signum(rectified.getElementAt(2, 1));
            rectified.multiplyByScalar(sign / Utils.normF(rectified));
            assertTrue(expected.equals(rectified, MATRIX_ERROR));
        }
    }

    /**
     * Images of different sizes can be rectified.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenImageSizesDiffer_matchesShareRow() throws Exception {
        final var random = new Random(SEED);
        final var cameras = randomCameras(random);
        final var matches = matches(random, cameras, MATCHES);
        final var rectifier = createRectifier(fundamentalMatrix(cameras));
        rectifier.setRightImageSize(HEIGHT, WIDTH);

        final var result = rectifier.rectify();

        assertSameRows(result, matches);
    }

    /**
     * A forward moving camera has its epipole inside the images, which planar rectification does not support.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipoleInsideImage_throwsEpipoleInsideImageException() throws Exception {
        final var cameras = new Cameras(createCamera(new Quaternion(), 0.0, 0.0, 0.0),
                createCamera(new Quaternion(), 0.0, 0.0, 1.0));
        final var rectifier = createRectifier(fundamentalMatrix(cameras));

        assertThrows(EpipoleInsideImageException.class, rectifier::rectify);
    }

    /**
     * With epipoles at infinity, rows of matches are equal.
     *
     * @param x horizontal component of the translation.
     * @param y vertical component of the translation.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"1.0,0.0", "-1.0,0.0", "0.0,1.0", "1.0,0.5"})
    void rectify_whenEpipolesAtInfinity_matchesShareRow(final double x, final double y) throws Exception {
        final var cameras = new Cameras(createCamera(new Quaternion(), 0.0, 0.0, 0.0),
                createCamera(new Quaternion(), x, y, 0.0));
        final var matches = matches(new Random(SEED), cameras, MATCHES);
        final var rectifier = createRectifier(new FundamentalMatrix(
                Utils.skewMatrix(new double[]{FOCAL_LENGTH * x, FOCAL_LENGTH * y, 0.0})));
        rectifier.setMatchedPoints(matches.left(), matches.right());

        final var result = rectifier.rectify();

        assertSameRows(result, matches);
    }

    /**
     * When the line preferred by Hartley intersects an image, another line is sent to infinity.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenPreferredLineIntersectsImage_matchesShareRow() throws Exception {
        // epipole close to the left side of both images, away from their center line
        final var epipole = new double[]{-20.0, 100.0, 1.0};
        final var rectifier = createRectifier(new FundamentalMatrix(Utils.skewMatrix(epipole)));
        final var random = new Random(SEED);
        final var left = new ArrayList<Point2D>();
        final var right = new ArrayList<Point2D>();
        for (var i = 0; i < MATCHES; i++) {
            final var x = random.nextDouble() * WIDTH;
            final var y = random.nextDouble() * HEIGHT;
            final var factor = 1.0 + random.nextDouble();
            left.add(new InhomogeneousPoint2D(x, y));
            right.add(new InhomogeneousPoint2D(epipole[0] + factor * (x - epipole[0]),
                    epipole[1] + factor * (y - epipole[1])));
        }

        final var result = rectifier.rectify();

        assertSameRows(result, new Matches(left, right));
    }

    /**
     * When both epipoles are next to their images and the correspondence of lines crosses the only free lines of one
     * image with the lines intersecting the other one, no planar rectification exists.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenNoFreePairOfLines_throwsRectificationException() throws Exception {
        // both epipoles are at (-1, 240), and lines are matched with a rotation of 90 degrees around the epipole
        final var epipole = new double[]{-1.0, HEIGHT / 2.0, 1.0};
        final var rotation = new Matrix(MATRIX_SIZE, MATRIX_SIZE);
        rotation.setElementAt(0, 1, -1.0);
        rotation.setElementAt(0, 2, epipole[0] + epipole[1]);
        rotation.setElementAt(1, 0, 1.0);
        rotation.setElementAt(1, 2, epipole[1] - epipole[0]);
        rotation.setElementAt(2, 2, 1.0);
        final var rectifier = createRectifier(new FundamentalMatrix(
                Utils.skewMatrix(epipole).multiplyAndReturnNew(rotation)));

        final var exception = assertThrows(RectificationException.class, rectifier::rectify);

        assertEquals(RectificationException.class, exception.getClass());
    }

    /**
     * Matched points reduce the range of disparities, without changing rows. A thin scene is used, because the changes of
     * disparity due to depth cannot be removed.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMatchesProvided_reducesDisparityRange() throws Exception {
        final var cameras = vergingCameras();
        final var matches = matches(new Random(SEED), cameras, MATCHES, MAX_THIN_DEPTH);
        final var rectifier = createRectifier(fundamentalMatrix(cameras));
        final var withoutMatches = rectifier.rectify();
        rectifier.setMatchedPoints(matches.left(), matches.right());

        final var result = rectifier.rectify();

        assertSameRows(result, matches);
        assertTrue(disparityRange(result, matches) < disparityRange(withoutMatches, matches));
        assertEquals(matches.left(), rectifier.getLeftPoints());
    }

    /**
     * With fewer than three matches, they are not used.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenFewerThanThreeMatches_ignoresThem() throws Exception {
        final var cameras = vergingCameras();
        final var matches = matches(new Random(SEED), cameras, 2);
        final var rectifier = createRectifier(fundamentalMatrix(cameras));
        final var withoutMatches = rectifier.rectify();
        rectifier.setMatchedPoints(matches.left(), matches.right());

        final var result = rectifier.rectify();

        assertEquals(withoutMatches.getLeftTransformation().asMatrix(), result.getLeftTransformation().asMatrix());
        assertEquals(withoutMatches.getRightTransformation().asMatrix(), result.getRightTransformation().asMatrix());
    }

    /**
     * Collinear matches only remove the mean disparity.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMatchesAreCollinear_removesMeanDisparityOnly() throws Exception {
        final var cameras = vergingCameras();
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < COLLINEAR_MATCHES; i++) {
            points.add(new InhomogeneousPoint3D(0.2 * i, 0.3 * i, MIN_DEPTH + 0.5 * i));
        }

        assertOnlyMeanDisparityRemoved(cameras, project(cameras, points));
    }

    /**
     * Matches which would mirror the right image only remove the mean disparity.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMatchesWouldMirrorImage_removesMeanDisparityOnly() throws Exception {
        final var matches = new Matches(
                List.of(new InhomogeneousPoint2D(100.0, 100.0), new InhomogeneousPoint2D(500.0, 120.0),
                        new InhomogeneousPoint2D(120.0, 400.0), new InhomogeneousPoint2D(520.0, 380.0)),
                List.of(new InhomogeneousPoint2D(500.0, 100.0), new InhomogeneousPoint2D(100.0, 120.0),
                        new InhomogeneousPoint2D(480.0, 400.0), new InhomogeneousPoint2D(80.0, 380.0)));

        assertOnlyMeanDisparityRemoved(vergingCameras(), matches);
    }

    /**
     * Matches with almost the same left column and different depths would collapse the right image, hence they only remove the
     * mean disparity.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMatchesWouldCollapseImage_removesMeanDisparityOnly() throws Exception {
        final var random = new Random(SEED);
        final var points = new ArrayList<Point3D>();
        for (var i = 0; i < MATCHES; i++) {
            final var depth = MIN_DEPTH + random.nextDouble() * (MAX_DEPTH - MIN_DEPTH);
            points.add(new InhomogeneousPoint3D(COLUMN_SLOPE * depth + uniform(random, COLUMN_SPREAD),
                    uniform(random, 1.0), depth));
        }

        assertOnlyMeanDisparityRemoved(vergingCameras(), project(vergingCameras(), points));
    }

    /**
     * Matches which almost lie on one row would shear the right image, hence they only remove the mean disparity.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMatchesWouldShearImage_removesMeanDisparityOnly() throws Exception {
        final var matches = new Matches(
                List.of(new InhomogeneousPoint2D(100.0, 240.0), new InhomogeneousPoint2D(500.0, 240.0),
                        new InhomogeneousPoint2D(100.0, 241.0), new InhomogeneousPoint2D(500.0, 241.0)),
                List.of(new InhomogeneousPoint2D(100.0, 240.0), new InhomogeneousPoint2D(500.0, 240.0),
                        new InhomogeneousPoint2D(80.0, 241.0), new InhomogeneousPoint2D(480.0, 241.0)));

        assertOnlyMeanDisparityRemoved(vergingCameras(), matches);
    }

    /**
     * Checks that providing some matches only moves the right image horizontally, so that their mean disparity is zero.
     *
     * @param cameras cameras of the pair of views.
     * @param matches matched points.
     * @throws Exception never thrown.
     */
    private static void assertOnlyMeanDisparityRemoved(final Cameras cameras, final Matches matches)
            throws Exception {
        final var rectifier = createRectifier(fundamentalMatrix(cameras));
        final var withoutMatches = rectifier.rectify();
        rectifier.setMatchedPoints(matches.left(), matches.right());

        final var result = rectifier.rectify();

        final var shift = disparity(result, matches, 0) - disparity(withoutMatches, matches, 0);
        var mean = 0.0;
        for (var i = 0; i < matches.left().size(); i++) {
            mean += disparity(result, matches, i) / matches.left().size();
            assertEquals(shift, disparity(result, matches, i) - disparity(withoutMatches, matches, i), ROW_ERROR);
        }
        assertEquals(0.0, mean, ROW_ERROR);
    }

    /**
     * Checks that all matches have the same row once rectified.
     *
     * @param result  rectification.
     * @param matches matched points.
     */
    private static void assertSameRows(final PlanarRectification result, final Matches matches) {
        for (var i = 0; i < matches.left().size(); i++) {
            assertEquals(rectified(result.getLeftMapping(), matches.left().get(i)).getInhomY(),
                    rectified(result.getRightMapping(), matches.right().get(i)).getInhomY(), ROW_ERROR);
        }
    }

    /**
     * Checks that a point lies inside the rectified images.
     *
     * @param result rectification.
     * @param point  rectified point.
     */
    private static void assertInside(final PlanarRectification result, final Point2D point) {
        assertTrue(point.getInhomX() >= -ROW_ERROR && point.getInhomX() <= result.getWidth() + ROW_ERROR);
        assertTrue(point.getInhomY() >= -ROW_ERROR && point.getInhomY() <= result.getHeight() + ROW_ERROR);
    }

    /**
     * Gets the disparity of a match.
     *
     * @param result  rectification.
     * @param matches matched points.
     * @param index   position of the match.
     * @return the left column minus the right one.
     */
    private static double disparity(final PlanarRectification result, final Matches matches, final int index) {
        return rectified(result.getLeftMapping(), matches.left().get(index)).getInhomX()
                - rectified(result.getRightMapping(), matches.right().get(index)).getInhomX();
    }

    /**
     * Gets the difference between the largest and the smallest disparities.
     *
     * @param result  rectification.
     * @param matches matched points.
     * @return the range of disparities.
     */
    private static double disparityRange(final PlanarRectification result, final Matches matches) {
        var min = Double.MAX_VALUE;
        var max = -Double.MAX_VALUE;
        for (var i = 0; i < matches.left().size(); i++) {
            final var disparity = disparity(result, matches, i);
            min = Math.min(min, disparity);
            max = Math.max(max, disparity);
        }
        return max - min;
    }

    /**
     * Maps a point into its rectified image.
     *
     * @param mapping mapping of the image.
     * @param point   original point.
     * @return the rectified point.
     */
    private static Point2D rectified(final RectificationMapping mapping, final Point2D point) {
        final var result = new InhomogeneousPoint2D();
        assertTrue(mapping.toRectified(point, result));
        return result;
    }

    /**
     * Creates a rectifier for images of the default size.
     *
     * @param fundamentalMatrix fundamental matrix of the pair of views.
     * @return a new rectifier.
     * @throws EpipolarException never thrown.
     */
    private static HartleyRectifier createRectifier(final FundamentalMatrix fundamentalMatrix)
            throws EpipolarException {
        final var result = new HartleyRectifier();
        result.setFundamentalMatrix(fundamentalMatrix);
        result.setLeftImageSize(WIDTH, HEIGHT);
        result.setRightImageSize(WIDTH, HEIGHT);
        return result;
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
     * Creates a pair of random cameras with a mostly horizontal baseline and small rotations, so that both epipoles are
     * far outside the images.
     *
     * @param random source of randomness.
     * @return the cameras.
     * @throws Exception never thrown.
     */
    private static Cameras randomCameras(final Random random) throws Exception {
        final var side = random.nextBoolean() ? 1.0 : -1.0;
        return new Cameras(
                createCamera(randomRotation(random), 0.0, 0.0, 0.0),
                createCamera(randomRotation(random), side, uniform(random, MAX_VERTICAL_BASELINE),
                        uniform(random, MAX_DEPTH_BASELINE)));
    }

    /**
     * Creates a pair of cameras looking towards each other.
     *
     * @return the cameras.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static Cameras vergingCameras() throws GeometryException, AlgebraException {
        return new Cameras(createCamera(new Quaternion(), 0.0, 0.0, 0.0),
                createCamera(new Quaternion(0.0, VERGENCE, 0.0), 1.5, 0.0, 0.1));
    }

    /**
     * Creates a random small rotation.
     *
     * @param random source of randomness.
     * @return the rotation.
     */
    private static Quaternion randomRotation(final Random random) {
        return new Quaternion(uniform(random, MAX_ANGLE), uniform(random, MAX_ANGLE), uniform(random, MAX_ANGLE));
    }

    /**
     * Gets a random value in a range centered at zero.
     *
     * @param random source of randomness.
     * @param limit  largest absolute value.
     * @return the value.
     */
    private static double uniform(final Random random, final double limit) {
        return limit * (2.0 * random.nextDouble() - 1.0);
    }

    /**
     * Creates a camera.
     *
     * @param rotation rotation of the camera.
     * @param x        x coordinate of the center.
     * @param y        y coordinate of the center.
     * @param z        z coordinate of the center.
     * @return a new camera.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static PinholeCamera createCamera(final Quaternion rotation, final double x, final double y,
                                              final double z) throws GeometryException, AlgebraException {
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, WIDTH / 2.0,
                HEIGHT / 2.0, 0.0);
        return new PinholeCamera(intrinsic, rotation, new InhomogeneousPoint3D(x, y, z));
    }

    /**
     * Projects points in both images.
     *
     * @param cameras pair of cameras.
     * @param points  points to be projected.
     * @return the matched points.
     */
    private static Matches project(final Cameras cameras, final List<Point3D> points) {
        return new Matches(points.stream().map(cameras.left()::project).toList(),
                points.stream().map(cameras.right()::project).toList());
    }

    /**
     * Projects random points which are visible in both images.
     *
     * @param random  source of randomness.
     * @param cameras pair of cameras.
     * @param number  number of matches.
     * @return the matched points.
     */
    private static Matches matches(final Random random, final Cameras cameras, final int number) {
        return matches(random, cameras, number, MAX_DEPTH);
    }

    /**
     * Projects random points, up to a given depth, which are visible in both images.
     *
     * @param random   source of randomness.
     * @param cameras  pair of cameras.
     * @param number   number of matches.
     * @param maxDepth largest depth of the points.
     * @return the matched points.
     */
    private static Matches matches(final Random random, final Cameras cameras, final int number,
                                   final double maxDepth) {
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        while (leftPoints.size() < number) {
            final var point = new InhomogeneousPoint3D(uniform(random, MAX_LATERAL), uniform(random, MAX_LATERAL),
                    MIN_DEPTH + random.nextDouble() * (maxDepth - MIN_DEPTH));
            final var left = cameras.left().project(point);
            final var right = cameras.right().project(point);
            if (isVisible(left) && isVisible(right)) {
                leftPoints.add(left);
                rightPoints.add(right);
            }
        }
        return new Matches(leftPoints, rightPoints);
    }

    /**
     * Indicates whether a point is inside an image.
     *
     * @param point point.
     * @return true if inside.
     */
    private static boolean isVisible(final Point2D point) {
        return point.getInhomX() >= 0.0 && point.getInhomX() <= WIDTH && point.getInhomY() >= 0.0
                && point.getInhomY() <= HEIGHT;
    }

    /**
     * Pair of cameras.
     *
     * @param left  camera of the left view.
     * @param right camera of the right view.
     */
    private record Cameras(PinholeCamera left, PinholeCamera right) {
    }

    /**
     * Matched points of both images.
     *
     * @param left  points of the left image.
     * @param right points of the right image.
     */
    private record Matches(List<Point2D> left, List<Point2D> right) {
    }
}
