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
import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.estimators.NotReadyException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PolarRectifier}.
 */
class PolarRectifierTest {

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
     * Size of an image too large to be rectified.
     */
    private static final int HUGE_SIZE = 2_000_000;

    /**
     * Focal length of the cameras.
     */
    private static final double FOCAL_LENGTH = 600.0;

    /**
     * Number of matched points.
     */
    private static final int MATCHES = 100;

    /**
     * Number of corners of an image.
     */
    private static final int CORNERS = 4;

    /**
     * Number of coordinates of a 3D point, and of homogeneous coordinates of its projection.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Seed of the random points.
     */
    private static final long SEED = 1L;

    /**
     * Largest allowed difference of rows of a match, in pixels.
     */
    private static final double ROW_ERROR = 0.5;

    /**
     * Allowed error of round trips and bounds, in pixels.
     */
    private static final double PIXEL_ERROR = 1e-6;

    /**
     * Largest allowed distance in the original image between consecutive rows, in pixels.
     */
    private static final double ROW_SPACING = 1.1;

    /**
     * Displacement used to compute derivatives, in pixels.
     */
    private static final double STEP = 1e-3;

    /**
     * Number of steps used to sample columns.
     */
    private static final int COLUMN_SAMPLES = 40;

    /**
     * The method of the rectifier is polar.
     */
    @Test
    void getMethod_whenCalled_returnsPolar() {
        assertEquals(RectifierMethod.POLAR, new PolarRectifier().getMethod());
    }

    /**
     * A rectifier without data cannot rectify.
     */
    @Test
    void rectify_whenNotReady_throwsNotReadyException() {
        final var rectifier = new PolarRectifier();

        assertThrows(NotReadyException.class, rectifier::rectify);
    }

    /**
     * A forward moving camera has both epipoles at the image centers, and matches share the row.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipoleInsideImage_matchesShareRow() throws Exception {
        final var scene = createScene(0.0, 0.0, 1.0);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());
        final var pencil = rectifier.createPencil();
        assertTrue(pencil.left().isEpipoleInside());
        assertTrue(pencil.right().isEpipoleInside());

        final var result = rectifier.rectify();

        assertEquals(RectifierMethod.POLAR, result.getMethod());
        assertEquals(MATCHES, scene.leftPoints().size());
        assertSameRows(result, scene);
    }

    /**
     * Matches share the row when both epipoles are finite and outside their images, whatever the source of the
     * orientation is.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param y vertical coordinate of the right camera center.
     * @param z depth of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"0.6,0.1,0.2", "-0.6,-0.1,0.2", "0.56,0.4,1.0", "0.1,1.0,0.3"})
    void rectify_whenEpipolesOutsideImages_matchesShareRow(final double x, final double y, final double z)
            throws Exception {
        final var scene = createScene(x, y, z);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());
        final var pencil = rectifier.createPencil();
        assertFalse(pencil.left().isEpipoleInside());
        assertFalse(pencil.right().isEpipoleInside());

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * Matches share the row when the epipoles are exactly at infinity.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipolesAtInfinity_matchesShareRow() throws Exception {
        final var matrix = new Matrix(3, 3);
        matrix.setElementAt(1, 2, -1.0);
        matrix.setElementAt(2, 1, 1.0);
        final var rectifier = new PolarRectifier();
        rectifier.setFundamentalMatrix(new FundamentalMatrix(matrix));
        rectifier.setLeftImageSize(WIDTH, HEIGHT);
        rectifier.setRightImageSize(WIDTH, HEIGHT);

        final var result = rectifier.rectify();

        final var random = new Random(SEED);
        for (var i = 0; i < MATCHES; i++) {
            final var y = random.nextDouble() * HEIGHT;
            final var left = new InhomogeneousPoint2D(random.nextDouble() * WIDTH, y);
            final var right = new InhomogeneousPoint2D(random.nextDouble() * WIDTH, y);
            assertEquals(row(result.getLeftMapping(), left), row(result.getRightMapping(), right), PIXEL_ERROR);
        }
    }

    /**
     * Matches share the row for sideways and vertical motions, whose epipoles are at infinity.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param y vertical coordinate of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"1.0,0.0", "-1.0,0.0", "0.0,1.0", "0.0,-1.0"})
    void rectify_whenSidewaysMotion_matchesShareRow(final double x, final double y) throws Exception {
        final var scene = createScene(x, y, 0.0);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * Matches share the row when only one of both images contains its epipole.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenEpipoleInsideOnlyOneImage_matchesShareRow() throws Exception {
        final var scene = createScene(new double[]{0.45, 0.0, 1.0}, new double[]{0.0, 1.0, 0.0}, 0.45);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());
        final var pencil = rectifier.createPencil();
        assertTrue(pencil.left().isEpipoleInside());
        assertFalse(pencil.right().isEpipoleInside());
        assertSameRows(rectifier.rectify(), scene);

        rectifier.setCameras(scene.right(), scene.left());
        rectifier.setMatchedPoints(scene.rightPoints(), scene.leftPoints());

        assertSameRows(rectifier.rectify(), new Scene(scene.right(), scene.left(), scene.rightPoints(),
                scene.leftPoints()));
    }

    /**
     * Matches share the row when the camera moves backwards.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenBackwardMotion_matchesShareRow() throws Exception {
        final var scene = createScene(0.1, 0.0, -1.0);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * With a relative roll of 180 degrees, the orientation obtained from the cameras gives the right rows.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param z depth of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"0.0,1.0", "0.6,0.2", "1.0,0.0"})
    void rectify_whenRelativeRollWithCameras_matchesShareRow(final double x, final double z) throws Exception {
        final var scene = createScene(new double[]{x, 0.0, z}, new double[]{0.0, 0.0, 1.0}, Math.PI);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * With a relative roll of 180 degrees, the orientation obtained from matched points gives the right rows.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param z depth of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"0.0,1.0", "0.6,0.2", "1.0,0.0"})
    void rectify_whenRelativeRollWithMatches_matchesShareRow(final double x, final double z) throws Exception {
        final var scene = createScene(new double[]{x, 0.0, z}, new double[]{0.0, 0.0, 1.0}, Math.PI);
        final var rectifier = createRectifier(scene);
        rectifier.setFundamentalMatrix(fundamentalMatrix(scene, 1.0));
        rectifier.setMatchedPoints(scene.leftPoints(), scene.rightPoints());

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * Without cameras or matched points, a small relative roll is assumed.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param z depth of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"0.0,1.0", "0.6,0.2", "1.0,0.0", "-1.0,0.0"})
    void rectify_whenOnlyFundamentalMatrix_matchesShareRow(final double x, final double z) throws Exception {
        final var scene = createScene(x, 0.0, z);
        final var rectifier = createRectifier(scene);
        rectifier.setFundamentalMatrix(fundamentalMatrix(scene, 1.0));

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * Matched points which are epipoles give no information about the orientation, so a small roll is assumed.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenMatchesGiveNoOrientation_assumesSmallRoll() throws Exception {
        final var scene = createScene(0.0, 0.0, 1.0);
        final var rectifier = createRectifier(scene);
        rectifier.setFundamentalMatrix(fundamentalMatrix(scene, 1.0));
        final var epipole = List.<Point2D>of(new InhomogeneousPoint2D(WIDTH / 2.0, HEIGHT / 2.0));
        rectifier.setMatchedPoints(epipole, epipole);

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * The sign of the fundamental matrix does not change the rows of matched points.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param z depth of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"0.0,1.0", "0.6,0.2", "1.0,0.0"})
    void rectify_whenFundamentalMatrixIsNegated_givesSameRows(final double x, final double z) throws Exception {
        final var scene = createScene(x, 0.1, z);
        final var rectifier = createRectifier(scene);
        rectifier.setMatchedPoints(scene.leftPoints(), scene.rightPoints());
        rectifier.setFundamentalMatrix(fundamentalMatrix(scene, 1.0));
        final var positive = rectifier.rectify();
        rectifier.setFundamentalMatrix(fundamentalMatrix(scene, -1.0));

        final var negative = rectifier.rectify();

        assertEquals(positive.getHeight(), negative.getHeight(), 1);
        assertSameRows(negative, scene);
        for (final var point : scene.leftPoints()) {
            assertEquals(row(positive.getLeftMapping(), point), row(negative.getLeftMapping(), point), 1.0);
        }
    }

    /**
     * Cameras whose matrices have a negative scale give the same rectification.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenCameraMatricesAreNegated_matchesShareRow() throws Exception {
        final var scene = createScene(0.6, 0.1, 0.2);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(negated(scene.left()), negated(scene.right()));

        assertSameRows(rectifier.rectify(), scene);
    }

    /**
     * Neither rotated nor swapped views give mirrored images.
     *
     * @param x     horizontal coordinate of the right camera center.
     * @param z     depth of the right camera center.
     * @param roll  roll of the right camera.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"0.0,1.0,0.0", "1.0,0.0,0.0", "-1.0,0.0,0.0", "0.6,0.2,0.0", "1.0,0.0,3.14159", "0.0,1.0,3.14159",
            "0.1,-1.0,0.3"})
    void rectify_whenViewsAreRotatedOrSwapped_mappingsAreNotMirrored(final double x, final double z,
                                                                    final double roll) throws Exception {
        final var scene = createScene(new double[]{x, 0.0, z}, new double[]{0.0, 0.0, 1.0}, roll);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());
        final var direct = rectifier.rectify();
        rectifier.setCameras(scene.right(), scene.left());
        final var swapped = rectifier.rectify();

        for (var i = 0; i < MATCHES; i++) {
            assertNotMirrored(direct.getLeftMapping(), scene.leftPoints().get(i));
            assertNotMirrored(direct.getRightMapping(), scene.rightPoints().get(i));
            assertNotMirrored(swapped.getLeftMapping(), scene.rightPoints().get(i));
            assertNotMirrored(swapped.getRightMapping(), scene.leftPoints().get(i));
        }
    }

    /**
     * When the epipole is at the right or left of the image, columns of the rectified image grow to the right.
     *
     * @param x horizontal coordinate of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"1.0", "-1.0"})
    void rectify_whenEpipoleAtOneSide_columnsGrowToTheRight(final double x) throws Exception {
        final var scene = createScene(x, 0.0, 0.0);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());
        final var mapping = rectifier.rectify().getLeftMapping();
        final var first = new InhomogeneousPoint2D();
        final var second = new InhomogeneousPoint2D();

        assertTrue(mapping.toRectified(new InhomogeneousPoint2D(0.0, 0.0), first));
        assertTrue(mapping.toRectified(new InhomogeneousPoint2D(WIDTH, 0.0), second));

        assertEquals(0.0, first.getInhomX(), PIXEL_ERROR);
        assertEquals(WIDTH, second.getInhomX(), PIXEL_ERROR);
        assertEquals(first.getInhomY(), second.getInhomY(), PIXEL_ERROR);
    }

    /**
     * Images of different sizes are contained in the rectified images, mappings can be inverted and consecutive rows
     * do not skip pixels.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param y vertical coordinate of the right camera center.
     * @param z depth of the right camera center.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"0.0,0.0,1.0", "1.0,0.0,0.0", "0.6,0.1,0.2", "0.56,0.4,1.0", "0.45,0.0,1.0", "0.54,0.0,1.0",
            "0.1,0.0,-1.0"})
    void rectify_whenImagesHaveDifferentSizes_mapsWholeImages(final double x, final double y, final double z)
            throws Exception {
        final var scene = createScene(x, y, z);
        final var rectifier = createRectifier(scene);
        rectifier.setRightImageSize(LARGE_WIDTH, LARGE_HEIGHT);
        rectifier.setCameras(scene.left(), scene.right());

        final var result = rectifier.rectify();

        assertSameRows(result, scene);
        assertWholeImage(result, result.getLeftMapping(), WIDTH, HEIGHT);
        assertWholeImage(result, result.getRightMapping(), LARGE_WIDTH, LARGE_HEIGHT);
    }

    /**
     * Images requiring too many rows are rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void rectify_whenImagesAreTooLarge_throwsRectificationException() throws Exception {
        final var scene = createScene(0.0, 0.0, 1.0);
        final var rectifier = createRectifier(scene);
        rectifier.setCameras(scene.left(), scene.right());
        rectifier.setLeftImageSize(HUGE_SIZE, HUGE_SIZE);

        assertThrows(RectificationException.class, rectifier::rectify);
    }

    /**
     * Checks that the rectified images contain an image, that its pixels can be recovered and that consecutive rows are
     * close to each other within the image.
     *
     * @param rectification rectification.
     * @param mapping       mapping of the image.
     * @param width         width of the image.
     * @param height        height of the image.
     */
    private static void assertWholeImage(final Rectification rectification, final RectificationMapping mapping,
                                         final int width, final int height) {
        final var rectified = new InhomogeneousPoint2D();
        final var original = new InhomogeneousPoint2D();
        final var random = new Random(SEED);
        for (var i = 0; i < MATCHES; i++) {
            final var point = i < CORNERS
                    ? new InhomogeneousPoint2D(i % 2 * width, i / 2 * height)
                    : new InhomogeneousPoint2D(random.nextDouble() * width, random.nextDouble() * height);

            assertTrue(mapping.toRectified(point, rectified));
            assertTrue(rectified.getInhomX() >= -PIXEL_ERROR);
            assertTrue(rectified.getInhomX() <= rectification.getWidth() + PIXEL_ERROR);
            assertTrue(rectified.getInhomY() >= -PIXEL_ERROR);
            assertTrue(rectified.getInhomY() <= rectification.getHeight() + PIXEL_ERROR);
            assertTrue(mapping.toOriginal(rectified, original));
            assertEquals(point.getInhomX(), original.getInhomX(), PIXEL_ERROR);
            assertEquals(point.getInhomY(), original.getInhomY(), PIXEL_ERROR);
        }

        final var next = new InhomogeneousPoint2D();
        for (var column = 0; column <= COLUMN_SAMPLES; column++) {
            final var x = (double) column * rectification.getWidth() / COLUMN_SAMPLES;
            for (var row = 0; row < rectification.getHeight(); row++) {
                if (mapping.toOriginal(new InhomogeneousPoint2D(x, row), original)
                        && mapping.toOriginal(new InhomogeneousPoint2D(x, row + 1), next)
                        && isInside(original, width, height) && isInside(next, width, height)) {
                    assertTrue(original.distanceTo(next) <= ROW_SPACING);
                }
            }
        }
    }

    /**
     * Indicates whether a point is inside an image.
     *
     * @param point  point.
     * @param width  width of the image.
     * @param height height of the image.
     * @return true if inside.
     */
    private static boolean isInside(final Point2D point, final int width, final int height) {
        return point.getInhomX() >= 0.0 && point.getInhomX() <= width
                && point.getInhomY() >= 0.0 && point.getInhomY() <= height;
    }

    /**
     * Checks that a mapping preserves the orientation around a point.
     *
     * @param mapping mapping.
     * @param point   point of the original image.
     */
    private static void assertNotMirrored(final RectificationMapping mapping, final Point2D point) {
        final var origin = new InhomogeneousPoint2D();
        final var right = new InhomogeneousPoint2D();
        final var down = new InhomogeneousPoint2D();

        assertTrue(mapping.toRectified(point, origin));
        assertTrue(mapping.toRectified(
                new InhomogeneousPoint2D(point.getInhomX() + STEP, point.getInhomY()), right));
        assertTrue(mapping.toRectified(
                new InhomogeneousPoint2D(point.getInhomX(), point.getInhomY() + STEP), down));

        final var determinant = (right.getInhomX() - origin.getInhomX()) * (down.getInhomY() - origin.getInhomY())
                - (right.getInhomY() - origin.getInhomY()) * (down.getInhomX() - origin.getInhomX());
        assertTrue(determinant > 0.0);
    }

    /**
     * Checks that every match has the same row in both rectified images.
     *
     * @param rectification rectification.
     * @param scene         scene containing the matches.
     */
    private static void assertSameRows(final Rectification rectification, final Scene scene) {
        for (var i = 0; i < scene.leftPoints().size(); i++) {
            assertEquals(row(rectification.getLeftMapping(), scene.leftPoints().get(i)),
                    row(rectification.getRightMapping(), scene.rightPoints().get(i)), ROW_ERROR);
        }
    }

    /**
     * Gets the row of a point in a rectified image.
     *
     * @param mapping mapping of the image.
     * @param point   point of the original image.
     * @return the row.
     */
    private static double row(final RectificationMapping mapping, final Point2D point) {
        final var result = new InhomogeneousPoint2D();
        assertTrue(mapping.toRectified(point, result));
        return result.getInhomY();
    }

    /**
     * Creates a rectifier with the image sizes of a scene.
     *
     * @param scene scene.
     * @return a new rectifier.
     */
    private static PolarRectifier createRectifier(final Scene scene) {
        assertEquals(MATCHES, scene.leftPoints().size());
        final var result = new PolarRectifier();
        result.setLeftImageSize(WIDTH, HEIGHT);
        result.setRightImageSize(WIDTH, HEIGHT);
        return result;
    }

    /**
     * Computes the fundamental matrix of a scene.
     *
     * @param scene scene.
     * @param scale scale applied to the matrix.
     * @return the fundamental matrix.
     * @throws EpipolarException never thrown.
     * @throws GeometryException never thrown.
     */
    private static FundamentalMatrix fundamentalMatrix(final Scene scene, final double scale)
            throws EpipolarException, GeometryException {
        final var matrix = new FundamentalMatrix(new PinholeCamera(scene.left()), new PinholeCamera(scene.right()))
                .getInternalMatrix();
        matrix.multiplyByScalar(scale);
        return new FundamentalMatrix(matrix);
    }

    /**
     * Creates a copy of a camera with its matrix negated.
     *
     * @param camera camera.
     * @return the new camera.
     * @throws AlgebraException never thrown.
     */
    private static PinholeCamera negated(final PinholeCamera camera) throws AlgebraException {
        final var matrix = new Matrix(camera.getInternalMatrix());
        matrix.multiplyByScalar(-1.0);
        return new PinholeCamera(matrix);
    }

    /**
     * Creates a scene where the right camera is only translated.
     *
     * @param x horizontal coordinate of the right camera center.
     * @param y vertical coordinate of the right camera center.
     * @param z depth of the right camera center.
     * @return the scene.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static Scene createScene(final double x, final double y, final double z)
            throws GeometryException, AlgebraException {
        return createScene(new double[]{x, y, z}, new double[]{0.0, 0.0, 1.0}, 0.0);
    }

    /**
     * Creates a scene with a left camera at the origin and exact matches of random points seen by both cameras.
     *
     * @param center center of the right camera.
     * @param axis   rotation axis of the right camera.
     * @param angle  rotation angle of the right camera.
     * @return the scene.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static Scene createScene(final double[] center, final double[] axis, final double angle)
            throws GeometryException, AlgebraException {
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, WIDTH / 2.0,
                HEIGHT / 2.0, 0.0);
        final var left = new PinholeCamera(intrinsic, Rotation3D.create(), new InhomogeneousPoint3D(0.0, 0.0, 0.0));
        final var right = new PinholeCamera(intrinsic, Rotation3D.create(axis, angle),
                new InhomogeneousPoint3D(center[0], center[1], center[2]));
        final var projectionLeft = left.getInternalMatrix();
        final var projectionRight = right.getInternalMatrix();

        final var random = new Random(SEED);
        final var leftPoints = new ArrayList<Point2D>();
        final var rightPoints = new ArrayList<Point2D>();
        while (leftPoints.size() < MATCHES) {
            final var point = new double[]{12.0 * random.nextDouble() - 6.0, 12.0 * random.nextDouble() - 6.0,
                    3.0 + 9.0 * random.nextDouble()};
            final var leftPoint = project(projectionLeft, point);
            final var rightPoint = project(projectionRight, point);
            if (leftPoint != null && rightPoint != null) {
                leftPoints.add(leftPoint);
                rightPoints.add(rightPoint);
            }
        }
        return new Scene(left, right, leftPoints, rightPoints);
    }

    /**
     * Projects a point in front of a camera into its image.
     *
     * @param camera camera matrix with positive determinant.
     * @param point  inhomogeneous point.
     * @return the projected point, or null if it is not seen.
     */
    private static Point2D project(final Matrix camera, final double[] point) {
        final var values = new double[DIMENSIONS];
        for (var i = 0; i < values.length; i++) {
            values[i] = camera.getElementAt(i, 0) * point[0] + camera.getElementAt(i, 1) * point[1]
                    + camera.getElementAt(i, 2) * point[2] + camera.getElementAt(i, DIMENSIONS);
        }
        if (values[2] <= 0.0) {
            return null;
        }
        final var result = new InhomogeneousPoint2D(values[0] / values[2], values[1] / values[2]);
        return isInside(result, WIDTH, HEIGHT) ? result : null;
    }

    /**
     * A pair of cameras with matched points.
     *
     * @param left        left camera.
     * @param right       right camera.
     * @param leftPoints  points of the left image.
     * @param rightPoints points of the right image.
     */
    private record Scene(PinholeCamera left, PinholeCamera right, List<Point2D> leftPoints,
                         List<Point2D> rightPoints) {
    }
}
