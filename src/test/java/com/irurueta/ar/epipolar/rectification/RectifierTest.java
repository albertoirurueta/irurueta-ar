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
import com.irurueta.ar.epipolar.EssentialMatrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.estimators.NotReadyException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

/**
 * Tests for {@link Rectifier}.
 */
class RectifierTest {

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
     * Baseline of the cameras.
     */
    private static final double BASELINE = 0.5;

    /**
     * Coordinate of the center of a camera which is far from the origin.
     */
    private static final double FAR_CENTER = 6e6;

    /**
     * Allowed error.
     */
    private static final double ABSOLUTE_ERROR = 1e-9;

    /**
     * Number of rows and columns of a fundamental matrix.
     */
    private static final int MATRIX_SIZE = 3;

    /**
     * Negative scale applied to a camera matrix.
     */
    private static final double NEGATIVE_SCALE = -2.0;

    /**
     * Number of random pixels and of matched points.
     */
    private static final int SAMPLES = 100;

    /**
     * Seed of the random pixels and points, so that tests are repeatable.
     */
    private static final long SEED = 60L;

    /**
     * Allowed error of round trips and rows of planar rectifications, in pixels.
     */
    private static final double PLANAR_ERROR = 1e-6;

    /**
     * Allowed error of round trips and rows of polar rectifications, in pixels.
     */
    private static final double POLAR_ERROR = 0.5;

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
     * A new instance has no data and is not ready.
     *
     * @throws EpipolarException never thrown.
     */
    @Test
    void constructor_whenCalled_hasNoData() throws EpipolarException {
        final var rectifier = createRectifier();

        assertNull(rectifier.getFundamentalMatrix());
        assertNull(rectifier.getEssentialMatrix());
        assertNull(rectifier.getLeftIntrinsicParameters());
        assertNull(rectifier.getRightIntrinsicParameters());
        assertNull(rectifier.getLeftCamera());
        assertNull(rectifier.getRightCamera());
        assertNull(rectifier.getLeftPoints());
        assertNull(rectifier.getRightPoints());
        assertEquals(0, rectifier.getLeftWidth());
        assertEquals(0, rectifier.getLeftHeight());
        assertEquals(0, rectifier.getRightWidth());
        assertEquals(0, rectifier.getRightHeight());
        assertFalse(rectifier.isReady());
    }

    /**
     * A valid fundamental matrix is copied and not modified.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setFundamentalMatrix_whenValid_keepsCopyWithoutModifyingIt() throws Exception {
        final var rectifier = createRectifier();
        final var matrix = Utils.skewMatrix(new double[]{2.0, 3.0, 4.0});
        final var fundamentalMatrix = new FundamentalMatrix(matrix);

        rectifier.setFundamentalMatrix(fundamentalMatrix);

        assertEquals(matrix, fundamentalMatrix.getInternalMatrix());
        assertEquals(matrix, rectifier.getFundamentalMatrix().getInternalMatrix());
    }

    /**
     * A matrix of rank 3 is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setFundamentalMatrix_whenRankIsThree_throwsInvalidFundamentalMatrixException() throws Exception {
        final var rectifier = createRectifier();
        // instances of fundamental matrices validate their rank, hence a mock is needed
        final var fundamentalMatrix = mock(FundamentalMatrix.class);
        when(fundamentalMatrix.getInternalMatrix()).thenReturn(Matrix.identity(MATRIX_SIZE, MATRIX_SIZE));

        assertThrows(InvalidFundamentalMatrixException.class,
                () -> rectifier.setFundamentalMatrix(fundamentalMatrix));
        assertNull(rectifier.getFundamentalMatrix());
    }

    /**
     * A missing fundamental matrix is rejected.
     */
    @Test
    void setFundamentalMatrix_whenNull_throwsInvalidFundamentalMatrixException() {
        final var rectifier = createRectifier();

        assertThrows(InvalidFundamentalMatrixException.class, () -> rectifier.setFundamentalMatrix(null));
    }

    /**
     * A fundamental matrix without an internal matrix is rejected.
     */
    @Test
    void setFundamentalMatrix_whenNotAvailable_throwsInvalidFundamentalMatrixException() {
        final var rectifier = createRectifier();

        assertThrows(InvalidFundamentalMatrixException.class,
                () -> rectifier.setFundamentalMatrix(new FundamentalMatrix()));
    }

    /**
     * An essential matrix with intrinsic parameters gives the fundamental matrix of the pair of cameras, and provided
     * instances are not modified.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setEssentialMatrix_whenValid_computesFundamentalMatrixWithoutModifyingInputs() throws Exception {
        final var rectifier = createRectifier();
        final var intrinsic = createIntrinsicParameters();
        final var essentialMatrix = new EssentialMatrix(createCamera(0.0), createCamera(BASELINE));
        final var original = essentialMatrix.getInternalMatrix();
        final var intrinsicMatrix = intrinsic.getInternalMatrix();

        rectifier.setEssentialMatrix(essentialMatrix, intrinsic, intrinsic);

        assertEquals(original, essentialMatrix.getInternalMatrix());
        assertEquals(intrinsicMatrix, intrinsic.getInternalMatrix());
        assertEquals(original, rectifier.getEssentialMatrix().getInternalMatrix());
        assertEquals(intrinsicMatrix, rectifier.getLeftIntrinsicParameters().getInternalMatrix());
        assertEquals(intrinsicMatrix, rectifier.getRightIntrinsicParameters().getInternalMatrix());
        assertSameUpToScale(new FundamentalMatrix(createCamera(0.0), createCamera(BASELINE)).getInternalMatrix(),
                rectifier.getFundamentalMatrix().getInternalMatrix());
    }

    /**
     * A missing essential matrix is rejected.
     */
    @Test
    void setEssentialMatrix_whenNotAvailable_throwsInvalidFundamentalMatrixException() {
        final var rectifier = createRectifier();
        final var intrinsic = createIntrinsicParameters();

        assertThrows(InvalidFundamentalMatrixException.class,
                () -> rectifier.setEssentialMatrix(new EssentialMatrix(), intrinsic, intrinsic));
    }

    /**
     * Intrinsic parameters which cannot be inverted are rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setEssentialMatrix_whenIntrinsicsAreSingular_throwsInvalidFundamentalMatrixException() throws Exception {
        final var rectifier = createRectifier();
        final var essentialMatrix = new EssentialMatrix(createCamera(0.0), createCamera(BASELINE));
        final var intrinsic = new PinholeCameraIntrinsicParameters(0.0, 0.0, 0.0, 0.0, 0.0);

        assertThrows(InvalidFundamentalMatrixException.class,
                () -> rectifier.setEssentialMatrix(essentialMatrix, intrinsic, intrinsic));
        assertNull(rectifier.getFundamentalMatrix());
    }

    /**
     * A pair of cameras is copied, without modifying the provided ones.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setCameras_whenValid_keepsCopiesWithoutModifyingThem() throws Exception {
        final var rectifier = createRectifier();
        final var leftCamera = createCamera(0.0);
        final var rightCamera = createCamera(BASELINE);
        // a camera with negative sign and scale, which would be changed by normalization or sign fixing
        final var scaled = leftCamera.getInternalMatrix();
        scaled.multiplyByScalar(NEGATIVE_SCALE);
        leftCamera.setInternalMatrix(scaled);
        final var leftMatrix = new Matrix(leftCamera.getInternalMatrix());
        final var rightMatrix = new Matrix(rightCamera.getInternalMatrix());

        rectifier.setCameras(leftCamera, rightCamera);

        assertEquals(leftMatrix, leftCamera.getInternalMatrix());
        assertEquals(rightMatrix, rightCamera.getInternalMatrix());
        assertFalse(leftCamera.isNormalized());
        assertFalse(leftCamera.isCameraSignFixed());
        assertEquals(leftMatrix, rectifier.getLeftCamera().getInternalMatrix());
        assertEquals(rightMatrix, rectifier.getRightCamera().getInternalMatrix());
        assertNotNull(rectifier.getFundamentalMatrix());
    }

    /**
     * Two cameras with the same center are rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setCameras_whenCentersAreEqual_throwsInvalidPairOfCamerasException() throws Exception {
        final var rectifier = createRectifier();
        final var camera = createCamera(BASELINE);

        assertThrows(InvalidPairOfCamerasException.class,
                () -> rectifier.setCameras(camera, createCamera(BASELINE)));
        assertNull(rectifier.getLeftCamera());
    }

    /**
     * Two cameras with the same center are also rejected when they are far from the origin.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setCameras_whenEqualCentersAreFarFromOrigin_throwsInvalidPairOfCamerasException() throws Exception {
        final var rectifier = createRectifier();
        final var camera = createCamera(FAR_CENTER);

        assertThrows(InvalidPairOfCamerasException.class,
                () -> rectifier.setCameras(camera, createCamera(FAR_CENTER)));
    }

    /**
     * A camera with its center at infinity is rejected.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setCameras_whenCenterIsAtInfinity_throwsInvalidPairOfCamerasException() throws Exception {
        final var rectifier = createRectifier();
        final var affine = new Matrix(3, 4);
        affine.setElementAt(0, 0, 1.0);
        affine.setElementAt(1, 1, 1.0);
        affine.setElementAt(2, 3, 1.0);

        assertThrows(InvalidPairOfCamerasException.class,
                () -> rectifier.setCameras(createCamera(0.0), new PinholeCamera(affine)));
    }

    /**
     * A new epipolar geometry replaces the previous one.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setFundamentalMatrix_whenCamerasWereSet_replacesThem() throws Exception {
        final var rectifier = createRectifier();
        rectifier.setCameras(createCamera(0.0), createCamera(BASELINE));

        rectifier.setFundamentalMatrix(new FundamentalMatrix(Utils.skewMatrix(new double[]{1.0, 0.0, 0.0})));

        assertNull(rectifier.getLeftCamera());
        assertNull(rectifier.getRightCamera());
    }

    /**
     * Cameras replace a previous essential matrix.
     *
     * @throws Exception never thrown.
     */
    @Test
    void setCameras_whenEssentialMatrixWasSet_replacesIt() throws Exception {
        final var rectifier = createRectifier();
        final var intrinsic = createIntrinsicParameters();
        rectifier.setEssentialMatrix(new EssentialMatrix(createCamera(0.0), createCamera(BASELINE)), intrinsic,
                intrinsic);

        rectifier.setCameras(createCamera(0.0), createCamera(BASELINE));

        assertNull(rectifier.getEssentialMatrix());
        assertNull(rectifier.getLeftIntrinsicParameters());
        assertNull(rectifier.getRightIntrinsicParameters());
    }

    /**
     * Valid sizes are kept.
     */
    @Test
    void setLeftImageSize_whenValid_keepsSize() {
        final var rectifier = createRectifier();

        rectifier.setLeftImageSize(WIDTH, HEIGHT);

        assertEquals(WIDTH, rectifier.getLeftWidth());
        assertEquals(HEIGHT, rectifier.getLeftHeight());
    }

    /**
     * A null width is rejected.
     */
    @Test
    void setLeftImageSize_whenWidthIsZero_throwsIllegalArgumentException() {
        final var rectifier = createRectifier();

        assertThrows(IllegalArgumentException.class, () -> rectifier.setLeftImageSize(0, HEIGHT));
    }

    /**
     * A negative height is rejected.
     */
    @Test
    void setLeftImageSize_whenHeightIsNegative_throwsIllegalArgumentException() {
        final var rectifier = createRectifier();

        assertThrows(IllegalArgumentException.class, () -> rectifier.setLeftImageSize(WIDTH, -1));
    }

    /**
     * Valid sizes are kept.
     */
    @Test
    void setRightImageSize_whenValid_keepsSize() {
        final var rectifier = createRectifier();

        rectifier.setRightImageSize(WIDTH, HEIGHT);

        assertEquals(WIDTH, rectifier.getRightWidth());
        assertEquals(HEIGHT, rectifier.getRightHeight());
    }

    /**
     * Sizes which are not positive are rejected.
     *
     * @param width  width.
     * @param height height.
     */
    @ParameterizedTest
    @CsvSource({"0,480", "640,0"})
    void setRightImageSize_whenNotPositive_throwsIllegalArgumentException(final int width, final int height) {
        final var rectifier = createRectifier();

        assertThrows(IllegalArgumentException.class, () -> rectifier.setRightImageSize(width, height));
    }

    /**
     * Matched points are copied into unmodifiable lists.
     */
    @Test
    void setMatchedPoints_whenSameSize_keepsCopies() {
        final var rectifier = createRectifier();
        final var leftPoints = new ArrayList<Point2D>(List.of(new InhomogeneousPoint2D(1.0, 2.0)));
        final var rightPoints = new ArrayList<Point2D>(List.of(new InhomogeneousPoint2D(3.0, 4.0)));
        final var expectedLeft = List.copyOf(leftPoints);
        final var expectedRight = List.copyOf(rightPoints);

        rectifier.setMatchedPoints(leftPoints, rightPoints);
        leftPoints.clear();
        rightPoints.clear();

        assertEquals(expectedLeft, rectifier.getLeftPoints());
        assertEquals(expectedRight, rectifier.getRightPoints());
        final var result = rectifier.getLeftPoints();
        assertThrows(UnsupportedOperationException.class, result::clear);
    }

    /**
     * Matched points can be removed.
     */
    @Test
    void setMatchedPoints_whenBothNull_removesPoints() {
        final var rectifier = createRectifier();
        rectifier.setMatchedPoints(List.of(), List.of());

        rectifier.setMatchedPoints(null, null);

        assertNull(rectifier.getLeftPoints());
        assertNull(rectifier.getRightPoints());
    }

    /**
     * Lists of different size are rejected.
     */
    @Test
    void setMatchedPoints_whenDifferentSizes_throwsIllegalArgumentException() {
        final var rectifier = createRectifier();
        final var points = List.<Point2D>of(new InhomogeneousPoint2D());
        final var empty = List.<Point2D>of();

        assertThrows(IllegalArgumentException.class, () -> rectifier.setMatchedPoints(points, empty));
        assertThrows(IllegalArgumentException.class, () -> rectifier.setMatchedPoints(null, empty));
        assertThrows(IllegalArgumentException.class, () -> rectifier.setMatchedPoints(empty, null));
    }

    /**
     * The rectifier is ready once it has an epipolar geometry and both image sizes.
     *
     * @throws Exception never thrown.
     */
    @Test
    void isReady_whenAllDataProvided_returnsTrue() throws Exception {
        final var rectifier = createRectifier();

        rectifier.setLeftImageSize(WIDTH, HEIGHT);
        assertFalse(rectifier.isReady());
        rectifier.setRightImageSize(WIDTH, HEIGHT);
        assertFalse(rectifier.isReady());
        rectifier.setCameras(createCamera(0.0), createCamera(BASELINE));

        assertTrue(rectifier.isReady());
    }

    /**
     * Without the right image size the rectifier is not ready.
     *
     * @throws Exception never thrown.
     */
    @Test
    void isReady_whenRightSizeMissing_returnsFalse() throws Exception {
        final var rectifier = createRectifier();
        rectifier.setCameras(createCamera(0.0), createCamera(BASELINE));
        rectifier.setLeftImageSize(WIDTH, HEIGHT);

        assertFalse(rectifier.isReady());
    }

    /**
     * Pencils cannot be created without data.
     */
    @Test
    void createPencil_whenNotReady_throwsNotReadyException() {
        final var rectifier = createRectifier();

        assertThrows(NotReadyException.class, rectifier::createPencil);
    }

    /**
     * Pencils are created with the sizes of both images.
     *
     * @throws Exception never thrown.
     */
    @Test
    void createPencil_whenReady_usesImageSizes() throws Exception {
        final var rectifier = createRectifier();
        rectifier.setCameras(createCamera(0.0), createCamera(BASELINE));
        rectifier.setLeftImageSize(WIDTH, HEIGHT);
        rectifier.setRightImageSize(HEIGHT, WIDTH);

        final var pencil = rectifier.createPencil();

        assertEquals(WIDTH, pencil.left().getWidth());
        assertEquals(HEIGHT, pencil.right().getWidth());
    }

    /**
     * The default method is automatic.
     */
    @Test
    void create_whenNoMethod_returnsAutomaticRectifier() {
        final var rectifier = Rectifier.create();

        assertInstanceOf(AutomaticRectifier.class, rectifier);
    }

    /**
     * Each method has its own rectifier.
     *
     * @param method method of the rectifier.
     */
    @ParameterizedTest
    @EnumSource(RectifierMethod.class)
    void create_whenMethod_returnsRectifierOfThatMethod(final RectifierMethod method) {
        final var rectifier = Rectifier.create(method);

        assertEquals(method, rectifier.getMethod());
    }

    /**
     * A method is required.
     */
    @Test
    void create_whenMethodIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> Rectifier.create(null));
    }

    /**
     * Random pixels mapped to the rectified images and back do not change.
     *
     * @param method  method of the rectifier.
     * @param forward true for a forward motion, whose epipoles are inside the images.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"HARTLEY,false", "CALIBRATED,false", "POLAR,false", "POLAR,true", "AUTOMATIC,false",
            "AUTOMATIC,true"})
    void rectify_whenAnyMethod_mappingsAreInvertible(final RectifierMethod method, final boolean forward)
            throws Exception {
        final var result = rectify(method, forward);

        final var error = errorOf(result);
        final var random = new Random(SEED);
        for (final var mapping : List.of(result.getLeftMapping(), result.getRightMapping())) {
            for (var i = 0; i < SAMPLES; i++) {
                final var original = new InhomogeneousPoint2D(WIDTH * random.nextDouble(),
                        HEIGHT * random.nextDouble());
                final var rectified = new InhomogeneousPoint2D();
                final var restored = new InhomogeneousPoint2D();

                assertTrue(mapping.toRectified(original, rectified));
                assertTrue(mapping.toOriginal(rectified, restored));

                assertEquals(0.0, original.distanceTo(restored), error);
            }
        }
    }

    /**
     * The rectified images contain the corners of the original ones.
     *
     * @param method  method of the rectifier.
     * @param forward true for a forward motion, whose epipoles are inside the images.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"HARTLEY,false", "CALIBRATED,false", "POLAR,false", "POLAR,true", "AUTOMATIC,false",
            "AUTOMATIC,true"})
    void rectify_whenAnyMethod_sizeContainsMappedCorners(final RectifierMethod method, final boolean forward)
            throws Exception {
        final var result = rectify(method, forward);

        final var corners = List.of(new InhomogeneousPoint2D(0.0, 0.0), new InhomogeneousPoint2D(WIDTH, 0.0),
                new InhomogeneousPoint2D(0.0, HEIGHT), new InhomogeneousPoint2D(WIDTH, HEIGHT));
        for (final var mapping : List.of(result.getLeftMapping(), result.getRightMapping())) {
            for (final var corner : corners) {
                final var rectified = new InhomogeneousPoint2D();

                assertTrue(mapping.toRectified(corner, rectified));

                assertTrue(rectified.getInhomX() >= -PLANAR_ERROR
                        && rectified.getInhomX() <= result.getWidth() + PLANAR_ERROR);
                assertTrue(rectified.getInhomY() >= -PLANAR_ERROR
                        && rectified.getInhomY() <= result.getHeight() + PLANAR_ERROR);
            }
        }
    }

    /**
     * Matches have the same row once rectified, for every kind of input.
     *
     * @param input  kind of epipolar geometry.
     * @param method method of the rectifier.
     * @throws Exception never thrown.
     */
    @ParameterizedTest
    @CsvSource({"FUNDAMENTAL,HARTLEY", "FUNDAMENTAL,POLAR", "FUNDAMENTAL,AUTOMATIC", "ESSENTIAL,HARTLEY",
            "ESSENTIAL,POLAR", "ESSENTIAL,AUTOMATIC", "CAMERAS,HARTLEY", "CAMERAS,CALIBRATED", "CAMERAS,POLAR",
            "CAMERAS,AUTOMATIC"})
    void rectify_whenAnyInput_matchesShareRow(final Input input, final RectifierMethod method) throws Exception {
        final var leftCamera = createSidewaysCamera(false);
        final var rightCamera = createSidewaysCamera(true);
        final var rectifier = createRectifier(method);
        switch (input) {
            case FUNDAMENTAL -> rectifier.setFundamentalMatrix(
                    new FundamentalMatrix(new PinholeCamera(leftCamera), new PinholeCamera(rightCamera)));
            case ESSENTIAL -> {
                final var intrinsic = createIntrinsicParameters();
                rectifier.setEssentialMatrix(new EssentialMatrix(new PinholeCamera(leftCamera),
                        new PinholeCamera(rightCamera)), intrinsic, intrinsic);
            }
            case CAMERAS -> rectifier.setCameras(leftCamera, rightCamera);
        }

        final var result = rectifier.rectify();

        final var error = errorOf(result);
        final var random = new Random(SEED);
        for (var i = 0; i < SAMPLES; i++) {
            final var point = new InhomogeneousPoint3D(MAX_LATERAL * (2.0 * random.nextDouble() - 1.0),
                    MAX_LATERAL * (2.0 * random.nextDouble() - 1.0),
                    MIN_DEPTH + DEPTH_RANGE * random.nextDouble());
            final var left = new InhomogeneousPoint2D();
            final var right = new InhomogeneousPoint2D();
            assertTrue(result.getLeftMapping().toRectified(leftCamera.project(point), left));
            assertTrue(result.getRightMapping().toRectified(rightCamera.project(point), right));
            assertEquals(left.getInhomY(), right.getInhomY(), error);
        }
    }

    /**
     * Rectifies a pair of cameras with a method.
     *
     * @param method  method of the rectifier.
     * @param forward true for a forward motion, false for a mostly sideways one.
     * @return the rectification.
     * @throws Exception never thrown.
     */
    private static Rectification rectify(final RectifierMethod method, final boolean forward) throws Exception {
        final var rectifier = createRectifier(method);
        if (forward) {
            rectifier.setCameras(createCamera(0.0),
                    new PinholeCamera(createIntrinsicParameters(), new Quaternion(),
                            new InhomogeneousPoint3D(0.0, 0.0, 1.0)));
        } else {
            rectifier.setCameras(createSidewaysCamera(false), createSidewaysCamera(true));
        }
        return rectifier.rectify();
    }

    /**
     * Creates a rectifier to test the behaviour of the base class.
     *
     * @return a new rectifier.
     */
    private static Rectifier createRectifier() {
        return mock(Rectifier.class, CALLS_REAL_METHODS);
    }

    /**
     * Creates a rectifier of a method for images of the default size.
     *
     * @param method method of the rectifier.
     * @return a new rectifier.
     */
    private static Rectifier createRectifier(final RectifierMethod method) {
        final var result = Rectifier.create(method);
        result.setLeftImageSize(WIDTH, HEIGHT);
        result.setRightImageSize(WIDTH, HEIGHT);
        return result;
    }

    /**
     * Gets the allowed error of a rectification.
     *
     * @param result rectification.
     * @return the allowed error, in pixels.
     */
    private static double errorOf(final Rectification result) {
        return result.getMethod() == RectifierMethod.POLAR ? POLAR_ERROR : PLANAR_ERROR;
    }

    /**
     * Creates one of the cameras of a pair with a mostly horizontal baseline, whose epipoles are far outside the images.
     *
     * @param right true for the right camera.
     * @return a new camera.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static PinholeCamera createSidewaysCamera(final boolean right)
            throws GeometryException, AlgebraException {
        final var rotation = right ? new Quaternion(0.02, -0.05, 0.03) : new Quaternion();
        final var center = right ? new InhomogeneousPoint3D(1.0, 0.1, 0.1) : new InhomogeneousPoint3D();
        return new PinholeCamera(createIntrinsicParameters(), rotation, center);
    }

    /**
     * Creates the intrinsic parameters of the test cameras.
     *
     * @return the intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters createIntrinsicParameters() {
        return new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, WIDTH / 2.0, HEIGHT / 2.0, 0.0);
    }

    /**
     * Creates a camera without rotation located on the horizontal axis.
     *
     * @param centerX horizontal coordinate of the camera center.
     * @return a new camera.
     * @throws GeometryException never thrown.
     * @throws AlgebraException  never thrown.
     */
    private static PinholeCamera createCamera(final double centerX) throws GeometryException, AlgebraException {
        return new PinholeCamera(createIntrinsicParameters(), Rotation3D.create(),
                new InhomogeneousPoint3D(centerX, 0.0, 0.0));
    }

    /**
     * Checks that two matrices are equal up to scale and sign.
     *
     * @param expected expected matrix.
     * @param actual   actual matrix.
     */
    private static void assertSameUpToScale(final Matrix expected, final Matrix actual) {
        final var a = new Matrix(expected);
        a.multiplyByScalar(1.0 / Utils.normF(expected));
        final var b = new Matrix(actual);
        b.multiplyByScalar(1.0 / Utils.normF(actual));
        final var negated = new Matrix(b);
        negated.multiplyByScalar(-1.0);

        assertTrue(a.equals(b, ABSOLUTE_ERROR) || a.equals(negated, ABSOLUTE_ERROR));
    }

    /**
     * Kinds of epipolar geometry accepted as input.
     */
    private enum Input {
        /**
         * A fundamental matrix.
         */
        FUNDAMENTAL,

        /**
         * An essential matrix with intrinsic parameters.
         */
        ESSENTIAL,

        /**
         * A pair of cameras.
         */
        CAMERAS
    }
}
