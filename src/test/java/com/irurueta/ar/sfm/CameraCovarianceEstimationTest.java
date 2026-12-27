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
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Set;
import java.util.stream.IntStream;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link CameraCovarianceEstimation}.
 */
class CameraCovarianceEstimationTest {

    /**
     * View whose camera is used.
     */
    private static final int VIEW = 2;

    /**
     * Number of coordinates of a sample.
     */
    private static final int COORDINATES = 2;

    /**
     * Factor by which the covariances of the samples are multiplied.
     */
    private static final double COVARIANCE_FACTOR = 2.0;

    /**
     * Number of views of an adjustment: the adjusted one and its held copy.
     */
    private static final int ADJUSTMENT_VIEWS = 2;

    /**
     * View of an adjustment which is held.
     */
    private static final int HELD_VIEW = 1;

    /**
     * Standard deviation, in pixels, of the noise of the samples.
     */
    private static final double NOISE = 0.5;

    /**
     * Aspect ratio of the cameras of the scene.
     */
    private static final double ASPECT_RATIO = 1.25;

    /**
     * Horizontal focal length of the cameras of the scene.
     */
    private static final double FOCAL_LENGTH = 1000.0;

    /**
     * Size of a covariance of a pose.
     */
    private static final int POSE_SIZE = 6;

    /**
     * Size of a covariance of a pose and intrinsic parameters.
     */
    private static final int FULL_SIZE = 11;

    /**
     * Position of the first coordinate of the centre.
     */
    private static final int CENTRE = 3;

    /**
     * Position of the horizontal focal length.
     */
    private static final int FX = 6;

    /**
     * Position of the vertical focal length.
     */
    private static final int FY = 7;

    /**
     * Position of the horizontal principal point.
     */
    private static final int PX = 8;

    /**
     * Position of the vertical principal point.
     */
    private static final int PY = 9;

    /**
     * Position of the skewness.
     */
    private static final int SKEW = 10;

    /**
     * Number of samples which cannot determine all parameters of a camera.
     */
    private static final int TOO_FEW_SAMPLES = 3;

    /**
     * Number of samples used to check that repeated points do not determine a camera.
     */
    private static final int REPEATED_SAMPLES = 20;

    /**
     * Variance of each coordinate of the samples.
     */
    private static final double SAMPLE_VARIANCE = 0.25;

    /**
     * Relative tolerance of the comparisons with other results.
     */
    private static final double RELATIVE_ERROR = 1e-5;

    /**
     * Relative tolerance of values which are equal up to rounding errors.
     */
    private static final double ROUNDING_ERROR = 1e-9;

    /**
     * Scene with noisy samples and cameras whose focal lengths differ.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().noise(NOISE)
            .intrinsics(new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, ASPECT_RATIO * FOCAL_LENGTH, 0.0, 0.0,
                    0.0))
            .build();

    /**
     * A free camera with fixed intrinsic parameters has a 6 x 6 covariance of its pose.
     */
    @Test
    void estimate_whenIntrinsicsFixed_returnsPoseCovariance() {
        final var covariance = estimate(CameraCovarianceEstimation.Pose.FREE,
                CameraCovarianceEstimation.Intrinsics.FIXED);

        assertSymmetric(covariance, POSE_SIZE);
        IntStream.range(0, POSE_SIZE).forEach(i -> assertTrue(covariance.getElementAt(i, i) > 0.0));
    }

    /**
     * Estimated intrinsic parameters give an 11 x 11 covariance.
     */
    @Test
    void estimate_whenAllIntrinsics_returnsFullCovariance() {
        final var covariance = estimate(CameraCovarianceEstimation.Pose.FREE,
                CameraCovarianceEstimation.Intrinsics.ALL);

        assertSymmetric(covariance, FULL_SIZE);
        IntStream.range(0, FULL_SIZE).forEach(i -> assertTrue(covariance.getElementAt(i, i) > 0.0));
    }

    /**
     * A skewness which is not estimated has zeros.
     */
    @Test
    void estimate_whenWithoutSkewness_returnsZeroSkewness() {
        final var covariance = estimate(CameraCovarianceEstimation.Pose.FREE,
                CameraCovarianceEstimation.Intrinsics.WITHOUT_SKEWNESS);

        assertSymmetric(covariance, FULL_SIZE);
        assertZero(covariance, SKEW);
        assertTrue(covariance.getElementAt(PX, PX) > 0.0);
    }

    /**
     * With tied focal lengths, both are related by the aspect ratio of the camera, and the principal point and the
     * skewness have zeros.
     */
    @Test
    void estimate_whenTiedFocalLengths_relatesThemByAspectRatio() {
        final var covariance = estimate(CameraCovarianceEstimation.Pose.FREE,
                CameraCovarianceEstimation.Intrinsics.TIED_FOCAL_LENGTHS);

        assertSymmetric(covariance, FULL_SIZE);
        final var variance = covariance.getElementAt(FX, FX);
        assertTrue(variance > 0.0);
        assertEquals(ASPECT_RATIO * ASPECT_RATIO * variance, covariance.getElementAt(FY, FY),
                ROUNDING_ERROR * variance);
        assertEquals(ASPECT_RATIO * variance, covariance.getElementAt(FX, FY), ROUNDING_ERROR * variance);
        assertZero(covariance, PX);
        assertZero(covariance, PY);
        assertZero(covariance, SKEW);
    }

    /**
     * A held camera with estimated intrinsic parameters has zeros in its pose.
     */
    @Test
    void estimate_whenHeldWithIntrinsics_returnsZeroPose() {
        final var covariance = estimate(CameraCovarianceEstimation.Pose.HELD,
                CameraCovarianceEstimation.Intrinsics.ALL);

        assertSymmetric(covariance, FULL_SIZE);
        IntStream.range(0, POSE_SIZE).forEach(i -> assertZero(covariance, i));
        assertTrue(covariance.getElementAt(FX, FX) > 0.0);
    }

    /**
     * A held camera with fixed intrinsic parameters has no covariance.
     */
    @Test
    void estimate_whenHeldWithFixedIntrinsics_returnsNull() {
        assertNull(estimate(CameraCovarianceEstimation.Pose.HELD, CameraCovarianceEstimation.Intrinsics.FIXED));
    }

    /**
     * A camera whose centre moves on a sphere has no uncertainty along the direction from its reference centre.
     *
     * @throws AlgebraException if matrices cannot be multiplied.
     */
    @Test
    void estimate_whenOnSphere_hasNoUncertaintyAlongBaseline() throws AlgebraException {
        final var camera = camera();
        final var reference = new InhomogeneousPoint3D();
        final var centre = new AdjustedView(camera).getCenter();
        final var model = new CameraCovarianceEstimation.Model(CameraCovarianceEstimation.Pose.ON_SPHERE, reference,
                CameraCovarianceEstimation.Intrinsics.FIXED, noSuggestions());

        final var covariance = estimate(camera, model, points(), samples(), noCovariances(points().size()));

        assertSymmetric(covariance, POSE_SIZE);
        final var direction = new Matrix(1, CENTRE);
        for (var i = 0; i < CENTRE; i++) {
            direction.setElementAt(0, i, centre.getInhomogeneousCoordinate(i) / centre.distanceTo(reference));
        }
        final var block = covariance.getSubmatrix(CENTRE, CENTRE, POSE_SIZE - 1, POSE_SIZE - 1);
        final var alongBaseline = direction.multiplyAndReturnNew(block)
                .multiplyAndReturnNew(direction.transposeAndReturnNew()).getElementAtIndex(0);
        final var trace = IntStream.range(0, CENTRE).mapToDouble(i -> block.getElementAt(i, i)).sum();

        assertTrue(trace > 0.0);
        assertEquals(0.0, alongBaseline, ROUNDING_ERROR * trace);
    }

    /**
     * The covariance of a free camera with fixed intrinsic parameters is the one that the adjuster gives with held
     * points, once corrected for the held copy of the camera.
     *
     * @throws LockedException         if the adjuster is locked.
     * @throws ReconstructionException if the adjustment fails.
     */
    @Test
    void estimate_whenSameCameraAsAdjuster_returnsItsCovariance() throws LockedException, ReconstructionException {
        final var points = points();
        final var samples = samples();
        final var adjusted = adjust(camera().getCamera(), points, samples, false).getCameras().getFirst()
                .getCamera();
        final var result = adjust(adjusted, points, samples, true).getCameras().getFirst();
        final var residuals = COORDINATES * points.size();
        final var expected = new Matrix(result.getCovariance());
        expected.multiplyByScalar((double) (ADJUSTMENT_VIEWS * residuals - POSE_SIZE)
                / (ADJUSTMENT_VIEWS * (residuals - POSE_SIZE)));

        final var covariance = estimate(result, model(CameraCovarianceEstimation.Pose.FREE,
                CameraCovarianceEstimation.Intrinsics.FIXED), points, samples, noCovariances(points.size()));

        assertNotNull(covariance);
        assertArrayEquals(expected.getBuffer(), covariance.getBuffer(),
                RELATIVE_ERROR * Arrays.stream(expected.getBuffer()).map(Math::abs).max().orElseThrow());
    }

    /**
     * Covariances of the samples replace the variance of the residuals when all samples have one.
     *
     * @throws AlgebraException if the covariance of a sample cannot be created.
     */
    @Test
    void estimate_whenSampleCovariances_usesThem() throws AlgebraException {
        final var points = points();
        final var model = model(CameraCovarianceEstimation.Pose.FREE, CameraCovarianceEstimation.Intrinsics.FIXED);
        final var single = Matrix.identity(COORDINATES, COORDINATES);
        single.multiplyByScalar(SAMPLE_VARIANCE);
        final var doubled = new Matrix(single);
        doubled.multiplyByScalar(COVARIANCE_FACTOR);

        final var first = estimate(camera(), model, points, samples(), Collections.nCopies(points.size(), single));
        final var second = estimate(camera(), model, points, samples(), Collections.nCopies(points.size(), doubled));

        assertNotNull(first);
        assertNotNull(second);
        final var expected = new Matrix(first);
        expected.multiplyByScalar(COVARIANCE_FACTOR);
        assertArrayEquals(expected.getBuffer(), second.getBuffer(),
                ROUNDING_ERROR * Arrays.stream(expected.getBuffer()).map(Math::abs).max().orElseThrow());
    }

    /**
     * A single sample without covariance selects the variance of the residuals.
     *
     * @throws AlgebraException if the covariance of a sample cannot be created.
     */
    @Test
    void estimate_whenSampleWithoutCovariance_usesResidualVariance() throws AlgebraException {
        final var points = points();
        final var model = model(CameraCovarianceEstimation.Pose.FREE, CameraCovarianceEstimation.Intrinsics.FIXED);
        final var covariances = Arrays.asList(new Matrix[points.size()]);
        Collections.fill(covariances.subList(1, covariances.size()), Matrix.identity(COORDINATES, COORDINATES));

        final var result = estimate(camera(), model, points, samples(), covariances);
        final var expected = estimate(camera(), model, points, samples(), noCovariances(points.size()));

        assertNotNull(result);
        assertEquals(expected, result);
    }

    /**
     * A suggested value reduces the uncertainty of the parameter it restricts.
     */
    @Test
    void estimate_whenValueSuggested_reducesItsUncertainty() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration()
                .setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(true)
                .setAdditionalCamerasSuggestedHorizontalFocalLengthValue(FOCAL_LENGTH));
        final var points = points();

        for (final var intrinsics : List.of(CameraCovarianceEstimation.Intrinsics.ALL,
                CameraCovarianceEstimation.Intrinsics.TIED_FOCAL_LENGTHS)) {
            final var free = estimate(camera(), model(CameraCovarianceEstimation.Pose.FREE, intrinsics), points,
                    samples(), noCovariances(points.size()));
            final var restricted = estimate(camera(), new CameraCovarianceEstimation.Model(
                    CameraCovarianceEstimation.Pose.FREE, null, intrinsics, suggested), points, samples(),
                    noCovariances(points.size()));

            assertNotNull(free);
            assertNotNull(restricted);
            assertTrue(restricted.getElementAt(FX, FX) < free.getElementAt(FX, FX));
        }
    }

    /**
     * There is no covariance without more sample coordinates than parameters.
     *
     * @param intrinsics estimated intrinsic parameters.
     */
    @ParameterizedTest
    @EnumSource(CameraCovarianceEstimation.Intrinsics.class)
    void estimate_whenNotEnoughSamples_returnsNull(final CameraCovarianceEstimation.Intrinsics intrinsics) {
        assertNull(estimate(camera(), model(CameraCovarianceEstimation.Pose.FREE, intrinsics),
                points().subList(0, TOO_FEW_SAMPLES), samples().subList(0, TOO_FEW_SAMPLES),
                noCovariances(TOO_FEW_SAMPLES)));
    }

    /**
     * A single repeated point does not determine a camera.
     */
    @Test
    void estimate_whenNotDetermined_returnsNull() {
        final var points = Collections.nCopies(REPEATED_SAMPLES, points().getFirst());
        final var samples = Collections.nCopies(REPEATED_SAMPLES, samples().getFirst());

        assertNull(estimate(camera(),
                model(CameraCovarianceEstimation.Pose.FREE, CameraCovarianceEstimation.Intrinsics.FIXED), points,
                samples, noCovariances(REPEATED_SAMPLES)));
    }

    /**
     * A point at the camera centre has no projection.
     */
    @Test
    void estimate_whenPointAtCameraCentre_returnsNull() {
        final var camera = camera();
        final var points = Collections.nCopies(REPEATED_SAMPLES, new AdjustedView(camera).getCenter());
        final var samples = Collections.nCopies(REPEATED_SAMPLES, samples().getFirst());

        assertNull(estimate(camera,
                model(CameraCovarianceEstimation.Pose.FREE, CameraCovarianceEstimation.Intrinsics.FIXED), points,
                samples, noCovariances(REPEATED_SAMPLES)));
    }

    /**
     * A camera without a pinhole camera cannot be decomposed.
     */
    @Test
    void estimate_whenCameraCannotBeDecomposed_returnsNull() {
        final var points = points();

        assertNull(estimate(new EstimatedCamera(),
                model(CameraCovarianceEstimation.Pose.FREE, CameraCovarianceEstimation.Intrinsics.FIXED), points,
                samples(), noCovariances(points.size())));
    }

    /**
     * A camera at the reference centre cannot be on a sphere around it.
     */
    @Test
    void estimate_whenCameraAtReferenceCentre_returnsNull() {
        final var camera = camera();
        final var points = points();
        final var model = new CameraCovarianceEstimation.Model(CameraCovarianceEstimation.Pose.ON_SPHERE,
                new AdjustedView(camera).getCenter(), CameraCovarianceEstimation.Intrinsics.FIXED, noSuggestions());

        assertNull(estimate(camera, model, points, samples(), noCovariances(points.size())));
    }

    /**
     * A pose on a sphere cannot be described without the centre of the sphere.
     */
    @Test
    void constructor_whenOnSphereWithoutReferenceCentre_throwsIllegalArgumentException() {
        final var suggested = noSuggestions();

        assertThrows(IllegalArgumentException.class, () -> new CameraCovarianceEstimation.Model(
                CameraCovarianceEstimation.Pose.ON_SPHERE, null, CameraCovarianceEstimation.Intrinsics.FIXED,
                suggested));
    }

    /**
     * Poses can be held, free or on a sphere.
     */
    @Test
    void values_whenPose_returnsAllKinds() {
        assertArrayEquals(new CameraCovarianceEstimation.Pose[]{CameraCovarianceEstimation.Pose.HELD,
                        CameraCovarianceEstimation.Pose.FREE, CameraCovarianceEstimation.Pose.ON_SPHERE},
                CameraCovarianceEstimation.Pose.values());
        assertEquals(CameraCovarianceEstimation.Pose.FREE, CameraCovarianceEstimation.Pose.valueOf("FREE"));
    }

    /**
     * Intrinsic parameters can be estimated in four ways.
     */
    @Test
    void values_whenIntrinsics_returnsAllKinds() {
        assertArrayEquals(new CameraCovarianceEstimation.Intrinsics[]{CameraCovarianceEstimation.Intrinsics.FIXED,
                        CameraCovarianceEstimation.Intrinsics.TIED_FOCAL_LENGTHS,
                        CameraCovarianceEstimation.Intrinsics.WITHOUT_SKEWNESS,
                        CameraCovarianceEstimation.Intrinsics.ALL},
                CameraCovarianceEstimation.Intrinsics.values());
        assertEquals(CameraCovarianceEstimation.Intrinsics.ALL,
                CameraCovarianceEstimation.Intrinsics.valueOf("ALL"));
    }

    /**
     * Computes the covariance of the exact camera of the view from its noisy samples.
     *
     * @param pose       how the pose was estimated.
     * @param intrinsics which intrinsic parameters were estimated.
     * @return the covariance.
     */
    private static Matrix estimate(
            final CameraCovarianceEstimation.Pose pose, final CameraCovarianceEstimation.Intrinsics intrinsics) {
        final var points = points();
        return estimate(camera(), model(pose, intrinsics), points, samples(), noCovariances(points.size()));
    }

    /**
     * Computes a covariance.
     *
     * @param camera      camera.
     * @param model       how the camera was estimated.
     * @param points      points.
     * @param samples     samples.
     * @param covariances covariances of the samples.
     * @return the covariance.
     */
    private static Matrix estimate(
            final EstimatedCamera camera, final CameraCovarianceEstimation.Model model, final List<Point3D> points,
            final List<Point2D> samples, final List<Matrix> covariances) {
        return CameraCovarianceEstimation.estimate(camera, model, points, samples, covariances);
    }

    /**
     * Creates a model without suggested values, whose reference centre is the origin.
     *
     * @param pose       how the pose was estimated.
     * @param intrinsics which intrinsic parameters were estimated.
     * @return the model.
     */
    private static CameraCovarianceEstimation.Model model(
            final CameraCovarianceEstimation.Pose pose, final CameraCovarianceEstimation.Intrinsics intrinsics) {
        return new CameraCovarianceEstimation.Model(pose, new InhomogeneousPoint3D(), intrinsics, noSuggestions());
    }

    /**
     * Gets an empty set of suggested values.
     *
     * @return no suggested values.
     */
    private static SuggestedIntrinsics noSuggestions() {
        return SuggestedIntrinsics.of(new SparseReconstructorConfiguration());
    }

    /**
     * Gets the exact camera of the view.
     *
     * @return the camera.
     */
    private static EstimatedCamera camera() {
        final var result = new EstimatedCamera();
        result.setViewId(VIEW);
        result.setCamera(SCENE.getTrueCameras().get(VIEW));
        return result;
    }

    /**
     * Gets the exact points seen by the view.
     *
     * @return 3D points.
     */
    private static List<Point3D> points() {
        final var points = SCENE.getTruePoints();
        return SCENE.getPointIndices(VIEW).stream().map(points::get).toList();
    }

    /**
     * Gets the noisy projections on the view.
     *
     * @return 2D points.
     */
    private static List<Point2D> samples() {
        return SCENE.createViewSamples(VIEW).stream().map(Sample2D::getPoint).toList();
    }

    /**
     * Creates the covariances of samples which have none.
     *
     * @param size number of samples.
     * @return list of null elements.
     */
    private static List<Matrix> noCovariances(final int size) {
        return Arrays.asList(new Matrix[size]);
    }

    /**
     * Adjusts the pose of a camera with held points, as additional cameras are refined, with a held copy of the camera
     * because the adjuster needs two views.
     *
     * @param camera         camera to be adjusted.
     * @param points         points seen by the camera.
     * @param samples        samples of the points.
     * @param covarianceKept whether the covariance is computed.
     * @return result of the adjustment, whose first camera is the adjusted one.
     * @throws LockedException         if the adjuster is locked.
     * @throws ReconstructionException if the adjustment fails.
     */
    private static BundleAdjusterResult adjust(
            final PinholeCamera camera, final List<Point3D> points, final List<Point2D> samples,
            final boolean covarianceKept) throws LockedException, ReconstructionException {
        final var reconstructed = points.stream().map(point -> {
            final var result = new ReconstructedPoint3D();
            result.setPoint(point);
            return result;
        }).toList();
        final var allSamples = IntStream.range(0, points.size()).boxed()
                .flatMap(i -> IntStream.range(0, ADJUSTMENT_VIEWS)
                        .mapToObj(view -> sample(view, samples.get(i), reconstructed.get(i))))
                .toList();
        final var cameras = IntStream.range(0, ADJUSTMENT_VIEWS).mapToObj(view -> {
            final var result = new EstimatedCamera();
            result.setViewId(view);
            result.setCamera(camera.copy());
            return result;
        }).toList();
        final var configuration = BundleAdjusterConfiguration.make()
                .setHeldViewIds(Set.of(HELD_VIEW))
                .setHeldPoints(Set.copyOf(IntStream.range(0, points.size()).boxed().toList()))
                .setCovariancesKept(covarianceKept);

        return new InMemoryBundleAdjuster(configuration)
                .adjust(new InMemoryBundleAdjusterInput(cameras, reconstructed, allSamples));
    }

    /**
     * Creates a sample of a view of an adjustment.
     *
     * @param viewId  identifier of the view.
     * @param point   projection on the view.
     * @param point3D reconstructed point of the sample.
     * @return the sample.
     */
    private static Sample2D sample(final int viewId, final Point2D point, final ReconstructedPoint3D point3D) {
        final var result = new Sample2D();
        result.setViewId(viewId);
        result.setPoint(point);
        result.setReconstructedPoint(point3D);
        return result;
    }

    /**
     * Asserts that a matrix is a finite symmetric matrix of a size.
     *
     * @param matrix matrix to be checked.
     * @param size   expected number of rows and columns.
     */
    private static void assertSymmetric(final Matrix matrix, final int size) {
        assertNotNull(matrix);
        assertEquals(size, matrix.getRows());
        assertEquals(size, matrix.getColumns());
        for (var row = 0; row < size; row++) {
            for (var column = 0; column < size; column++) {
                assertTrue(Double.isFinite(matrix.getElementAt(row, column)));
                assertEquals(matrix.getElementAt(row, column), matrix.getElementAt(column, row));
            }
        }
    }

    /**
     * Asserts that a row and a column of a matrix are zero.
     *
     * @param matrix   matrix to be checked.
     * @param position position of the row and column.
     */
    private static void assertZero(final Matrix matrix, final int position) {
        for (var i = 0; i < matrix.getRows(); i++) {
            assertEquals(0.0, matrix.getElementAt(position, i));
            assertEquals(0.0, matrix.getElementAt(i, position));
        }
    }
}
