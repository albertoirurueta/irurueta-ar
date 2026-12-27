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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.InvalidRotationMatrixException;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link CameraRefinement}.
 */
class CameraRefinementTest {

    /**
     * View whose camera is fitted.
     */
    private static final int VIEW = 2;

    /**
     * Standard deviation, in pixels, of the noise of the noisy samples.
     */
    private static final double NOISE = 0.5;

    /**
     * Factor applied to the focal length of the initial camera.
     */
    private static final double FOCAL_LENGTH_FACTOR = 1.05;

    /**
     * Displacement of the centre of the initial camera along each axis.
     */
    private static final double CENTRE_DISPLACEMENT = 0.05;

    /**
     * Maximum error, in pixels, of the projections of a camera fitted to exact samples.
     */
    private static final double MAXIMUM_ERROR = 1e-4;

    /**
     * Horizontal focal length suggested to a fit, which is far from the true one.
     */
    private static final double SUGGESTED_FOCAL_LENGTH = 1100.0;

    /**
     * Number of samples that are not enough to fit 11 parameters.
     */
    private static final int TOO_FEW_SAMPLES = 5;

    /**
     * Maximum error of a computed cost.
     */
    private static final double COST_ERROR = 1e-6;

    /**
     * Number of rows of a camera matrix.
     */
    private static final int CAMERA_ROWS = 3;

    /**
     * Number of columns of a camera matrix.
     */
    private static final int CAMERA_COLUMNS = 4;

    /**
     * Values of no suggestion.
     */
    private static final SuggestedIntrinsics NONE = new SuggestedIntrinsics(null, null, null, null, null, null);

    /**
     * Suggestion of a wrong horizontal focal length.
     */
    private static final SuggestedIntrinsics FOCAL_LENGTH =
            new SuggestedIntrinsics(null, SUGGESTED_FOCAL_LENGTH, null, null, null, null);

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().build();

    /**
     * Scene with noisy samples.
     */
    private static final SequenceScene NOISY_SCENE = SequenceScene.builder().noise(NOISE).build();

    /**
     * A camera fitted to exact samples projects every point onto its sample.
     *
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if its parameters are not available.
     */
    @Test
    void fit_whenExactSamples_recoversCamera() throws CameraException, NotAvailableException {
        final var points = points(SCENE);
        final var samples = samples(SCENE);

        final var result = CameraRefinement.fit(initialCamera(), points, samples, NONE);

        assertNotNull(result);
        for (var i = 0; i < points.size(); i++) {
            assertEquals(0.0, result.project(points.get(i)).distanceTo(samples.get(i)), MAXIMUM_ERROR);
        }
    }

    /**
     * A suggested value pulls the fitted parameter towards it.
     *
     * @throws CameraException       if a camera cannot be decomposed.
     * @throws NotAvailableException if its parameters are not available.
     */
    @Test
    void fit_whenValueSuggested_pullsParameterTowardsIt() throws CameraException, NotAvailableException {
        final var points = points(NOISY_SCENE);
        final var samples = samples(NOISY_SCENE);

        final var free = CameraRefinement.fit(initialCamera(), points, samples, NONE);
        final var pulled = CameraRefinement.fit(initialCamera(), points, samples, FOCAL_LENGTH);

        assertNotNull(free);
        assertNotNull(pulled);
        free.decompose();
        pulled.decompose();
        assertTrue(Math.abs(pulled.getIntrinsicParameters().getHorizontalFocalLength() - SUGGESTED_FOCAL_LENGTH)
                < Math.abs(free.getIntrinsicParameters().getHorizontalFocalLength() - SUGGESTED_FOCAL_LENGTH));
        assertTrue(CameraRefinement.cost(pulled, points, samples, FOCAL_LENGTH)
                < CameraRefinement.cost(free, points, samples, FOCAL_LENGTH));
    }

    /**
     * The given camera is not modified.
     */
    @Test
    void fit_whenCalled_doesNotModifyCamera() {
        final var camera = initialCamera();
        final var matrix = new Matrix(camera.getInternalMatrix());

        CameraRefinement.fit(camera, points(SCENE), samples(SCENE), NONE);

        assertEquals(matrix, camera.getInternalMatrix());
    }

    /**
     * A camera cannot be fitted to fewer coordinates than parameters.
     */
    @Test
    void fit_whenTooFewSamples_returnsNull() {
        assertNull(CameraRefinement.fit(initialCamera(), points(SCENE).subList(0, TOO_FEW_SAMPLES),
                samples(SCENE).subList(0, TOO_FEW_SAMPLES), NONE));
    }

    /**
     * A camera that cannot be decomposed is not fitted.
     *
     * @throws WrongSizeException if the camera matrix cannot be created.
     */
    @Test
    void fit_whenCameraCannotBeDecomposed_returnsNull() throws WrongSizeException {
        final var camera = new PinholeCamera(new Matrix(CAMERA_ROWS, CAMERA_COLUMNS));

        assertNull(CameraRefinement.fit(camera, points(SCENE), samples(SCENE), NONE));
    }

    /**
     * The fit fails when the samples are not finite.
     */
    @Test
    void fit_whenSamplesNotFinite_returnsNull() {
        final var samples = samples(SCENE).stream()
                .<Point2D>map(sample -> new InhomogeneousPoint2D(Double.NaN, Double.NaN))
                .toList();

        assertNull(CameraRefinement.fit(initialCamera(), points(SCENE), samples, NONE));
    }

    /**
     * The cost adds the weighted squared difference with each suggested value to the reprojection errors.
     *
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if its parameters are not available.
     */
    @Test
    void cost_whenValueSuggested_addsWeightedDifference() throws CameraException, NotAvailableException {
        final var camera = SCENE.getTrueCameras().get(VIEW);
        final var points = points(SCENE);
        final var samples = samples(SCENE);
        final var difference = SCENE.getIntrinsics().getHorizontalFocalLength() - SUGGESTED_FOCAL_LENGTH;

        assertEquals(0.0, CameraRefinement.cost(camera, points, samples, NONE), COST_ERROR);
        assertEquals(SuggestedIntrinsics.WEIGHT * difference * difference,
                CameraRefinement.cost(camera, points, samples, FOCAL_LENGTH), COST_ERROR);
    }

    /**
     * The cost with suggested values of a camera that cannot be decomposed is not a number.
     *
     * @throws WrongSizeException if the camera matrix cannot be created.
     */
    @Test
    void cost_whenCameraCannotBeDecomposed_returnsNaN() throws WrongSizeException {
        final var camera = new PinholeCamera(new Matrix(CAMERA_ROWS, CAMERA_COLUMNS));

        assertTrue(Double.isNaN(CameraRefinement.cost(camera, points(SCENE), samples(SCENE), FOCAL_LENGTH)));
    }

    /**
     * Creates a camera close to the true one of the view.
     *
     * @return the camera.
     */
    private static PinholeCamera initialCamera() {
        try {
            final var camera = SCENE.getTrueCameras().get(VIEW);
            camera.decompose();
            final var intrinsics = new PinholeCameraIntrinsicParameters(camera.getIntrinsicParameters());
            intrinsics.setHorizontalFocalLength(FOCAL_LENGTH_FACTOR * intrinsics.getHorizontalFocalLength());
            intrinsics.setVerticalFocalLength(FOCAL_LENGTH_FACTOR * intrinsics.getVerticalFocalLength());
            final var centre = camera.getCameraCenter();
            return new PinholeCamera(intrinsics, new MatrixRotation3D(camera.getCameraRotation()
                    .asInhomogeneousMatrix()), new InhomogeneousPoint3D(centre.getInhomX() + CENTRE_DISPLACEMENT,
                    centre.getInhomY() + CENTRE_DISPLACEMENT, centre.getInhomZ() + CENTRE_DISPLACEMENT));
        } catch (final CameraException | NotAvailableException | InvalidRotationMatrixException e) {
            throw new IllegalStateException(e);
        }
    }

    /**
     * Gets the exact points seen by the view.
     *
     * @param scene scene.
     * @return 3D points.
     */
    private static List<Point3D> points(final SequenceScene scene) {
        final var points = scene.getTruePoints();
        return scene.getPointIndices(VIEW).stream().map(points::get).toList();
    }

    /**
     * Gets the projections on the view.
     *
     * @param scene scene.
     * @return 2D points.
     */
    private static List<Point2D> samples(final SequenceScene scene) {
        return scene.createViewSamples(VIEW).stream().map(Sample2D::getPoint).toList();
    }
}
