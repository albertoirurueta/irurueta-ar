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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link SuggestedIntrinsics}.
 */
class SuggestedIntrinsicsTest {

    /**
     * Horizontal focal length of the camera.
     */
    private static final double HORIZONTAL_FOCAL_LENGTH = 800.0;

    /**
     * Vertical focal length of the camera.
     */
    private static final double VERTICAL_FOCAL_LENGTH = 1000.0;

    /**
     * Horizontal principal point of the camera.
     */
    private static final double PRINCIPAL_POINT_X = 3.0;

    /**
     * Vertical principal point of the camera.
     */
    private static final double PRINCIPAL_POINT_Y = 4.0;

    /**
     * Skewness of the camera.
     */
    private static final double SKEWNESS = 0.5;

    /**
     * Suggested skewness.
     */
    private static final double SUGGESTED_SKEWNESS = 0.25;

    /**
     * Suggested horizontal focal length.
     */
    private static final double SUGGESTED_HORIZONTAL_FOCAL_LENGTH = 790.0;

    /**
     * Suggested vertical focal length.
     */
    private static final double SUGGESTED_VERTICAL_FOCAL_LENGTH = 1010.0;

    /**
     * Suggested aspect ratio.
     */
    private static final double SUGGESTED_ASPECT_RATIO = 1.0;

    /**
     * Suggested horizontal principal point.
     */
    private static final double SUGGESTED_PRINCIPAL_POINT_X = 1.0;

    /**
     * Suggested vertical principal point.
     */
    private static final double SUGGESTED_PRINCIPAL_POINT_Y = 7.0;

    /**
     * Weight that the robust estimators reach with their default steps.
     */
    private static final double EXPECTED_WEIGHT = 2.0;

    /**
     * Number of residuals of a suggested principal point, one for each coordinate.
     */
    private static final int PRINCIPAL_POINT_RESIDUALS = 2;

    /**
     * Tolerance of the comparisons.
     */
    private static final double ERROR = 1e-12;

    /**
     * Without any enabled suggestion there are no values.
     */
    @Test
    void of_whenNoSuggestionEnabled_isEmpty() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration());

        assertTrue(suggested.isEmpty());
        assertTrue(residuals(suggested).isEmpty());
    }

    /**
     * The weight is the largest one of the robust estimators.
     */
    @Test
    void of_whenDefaultWeight_usesMaximumWeight() {
        assertEquals(EXPECTED_WEIGHT, SuggestedIntrinsics.WEIGHT);
    }

    /**
     * A suggested skewness gives its residual and gradient.
     */
    @Test
    void forEachResidual_whenSkewnessSuggested_givesItsResidual() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration()
                .setAdditionalCamerasSuggestSkewnessValueEnabled(true)
                .setAdditionalCamerasSuggestedSkewnessValue(SUGGESTED_SKEWNESS));

        assertSingleResidual(suggested, SKEWNESS - SUGGESTED_SKEWNESS, new double[]{0.0, 0.0, 0.0, 0.0, 1.0});
    }

    /**
     * A suggested horizontal focal length gives its residual and gradient.
     */
    @Test
    void forEachResidual_whenHorizontalFocalLengthSuggested_givesItsResidual() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration()
                .setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(true)
                .setAdditionalCamerasSuggestedHorizontalFocalLengthValue(SUGGESTED_HORIZONTAL_FOCAL_LENGTH));

        assertSingleResidual(suggested, HORIZONTAL_FOCAL_LENGTH - SUGGESTED_HORIZONTAL_FOCAL_LENGTH,
                new double[]{1.0, 0.0, 0.0, 0.0, 0.0});
    }

    /**
     * A suggested vertical focal length gives its residual and gradient.
     */
    @Test
    void forEachResidual_whenVerticalFocalLengthSuggested_givesItsResidual() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration()
                .setAdditionalCamerasSuggestVerticalFocalLengthEnabled(true)
                .setAdditionalCamerasSuggestedVerticalFocalLengthValue(SUGGESTED_VERTICAL_FOCAL_LENGTH));

        assertSingleResidual(suggested, VERTICAL_FOCAL_LENGTH - SUGGESTED_VERTICAL_FOCAL_LENGTH,
                new double[]{0.0, 1.0, 0.0, 0.0, 0.0});
    }

    /**
     * A suggested aspect ratio is the vertical over the horizontal focal length, and depends on both of them.
     */
    @Test
    void forEachResidual_whenAspectRatioSuggested_givesItsResidual() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration()
                .setAdditionalCamerasSuggestAspectRatioEnabled(true)
                .setAdditionalCamerasSuggestedAspectRatioValue(SUGGESTED_ASPECT_RATIO));

        assertSingleResidual(suggested,
                VERTICAL_FOCAL_LENGTH / HORIZONTAL_FOCAL_LENGTH - SUGGESTED_ASPECT_RATIO,
                new double[]{-VERTICAL_FOCAL_LENGTH / (HORIZONTAL_FOCAL_LENGTH * HORIZONTAL_FOCAL_LENGTH),
                        1.0 / HORIZONTAL_FOCAL_LENGTH, 0.0, 0.0, 0.0});
    }

    /**
     * A suggested principal point gives one residual for each coordinate.
     */
    @Test
    void forEachResidual_whenPrincipalPointSuggested_givesBothCoordinates() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration()
                .setAdditionalCamerasSuggestPrincipalPointEnabled(true)
                .setAdditionalCamerasSuggestedPrincipalPointValue(
                        new InhomogeneousPoint2D(SUGGESTED_PRINCIPAL_POINT_X, SUGGESTED_PRINCIPAL_POINT_Y)));

        final var residuals = residuals(suggested);

        assertFalse(suggested.isEmpty());
        assertEquals(PRINCIPAL_POINT_RESIDUALS, residuals.size());
        assertEquals(PRINCIPAL_POINT_X - SUGGESTED_PRINCIPAL_POINT_X, residuals.getFirst().value(), ERROR);
        assertArrayEquals(new double[]{0.0, 0.0, 1.0, 0.0, 0.0}, residuals.getFirst().gradient(), ERROR);
        assertEquals(PRINCIPAL_POINT_Y - SUGGESTED_PRINCIPAL_POINT_Y, residuals.getLast().value(), ERROR);
        assertArrayEquals(new double[]{0.0, 0.0, 0.0, 1.0, 0.0}, residuals.getLast().gradient(), ERROR);
    }

    /**
     * A suggested principal point without a value is at the origin.
     */
    @Test
    void of_whenPrincipalPointWithoutValue_usesOrigin() {
        final var suggested = SuggestedIntrinsics.of(new SparseReconstructorConfiguration()
                .setAdditionalCamerasSuggestPrincipalPointEnabled(true)
                .setAdditionalCamerasSuggestedPrincipalPointValue(null));

        assertEquals(0.0, suggested.principalPointX());
        assertEquals(0.0, suggested.principalPointY());
    }

    /**
     * Asserts that there is a single suggested value with a residual and gradient.
     *
     * @param suggested suggested values.
     * @param residual  expected residual.
     * @param gradient  expected gradient.
     */
    private static void assertSingleResidual(
            final SuggestedIntrinsics suggested, final double residual, final double[] gradient) {
        final var residuals = residuals(suggested);

        assertFalse(suggested.isEmpty());
        assertEquals(1, residuals.size());
        assertEquals(residual, residuals.getFirst().value(), ERROR);
        assertArrayEquals(gradient, residuals.getFirst().gradient(), ERROR);
    }

    /**
     * Gets the residuals of the suggested values for the camera of the tests.
     *
     * @param suggested suggested values.
     * @return the residuals.
     */
    private static List<Residual> residuals(final SuggestedIntrinsics suggested) {
        final var result = new ArrayList<Residual>();
        suggested.forEachResidual(new PinholeCameraIntrinsicParameters(HORIZONTAL_FOCAL_LENGTH,
                        VERTICAL_FOCAL_LENGTH, PRINCIPAL_POINT_X, PRINCIPAL_POINT_Y, SKEWNESS),
                (gradient, value) -> result.add(new Residual(gradient, value)));
        return result;
    }

    /**
     * Residual of a suggested value.
     *
     * @param gradient derivatives of the residual.
     * @param value    residual.
     */
    private record Residual(double[] gradient, double value) {
    }
}
