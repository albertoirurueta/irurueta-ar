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

import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests for {@link BaseSparseReconstructorConfiguration}.
 */
class BaseSparseReconstructorConfigurationTest {

    /**
     * Value assigned to double properties.
     */
    private static final double NEW_VALUE = 0.5;

    /**
     * Value assigned to iteration count properties.
     */
    private static final int NEW_ITERATIONS = 10;

    /**
     * Value assigned to the number of views of a local adjustment.
     */
    private static final int NEW_LOCAL_ADJUSTMENT_VIEWS = 7;

    /**
     * Minimum number of views accepted for a local adjustment.
     */
    private static final int MIN_LOCAL_ADJUSTMENT_VIEWS = 2;

    /**
     * Largest number of views rejected for a local adjustment.
     */
    private static final int REJECTED_LOCAL_ADJUSTMENT_VIEWS = 1;

    /**
     * Expected default number of views of a local adjustment.
     */
    private static final int EXPECTED_DEFAULT_LOCAL_ADJUSTMENT_VIEWS = 5;

    /**
     * Checks the default values of the properties declared by the class.
     */
    @Test
    void constructor_whenCalled_setsAdditionalCamerasAndTriangulatorDefaultValues() {
        final var configuration = createConfiguration();

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                configuration.getUseDAQForAdditionalCamerasIntrinsics());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                configuration.getUseDIACForAdditionalCamerasIntrinsics());
        assertNull(configuration.getAdditionalCamerasIntrinsics());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SKEWNESS,
                configuration.getAdditionalCamerasSkewness(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT,
                configuration.getAdditionalCamerasHorizontalPrincipalPoint(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT,
                configuration.getAdditionalCamerasVerticalPrincipalPoint(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ASPECT_RATIO,
                configuration.getAdditionalCamerasAspectRatio(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                configuration.getUseEPnPForAdditionalCamerasEstimation());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                configuration.getUseUPnPForAdditionalCamerasEstimation());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ROBUST_ESTIMATION_METHOD,
                configuration.getAdditionalCamerasRobustEstimationMethod());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ALLOW_PLANAR_CONFIGURATION,
                configuration.getAdditionalCamerasAllowPlanarConfiguration());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ALLOW_NULLSPACE_DIMENSION2,
                configuration.getAdditionalCamerasAllowNullspaceDimension2());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ALLOW_NULLSPACE_DIMENSION3,
                configuration.getAdditionalCamerasAllowNullspaceDimension3());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD,
                configuration.getAdditionalCamerasPlanarThreshold(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_REFINE_ADDITIONAL_CAMERAS,
                configuration.areAdditionalCamerasRefined());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS,
                configuration.isAdditionalCamerasCovarianceKept());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_POINTS,
                configuration.isPointsCovarianceKept());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_INITIAL_CAMERAS,
                configuration.isInitialCamerasCovarianceKept());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT,
                configuration.getAdditionalCamerasUseFastRefinement());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_CONFIDENCE,
                configuration.getAdditionalCamerasConfidence(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_MAX_ITERATIONS,
                configuration.getAdditionalCamerasMaxIterations());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_THRESHOLD,
                configuration.getAdditionalCamerasThreshold(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS,
                configuration.getAdditionalCamerasComputeAndKeepInliers());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS,
                configuration.getAdditionalCamerasComputeAndKeepResiduals());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_SKEWNESS_VALUE_ENABLED,
                configuration.isAdditionalCamerasSuggestSkewnessValueEnabled());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE,
                configuration.getAdditionalCamerasSuggestedSkewnessValue(), 0.0);
        assertEquals(
                BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED,
                configuration.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, configuration.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(
                BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED,
                configuration.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, configuration.getAdditionalCamerasSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_ASPECT_RATIO_ENABLED,
                configuration.isAdditionalCamerasSuggestAspectRatioEnabled());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE,
                configuration.getAdditionalCamerasSuggestedAspectRatioValue(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_PRINCIPAL_POINT_ENABLED,
                configuration.isAdditionalCamerasSuggestPrincipalPointEnabled());
        assertNull(configuration.getAdditionalCamerasSuggestedPrincipalPointValue());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_USE_HOMOGENEOUS_POINT_TRIANGULATOR,
                configuration.isHomogeneousPointTriangulatorUsed());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_ROBUST_POINT_TRIANGULATOR_METHOD,
                configuration.getRobustPointTriangulatorMethod());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_CONFIDENCE,
                configuration.getPointTriangulatorConfidence(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_MAX_ITERATIONS,
                configuration.getPointTriangulatorMaxIterations());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_THRESHOLD,
                configuration.getPointTriangulatorThreshold(), 0.0);
    }

    /**
     * Checks that adjustments are disabled by default and that local adjustments use 5 views.
     */
    @Test
    void constructor_whenCalled_setsAdjustmentDefaultValues() {
        final var configuration = createConfiguration();

        assertFalse(configuration.isLocalAdjustmentEnabled());
        assertEquals(EXPECTED_DEFAULT_LOCAL_ADJUSTMENT_VIEWS, configuration.getLocalAdjustmentViews());
        assertFalse(configuration.isFinalAdjustmentEnabled());
    }

    /**
     * Checks that every setter declared by the class returns the configuration to allow chaining.
     */
    @Test
    void setters_whenCalled_returnSameInstance() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setUseDAQForAdditionalCamerasIntrinics(true));
        assertSame(configuration, configuration.setUseDIACForAdditionalCamerasIntrinsics(true));
        assertSame(configuration, configuration.setAdditionalCamerasIntrinsics(null));
        assertSame(configuration, configuration.setAdditionalCamerasSkewness(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasHorizontalPrincipalPoint(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasVerticalPrincipalPoint(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasAspectRatio(NEW_VALUE));
        assertSame(configuration, configuration.setUseEPnPForAdditionalCamerasEstimation(true));
        assertSame(configuration, configuration.setUseUPnPForAdditionalCamerasEstimation(true));
        assertSame(
                configuration, configuration.setAdditionalCamerasRobustEstimationMethod(RobustEstimatorMethod.RANSAC));
        assertSame(configuration, configuration.setAdditionalCamerasAllowPlanarConfiguration(true));
        assertSame(configuration, configuration.setAdditionalCamerasAllowNullspaceDimension2(true));
        assertSame(configuration, configuration.setAdditionalCamerasAllowNullspaceDimension3(true));
        assertSame(configuration, configuration.setAdditionalCamerasPlanarThreshold(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasRefined(true));
        assertSame(configuration, configuration.setAdditionalCamerasCovarianceKept(true));
        assertSame(configuration, configuration.setPointsCovarianceKept(true));
        assertSame(configuration, configuration.setInitialCamerasCovarianceKept(true));
        assertSame(configuration, configuration.setAdditionalCamerasUseFastRefinement(true));
        assertSame(configuration, configuration.setAdditionalCamerasConfidence(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasMaxIterations(NEW_ITERATIONS));
        assertSame(configuration, configuration.setAdditionalCamerasThreshold(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasComputeAndKeepInliers(true));
        assertSame(configuration, configuration.setAdditionalCamerasComputeAndKeepResiduals(true));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestSkewnessValueEnabled(true));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestedSkewnessValue(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(true));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestedHorizontalFocalLengthValue(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestVerticalFocalLengthEnabled(true));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestedVerticalFocalLengthValue(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestAspectRatioEnabled(true));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestedAspectRatioValue(NEW_VALUE));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestPrincipalPointEnabled(true));
        assertSame(configuration, configuration.setAdditionalCamerasSuggestedPrincipalPointValue(null));
        assertSame(configuration, configuration.setHomogeneousPointTriangulatorUsed(true));
        assertSame(configuration, configuration.setRobustPointTriangulatorMethod(RobustEstimatorMethod.RANSAC));
        assertSame(configuration, configuration.setPointTriangulatorConfidence(NEW_VALUE));
        assertSame(configuration, configuration.setPointTriangulatorMaxIterations(NEW_ITERATIONS));
        assertSame(configuration, configuration.setPointTriangulatorThreshold(NEW_VALUE));
        assertSame(configuration, configuration.setLocalAdjustmentEnabled(true));
        assertSame(configuration, configuration.setLocalAdjustmentViews(NEW_LOCAL_ADJUSTMENT_VIEWS));
        assertSame(configuration, configuration.setFinalAdjustmentEnabled(true));
    }

    /**
     * Checks that the number of views of a local adjustment is updated.
     */
    @Test
    void setLocalAdjustmentViews_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        configuration.setLocalAdjustmentViews(NEW_LOCAL_ADJUSTMENT_VIEWS);

        assertEquals(NEW_LOCAL_ADJUSTMENT_VIEWS, configuration.getLocalAdjustmentViews());
    }

    /**
     * Checks that the minimum number of views of a local adjustment is accepted.
     */
    @Test
    void setLocalAdjustmentViews_whenMinimum_updatesValue() {
        final var configuration = createConfiguration();

        configuration.setLocalAdjustmentViews(MIN_LOCAL_ADJUSTMENT_VIEWS);

        assertEquals(MIN_LOCAL_ADJUSTMENT_VIEWS, configuration.getLocalAdjustmentViews());
    }

    /**
     * Checks that fewer than 2 views are rejected and the previous value is kept.
     */
    @Test
    void setLocalAdjustmentViews_whenFewerThanTwo_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setLocalAdjustmentViews(REJECTED_LOCAL_ADJUSTMENT_VIEWS));

        assertEquals(EXPECTED_DEFAULT_LOCAL_ADJUSTMENT_VIEWS, configuration.getLocalAdjustmentViews());
    }

    /**
     * Checks that local adjustments can be enabled.
     */
    @Test
    void setLocalAdjustmentEnabled_whenTrue_updatesValue() {
        final var configuration = createConfiguration();

        configuration.setLocalAdjustmentEnabled(true);

        assertTrue(configuration.isLocalAdjustmentEnabled());
    }

    /**
     * Checks that the final adjustment can be enabled.
     */
    @Test
    void setFinalAdjustmentEnabled_whenTrue_updatesValue() {
        final var configuration = createConfiguration();

        configuration.setFinalAdjustmentEnabled(true);

        assertTrue(configuration.isFinalAdjustmentEnabled());
    }

    /**
     * Checks that the points covariance can be discarded.
     */
    @Test
    void setPointsCovarianceKept_whenFalse_updatesValue() {
        final var configuration = createConfiguration();

        configuration.setPointsCovarianceKept(false);

        assertFalse(configuration.isPointsCovarianceKept());
    }

    /**
     * Checks that the initial cameras covariance can be discarded.
     */
    @Test
    void setInitialCamerasCovarianceKept_whenFalse_updatesValue() {
        final var configuration = createConfiguration();

        configuration.setInitialCamerasCovarianceKept(false);

        assertFalse(configuration.isInitialCamerasCovarianceKept());
    }

    /**
     * Creates a configuration running the real methods of the abstract class.
     *
     * @return a new configuration.
     */
    private static BaseSparseReconstructorConfiguration createConfiguration() {
        return mock(BaseSparseReconstructorConfiguration.class,
                withSettings().useConstructor().defaultAnswer(CALLS_REAL_METHODS));
    }
}
