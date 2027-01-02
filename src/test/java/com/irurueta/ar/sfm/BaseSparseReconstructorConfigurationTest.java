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

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.ObjectInputStream;
import java.io.ObjectOutputStream;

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
     * Smallest valid value of settings that count at least one element.
     */
    private static final int MIN_POSITIVE_COUNT = 1;

    /**
     * A negative minimum.
     */
    private static final int NEGATIVE_COUNT = -1;

    /**
     * Value assigned to integer settings.
     */
    private static final int NEW_COUNT = 25;

    /**
     * Ratio below the valid range.
     */
    private static final double NEGATIVE_RATIO = -0.1;

    /**
     * Ratio above the valid range.
     */
    private static final double EXCESSIVE_RATIO = 1.1;

    /**
     * Largest valid ratio.
     */
    private static final double MAX_RATIO = 1.0;

    /**
     * Largest valid triangulation angle, in radians.
     */
    private static final double MAX_ANGLE = Math.PI / 2.0;

    /**
     * Smallest valid reprojection error, in pixels.
     */
    private static final double SMALL_POSITIVE_ERROR = Double.MIN_VALUE;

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
     * Checks that every quality and recovery setting is disabled by default.
     */
    @Test
    void constructor_whenCalled_setsQualityAndRecoveryDefaultValues() {
        final var configuration = createConfiguration();

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_CONSECUTIVE_REJECTED_VIEWS,
                configuration.getMaxConsecutiveRejectedViews());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_CAMERA_INLIERS,
                configuration.getMinAdditionalCameraInliers());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_CAMERA_INLIER_RATIO,
                configuration.getMinAdditionalCameraInlierRatio(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_ADDITIONAL_CAMERA_MEDIAN_REPROJECTION_ERROR,
                configuration.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_VIEW_POINTS,
                configuration.getMinAdditionalViewPoints());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_NON_CONVERGED_ADJUSTMENT_DISCARDED,
                configuration.isNonConvergedAdjustmentDiscarded());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_LOCAL_ADJUSTMENT_MILLISECONDS,
                configuration.getMaxLocalAdjustmentMilliseconds());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_FINAL_ADJUSTMENT_MILLISECONDS,
                configuration.getMaxFinalAdjustmentMilliseconds());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_CONSECUTIVE_FAILED_LOCAL_ADJUSTMENTS,
                configuration.getMaxConsecutiveFailedLocalAdjustments());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_INITIAL_TRIANGULATION_ANGLE,
                configuration.getMinInitialTriangulationAngle(), 0.0);
        assertEquals(Integer.MAX_VALUE, configuration.getMaxConsecutiveRejectedViews());
        assertEquals(0, configuration.getMinAdditionalCameraInliers());
        assertEquals(0.0,
                configuration.getMinAdditionalCameraInlierRatio(), 0.0);
        assertEquals(Double.POSITIVE_INFINITY,
                configuration.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
        assertEquals(0, configuration.getMinAdditionalViewPoints());
        assertFalse(configuration.isNonConvergedAdjustmentDiscarded());
        assertEquals(Integer.MAX_VALUE,
                configuration.getMaxLocalAdjustmentMilliseconds());
        assertEquals(Integer.MAX_VALUE,
                configuration.getMaxFinalAdjustmentMilliseconds());
        assertEquals(Integer.MAX_VALUE,
                configuration.getMaxConsecutiveFailedLocalAdjustments());
        assertEquals(0.0, configuration.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that the maxConsecutiveRejectedViews setting accepts NEW_COUNT and returns the same instance.
     */
    @Test
    void setMaxConsecutiveRejectedViews_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxConsecutiveRejectedViews(NEW_COUNT));

        assertEquals(NEW_COUNT, configuration.getMaxConsecutiveRejectedViews());
    }

    /**
     * Checks that the maxConsecutiveRejectedViews setting accepts MIN_POSITIVE_COUNT and returns the same instance.
     */
    @Test
    void setMaxConsecutiveRejectedViews_whenMinimum_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxConsecutiveRejectedViews(MIN_POSITIVE_COUNT));

        assertEquals(MIN_POSITIVE_COUNT, configuration.getMaxConsecutiveRejectedViews());
    }

    /**
     * Checks that the maxConsecutiveRejectedViews setting rejects 0 and keeps its value.
     */
    @Test
    void setMaxConsecutiveRejectedViews_whenZero_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMaxConsecutiveRejectedViews(0));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_CONSECUTIVE_REJECTED_VIEWS,
                configuration.getMaxConsecutiveRejectedViews());
    }

    /**
     * Checks that the minAdditionalCameraInliers setting accepts NEW_COUNT and returns the same instance.
     */
    @Test
    void setMinAdditionalCameraInliers_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinAdditionalCameraInliers(NEW_COUNT));

        assertEquals(NEW_COUNT, configuration.getMinAdditionalCameraInliers());
    }

    /**
     * Checks that the minAdditionalCameraInliers setting accepts 0 and returns the same instance.
     */
    @Test
    void setMinAdditionalCameraInliers_whenZero_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinAdditionalCameraInliers(0));

        assertEquals(0, configuration.getMinAdditionalCameraInliers());
    }

    /**
     * Checks that the minAdditionalCameraInliers setting rejects NEGATIVE_COUNT and keeps its value.
     */
    @Test
    void setMinAdditionalCameraInliers_whenNegative_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinAdditionalCameraInliers(NEGATIVE_COUNT));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_CAMERA_INLIERS,
                configuration.getMinAdditionalCameraInliers());
    }

    /**
     * Checks that the minAdditionalCameraInlierRatio setting accepts NEW_VALUE and returns the same instance.
     */
    @Test
    void setMinAdditionalCameraInlierRatio_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinAdditionalCameraInlierRatio(NEW_VALUE));

        assertEquals(NEW_VALUE, configuration.getMinAdditionalCameraInlierRatio(), 0.0);
    }

    /**
     * Checks that the minAdditionalCameraInlierRatio setting accepts 0.0 and returns the same instance.
     */
    @Test
    void setMinAdditionalCameraInlierRatio_whenZero_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinAdditionalCameraInlierRatio(0.0));

        assertEquals(0.0, configuration.getMinAdditionalCameraInlierRatio(), 0.0);
    }

    /**
     * Checks that the minAdditionalCameraInlierRatio setting accepts MAX_RATIO and returns the same instance.
     */
    @Test
    void setMinAdditionalCameraInlierRatio_whenOne_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinAdditionalCameraInlierRatio(MAX_RATIO));

        assertEquals(MAX_RATIO, configuration.getMinAdditionalCameraInlierRatio(), 0.0);
    }

    /**
     * Checks that the minAdditionalCameraInlierRatio setting rejects NEGATIVE_RATIO and keeps its value.
     */
    @Test
    void setMinAdditionalCameraInlierRatio_whenNegative_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinAdditionalCameraInlierRatio(NEGATIVE_RATIO));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_CAMERA_INLIER_RATIO,
                configuration.getMinAdditionalCameraInlierRatio(), 0.0);
    }

    /**
     * Checks that the minAdditionalCameraInlierRatio setting rejects EXCESSIVE_RATIO and keeps its value.
     */
    @Test
    void setMinAdditionalCameraInlierRatio_whenGreaterThanOne_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinAdditionalCameraInlierRatio(EXCESSIVE_RATIO));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_CAMERA_INLIER_RATIO,
                configuration.getMinAdditionalCameraInlierRatio(), 0.0);
    }

    /**
     * Checks that the minAdditionalCameraInlierRatio setting rejects Double.NaN and keeps its value.
     */
    @Test
    void setMinAdditionalCameraInlierRatio_whenNaN_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinAdditionalCameraInlierRatio(Double.NaN));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_CAMERA_INLIER_RATIO,
                configuration.getMinAdditionalCameraInlierRatio(), 0.0);
    }

    /**
     * Checks that the maxAdditionalCameraMedianReprojectionError setting accepts NEW_VALUE and returns the same
     * instance.
     */
    @Test
    void setMaxAdditionalCameraMedianReprojectionError_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxAdditionalCameraMedianReprojectionError(NEW_VALUE));

        assertEquals(NEW_VALUE, configuration.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
    }

    /**
     * Checks that the maxAdditionalCameraMedianReprojectionError setting accepts SMALL_POSITIVE_ERROR and returns
     * the same instance.
     */
    @Test
    void setMaxAdditionalCameraMedianReprojectionError_whenSmallestPositive_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxAdditionalCameraMedianReprojectionError(SMALL_POSITIVE_ERROR));

        assertEquals(SMALL_POSITIVE_ERROR, configuration.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
    }

    /**
     * Checks that the maxAdditionalCameraMedianReprojectionError setting rejects 0.0 and keeps its value.
     */
    @Test
    void setMaxAdditionalCameraMedianReprojectionError_whenZero_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMaxAdditionalCameraMedianReprojectionError(0.0));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_ADDITIONAL_CAMERA_MEDIAN_REPROJECTION_ERROR,
                configuration.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
    }

    /**
     * Checks that the maxAdditionalCameraMedianReprojectionError setting rejects Double.NaN and keeps its value.
     */
    @Test
    void setMaxAdditionalCameraMedianReprojectionError_whenNaN_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMaxAdditionalCameraMedianReprojectionError(Double.NaN));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_ADDITIONAL_CAMERA_MEDIAN_REPROJECTION_ERROR,
                configuration.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
    }

    /**
     * Checks that the minAdditionalViewPoints setting accepts NEW_COUNT and returns the same instance.
     */
    @Test
    void setMinAdditionalViewPoints_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinAdditionalViewPoints(NEW_COUNT));

        assertEquals(NEW_COUNT, configuration.getMinAdditionalViewPoints());
    }

    /**
     * Checks that the minAdditionalViewPoints setting accepts 0 and returns the same instance.
     */
    @Test
    void setMinAdditionalViewPoints_whenZero_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinAdditionalViewPoints(0));

        assertEquals(0, configuration.getMinAdditionalViewPoints());
    }

    /**
     * Checks that the minAdditionalViewPoints setting rejects NEGATIVE_COUNT and keeps its value.
     */
    @Test
    void setMinAdditionalViewPoints_whenNegative_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinAdditionalViewPoints(NEGATIVE_COUNT));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_ADDITIONAL_VIEW_POINTS,
                configuration.getMinAdditionalViewPoints());
    }

    /**
     * Checks that the nonConvergedAdjustmentDiscarded setting accepts true and returns the same instance.
     */
    @Test
    void setNonConvergedAdjustmentDiscarded_whenTrue_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setNonConvergedAdjustmentDiscarded(true));

        assertTrue(configuration.isNonConvergedAdjustmentDiscarded());
    }

    /**
     * Checks that the maxLocalAdjustmentMilliseconds setting accepts NEW_COUNT and returns the same instance.
     */
    @Test
    void setMaxLocalAdjustmentMilliseconds_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxLocalAdjustmentMilliseconds(NEW_COUNT));

        assertEquals(NEW_COUNT, configuration.getMaxLocalAdjustmentMilliseconds());
    }

    /**
     * Checks that the maxLocalAdjustmentMilliseconds setting accepts MIN_POSITIVE_COUNT and returns the same
     * instance.
     */
    @Test
    void setMaxLocalAdjustmentMilliseconds_whenMinimum_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxLocalAdjustmentMilliseconds(MIN_POSITIVE_COUNT));

        assertEquals(MIN_POSITIVE_COUNT, configuration.getMaxLocalAdjustmentMilliseconds());
    }

    /**
     * Checks that the maxLocalAdjustmentMilliseconds setting rejects 0 and keeps its value.
     */
    @Test
    void setMaxLocalAdjustmentMilliseconds_whenZero_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMaxLocalAdjustmentMilliseconds(0));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_LOCAL_ADJUSTMENT_MILLISECONDS,
                configuration.getMaxLocalAdjustmentMilliseconds());
    }

    /**
     * Checks that the maxFinalAdjustmentMilliseconds setting accepts NEW_COUNT and returns the same instance.
     */
    @Test
    void setMaxFinalAdjustmentMilliseconds_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxFinalAdjustmentMilliseconds(NEW_COUNT));

        assertEquals(NEW_COUNT, configuration.getMaxFinalAdjustmentMilliseconds());
    }

    /**
     * Checks that the maxFinalAdjustmentMilliseconds setting accepts MIN_POSITIVE_COUNT and returns the same
     * instance.
     */
    @Test
    void setMaxFinalAdjustmentMilliseconds_whenMinimum_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxFinalAdjustmentMilliseconds(MIN_POSITIVE_COUNT));

        assertEquals(MIN_POSITIVE_COUNT, configuration.getMaxFinalAdjustmentMilliseconds());
    }

    /**
     * Checks that the maxFinalAdjustmentMilliseconds setting rejects 0 and keeps its value.
     */
    @Test
    void setMaxFinalAdjustmentMilliseconds_whenZero_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMaxFinalAdjustmentMilliseconds(0));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_FINAL_ADJUSTMENT_MILLISECONDS,
                configuration.getMaxFinalAdjustmentMilliseconds());
    }

    /**
     * Checks that the maxConsecutiveFailedLocalAdjustments setting accepts NEW_COUNT and returns the same instance.
     */
    @Test
    void setMaxConsecutiveFailedLocalAdjustments_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxConsecutiveFailedLocalAdjustments(NEW_COUNT));

        assertEquals(NEW_COUNT, configuration.getMaxConsecutiveFailedLocalAdjustments());
    }

    /**
     * Checks that the maxConsecutiveFailedLocalAdjustments setting accepts MIN_POSITIVE_COUNT and returns the same
     * instance.
     */
    @Test
    void setMaxConsecutiveFailedLocalAdjustments_whenMinimum_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMaxConsecutiveFailedLocalAdjustments(MIN_POSITIVE_COUNT));

        assertEquals(MIN_POSITIVE_COUNT, configuration.getMaxConsecutiveFailedLocalAdjustments());
    }

    /**
     * Checks that the maxConsecutiveFailedLocalAdjustments setting rejects 0 and keeps its value.
     */
    @Test
    void setMaxConsecutiveFailedLocalAdjustments_whenZero_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMaxConsecutiveFailedLocalAdjustments(0));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_CONSECUTIVE_FAILED_LOCAL_ADJUSTMENTS,
                configuration.getMaxConsecutiveFailedLocalAdjustments());
    }

    /**
     * Checks that the minInitialTriangulationAngle setting accepts NEW_VALUE and returns the same instance.
     */
    @Test
    void setMinInitialTriangulationAngle_whenValid_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinInitialTriangulationAngle(NEW_VALUE));

        assertEquals(NEW_VALUE, configuration.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that the minInitialTriangulationAngle setting accepts 0.0 and returns the same instance.
     */
    @Test
    void setMinInitialTriangulationAngle_whenZero_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinInitialTriangulationAngle(0.0));

        assertEquals(0.0, configuration.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that the minInitialTriangulationAngle setting accepts MAX_ANGLE and returns the same instance.
     */
    @Test
    void setMinInitialTriangulationAngle_whenRightAngle_updatesValue() {
        final var configuration = createConfiguration();

        assertSame(configuration, configuration.setMinInitialTriangulationAngle(MAX_ANGLE));

        assertEquals(MAX_ANGLE, configuration.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that the minInitialTriangulationAngle setting rejects NEGATIVE_RATIO and keeps its value.
     */
    @Test
    void setMinInitialTriangulationAngle_whenNegative_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinInitialTriangulationAngle(NEGATIVE_RATIO));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_INITIAL_TRIANGULATION_ANGLE,
                configuration.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that the minInitialTriangulationAngle setting rejects Math.nextUp(MAX_ANGLE) and keeps its value.
     */
    @Test
    void setMinInitialTriangulationAngle_whenGreaterThanRightAngle_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinInitialTriangulationAngle(Math.nextUp(MAX_ANGLE)));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_INITIAL_TRIANGULATION_ANGLE,
                configuration.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that the minInitialTriangulationAngle setting rejects Double.NaN and keeps its value.
     */
    @Test
    void setMinInitialTriangulationAngle_whenNaN_throwsIllegalArgumentException() {
        final var configuration = createConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> configuration.setMinInitialTriangulationAngle(Double.NaN));

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MIN_INITIAL_TRIANGULATION_ANGLE,
                configuration.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that copying a configuration copies every quality and recovery setting.
     */
    @Test
    void copyFrom_whenQualityAndRecoverySettingsChanged_copiesThem() {
        final var configuration = new SparseReconstructorConfiguration();
        configuration.setMaxConsecutiveRejectedViews(NEW_COUNT);
        configuration.setMinAdditionalCameraInliers(NEW_COUNT);
        configuration.setMinAdditionalCameraInlierRatio(NEW_VALUE);
        configuration.setMaxAdditionalCameraMedianReprojectionError(NEW_VALUE);
        configuration.setMinAdditionalViewPoints(NEW_COUNT);
        configuration.setNonConvergedAdjustmentDiscarded(true);
        configuration.setMaxLocalAdjustmentMilliseconds(NEW_COUNT);
        configuration.setMaxFinalAdjustmentMilliseconds(NEW_COUNT);
        configuration.setMaxConsecutiveFailedLocalAdjustments(NEW_COUNT);
        configuration.setMinInitialTriangulationAngle(NEW_VALUE);
        final var copy = new SparseReconstructorConfiguration();

        copy.copyFrom(configuration);

        assertEquals(NEW_COUNT, copy.getMaxConsecutiveRejectedViews());
        assertEquals(NEW_COUNT, copy.getMinAdditionalCameraInliers());
        assertEquals(NEW_VALUE, copy.getMinAdditionalCameraInlierRatio(), 0.0);
        assertEquals(NEW_VALUE, copy.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
        assertEquals(NEW_COUNT, copy.getMinAdditionalViewPoints());
        assertTrue(copy.isNonConvergedAdjustmentDiscarded());
        assertEquals(NEW_COUNT, copy.getMaxLocalAdjustmentMilliseconds());
        assertEquals(NEW_COUNT, copy.getMaxFinalAdjustmentMilliseconds());
        assertEquals(NEW_COUNT, copy.getMaxConsecutiveFailedLocalAdjustments());
        assertEquals(NEW_VALUE, copy.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that every quality and recovery setting survives a serialization round trip.
     */
    @Test
    void readObject_whenSettingsChanged_keepsThem() throws IOException, ClassNotFoundException {
        final var configuration = new SparseReconstructorConfiguration();
        configuration.setMaxConsecutiveRejectedViews(NEW_COUNT);
        configuration.setMinAdditionalCameraInliers(NEW_COUNT);
        configuration.setMinAdditionalCameraInlierRatio(NEW_VALUE);
        configuration.setMaxAdditionalCameraMedianReprojectionError(NEW_VALUE);
        configuration.setMinAdditionalViewPoints(NEW_COUNT);
        configuration.setNonConvergedAdjustmentDiscarded(true);
        configuration.setMaxLocalAdjustmentMilliseconds(NEW_COUNT);
        configuration.setMaxFinalAdjustmentMilliseconds(NEW_COUNT);
        configuration.setMaxConsecutiveFailedLocalAdjustments(NEW_COUNT);
        configuration.setMinInitialTriangulationAngle(NEW_VALUE);

        final var read = serializeAndDeserialize(configuration);

        assertEquals(NEW_COUNT, read.getMaxConsecutiveRejectedViews());
        assertEquals(NEW_COUNT, read.getMinAdditionalCameraInliers());
        assertEquals(NEW_VALUE, read.getMinAdditionalCameraInlierRatio(), 0.0);
        assertEquals(NEW_VALUE, read.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
        assertEquals(NEW_COUNT, read.getMinAdditionalViewPoints());
        assertTrue(read.isNonConvergedAdjustmentDiscarded());
        assertEquals(NEW_COUNT, read.getMaxLocalAdjustmentMilliseconds());
        assertEquals(NEW_COUNT, read.getMaxFinalAdjustmentMilliseconds());
        assertEquals(NEW_COUNT, read.getMaxConsecutiveFailedLocalAdjustments());
        assertEquals(NEW_VALUE, read.getMinInitialTriangulationAngle(), 0.0);
    }

    /**
     * Checks that the zeros read from data lacking the maximum settings are replaced by their default values.
     */
    @Test
    void readObject_whenMaximumSettingsAreZero_replacesThemByDefaults()
            throws IOException, ClassNotFoundException, NoSuchFieldException, IllegalAccessException {
        final var configuration = new SparseReconstructorConfiguration();
        setZero(configuration, "maxConsecutiveRejectedViews");
        setZero(configuration, "maxAdditionalCameraMedianReprojectionError");
        setZero(configuration, "maxLocalAdjustmentMilliseconds");
        setZero(configuration, "maxFinalAdjustmentMilliseconds");
        setZero(configuration, "maxConsecutiveFailedLocalAdjustments");

        final var read = serializeAndDeserialize(configuration);

        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_CONSECUTIVE_REJECTED_VIEWS,
                read.getMaxConsecutiveRejectedViews());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_ADDITIONAL_CAMERA_MEDIAN_REPROJECTION_ERROR,
                read.getMaxAdditionalCameraMedianReprojectionError(), 0.0);
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_LOCAL_ADJUSTMENT_MILLISECONDS,
                read.getMaxLocalAdjustmentMilliseconds());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_FINAL_ADJUSTMENT_MILLISECONDS,
                read.getMaxFinalAdjustmentMilliseconds());
        assertEquals(BaseSparseReconstructorConfiguration.DEFAULT_MAX_CONSECUTIVE_FAILED_LOCAL_ADJUSTMENTS,
                read.getMaxConsecutiveFailedLocalAdjustments());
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

    /**
     * Serializes a configuration and reads it back.
     *
     * @param configuration configuration to serialize.
     * @return the configuration read.
     * @throws IOException if serialization fails.
     * @throws ClassNotFoundException if a class cannot be found.
     */
    private static SparseReconstructorConfiguration serializeAndDeserialize(
            final SparseReconstructorConfiguration configuration) throws IOException, ClassNotFoundException {
        final var bytes = new ByteArrayOutputStream();
        try (final var output = new ObjectOutputStream(bytes)) {
            output.writeObject(configuration);
        }
        try (final var input = new ObjectInputStream(new ByteArrayInputStream(bytes.toByteArray()))) {
            return (SparseReconstructorConfiguration) input.readObject();
        }
    }

    /**
     * Sets to zero a numeric field declared by the base class, as when reading data that lacks it.
     *
     * @param configuration configuration to modify.
     * @param name name of the field.
     * @throws NoSuchFieldException if there is no such field.
     * @throws IllegalAccessException if the field cannot be accessed.
     */
    private static void setZero(final SparseReconstructorConfiguration configuration, final String name)
            throws NoSuchFieldException, IllegalAccessException {
        final var field = BaseSparseReconstructorConfiguration.class.getDeclaredField(name);
        field.setAccessible(true);
        if (field.getType() == double.class) {
            field.setDouble(configuration, 0.0);
        } else {
            field.setInt(configuration, 0);
        }
    }
}
