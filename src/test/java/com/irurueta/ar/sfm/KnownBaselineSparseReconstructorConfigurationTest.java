/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.ar.SerializationHelper;
import com.irurueta.ar.epipolar.CorrectorType;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorMethod;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.mockito.MockMakers;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/** Tests for {@link KnownBaselineSparseReconstructorConfiguration}. */
class KnownBaselineSparseReconstructorConfigurationTest {

    /** Value assigned to the fundamental matrix confidence by its setter test. */
    private static final double NEW_FUNDAMENTAL_MATRIX_CONFIDENCE = 0.7;

    /** Value assigned to the fundamental matrix max iterations by its setter test. */
    private static final int NEW_FUNDAMENTAL_MATRIX_MAX_ITERATIONS = 10;

    /** Value assigned to the initial cameras aspect ratio by its setter test. */
    private static final double NEW_INITIAL_CAMERAS_ASPECT_RATIO = 0.5;

    /** Value assigned to the principal point x by its setter test. */
    private static final double NEW_PRINCIPAL_POINT_X = 10.0;

    /** Value assigned to the principal point y by its setter test. */
    private static final double NEW_PRINCIPAL_POINT_Y = 10.0;

    /** Value assigned to the planar homography confidence by its setter test. */
    private static final double NEW_PLANAR_HOMOGRAPHY_CONFIDENCE = 0.5;

    /** Value assigned to the planar homography max iterations by its setter test. */
    private static final int NEW_PLANAR_HOMOGRAPHY_MAX_ITERATIONS = 100;

    /** Value assigned to the planar homography threshold by its setter test. */
    private static final double NEW_PLANAR_HOMOGRAPHY_THRESHOLD = 0.5;

    /** Value assigned to the additional cameras skewness by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_SKEWNESS = 1e-3;

    /** Value assigned to the additional cameras horizontal principal point by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT = 320.0;

    /** Value assigned to the additional cameras vertical principal point by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT = 240.0;

    /** Value assigned to the additional cameras planar threshold by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD = 1e-3;

    /** Value assigned to the additional cameras confidence by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_CONFIDENCE = 0.8;

    /** Value assigned to the additional cameras max iterations by its setter test. */
    private static final int NEW_ADDITIONAL_CAMERAS_MAX_ITERATIONS = 100;

    /** Value assigned to the additional cameras suggested skewness value by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE = 1e-3;

    /** Value assigned to the additional cameras suggested horizontal focal length value by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_SUGGESTED_HORIZONTAL_FOCAL_LENGTH_VALUE = 320.0;

    /** Value assigned to the additional cameras suggested vertical focal length value by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_SUGGESTED_VERTICAL_FOCAL_LENGTH_VALUE = 240.0;

    /** Value assigned to the additional cameras suggested aspect ratio value by its setter test. */
    private static final double NEW_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE = 1.1;

    /** Value assigned to the point triangulator confidence by its setter test. */
    private static final double NEW_POINT_TRIANGULATOR_CONFIDENCE = 0.8;

    /** Value assigned to the point triangulator max iterations by its setter test. */
    private static final int NEW_POINT_TRIANGULATOR_MAX_ITERATIONS = 100;

    /** Value assigned to the point triangulator threshold by its setter test. */
    private static final double NEW_POINT_TRIANGULATOR_THRESHOLD = 1e-3;

    /** Value of the fundamental matrix confidence of the serialized configuration. */
    private static final double SERIALIZED_FUNDAMENTAL_MATRIX_CONFIDENCE = 0.8;

    /** Value of the fundamental matrix max iterations of the serialized configuration. */
    private static final int SERIALIZED_FUNDAMENTAL_MATRIX_MAX_ITERATIONS = 500;

    /** Value of the fundamental matrix threshold of the serialized configuration. */
    private static final double SERIALIZED_FUNDAMENTAL_MATRIX_THRESHOLD = 0.5;

    /** Value of the initial cameras aspect ratio of the serialized configuration. */
    private static final double SERIALIZED_INITIAL_CAMERAS_ASPECT_RATIO = 0.99;

    /** Value of the principal point x of the serialized configuration. */
    private static final double SERIALIZED_PRINCIPAL_POINT_X = 1e-3;

    /** Value of the principal point y of the serialized configuration. */
    private static final double SERIALIZED_PRINCIPAL_POINT_Y = -1e-3;

    /** Value of the planar homography confidence of the serialized configuration. */
    private static final double SERIALIZED_PLANAR_HOMOGRAPHY_CONFIDENCE = 0.9;

    /** Value of the planar homography max iterations of the serialized configuration. */
    private static final int SERIALIZED_PLANAR_HOMOGRAPHY_MAX_ITERATIONS = 500;

    /** Value of the planar homography threshold of the serialized configuration. */
    private static final double SERIALIZED_PLANAR_HOMOGRAPHY_THRESHOLD = 1e-2;

    /** Value of the additional cameras skewness of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_SKEWNESS = 1e-4;

    /** Value of the additional cameras horizontal principal point of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT = 0.5;

    /** Value of the additional cameras vertical principal point of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT = -0.5;

    /** Value of the additional cameras aspect ratio of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_ASPECT_RATIO = 0.99;

    /** Value of the additional cameras planar threshold of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD = 1e9;

    /** Value of the additional cameras confidence of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_CONFIDENCE = 0.8;

    /** Value of the additional cameras max iterations of the serialized configuration. */
    private static final int SERIALIZED_ADDITIONAL_CAMERAS_MAX_ITERATIONS = 200;

    /** Value of the additional cameras threshold of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_THRESHOLD = 0.5;

    /** Value of the additional cameras suggested skewness value of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE = 1e-2;

    /** Value of the additional cameras suggested aspect ratio value of the serialized configuration. */
    private static final double SERIALIZED_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE = 0.99;

    /** Value of the point triangulator confidence of the serialized configuration. */
    private static final double SERIALIZED_POINT_TRIANGULATOR_CONFIDENCE = 0.8;

    /** Value of the point triangulator max iterations of the serialized configuration. */
    private static final int SERIALIZED_POINT_TRIANGULATOR_MAX_ITERATIONS = 100;

    /** Value of the point triangulator threshold of the serialized configuration. */
    private static final double SERIALIZED_POINT_TRIANGULATOR_THRESHOLD = 1.1;

    /** Value assigned to the number of views of a local adjustment. */
    private static final int NEW_LOCAL_ADJUSTMENT_VIEWS = 7;

    /** Number of views rejected for a local adjustment. */
    private static final int REJECTED_LOCAL_ADJUSTMENT_VIEWS = 1;

    /** Number of views of a local adjustment of the serialized configuration. */
    private static final int SERIALIZED_LOCAL_ADJUSTMENT_VIEWS = 3;

    /** Value of the baseline of the serialized configuration. */
    private static final double SERIALIZED_BASELINE = 0.5;

    /** Value of the baseline standard deviation of the serialized configuration. */
    private static final double SERIALIZED_BASELINE_STANDARD_DEVIATION = 0.01;

    /** Value assigned to the baseline standard deviation by its setter test. */
    private static final double NEW_BASELINE_STANDARD_DEVIATION = 0.02;

    /** Negative baseline standard deviation, which is rejected. */
    private static final double NEGATIVE_BASELINE_STANDARD_DEVIATION = -1.0;

    /** Verifies the values set by the constructor without arguments. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default values
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_NON_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getRobustFundamentalMatrixEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_FUNDAMENTAL_MATRIX,
                cfg.isFundamentalMatrixRefined());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_FUNDAMENTAL_MATRIX_COVARIANCE,
                cfg.isFundamentalMatrixCovarianceKept());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_CONFIDENCE,
                cfg.getFundamentalMatrixConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_MAX_ITERATIONS,
                cfg.getFundamentalMatrixMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_THRESHOLD,
                cfg.getFundamentalMatrixThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_INLIERS,
                cfg.getFundamentalMatrixComputeAndKeepInliers());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getFundamentalMatrixComputeAndKeepResiduals());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ESTIMATOR_METHOD,
                cfg.getInitialCamerasEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_DAQ_USE_HOMOGENEOUS_POINT_TRIANGULATOR,
                cfg.getDaqUseHomogeneousPointTriangulator());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ASPECT_RATIO,
                cfg.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(0.0, cfg.getPrincipalPointX(), 0.0);
        assertEquals(0.0, cfg.getPrincipalPointY(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_CORRECTOR_TYPE,
                cfg.getInitialCamerasCorrectorType());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_INITIAL_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                cfg.getInitialCamerasMarkValidTriangulatedPoints());
        assertNull(cfg.getInitialIntrinsic1());
        assertNull(cfg.getInitialIntrinsic2());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE,
                cfg.isGeneralSceneAllowed());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE,
                cfg.isPlanarSceneAllowed());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_PLANAR_HOMOGRAPHY_ESTIMATOR_METHOD,
                cfg.getRobustPlanarHomographyEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_CONFIDENCE,
                cfg.getPlanarHomographyConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_MAX_ITERATIONS,
                cfg.getPlanarHomographyMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_THRESHOLD,
                cfg.getPlanarHomographyThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getPlanarHomographyComputeAndKeepResiduals());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDAQForAdditionalCamerasIntrinsics());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDIACForAdditionalCamerasIntrinsics());
        assertNull(cfg.getAdditionalCamerasIntrinsics());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SKEWNESS,
                cfg.getAdditionalCamerasSkewness(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT,
                cfg.getAdditionalCamerasHorizontalPrincipalPoint(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT,
                cfg.getAdditionalCamerasVerticalPrincipalPoint(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ASPECT_RATIO,
                cfg.getAdditionalCamerasAspectRatio(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseEPnPForAdditionalCamerasEstimation());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseUPnPForAdditionalCamerasEstimation());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ROBUST_ESTIMATION_METHOD,
                cfg.getAdditionalCamerasRobustEstimationMethod());
        assertTrue(cfg.getAdditionalCamerasAllowPlanarConfiguration());
        assertTrue(cfg.getAdditionalCamerasAllowNullspaceDimension2());
        assertTrue(cfg.getAdditionalCamerasAllowNullspaceDimension3());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD,
                cfg.getAdditionalCamerasPlanarThreshold(), 0.0);
        assertTrue(cfg.areAdditionalCamerasRefined());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS,
                cfg.isAdditionalCamerasCovarianceKept());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT,
                cfg.getAdditionalCamerasUseFastRefinement());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_CONFIDENCE,
                cfg.getAdditionalCamerasConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_MAX_ITERATIONS,
                cfg.getAdditionalCamerasMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_THRESHOLD,
                cfg.getAdditionalCamerasThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS,
                cfg.getAdditionalCamerasComputeAndKeepInliers());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getAdditionalCamerasComputeAndKeepResiduals());
        assertFalse(cfg.isAdditionalCamerasSuggestSkewnessValueEnabled());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE,
                cfg.getAdditionalCamerasSuggestedSkewnessValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, cfg.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, cfg.getAdditionalCamerasSuggestedVerticalFocalLengthValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestAspectRatioEnabled());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE,
                cfg.getAdditionalCamerasSuggestedAspectRatioValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestPrincipalPointEnabled());
        assertNull(cfg.getAdditionalCamerasSuggestedPrincipalPointValue());
        assertTrue(cfg.isHomogeneousPointTriangulatorUsed());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_POINT_TRIANGULATOR_METHOD,
                cfg.getRobustPointTriangulatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_CONFIDENCE,
                cfg.getPointTriangulatorConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_MAX_ITERATIONS,
                cfg.getPointTriangulatorMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_THRESHOLD,
                cfg.getPointTriangulatorThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE, cfg.getBaseline(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_LOCAL_ADJUSTMENT_ENABLED,
                cfg.isLocalAdjustmentEnabled());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_LOCAL_ADJUSTMENT_VIEWS,
                cfg.getLocalAdjustmentViews());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FINAL_ADJUSTMENT_ENABLED,
                cfg.isFinalAdjustmentEnabled());
    }

    /** Verifies the values of the instance created by the factory method. */
    @Test
    void make_whenCalled_returnsInstanceWithDefaultValues() {
        final var cfg = KnownBaselineSparseReconstructorConfiguration.make();

        // check default values
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_NON_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getRobustFundamentalMatrixEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_FUNDAMENTAL_MATRIX,
                cfg.isFundamentalMatrixRefined());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_FUNDAMENTAL_MATRIX_COVARIANCE,
                cfg.isFundamentalMatrixCovarianceKept());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_CONFIDENCE,
                cfg.getFundamentalMatrixConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_MAX_ITERATIONS,
                cfg.getFundamentalMatrixMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_THRESHOLD,
                cfg.getFundamentalMatrixThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_INLIERS,
                cfg.getFundamentalMatrixComputeAndKeepInliers());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getFundamentalMatrixComputeAndKeepResiduals());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ESTIMATOR_METHOD,
                cfg.getInitialCamerasEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_DAQ_USE_HOMOGENEOUS_POINT_TRIANGULATOR,
                cfg.getDaqUseHomogeneousPointTriangulator());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ASPECT_RATIO,
                cfg.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_X,
                cfg.getPrincipalPointX(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_Y,
                cfg.getPrincipalPointY(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_CORRECTOR_TYPE,
                cfg.getInitialCamerasCorrectorType());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_INITIAL_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                cfg.getInitialCamerasMarkValidTriangulatedPoints());
        assertNull(cfg.getInitialIntrinsic1());
        assertNull(cfg.getInitialIntrinsic2());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE,
                cfg.isGeneralSceneAllowed());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE,
                cfg.isPlanarSceneAllowed());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_PLANAR_HOMOGRAPHY_ESTIMATOR_METHOD,
                cfg.getRobustPlanarHomographyEstimatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_CONFIDENCE,
                cfg.getPlanarHomographyConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_MAX_ITERATIONS,
                cfg.getPlanarHomographyMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_THRESHOLD,
                cfg.getPlanarHomographyThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getPlanarHomographyComputeAndKeepResiduals());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDAQForAdditionalCamerasIntrinsics());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDIACForAdditionalCamerasIntrinsics());
        assertNull(cfg.getAdditionalCamerasIntrinsics());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SKEWNESS,
                cfg.getAdditionalCamerasSkewness(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT,
                cfg.getAdditionalCamerasHorizontalPrincipalPoint(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT,
                cfg.getAdditionalCamerasVerticalPrincipalPoint(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ASPECT_RATIO,
                cfg.getAdditionalCamerasAspectRatio(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseEPnPForAdditionalCamerasEstimation());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseUPnPForAdditionalCamerasEstimation());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ROBUST_ESTIMATION_METHOD,
                cfg.getAdditionalCamerasRobustEstimationMethod());
        assertTrue(cfg.getAdditionalCamerasAllowPlanarConfiguration());
        assertTrue(cfg.getAdditionalCamerasAllowNullspaceDimension2());
        assertTrue(cfg.getAdditionalCamerasAllowNullspaceDimension3());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD,
                cfg.getAdditionalCamerasPlanarThreshold(), 0.0);
        assertTrue(cfg.areAdditionalCamerasRefined());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS,
                cfg.isAdditionalCamerasCovarianceKept());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT,
                cfg.getAdditionalCamerasUseFastRefinement());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_CONFIDENCE,
                cfg.getAdditionalCamerasConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_MAX_ITERATIONS,
                cfg.getAdditionalCamerasMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_THRESHOLD,
                cfg.getAdditionalCamerasThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS,
                cfg.getAdditionalCamerasComputeAndKeepInliers());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getAdditionalCamerasComputeAndKeepResiduals());
        assertFalse(cfg.isAdditionalCamerasSuggestSkewnessValueEnabled());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE,
                cfg.getAdditionalCamerasSuggestedSkewnessValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
        assertEquals(0.0, cfg.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
        assertEquals(0.0, cfg.getAdditionalCamerasSuggestedVerticalFocalLengthValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestAspectRatioEnabled());
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE,
                cfg.getAdditionalCamerasSuggestedAspectRatioValue(), 0.0);
        assertFalse(cfg.isAdditionalCamerasSuggestPrincipalPointEnabled());
        assertNull(cfg.getAdditionalCamerasSuggestedPrincipalPointValue());
        assertTrue(cfg.isHomogeneousPointTriangulatorUsed());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_POINT_TRIANGULATOR_METHOD,
                cfg.getRobustPointTriangulatorMethod());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_CONFIDENCE,
                cfg.getPointTriangulatorConfidence(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_MAX_ITERATIONS,
                cfg.getPointTriangulatorMaxIterations());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_THRESHOLD,
                cfg.getPointTriangulatorThreshold(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE,
                cfg.getBaseline(), 0.0);
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_LOCAL_ADJUSTMENT_ENABLED,
                cfg.isLocalAdjustmentEnabled());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_LOCAL_ADJUSTMENT_VIEWS,
                cfg.getLocalAdjustmentViews());
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FINAL_ADJUSTMENT_ENABLED,
                cfg.isFinalAdjustmentEnabled());
    }

    /** Verifies the default value returned by {@code getNonRobustFundamentalMatrixEstimatorMethod}. */
    @Test
    void getNonRobustFundamentalMatrixEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_NON_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getNonRobustFundamentalMatrixEstimatorMethod());
    }

    /**
     * Verifies that {@code setNonRobustFundamentalMatrixEstimatorMethod} returns the same instance and updates the
     * value.
     */
    @Test
    void setNonRobustFundamentalMatrixEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM));

        // check correctness
        assertEquals(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM,
                cfg.getNonRobustFundamentalMatrixEstimatorMethod());
    }

    /** Verifies the default value returned by {@code getRobustFundamentalMatrixEstimatorMethod}. */
    @Test
    void getRobustFundamentalMatrixEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getRobustFundamentalMatrixEstimatorMethod());
    }

    /**
     * Verifies that {@code setRobustFundamentalMatrixEstimatorMethod} returns the same instance and updates the
     * value.
     */
    @Test
    void setRobustFundamentalMatrixEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setRobustFundamentalMatrixEstimatorMethod(RobustEstimatorMethod.LMEDS));

        // check correctness
        assertEquals(RobustEstimatorMethod.LMEDS, cfg.getRobustFundamentalMatrixEstimatorMethod());
    }

    /** Verifies the default value returned by {@code isFundamentalMatrixRefined}. */
    @Test
    void isFundamentalMatrixRefined_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_FUNDAMENTAL_MATRIX,
                cfg.isFundamentalMatrixRefined());
    }

    /** Verifies that {@code setFundamentalMatrixRefined} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixRefined_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixRefined(false));

        // check correctness
        assertFalse(cfg.isFundamentalMatrixRefined());
    }

    /** Verifies the default value returned by {@code isFundamentalMatrixCovarianceKept}. */
    @Test
    void isFundamentalMatrixCovarianceKept_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_FUNDAMENTAL_MATRIX_COVARIANCE,
                cfg.isFundamentalMatrixCovarianceKept());
    }

    /** Verifies that {@code setFundamentalMatrixCovarianceKept} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixCovarianceKept_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixCovarianceKept(true));

        // check correctness
        assertTrue(cfg.isFundamentalMatrixCovarianceKept());
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixConfidence}. */
    @Test
    void getFundamentalMatrixConfidence_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_CONFIDENCE,
                cfg.getFundamentalMatrixConfidence(), 0.0);
    }

    /** Verifies that {@code setFundamentalMatrixConfidence} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixConfidence_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixConfidence(NEW_FUNDAMENTAL_MATRIX_CONFIDENCE));

        // check correctness
        assertEquals(NEW_FUNDAMENTAL_MATRIX_CONFIDENCE, cfg.getFundamentalMatrixConfidence(), 0.0);
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixMaxIterations}. */
    @Test
    void getFundamentalMatrixMaxIterations_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_MAX_ITERATIONS,
                cfg.getFundamentalMatrixMaxIterations());
    }

    /** Verifies that {@code setFundamentalMatrixMaxIterations} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixMaxIterations_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixMaxIterations(NEW_FUNDAMENTAL_MATRIX_MAX_ITERATIONS));

        // check correctness
        assertEquals(NEW_FUNDAMENTAL_MATRIX_MAX_ITERATIONS, cfg.getFundamentalMatrixMaxIterations());
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixThreshold}. */
    @Test
    void getFundamentalMatrixThreshold_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_THRESHOLD,
                cfg.getFundamentalMatrixThreshold(), 0.0);
    }

    /** Verifies that {@code setFundamentalMatrixThreshold} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixThreshold_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixThreshold(2.0));

        // check correctness
        assertEquals(2.0, cfg.getFundamentalMatrixThreshold(), 0.0);
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixComputeAndKeepInliers}. */
    @Test
    void getFundamentalMatrixComputeAndKeepInliers_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_INLIERS,
                cfg.getFundamentalMatrixComputeAndKeepInliers());
    }

    /**
     * Verifies that {@code setFundamentalMatrixComputeAndKeepInliers} returns the same instance and updates the
     * value.
     */
    @Test
    void setFundamentalMatrixComputeAndKeepInliers_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixComputeAndKeepInliers(false));

        // check correctness
        assertFalse(cfg.getFundamentalMatrixComputeAndKeepInliers());
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixComputeAndKeepResiduals}. */
    @Test
    void getFundamentalMatrixComputeAndKeepResiduals_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getFundamentalMatrixComputeAndKeepResiduals());
    }

    /**
     * Verifies that {@code setFundamentalMatrixComputeAndKeepResiduals} returns the same instance and updates the
     * value.
     */
    @Test
    void setFundamentalMatrixComputeAndKeepResiduals_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixComputeAndKeepResiduals(false));

        // check correctness
        assertFalse(cfg.getFundamentalMatrixComputeAndKeepResiduals());
    }

    /** Verifies the default value returned by {@code getInitialCamerasEstimatorMethod}. */
    @Test
    void getInitialCamerasEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ESTIMATOR_METHOD,
                cfg.getInitialCamerasEstimatorMethod());
    }

    /** Verifies that {@code setInitialCamerasEstimatorMethod} returns the same instance and updates the value. */
    @Test
    void setInitialCamerasEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setInitialCamerasEstimatorMethod(
                InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC));

        // check correctness
        assertEquals(InitialCamerasEstimatorMethod.DUAL_IMAGE_OF_ABSOLUTE_CONIC,
                cfg.getInitialCamerasEstimatorMethod());
    }

    /** Verifies the default value returned by {@code getDaqUseHomogeneousPointTriangulator}. */
    @Test
    void getDaqUseHomogeneousPointTriangulator_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_DAQ_USE_HOMOGENEOUS_POINT_TRIANGULATOR,
                cfg.getDaqUseHomogeneousPointTriangulator());
    }

    /** Verifies that {@code setDaqUseHomogeneousPointTriangulator} returns the same instance and updates the value. */
    @Test
    void setDaqUseHomogeneousPointTriangulator_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setDaqUseHomogeneousPointTriangulator(false));

        // check correctness
        assertFalse(cfg.getDaqUseHomogeneousPointTriangulator());
    }

    /** Verifies the default value returned by {@code getInitialCamerasAspectRatio}. */
    @Test
    void getInitialCamerasAspectRatio_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ASPECT_RATIO,
                cfg.getInitialCamerasAspectRatio(), 0.0);
    }

    /** Verifies that {@code setInitialCamerasAspectRatio} returns the same instance and updates the value. */
    @Test
    void setInitialCamerasAspectRatio_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setInitialCamerasAspectRatio(NEW_INITIAL_CAMERAS_ASPECT_RATIO));

        // check correctness
        assertEquals(NEW_INITIAL_CAMERAS_ASPECT_RATIO, cfg.getInitialCamerasAspectRatio(), 0.0);
    }

    /** Verifies the default value returned by {@code getPrincipalPointX}. */
    @Test
    void getPrincipalPointX_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_X,
                cfg.getPrincipalPointX(), 0.0);
    }

    /** Verifies that {@code setPrincipalPointX} returns the same instance and updates the value. */
    @Test
    void setPrincipalPointX_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPrincipalPointX(NEW_PRINCIPAL_POINT_X));

        // check correctness
        assertEquals(NEW_PRINCIPAL_POINT_X, cfg.getPrincipalPointX(), 0.0);
    }

    /** Verifies the default value returned by {@code getPrincipalPointY}. */
    @Test
    void getPrincipalPointY_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_Y,
                cfg.getPrincipalPointY(), 0.0);
    }

    /** Verifies that {@code setPrincipalPointY} returns the same instance and updates the value. */
    @Test
    void setPrincipalPointY_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPrincipalPointY(NEW_PRINCIPAL_POINT_Y));

        // check correctness
        assertEquals(NEW_PRINCIPAL_POINT_Y, cfg.getPrincipalPointY(), 0.0);
    }

    /** Verifies the default value returned by {@code getInitialCamerasCorrectorType}. */
    @Test
    void getInitialCamerasCorrectorType_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_CORRECTOR_TYPE,
                cfg.getInitialCamerasCorrectorType());
    }

    /** Verifies that {@code setInitialCamerasCorrectorType} returns the same instance and updates the value. */
    @Test
    void setInitialCamerasCorrectorType_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setInitialCamerasCorrectorType(CorrectorType.GOLD_STANDARD));

        // check correctness
        assertEquals(CorrectorType.GOLD_STANDARD, cfg.getInitialCamerasCorrectorType());
    }

    /** Verifies the default value returned by {@code getInitialCamerasMarkValidTriangulatedPoints}. */
    @Test
    void getInitialCamerasMarkValidTriangulatedPoints_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_INITIAL_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                cfg.getInitialCamerasMarkValidTriangulatedPoints());
    }

    /**
     * Verifies that {@code setInitialCamerasMarkValidTriangulatedPoints} returns the same instance and updates the
     * value.
     */
    @Test
    void setInitialCamerasMarkValidTriangulatedPoints_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setInitialCamerasMarkValidTriangulatedPoints(false));

        // check correctness
        assertFalse(cfg.getInitialCamerasMarkValidTriangulatedPoints());
    }

    /** Verifies the default value returned by {@code getInitialIntrinsic1}. */
    @Test
    void getInitialIntrinsic1_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertNull(cfg.getInitialIntrinsic1());
    }

    /** Verifies that {@code setInitialIntrinsic1} returns the same instance and updates the value. */
    @Test
    void setInitialIntrinsic1_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        final var intrinsic = new PinholeCameraIntrinsicParameters();
        assertSame(cfg, cfg.setInitialIntrinsic1(intrinsic));

        // check correctness
        assertSame(intrinsic, cfg.getInitialIntrinsic1());
    }

    /** Verifies the default value returned by {@code getInitialIntrinsic2}. */
    @Test
    void getInitialIntrinsic2_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertNull(cfg.getInitialIntrinsic2());
    }

    /** Verifies that {@code setInitialIntrinsic2} returns the same instance and updates the value. */
    @Test
    void setInitialIntrinsic2_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        final var intrinsic = new PinholeCameraIntrinsicParameters();
        assertSame(cfg, cfg.setInitialIntrinsic2(intrinsic));

        // check correctness
        assertSame(intrinsic, cfg.getInitialIntrinsic2());
    }

    /** Verifies the default value returned by {@code isGeneralSceneAllowed}. */
    @Test
    void isGeneralSceneAllowed_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE,
                cfg.isGeneralSceneAllowed());
    }

    /** Verifies that {@code setGeneralSceneAllowed} returns the same instance and updates the value. */
    @Test
    void setGeneralSceneAllowed_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setGeneralSceneAllowed(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE,
                cfg.isGeneralSceneAllowed());
    }

    /** Verifies the default value returned by {@code isPlanarSceneAllowed}. */
    @Test
    void isPlanarSceneAllowed_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE,
                cfg.isPlanarSceneAllowed());
    }

    /** Verifies that {@code setPlanarSceneAllowed} returns the same instance and updates the value. */
    @Test
    void setPlanarSceneAllowed_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarSceneAllowed(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE,
                cfg.isPlanarSceneAllowed());
    }

    /** Verifies the default value returned by {@code getRobustPlanarHomographyEstimatorMethod}. */
    @Test
    void getRobustPlanarHomographyEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_PLANAR_HOMOGRAPHY_ESTIMATOR_METHOD,
                cfg.getRobustPlanarHomographyEstimatorMethod());
    }

    /**
     * Verifies that {@code setRobustPlanarHomographyEstimatorMethod} returns the same instance and updates the value.
     */
    @Test
    void setRobustPlanarHomographyEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setRobustPlanarHomographyEstimatorMethod(RobustEstimatorMethod.RANSAC));

        // check correctness
        assertEquals(RobustEstimatorMethod.RANSAC, cfg.getRobustPlanarHomographyEstimatorMethod());
    }

    /** Verifies the default value returned by {@code isPlanarHomographyRefined}. */
    @Test
    void isPlanarHomographyRefined_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
    }

    /** Verifies that {@code setPlanarHomographyRefined} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyRefined_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyRefined(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
    }

    /** Verifies the default value returned by {@code isPlanarHomographyCovarianceKept}. */
    @Test
    void isPlanarHomographyCovarianceKept_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
    }

    /** Verifies that {@code setPlanarHomographyCovarianceKept} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyCovarianceKept_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyCovarianceKept(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
    }

    /** Verifies the default value returned by {@code getPlanarHomographyConfidence}. */
    @Test
    void getPlanarHomographyConfidence_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_CONFIDENCE,
                cfg.getPlanarHomographyConfidence(), 0.0);
    }

    /** Verifies that {@code setPlanarHomographyConfidence} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyConfidence_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyConfidence(NEW_PLANAR_HOMOGRAPHY_CONFIDENCE));

        // check correctness
        assertEquals(NEW_PLANAR_HOMOGRAPHY_CONFIDENCE, cfg.getPlanarHomographyConfidence(), 0.0);
    }

    /** Verifies the default value returned by {@code getPlanarHomographyMaxIterations}. */
    @Test
    void getPlanarHomographyMaxIterations_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_MAX_ITERATIONS,
                cfg.getPlanarHomographyMaxIterations());
    }

    /** Verifies that {@code setPlanarHomographyMaxIterations} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyMaxIterations_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyMaxIterations(NEW_PLANAR_HOMOGRAPHY_MAX_ITERATIONS));

        // check correctness
        assertEquals(NEW_PLANAR_HOMOGRAPHY_MAX_ITERATIONS, cfg.getPlanarHomographyMaxIterations());
    }

    /** Verifies the default value returned by {@code getPlanarHomographyThreshold}. */
    @Test
    void getPlanarHomographyThreshold_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_THRESHOLD,
                cfg.getPlanarHomographyThreshold(), 0.0);
    }

    /** Verifies that {@code setPlanarHomographyThreshold} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyThreshold_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyThreshold(NEW_PLANAR_HOMOGRAPHY_THRESHOLD));

        // check correctness
        assertEquals(NEW_PLANAR_HOMOGRAPHY_THRESHOLD, cfg.getPlanarHomographyThreshold(), 0.0);
    }

    /** Verifies the default value returned by {@code getPlanarHomographyComputeAndKeepInliers}. */
    @Test
    void getPlanarHomographyComputeAndKeepInliers_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
    }

    /**
     * Verifies that {@code setPlanarHomographyComputeAndKeepInliers} returns the same instance and updates the value.
     */
    @Test
    void setPlanarHomographyComputeAndKeepInliers_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyComputeAndKeepInliers(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
    }

    /** Verifies the default value returned by {@code getPlanarHomographyComputeAndKeepResiduals}. */
    @Test
    void getPlanarHomographyComputeAndKeepResiduals_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getPlanarHomographyComputeAndKeepResiduals());
    }

    /**
     * Verifies that {@code setPlanarHomographyComputeAndKeepResiduals} returns the same instance and updates the
     * value.
     */
    @Test
    void setPlanarHomographyComputeAndKeepResiduals_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyComputeAndKeepResiduals(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getPlanarHomographyComputeAndKeepResiduals());
    }

    /** Verifies the default value returned by {@code getUseDAQForAdditionalCamerasIntrinsics}. */
    @Test
    void getUseDAQForAdditionalCamerasIntrinsics_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDAQForAdditionalCamerasIntrinsics());
    }

    /** Verifies that {@code setUseDAQForAdditionalCamerasIntrinics} returns the same instance and updates the value. */
    @Test
    void setUseDAQForAdditionalCamerasIntrinics_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setUseDAQForAdditionalCamerasIntrinics(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDAQForAdditionalCamerasIntrinsics());
    }

    /** Verifies the default value returned by {@code getUseDIACForAdditionalCamerasIntrinsics}. */
    @Test
    void getUseDIACForAdditionalCamerasIntrinsics_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDIACForAdditionalCamerasIntrinsics());
    }

    /**
     * Verifies that {@code setUseDIACForAdditionalCamerasIntrinsics} returns the same instance and updates the value.
     */
    @Test
    void setUseDIACForAdditionalCamerasIntrinsics_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setUseDIACForAdditionalCamerasIntrinsics(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS,
                cfg.getUseDIACForAdditionalCamerasIntrinsics());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasIntrinsics}. */
    @Test
    void getAdditionalCamerasIntrinsics_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertNull(cfg.getAdditionalCamerasIntrinsics());
    }

    /** Verifies that {@code setAdditionalCamerasIntrinsics} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasIntrinsics_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        final var intrinsics = new PinholeCameraIntrinsicParameters();
        assertSame(cfg, cfg.setAdditionalCamerasIntrinsics(intrinsics));

        // check correctness
        assertSame(intrinsics, cfg.getAdditionalCamerasIntrinsics());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasSkewness}. */
    @Test
    void getAdditionalCamerasSkewness_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SKEWNESS,
                cfg.getAdditionalCamerasSkewness(), 0.0);
    }

    /** Verifies that {@code setAdditionalCamerasSkewness} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasSkewness_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasSkewness(NEW_ADDITIONAL_CAMERAS_SKEWNESS));

        // check correctness
        assertEquals(NEW_ADDITIONAL_CAMERAS_SKEWNESS, cfg.getAdditionalCamerasSkewness(), 0.0);
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasHorizontalPrincipalPoint}. */
    @Test
    void getAdditionalCamerasHorizontalPrincipalPoint_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT,
                cfg.getAdditionalCamerasHorizontalPrincipalPoint(), 0.0);
    }

    /**
     * Verifies that {@code setAdditionalCamerasHorizontalPrincipalPoint} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasHorizontalPrincipalPoint_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg,
                cfg.setAdditionalCamerasHorizontalPrincipalPoint(NEW_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT));

        // check correctness
        assertEquals(
                NEW_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT, cfg.getAdditionalCamerasHorizontalPrincipalPoint(),
                0.0);
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasVerticalPrincipalPoint}. */
    @Test
    void getAdditionalCamerasVerticalPrincipalPoint_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT,
                cfg.getAdditionalCamerasVerticalPrincipalPoint(), 0.0);
    }

    /**
     * Verifies that {@code setAdditionalCamerasVerticalPrincipalPoint} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasVerticalPrincipalPoint_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(
                cfg, cfg.setAdditionalCamerasVerticalPrincipalPoint(NEW_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT));

        // check correctness
        assertEquals(
                NEW_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT, cfg.getAdditionalCamerasVerticalPrincipalPoint(), 0.0);
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasAspectRatio}. */
    @Test
    void getAdditionalCamerasAspectRatio_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ASPECT_RATIO,
                cfg.getAdditionalCamerasAspectRatio(), 0.0);
    }

    /** Verifies that {@code setAdditionalCamerasAspectRatio} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasAspectRatio_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasAspectRatio(-1.0));

        // check correctness
        assertEquals(-1.0, cfg.getAdditionalCamerasAspectRatio(), 0.0);
    }

    /** Verifies the default value returned by {@code getUseEPnPForAdditionalCamerasEstimation}. */
    @Test
    void getUseEPnPForAdditionalCamerasEstimation_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseEPnPForAdditionalCamerasEstimation());
    }

    /**
     * Verifies that {@code setUseEPnPForAdditionalCamerasEstimation} returns the same instance and updates the value.
     */
    @Test
    void setUseEPnPForAdditionalCamerasEstimation_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setUseEPnPForAdditionalCamerasEstimation(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseEPnPForAdditionalCamerasEstimation());
    }

    /** Verifies the default value returned by {@code getUseUPnPForAdditionalCamerasEstimation}. */
    @Test
    void getUseUPnPForAdditionalCamerasEstimation_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseUPnPForAdditionalCamerasEstimation());
    }

    /**
     * Verifies that {@code setUseUPnPForAdditionalCamerasEstimation} returns the same instance and updates the value.
     */
    @Test
    void setUseUPnPForAdditionalCamerasEstimation_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setUseUPnPForAdditionalCamerasEstimation(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION,
                cfg.getUseUPnPForAdditionalCamerasEstimation());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasRobustEstimationMethod}. */
    @Test
    void getAdditionalCamerasRobustEstimationMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_ROBUST_ESTIMATION_METHOD,
                cfg.getAdditionalCamerasRobustEstimationMethod());
    }

    /**
     * Verifies that {@code setAdditionalCamerasRobustEstimationMethod} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasRobustEstimationMethod_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasRobustEstimationMethod(RobustEstimatorMethod.LMEDS));

        // check correctness
        assertEquals(RobustEstimatorMethod.LMEDS, cfg.getAdditionalCamerasRobustEstimationMethod());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasAllowPlanarConfiguration}. */
    @Test
    void getAdditionalCamerasAllowPlanarConfiguration_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertTrue(cfg.getAdditionalCamerasAllowPlanarConfiguration());
    }

    /**
     * Verifies that {@code setAdditionalCamerasAllowPlanarConfiguration} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasAllowPlanarConfiguration_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasAllowPlanarConfiguration(false));

        // check correctness
        assertFalse(cfg.getAdditionalCamerasAllowPlanarConfiguration());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasAllowNullspaceDimension2}. */
    @Test
    void getAdditionalCamerasAllowNullspaceDimension2_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertTrue(cfg.getAdditionalCamerasAllowNullspaceDimension2());
    }

    /**
     * Verifies that {@code setAdditionalCamerasAllowNullspaceDimension2} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasAllowNullspaceDimension2_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasAllowNullspaceDimension2(false));

        // check correctness
        assertFalse(cfg.getAdditionalCamerasAllowNullspaceDimension2());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasAllowNullspaceDimension3}. */
    @Test
    void getAdditionalCamerasAllowNullspaceDimension3_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertTrue(cfg.getAdditionalCamerasAllowNullspaceDimension3());
    }

    /**
     * Verifies that {@code setAdditionalCamerasAllowNullspaceDimension3} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasAllowNullspaceDimension3_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasAllowNullspaceDimension3(false));

        // check correctness
        assertFalse(cfg.getAdditionalCamerasAllowNullspaceDimension3());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasPlanarThreshold}. */
    @Test
    void getAdditionalCamerasPlanarThreshold_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD,
                cfg.getAdditionalCamerasPlanarThreshold(), 0.0);
    }

    /** Verifies that {@code setAdditionalCamerasPlanarThreshold} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasPlanarThreshold_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasPlanarThreshold(NEW_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD));

        // check correctness
        assertEquals(NEW_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD, cfg.getAdditionalCamerasPlanarThreshold(), 0.0);
    }

    /** Verifies the default value returned by {@code areAdditionalCamerasRefined}. */
    @Test
    void areAdditionalCamerasRefined_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertTrue(cfg.areAdditionalCamerasRefined());
    }

    /** Verifies that {@code setAdditionalCamerasRefined} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasRefined_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasRefined(false));

        // check correctness
        assertFalse(cfg.areAdditionalCamerasRefined());
    }

    /** Verifies the default value returned by {@code isPointsCovarianceKept}. */
    @Test
    void isPointsCovarianceKept_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_POINTS,
                cfg.isPointsCovarianceKept());
    }

    /** Verifies that {@code setPointsCovarianceKept} returns the same instance and updates the value. */
    @Test
    void setPointsCovarianceKept_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertSame(cfg, cfg.setPointsCovarianceKept(false));

        assertFalse(cfg.isPointsCovarianceKept());
    }

    /** Verifies the default value returned by {@code isInitialCamerasCovarianceKept}. */
    @Test
    void isInitialCamerasCovarianceKept_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_INITIAL_CAMERAS,
                cfg.isInitialCamerasCovarianceKept());
    }

    /** Verifies that {@code setInitialCamerasCovarianceKept} returns the same instance and updates the value. */
    @Test
    void setInitialCamerasCovarianceKept_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertSame(cfg, cfg.setInitialCamerasCovarianceKept(false));

        assertFalse(cfg.isInitialCamerasCovarianceKept());
    }

    /** Verifies the default value returned by {@code isAdditionalCamerasCovarianceKept}. */
    @Test
    void isAdditionalCamerasCovarianceKept_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS,
                cfg.isAdditionalCamerasCovarianceKept());
    }

    /** Verifies that {@code setAdditionalCamerasCovarianceKept} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasCovarianceKept_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasCovarianceKept(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS,
                cfg.isAdditionalCamerasCovarianceKept());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasUseFastRefinement}. */
    @Test
    void getAdditionalCamerasUseFastRefinement_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT,
                cfg.getAdditionalCamerasUseFastRefinement());
    }

    /** Verifies that {@code setAdditionalCamerasUseFastRefinement} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasUseFastRefinement_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasUseFastRefinement(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT,
                cfg.getAdditionalCamerasUseFastRefinement());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasConfidence}. */
    @Test
    void getAdditionalCamerasConfidence_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_CONFIDENCE,
                cfg.getAdditionalCamerasConfidence(), 0.0);
    }

    /** Verifies that {@code setAdditionalCamerasConfidence} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasConfidence_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasConfidence(NEW_ADDITIONAL_CAMERAS_CONFIDENCE));

        // check correctness
        assertEquals(NEW_ADDITIONAL_CAMERAS_CONFIDENCE, cfg.getAdditionalCamerasConfidence(), 0.0);
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasMaxIterations}. */
    @Test
    void getAdditionalCamerasMaxIterations_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_MAX_ITERATIONS,
                cfg.getAdditionalCamerasMaxIterations());
    }

    /** Verifies that {@code setAdditionalCamerasMaxIterations} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasMaxIterations_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasMaxIterations(NEW_ADDITIONAL_CAMERAS_MAX_ITERATIONS));

        // check correctness
        assertEquals(NEW_ADDITIONAL_CAMERAS_MAX_ITERATIONS, cfg.getAdditionalCamerasMaxIterations());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasThreshold}. */
    @Test
    void getAdditionalCamerasThreshold_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_THRESHOLD,
                cfg.getAdditionalCamerasThreshold(), 0.0);
    }

    /** Verifies that {@code setAdditionalCamerasThreshold} returns the same instance and updates the value. */
    @Test
    void setAdditionalCamerasThreshold_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasThreshold(2.0));

        // check correctness
        assertEquals(2.0, cfg.getAdditionalCamerasThreshold(), 0.0);
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasComputeAndKeepInliers}. */
    @Test
    void getAdditionalCamerasComputeAndKeepInliers_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS,
                cfg.getAdditionalCamerasComputeAndKeepInliers());
    }

    /**
     * Verifies that {@code setAdditionalCamerasComputeAndKeepInliers} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasComputeAndKeepInliers_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasComputeAndKeepInliers(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS,
                cfg.getAdditionalCamerasComputeAndKeepInliers());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasComputeAndKeepResiduals}. */
    @Test
    void getAdditionalCamerasComputeAndKeepResiduals_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getAdditionalCamerasComputeAndKeepResiduals());
    }

    /**
     * Verifies that {@code setAdditionalCamerasComputeAndKeepResiduals} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasComputeAndKeepResiduals_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasComputeAndKeepResiduals(
                !KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS));

        // check correctness
        assertEquals(!KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getAdditionalCamerasComputeAndKeepResiduals());
    }

    /** Verifies the default value returned by {@code isAdditionalCamerasSuggestSkewnessValueEnabled}. */
    @Test
    void isAdditionalCamerasSuggestSkewnessValueEnabled_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertFalse(cfg.isAdditionalCamerasSuggestSkewnessValueEnabled());
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestSkewnessValueEnabled} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasSuggestSkewnessValueEnabled_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasSuggestSkewnessValueEnabled(true));

        // check correctness
        assertTrue(cfg.isAdditionalCamerasSuggestSkewnessValueEnabled());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasSuggestedSkewnessValue}. */
    @Test
    void getAdditionalCamerasSuggestedSkewnessValue_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE,
                cfg.getAdditionalCamerasSuggestedSkewnessValue(), 0.0);
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestedSkewnessValue} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasSuggestedSkewnessValue_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(
                cfg, cfg.setAdditionalCamerasSuggestedSkewnessValue(NEW_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE));

        // check correctness
        assertEquals(
                NEW_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE, cfg.getAdditionalCamerasSuggestedSkewnessValue(), 0.0);
    }

    /** Verifies the default value returned by {@code isAdditionalCamerasSuggestHorizontalFocalLengthEnabled}. */
    @Test
    void isAdditionalCamerasSuggestHorizontalFocalLengthEnabled_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertFalse(cfg.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestHorizontalFocalLengthEnabled} returns the same instance and
     * updates the value.
     */
    @Test
    void setAdditionalCamerasSuggestHorizontalFocalLengthEnabled_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(true));

        // check correctness
        assertTrue(cfg.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasSuggestedHorizontalFocalLengthValue}. */
    @Test
    void getAdditionalCamerasSuggestedHorizontalFocalLengthValue_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(0.0, cfg.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(), 0.0);
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestedHorizontalFocalLengthValue} returns the same instance and
     * updates the value.
     */
    @Test
    void setAdditionalCamerasSuggestedHorizontalFocalLengthValue_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg,
                cfg.setAdditionalCamerasSuggestedHorizontalFocalLengthValue(
                        NEW_ADDITIONAL_CAMERAS_SUGGESTED_HORIZONTAL_FOCAL_LENGTH_VALUE));

        // check correctness
        assertEquals(NEW_ADDITIONAL_CAMERAS_SUGGESTED_HORIZONTAL_FOCAL_LENGTH_VALUE,
                cfg.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(), 0.0);
    }

    /** Verifies the default value returned by {@code isAdditionalCamerasSuggestVerticalFocalLengthEnabled}. */
    @Test
    void isAdditionalCamerasSuggestVerticalFocalLengthEnabled_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertFalse(cfg.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestVerticalFocalLengthEnabled} returns the same instance and
     * updates the value.
     */
    @Test
    void setAdditionalCamerasSuggestVerticalFocalLengthEnabled_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasSuggestVerticalFocalLengthEnabled(true));

        // check correctness
        assertTrue(cfg.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasSuggestedVerticalFocalLengthValue}. */
    @Test
    void getAdditionalCamerasSuggestedVerticalFocalLengthValue_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(0.0, cfg.getAdditionalCamerasSuggestedVerticalFocalLengthValue(), 0.0);
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestedVerticalFocalLengthValue} returns the same instance and
     * updates the value.
     */
    @Test
    void setAdditionalCamerasSuggestedVerticalFocalLengthValue_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg,
                cfg.setAdditionalCamerasSuggestedVerticalFocalLengthValue(
                        NEW_ADDITIONAL_CAMERAS_SUGGESTED_VERTICAL_FOCAL_LENGTH_VALUE));

        // check correctness
        assertEquals(NEW_ADDITIONAL_CAMERAS_SUGGESTED_VERTICAL_FOCAL_LENGTH_VALUE,
                cfg.getAdditionalCamerasSuggestedVerticalFocalLengthValue(), 0.0);
    }

    /** Verifies the default value returned by {@code isAdditionalCamerasSuggestAspectRatioEnabled}. */
    @Test
    void isAdditionalCamerasSuggestAspectRatioEnabled_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertFalse(cfg.isAdditionalCamerasSuggestAspectRatioEnabled());
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestAspectRatioEnabled} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasSuggestAspectRatioEnabled_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasSuggestAspectRatioEnabled(true));

        // check correctness
        assertTrue(cfg.isAdditionalCamerasSuggestAspectRatioEnabled());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasSuggestedAspectRatioValue}. */
    @Test
    void getAdditionalCamerasSuggestedAspectRatioValue_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration
                        .DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE,
                cfg.getAdditionalCamerasSuggestedAspectRatioValue(), 0.0);
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestedAspectRatioValue} returns the same instance and updates the
     * value.
     */
    @Test
    void setAdditionalCamerasSuggestedAspectRatioValue_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg,
                cfg.setAdditionalCamerasSuggestedAspectRatioValue(NEW_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE));

        // check correctness
        assertEquals(NEW_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE,
                cfg.getAdditionalCamerasSuggestedAspectRatioValue(), 0.0);
    }

    /** Verifies the default value returned by {@code isAdditionalCamerasSuggestPrincipalPointEnabled}. */
    @Test
    void isAdditionalCamerasSuggestPrincipalPointEnabled_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertFalse(cfg.isAdditionalCamerasSuggestPrincipalPointEnabled());
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestPrincipalPointEnabled} returns the same instance and updates
     * the value.
     */
    @Test
    void setAdditionalCamerasSuggestPrincipalPointEnabled_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setAdditionalCamerasSuggestPrincipalPointEnabled(true));

        assertTrue(cfg.isAdditionalCamerasSuggestPrincipalPointEnabled());
    }

    /** Verifies the default value returned by {@code getAdditionalCamerasSuggestedPrincipalPointValue}. */
    @Test
    void getAdditionalCamerasSuggestedPrincipalPointValue_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertNull(cfg.getAdditionalCamerasSuggestedPrincipalPointValue());
    }

    /**
     * Verifies that {@code setAdditionalCamerasSuggestedPrincipalPointValue} returns the same instance and updates
     * the value.
     */
    @Test
    void setAdditionalCamerasSuggestedPrincipalPointValue_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        final var principalPoint = new InhomogeneousPoint2D();
        assertSame(cfg, cfg.setAdditionalCamerasSuggestedPrincipalPointValue(principalPoint));

        // check correctness
        assertSame(principalPoint, cfg.getAdditionalCamerasSuggestedPrincipalPointValue());
    }

    /** Verifies the default value returned by {@code isHomogeneousPointTriangulatorUsed}. */
    @Test
    void isHomogeneousPointTriangulatorUsed_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertTrue(cfg.isHomogeneousPointTriangulatorUsed());
    }

    /** Verifies that {@code setHomogeneousPointTriangulatorUsed} returns the same instance and updates the value. */
    @Test
    void setHomogeneousPointTriangulatorUsed_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setHomogeneousPointTriangulatorUsed(false));

        // check correctness
        assertFalse(cfg.isHomogeneousPointTriangulatorUsed());
    }

    /** Verifies the default value returned by {@code getRobustPointTriangulatorMethod}. */
    @Test
    void getRobustPointTriangulatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_ROBUST_POINT_TRIANGULATOR_METHOD,
                cfg.getRobustPointTriangulatorMethod());
    }

    /** Verifies that {@code setRobustPointTriangulatorMethod} returns the same instance and updates the value. */
    @Test
    void setRobustPointTriangulatorMethod_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setRobustPointTriangulatorMethod(RobustEstimatorMethod.MSAC));

        // check correctness
        assertEquals(RobustEstimatorMethod.MSAC, cfg.getRobustPointTriangulatorMethod());
    }

    /** Verifies the default value returned by {@code getPointTriangulatorConfidence}. */
    @Test
    void getPointTriangulatorConfidence_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_CONFIDENCE,
                cfg.getPointTriangulatorConfidence(), 0.0);
    }

    /** Verifies that {@code setPointTriangulatorConfidence} returns the same instance and updates the value. */
    @Test
    void setPointTriangulatorConfidence_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPointTriangulatorConfidence(NEW_POINT_TRIANGULATOR_CONFIDENCE));

        // check correctness
        assertEquals(NEW_POINT_TRIANGULATOR_CONFIDENCE, cfg.getPointTriangulatorConfidence(), 0.0);
    }

    /** Verifies the default value returned by {@code getPointTriangulatorMaxIterations}. */
    @Test
    void getPointTriangulatorMaxIterations_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_MAX_ITERATIONS,
                cfg.getPointTriangulatorMaxIterations());
    }

    /** Verifies that {@code setPointTriangulatorMaxIterations} returns the same instance and updates the value. */
    @Test
    void setPointTriangulatorMaxIterations_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPointTriangulatorMaxIterations(NEW_POINT_TRIANGULATOR_MAX_ITERATIONS));

        // check correctness
        assertEquals(NEW_POINT_TRIANGULATOR_MAX_ITERATIONS, cfg.getPointTriangulatorMaxIterations());
    }

    /** Verifies the default value returned by {@code getPointTriangulatorThreshold}. */
    @Test
    void getPointTriangulatorThreshold_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_POINT_TRIANGULATOR_THRESHOLD,
                cfg.getPointTriangulatorThreshold(), 0.0);
    }

    /** Verifies that {@code setPointTriangulatorThreshold} returns the same instance and updates the value. */
    @Test
    void setPointTriangulatorThreshold_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPointTriangulatorThreshold(NEW_POINT_TRIANGULATOR_THRESHOLD));

        // check correctness
        assertEquals(NEW_POINT_TRIANGULATOR_THRESHOLD, cfg.getPointTriangulatorThreshold(), 0.0);
    }

    /** Verifies the default value returned by {@code getBaseline}. */
    @Test
    void getBaseline_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE, cfg.getBaseline(), 0.0);
    }

    /** Verifies that {@code setBaseline} returns the same instance and updates the value. */
    @Test
    void setBaseline_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setBaseline(2.0));

        // check correctness
        assertEquals(2.0, cfg.getBaseline(), 0.0);
    }

    /** Verifies the default value returned by {@code getBaselineStandardDeviation}. */
    @Test
    void getBaselineStandardDeviation_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE_STANDARD_DEVIATION,
                cfg.getBaselineStandardDeviation(), 0.0);
    }

    /** Verifies that {@code setBaselineStandardDeviation} returns the same instance and updates the value. */
    @Test
    void setBaselineStandardDeviation_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertSame(cfg, cfg.setBaselineStandardDeviation(NEW_BASELINE_STANDARD_DEVIATION));

        assertEquals(NEW_BASELINE_STANDARD_DEVIATION, cfg.getBaselineStandardDeviation(), 0.0);
    }

    /** Verifies that {@code setBaselineStandardDeviation} rejects a negative value. */
    @Test
    void setBaselineStandardDeviation_whenNegative_throwsIllegalArgumentException() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> cfg.setBaselineStandardDeviation(NEGATIVE_BASELINE_STANDARD_DEVIATION));

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE_STANDARD_DEVIATION,
                cfg.getBaselineStandardDeviation(), 0.0);
    }

    /** Verifies that {@code setBaselineStandardDeviation} rejects NaN. */
    @Test
    void setBaselineStandardDeviation_whenNaN_throwsIllegalArgumentException() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertThrows(IllegalArgumentException.class, () -> cfg.setBaselineStandardDeviation(Double.NaN));

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE_STANDARD_DEVIATION,
                cfg.getBaselineStandardDeviation(), 0.0);
    }

    /** Verifies that {@code setBaselineStandardDeviation} rejects positive infinity. */
    @Test
    void setBaselineStandardDeviation_whenPositiveInfinity_throwsIllegalArgumentException() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertThrows(IllegalArgumentException.class, () -> cfg.setBaselineStandardDeviation(Double.POSITIVE_INFINITY));

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE_STANDARD_DEVIATION,
                cfg.getBaselineStandardDeviation(), 0.0);
    }

    /** Verifies that {@code setBaselineStandardDeviation} rejects negative infinity. */
    @Test
    void setBaselineStandardDeviation_whenNegativeInfinity_throwsIllegalArgumentException() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertThrows(IllegalArgumentException.class, () -> cfg.setBaselineStandardDeviation(Double.NEGATIVE_INFINITY));

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_BASELINE_STANDARD_DEVIATION,
                cfg.getBaselineStandardDeviation(), 0.0);
    }

    /** Verifies that local adjustments are disabled by default. */
    @Test
    void isLocalAdjustmentEnabled_whenDefault_returnsFalse() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertFalse(cfg.isLocalAdjustmentEnabled());
    }

    /** Verifies that {@code setLocalAdjustmentEnabled} returns the same instance and updates the value. */
    @Test
    void setLocalAdjustmentEnabled_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setLocalAdjustmentEnabled(true));

        // check correctness
        assertTrue(cfg.isLocalAdjustmentEnabled());
    }

    /** Verifies the default value returned by {@code getLocalAdjustmentViews}. */
    @Test
    void getLocalAdjustmentViews_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_LOCAL_ADJUSTMENT_VIEWS,
                cfg.getLocalAdjustmentViews());
    }

    /** Verifies that {@code setLocalAdjustmentViews} returns the same instance and updates the value. */
    @Test
    void setLocalAdjustmentViews_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setLocalAdjustmentViews(NEW_LOCAL_ADJUSTMENT_VIEWS));

        // check correctness
        assertEquals(NEW_LOCAL_ADJUSTMENT_VIEWS, cfg.getLocalAdjustmentViews());
    }

    /** Verifies that {@code setLocalAdjustmentViews} rejects fewer than 2 views. */
    @Test
    void setLocalAdjustmentViews_whenFewerThanTwo_throwsIllegalArgumentException() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertThrows(IllegalArgumentException.class,
                () -> cfg.setLocalAdjustmentViews(REJECTED_LOCAL_ADJUSTMENT_VIEWS));

        assertEquals(KnownBaselineSparseReconstructorConfiguration.DEFAULT_LOCAL_ADJUSTMENT_VIEWS,
                cfg.getLocalAdjustmentViews());
    }

    /** Verifies that the final adjustment is disabled by default. */
    @Test
    void isFinalAdjustmentEnabled_whenDefault_returnsFalse() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertFalse(cfg.isFinalAdjustmentEnabled());
    }

    /** Verifies that {@code setFinalAdjustmentEnabled} returns the same instance and updates the value. */
    @Test
    void setFinalAdjustmentEnabled_whenValid_updatesValue() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFinalAdjustmentEnabled(true));

        // check correctness
        assertTrue(cfg.isFinalAdjustmentEnabled());
    }

    /**
     * Verifies that a configuration with custom values keeps them after being serialized and deserialized.
     *
     * @throws IOException if serialization fails.
     * @throws ClassNotFoundException if deserialization fails.
     */
    @Test
    void deserialize_whenSerializedWithCustomValues_restoresValues() throws IOException, ClassNotFoundException {
        final var cfg1 = new KnownBaselineSparseReconstructorConfiguration();

        // set new value
        cfg1.setNonRobustFundamentalMatrixEstimatorMethod(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);
        cfg1.setRobustFundamentalMatrixEstimatorMethod(RobustEstimatorMethod.RANSAC);
        cfg1.setFundamentalMatrixRefined(false);
        cfg1.setFundamentalMatrixCovarianceKept(true);
        cfg1.setFundamentalMatrixConfidence(SERIALIZED_FUNDAMENTAL_MATRIX_CONFIDENCE);
        cfg1.setFundamentalMatrixMaxIterations(SERIALIZED_FUNDAMENTAL_MATRIX_MAX_ITERATIONS);
        cfg1.setFundamentalMatrixThreshold(SERIALIZED_FUNDAMENTAL_MATRIX_THRESHOLD);
        cfg1.setFundamentalMatrixComputeAndKeepInliers(false);
        cfg1.setFundamentalMatrixComputeAndKeepResiduals(false);
        cfg1.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);
        cfg1.setDaqUseHomogeneousPointTriangulator(false);
        cfg1.setInitialCamerasAspectRatio(SERIALIZED_INITIAL_CAMERAS_ASPECT_RATIO);
        cfg1.setPrincipalPointX(SERIALIZED_PRINCIPAL_POINT_X);
        cfg1.setPrincipalPointY(SERIALIZED_PRINCIPAL_POINT_Y);
        cfg1.setInitialCamerasCorrectorType(CorrectorType.GOLD_STANDARD);
        cfg1.setInitialCamerasMarkValidTriangulatedPoints(false);
        final var intrinsic1 = new PinholeCameraIntrinsicParameters();
        cfg1.setInitialIntrinsic1(intrinsic1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters();
        cfg1.setInitialIntrinsic2(intrinsic2);
        cfg1.setGeneralSceneAllowed(false);
        cfg1.setPlanarSceneAllowed(false);
        cfg1.setRobustPlanarHomographyEstimatorMethod(RobustEstimatorMethod.RANSAC);
        cfg1.setPlanarHomographyRefined(false);
        cfg1.setPlanarHomographyCovarianceKept(true);
        cfg1.setPlanarHomographyConfidence(SERIALIZED_PLANAR_HOMOGRAPHY_CONFIDENCE);
        cfg1.setPlanarHomographyMaxIterations(SERIALIZED_PLANAR_HOMOGRAPHY_MAX_ITERATIONS);
        cfg1.setPlanarHomographyThreshold(SERIALIZED_PLANAR_HOMOGRAPHY_THRESHOLD);
        cfg1.setPlanarHomographyComputeAndKeepInliers(false);
        cfg1.setPlanarHomographyComputeAndKeepResiduals(false);
        cfg1.setUseDAQForAdditionalCamerasIntrinics(false);
        cfg1.setUseDIACForAdditionalCamerasIntrinsics(true);
        final var additionalIntrinsics = new PinholeCameraIntrinsicParameters();
        cfg1.setAdditionalCamerasIntrinsics(additionalIntrinsics);
        cfg1.setAdditionalCamerasSkewness(SERIALIZED_ADDITIONAL_CAMERAS_SKEWNESS);
        cfg1.setAdditionalCamerasHorizontalPrincipalPoint(SERIALIZED_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT);
        cfg1.setAdditionalCamerasVerticalPrincipalPoint(SERIALIZED_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT);
        cfg1.setAdditionalCamerasAspectRatio(SERIALIZED_ADDITIONAL_CAMERAS_ASPECT_RATIO);
        cfg1.setUseEPnPForAdditionalCamerasEstimation(true);
        cfg1.setUseUPnPForAdditionalCamerasEstimation(false);
        cfg1.setAdditionalCamerasRobustEstimationMethod(RobustEstimatorMethod.LMEDS);
        cfg1.setAdditionalCamerasAllowPlanarConfiguration(false);
        cfg1.setAdditionalCamerasAllowNullspaceDimension2(false);
        cfg1.setAdditionalCamerasAllowNullspaceDimension3(false);
        cfg1.setAdditionalCamerasPlanarThreshold(SERIALIZED_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD);
        cfg1.setAdditionalCamerasRefined(false);
        cfg1.setAdditionalCamerasCovarianceKept(false);
        cfg1.setPointsCovarianceKept(false);
        cfg1.setInitialCamerasCovarianceKept(false);
        cfg1.setAdditionalCamerasUseFastRefinement(false);
        cfg1.setAdditionalCamerasConfidence(SERIALIZED_ADDITIONAL_CAMERAS_CONFIDENCE);
        cfg1.setAdditionalCamerasMaxIterations(SERIALIZED_ADDITIONAL_CAMERAS_MAX_ITERATIONS);
        cfg1.setAdditionalCamerasThreshold(SERIALIZED_ADDITIONAL_CAMERAS_THRESHOLD);
        cfg1.setAdditionalCamerasComputeAndKeepInliers(false);
        cfg1.setAdditionalCamerasComputeAndKeepResiduals(false);
        cfg1.setAdditionalCamerasSuggestSkewnessValueEnabled(true);
        cfg1.setAdditionalCamerasSuggestedSkewnessValue(SERIALIZED_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE);
        cfg1.setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(true);
        cfg1.setAdditionalCamerasSuggestedHorizontalFocalLengthValue(1.0);
        cfg1.setAdditionalCamerasSuggestVerticalFocalLengthEnabled(true);
        cfg1.setAdditionalCamerasSuggestedVerticalFocalLengthValue(-1.0);
        cfg1.setAdditionalCamerasSuggestAspectRatioEnabled(true);
        cfg1.setAdditionalCamerasSuggestedAspectRatioValue(SERIALIZED_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE);
        cfg1.setAdditionalCamerasSuggestPrincipalPointEnabled(true);
        final var principalPoint = new InhomogeneousPoint2D();
        cfg1.setAdditionalCamerasSuggestedPrincipalPointValue(principalPoint);
        cfg1.setHomogeneousPointTriangulatorUsed(false);
        cfg1.setRobustPointTriangulatorMethod(RobustEstimatorMethod.PROSAC);
        cfg1.setPointTriangulatorConfidence(SERIALIZED_POINT_TRIANGULATOR_CONFIDENCE);
        cfg1.setPointTriangulatorMaxIterations(SERIALIZED_POINT_TRIANGULATOR_MAX_ITERATIONS);
        cfg1.setPointTriangulatorThreshold(SERIALIZED_POINT_TRIANGULATOR_THRESHOLD);
        cfg1.setBaseline(SERIALIZED_BASELINE);
        cfg1.setBaselineStandardDeviation(SERIALIZED_BASELINE_STANDARD_DEVIATION);
        cfg1.setLocalAdjustmentEnabled(true);
        cfg1.setLocalAdjustmentViews(SERIALIZED_LOCAL_ADJUSTMENT_VIEWS);
        cfg1.setFinalAdjustmentEnabled(true);

        // check
        assertEquals(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM,
                cfg1.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(RobustEstimatorMethod.RANSAC, cfg1.getRobustFundamentalMatrixEstimatorMethod());
        assertFalse(cfg1.isFundamentalMatrixRefined());
        assertTrue(cfg1.isFundamentalMatrixCovarianceKept());
        assertEquals(SERIALIZED_FUNDAMENTAL_MATRIX_CONFIDENCE, cfg1.getFundamentalMatrixConfidence(), 0.0);
        assertEquals(SERIALIZED_FUNDAMENTAL_MATRIX_MAX_ITERATIONS, cfg1.getFundamentalMatrixMaxIterations());
        assertEquals(SERIALIZED_FUNDAMENTAL_MATRIX_THRESHOLD, cfg1.getFundamentalMatrixThreshold(), 0.0);
        assertFalse(cfg1.getFundamentalMatrixComputeAndKeepInliers());
        assertFalse(cfg1.getFundamentalMatrixComputeAndKeepResiduals());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, cfg1.getInitialCamerasEstimatorMethod());
        assertFalse(cfg1.getDaqUseHomogeneousPointTriangulator());
        assertEquals(SERIALIZED_INITIAL_CAMERAS_ASPECT_RATIO, cfg1.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(SERIALIZED_PRINCIPAL_POINT_X, cfg1.getPrincipalPointX(), 0.0);
        assertEquals(SERIALIZED_PRINCIPAL_POINT_Y, cfg1.getPrincipalPointY(), 0.0);
        assertEquals(CorrectorType.GOLD_STANDARD, cfg1.getInitialCamerasCorrectorType());
        assertFalse(cfg1.getInitialCamerasMarkValidTriangulatedPoints());
        assertSame(intrinsic1, cfg1.getInitialIntrinsic1());
        assertSame(intrinsic2, cfg1.getInitialIntrinsic2());
        assertFalse(cfg1.isGeneralSceneAllowed());
        assertFalse(cfg1.isPlanarSceneAllowed());
        assertEquals(RobustEstimatorMethod.RANSAC, cfg1.getRobustPlanarHomographyEstimatorMethod());
        assertFalse(cfg1.isPlanarHomographyRefined());
        assertTrue(cfg1.isPlanarHomographyCovarianceKept());
        assertEquals(SERIALIZED_PLANAR_HOMOGRAPHY_CONFIDENCE, cfg1.getPlanarHomographyConfidence(), 0.0);
        assertEquals(SERIALIZED_PLANAR_HOMOGRAPHY_MAX_ITERATIONS, cfg1.getPlanarHomographyMaxIterations());
        assertEquals(SERIALIZED_PLANAR_HOMOGRAPHY_THRESHOLD, cfg1.getPlanarHomographyThreshold(), 0.0);
        assertFalse(cfg1.getPlanarHomographyComputeAndKeepInliers());
        assertFalse(cfg1.getPlanarHomographyComputeAndKeepResiduals());
        assertFalse(cfg1.getUseDAQForAdditionalCamerasIntrinsics());
        assertTrue(cfg1.getUseDIACForAdditionalCamerasIntrinsics());
        assertSame(additionalIntrinsics, cfg1.getAdditionalCamerasIntrinsics());
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_SKEWNESS, cfg1.getAdditionalCamerasSkewness(), 0.0);
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT,
                cfg1.getAdditionalCamerasHorizontalPrincipalPoint(), 0.0);
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT,
                cfg1.getAdditionalCamerasVerticalPrincipalPoint(), 0.0);
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_ASPECT_RATIO, cfg1.getAdditionalCamerasAspectRatio(), 0.0);
        assertTrue(cfg1.getUseEPnPForAdditionalCamerasEstimation());
        assertFalse(cfg1.getUseUPnPForAdditionalCamerasEstimation());
        assertEquals(RobustEstimatorMethod.LMEDS, cfg1.getAdditionalCamerasRobustEstimationMethod());
        assertFalse(cfg1.getAdditionalCamerasAllowPlanarConfiguration());
        assertFalse(cfg1.getAdditionalCamerasAllowNullspaceDimension2());
        assertFalse(cfg1.getAdditionalCamerasAllowNullspaceDimension3());
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD, cfg1.getAdditionalCamerasPlanarThreshold(), 0.0);
        assertFalse(cfg1.areAdditionalCamerasRefined());
        assertFalse(cfg1.isAdditionalCamerasCovarianceKept());
        assertFalse(cfg1.isPointsCovarianceKept());
        assertFalse(cfg1.isInitialCamerasCovarianceKept());
        assertFalse(cfg1.getAdditionalCamerasUseFastRefinement());
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_CONFIDENCE, cfg1.getAdditionalCamerasConfidence(), 0.0);
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_MAX_ITERATIONS, cfg1.getAdditionalCamerasMaxIterations());
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_THRESHOLD, cfg1.getAdditionalCamerasThreshold(), 0.0);
        assertFalse(cfg1.getAdditionalCamerasComputeAndKeepInliers());
        assertFalse(cfg1.getAdditionalCamerasComputeAndKeepResiduals());
        assertTrue(cfg1.isAdditionalCamerasSuggestSkewnessValueEnabled());
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE,
                cfg1.getAdditionalCamerasSuggestedSkewnessValue(), 0.0);
        assertTrue(cfg1.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
        assertEquals(1.0, cfg1.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(), 0.0);
        assertTrue(cfg1.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
        assertEquals(-1.0, cfg1.getAdditionalCamerasSuggestedVerticalFocalLengthValue(), 0.0);
        assertTrue(cfg1.isAdditionalCamerasSuggestAspectRatioEnabled());
        assertEquals(SERIALIZED_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE,
                cfg1.getAdditionalCamerasSuggestedAspectRatioValue(), 0.0);
        assertTrue(cfg1.isAdditionalCamerasSuggestPrincipalPointEnabled());
        assertSame(principalPoint, cfg1.getAdditionalCamerasSuggestedPrincipalPointValue());
        assertFalse(cfg1.isHomogeneousPointTriangulatorUsed());
        assertEquals(RobustEstimatorMethod.PROSAC, cfg1.getRobustPointTriangulatorMethod());
        assertEquals(SERIALIZED_POINT_TRIANGULATOR_CONFIDENCE, cfg1.getPointTriangulatorConfidence(), 0.0);
        assertEquals(SERIALIZED_POINT_TRIANGULATOR_MAX_ITERATIONS, cfg1.getPointTriangulatorMaxIterations());
        assertEquals(SERIALIZED_POINT_TRIANGULATOR_THRESHOLD, cfg1.getPointTriangulatorThreshold(), 0.0);
        assertEquals(SERIALIZED_BASELINE, cfg1.getBaseline(), 0.0);
        assertEquals(SERIALIZED_BASELINE_STANDARD_DEVIATION, cfg1.getBaselineStandardDeviation(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(cfg1);
        final var cfg2 = SerializationHelper.<KnownBaselineSparseReconstructorConfiguration>deserialize(bytes);

        // check
        assertEquals(cfg1.getNonRobustFundamentalMatrixEstimatorMethod(),
                cfg2.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(cfg1.getRobustFundamentalMatrixEstimatorMethod(),
                cfg2.getRobustFundamentalMatrixEstimatorMethod());
        assertEquals(cfg1.isFundamentalMatrixRefined(), cfg2.isFundamentalMatrixRefined());
        assertEquals(cfg1.isFundamentalMatrixCovarianceKept(), cfg2.isFundamentalMatrixCovarianceKept());
        assertEquals(cfg1.getFundamentalMatrixConfidence(), cfg2.getFundamentalMatrixConfidence(), 0.0);
        assertEquals(cfg1.getFundamentalMatrixMaxIterations(), cfg2.getFundamentalMatrixMaxIterations());
        assertEquals(cfg1.getFundamentalMatrixThreshold(), cfg2.getFundamentalMatrixThreshold(), 0.0);
        assertEquals(cfg1.getFundamentalMatrixComputeAndKeepInliers(),
                cfg2.getFundamentalMatrixComputeAndKeepInliers());
        assertEquals(cfg1.getFundamentalMatrixComputeAndKeepResiduals(),
                cfg2.getFundamentalMatrixComputeAndKeepResiduals());
        assertEquals(cfg1.getInitialCamerasEstimatorMethod(), cfg2.getInitialCamerasEstimatorMethod());
        assertEquals(cfg1.getDaqUseHomogeneousPointTriangulator(), cfg2.getDaqUseHomogeneousPointTriangulator());
        assertEquals(cfg1.getInitialCamerasAspectRatio(), cfg2.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(cfg1.getPrincipalPointX(), cfg2.getPrincipalPointX(), 0.0);
        assertEquals(cfg1.getPrincipalPointY(), cfg2.getPrincipalPointY(), 0.0);
        assertEquals(cfg1.getInitialCamerasCorrectorType(), cfg2.getInitialCamerasCorrectorType());
        assertEquals(cfg1.getInitialCamerasMarkValidTriangulatedPoints(),
                cfg2.getInitialCamerasMarkValidTriangulatedPoints());
        assertEquals(cfg1.getInitialIntrinsic1().getInternalMatrix(), cfg2.getInitialIntrinsic1().getInternalMatrix());
        assertEquals(cfg1.getInitialIntrinsic2().getInternalMatrix(), cfg2.getInitialIntrinsic2().getInternalMatrix());
        assertEquals(cfg1.isGeneralSceneAllowed(), cfg2.isGeneralSceneAllowed());
        assertEquals(cfg1.isPlanarSceneAllowed(), cfg2.isPlanarSceneAllowed());
        assertEquals(cfg2.getRobustPlanarHomographyEstimatorMethod(), cfg1.getRobustPlanarHomographyEstimatorMethod());
        assertEquals(cfg1.isPlanarHomographyRefined(), cfg2.isPlanarHomographyRefined());
        assertEquals(cfg1.isPlanarHomographyCovarianceKept(), cfg2.isPlanarHomographyCovarianceKept());
        assertEquals(cfg1.getPlanarHomographyConfidence(), cfg2.getPlanarHomographyConfidence(), 0.0);
        assertEquals(cfg1.getPlanarHomographyMaxIterations(), cfg2.getPlanarHomographyMaxIterations());
        assertEquals(cfg1.getPlanarHomographyThreshold(), cfg2.getPlanarHomographyThreshold(), 0.0);
        assertEquals(cfg1.getPlanarHomographyComputeAndKeepInliers(), cfg2.getPlanarHomographyComputeAndKeepInliers());
        assertEquals(cfg1.getPlanarHomographyComputeAndKeepResiduals(),
                cfg2.getPlanarHomographyComputeAndKeepResiduals());
        assertEquals(cfg1.getUseDAQForAdditionalCamerasIntrinsics(), cfg2.getUseDAQForAdditionalCamerasIntrinsics());
        assertEquals(cfg1.getUseDIACForAdditionalCamerasIntrinsics(), cfg2.getUseDIACForAdditionalCamerasIntrinsics());
        assertEquals(cfg1.getAdditionalCamerasIntrinsics().getInternalMatrix(),
                cfg2.getAdditionalCamerasIntrinsics().getInternalMatrix());
        assertEquals(cfg1.getAdditionalCamerasSkewness(), cfg2.getAdditionalCamerasSkewness(), 0.0);
        assertEquals(cfg1.getAdditionalCamerasHorizontalPrincipalPoint(),
                cfg2.getAdditionalCamerasHorizontalPrincipalPoint(), 0.0);
        assertEquals(cfg1.getAdditionalCamerasVerticalPrincipalPoint(),
                cfg2.getAdditionalCamerasVerticalPrincipalPoint(), 0.0);
        assertEquals(cfg1.getAdditionalCamerasAspectRatio(), cfg2.getAdditionalCamerasAspectRatio(), 0.0);
        assertEquals(cfg1.getUseEPnPForAdditionalCamerasEstimation(), cfg2.getUseEPnPForAdditionalCamerasEstimation());
        assertEquals(cfg1.getUseUPnPForAdditionalCamerasEstimation(), cfg2.getUseUPnPForAdditionalCamerasEstimation());
        assertEquals(cfg1.getAdditionalCamerasRobustEstimationMethod(),
                cfg2.getAdditionalCamerasRobustEstimationMethod());
        assertEquals(cfg1.getAdditionalCamerasAllowPlanarConfiguration(),
                cfg2.getAdditionalCamerasAllowPlanarConfiguration());
        assertEquals(cfg1.getAdditionalCamerasAllowNullspaceDimension2(),
                cfg2.getAdditionalCamerasAllowNullspaceDimension2());
        assertEquals(cfg1.getAdditionalCamerasAllowNullspaceDimension3(),
                cfg2.getAdditionalCamerasAllowNullspaceDimension3());
        assertEquals(cfg1.getAdditionalCamerasPlanarThreshold(), cfg2.getAdditionalCamerasPlanarThreshold(), 0.0);
        assertEquals(cfg1.areAdditionalCamerasRefined(), cfg2.areAdditionalCamerasRefined());
        assertEquals(cfg1.isAdditionalCamerasCovarianceKept(), cfg2.isAdditionalCamerasCovarianceKept());
        assertEquals(cfg1.isPointsCovarianceKept(), cfg2.isPointsCovarianceKept());
        assertEquals(cfg1.isInitialCamerasCovarianceKept(), cfg2.isInitialCamerasCovarianceKept());
        assertEquals(cfg1.getAdditionalCamerasUseFastRefinement(), cfg2.getAdditionalCamerasUseFastRefinement());
        assertEquals(cfg1.getAdditionalCamerasConfidence(), cfg2.getAdditionalCamerasConfidence(), 0.0);
        assertEquals(cfg1.getAdditionalCamerasMaxIterations(), cfg2.getAdditionalCamerasMaxIterations());
        assertEquals(cfg1.getAdditionalCamerasThreshold(), cfg2.getAdditionalCamerasThreshold(), 0.0);
        assertEquals(cfg1.getAdditionalCamerasComputeAndKeepInliers(),
                cfg2.getAdditionalCamerasComputeAndKeepInliers());
        assertEquals(cfg1.getAdditionalCamerasComputeAndKeepResiduals(),
                cfg2.getAdditionalCamerasComputeAndKeepResiduals());
        assertEquals(cfg1.isAdditionalCamerasSuggestSkewnessValueEnabled(),
                cfg2.isAdditionalCamerasSuggestSkewnessValueEnabled());
        assertEquals(cfg1.getAdditionalCamerasSuggestedSkewnessValue(),
                cfg2.getAdditionalCamerasSuggestedSkewnessValue(), 0.0);
        assertEquals(cfg1.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled(),
                cfg2.isAdditionalCamerasSuggestHorizontalFocalLengthEnabled());
        assertEquals(cfg1.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(),
                cfg2.getAdditionalCamerasSuggestedHorizontalFocalLengthValue(), 0.0);
        assertEquals(cfg1.isAdditionalCamerasSuggestVerticalFocalLengthEnabled(),
                cfg2.isAdditionalCamerasSuggestVerticalFocalLengthEnabled());
        assertEquals(cfg1.getAdditionalCamerasSuggestedVerticalFocalLengthValue(),
                cfg2.getAdditionalCamerasSuggestedVerticalFocalLengthValue(), 0.0);
        assertEquals(cfg1.isAdditionalCamerasSuggestAspectRatioEnabled(),
                cfg2.isAdditionalCamerasSuggestAspectRatioEnabled());
        assertEquals(cfg1.getAdditionalCamerasSuggestedAspectRatioValue(),
                cfg2.getAdditionalCamerasSuggestedAspectRatioValue(), 0.0);
        assertEquals(cfg1.isAdditionalCamerasSuggestPrincipalPointEnabled(),
                cfg2.isAdditionalCamerasSuggestPrincipalPointEnabled());
        assertEquals(cfg1.getAdditionalCamerasSuggestedPrincipalPointValue(),
                cfg2.getAdditionalCamerasSuggestedPrincipalPointValue());
        assertEquals(cfg1.isHomogeneousPointTriangulatorUsed(), cfg2.isHomogeneousPointTriangulatorUsed());
        assertEquals(cfg1.getRobustPointTriangulatorMethod(), cfg2.getRobustPointTriangulatorMethod());
        assertEquals(cfg1.getPointTriangulatorConfidence(), cfg2.getPointTriangulatorConfidence(), 0.0);
        assertEquals(cfg1.getPointTriangulatorMaxIterations(), cfg2.getPointTriangulatorMaxIterations());
        assertEquals(cfg1.getPointTriangulatorThreshold(), cfg2.getPointTriangulatorThreshold(), 0.0);
        assertEquals(cfg1.getBaseline(), cfg2.getBaseline(), 0.0);
        assertEquals(cfg1.getBaselineStandardDeviation(), cfg2.getBaselineStandardDeviation(), 0.0);
        assertTrue(cfg2.isLocalAdjustmentEnabled());
        assertEquals(SERIALIZED_LOCAL_ADJUSTMENT_VIEWS, cfg2.getLocalAdjustmentViews());
        assertTrue(cfg2.isFinalAdjustmentEnabled());
    }

    /**
     * Verifies that the copy constructor creates another configuration having the same values in every field.
     */
    @Test
    void constructor_whenCopy_copiesEveryField() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();

        final var result = new KnownBaselineSparseReconstructorConfiguration(cfg);

        assertNotSame(cfg, result);
        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
    }

    /**
     * Verifies that copying a configuration having default values keeps them, including null ones.
     */
    @Test
    void constructor_whenCopyOfDefaultConfiguration_keepsDefaultValues() throws IllegalAccessException {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        final var result = new KnownBaselineSparseReconstructorConfiguration(cfg);

        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
    }

    /**
     * Verifies that the copy constructor throws when no configuration is provided.
     */
    @Test
    void constructor_whenCopyIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new KnownBaselineSparseReconstructorConfiguration(null));
    }

    /**
     * Verifies that copy returns another configuration of the same class having the same values.
     */
    @Test
    void copy_whenAllFieldsSet_returnsEqualConfigurationOfSameClass() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();

        final var result = cfg.copy();

        assertNotSame(cfg, result);
        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
    }

    /**
     * Verifies that copy does not share nested objects, so changing them does not change the original.
     */
    @Test
    void copy_whenNestedObjectsExist_doesNotShareThem() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();

        final var result = cfg.copy();

        ReconstructorConfigurationCopyHelper.assertNestedObjectsNotShared(cfg, result);
        ReconstructorConfigurationCopyHelper.modifyNestedObjects(result);
        final var expected = createWithNonDefaultValues();
        ReconstructorConfigurationCopyHelper.assertSameState(expected, cfg);
    }

    /**
     * Verifies that copyFrom replaces every field with the values of the provided configuration.
     */
    @Test
    void copyFrom_whenAllFieldsSet_replacesWholeState() throws IllegalAccessException {
        final var source = createWithNonDefaultValues();
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        cfg.copyFrom(source);

        ReconstructorConfigurationCopyHelper.assertSameState(source, cfg);
        ReconstructorConfigurationCopyHelper.assertNestedObjectsNotShared(source, cfg);
    }

    /**
     * Verifies that copyFrom also replaces values with default and null ones.
     */
    @Test
    void copyFrom_whenSourceHasDefaultValues_restoresDefaultValues() throws IllegalAccessException {
        final var source = new KnownBaselineSparseReconstructorConfiguration();
        final var cfg = createWithNonDefaultValues();

        cfg.copyFrom(source);

        ReconstructorConfigurationCopyHelper.assertSameState(source, cfg);
    }

    /**
     * Verifies that copyFrom replaces the nested objects instead of writing into the previous ones.
     */
    @Test
    void copyFrom_whenNestedObjectsExist_replacesThemWithoutChangingThem() throws IllegalAccessException {
        final var source = createWithNonDefaultValues();
        ReconstructorConfigurationCopyHelper.modifyNestedObjects(source);
        final var cfg = createWithNonDefaultValues();
        final var previous = ReconstructorConfigurationCopyHelper.nestedObjects(cfg);

        cfg.copyFrom(source);

        ReconstructorConfigurationCopyHelper.assertSameState(source, cfg);
        ReconstructorConfigurationCopyHelper.assertNestedObjectsNotShared(source, cfg);
        final var expected = createWithNonDefaultValues();
        ReconstructorConfigurationCopyHelper.assertEqualNestedObjects(
                ReconstructorConfigurationCopyHelper.nestedObjects(expected), previous);
    }

    /**
     * Verifies that copyFrom throws when no configuration is provided.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var cfg = new KnownBaselineSparseReconstructorConfiguration();

        assertThrows(NullPointerException.class, () -> cfg.copyFrom(null));
    }

    /**
     * Verifies that copying a configuration into itself has no effect.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();
        final var previous = ReconstructorConfigurationCopyHelper.nestedObjects(cfg);

        cfg.copyFrom(cfg);

        final var expected = createWithNonDefaultValues();
        ReconstructorConfigurationCopyHelper.assertSameState(expected, cfg);
        final var current = ReconstructorConfigurationCopyHelper.nestedObjects(cfg);
        for (var i = 0; i < previous.size(); i++) {
            assertSame(previous.get(i), current.get(i));
        }
    }

    /**
     * Verifies that copyFrom rejects a configuration of another concrete class and keeps the current state.
     */
    @Test
    void copyFrom_whenOtherClass_throwsIllegalArgumentExceptionAndKeepsState() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();
        // a subclass mock is type compatible while being of another concrete class
        final var other = mock(KnownBaselineSparseReconstructorConfiguration.class,
                withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> cfg.copyFrom(other));
        final var expected = createWithNonDefaultValues();
        ReconstructorConfigurationCopyHelper.assertSameState(expected, cfg);
    }

    /**
     * Verifies that copyTo copies every field into the provided configuration.
     */
    @Test
    void copyTo_whenAllFieldsSet_replacesWholeStateOfResult() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();
        final var result = new KnownBaselineSparseReconstructorConfiguration();

        cfg.copyTo(result);

        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
        ReconstructorConfigurationCopyHelper.assertNestedObjectsNotShared(cfg, result);
    }

    /**
     * Creates a configuration having values different from the default ones in every field. All the instances created
     * by this method have equal values.
     *
     * @return a new configuration.
     * @throws IllegalAccessException if a field cannot be accessed.
     */
    private static KnownBaselineSparseReconstructorConfiguration createWithNonDefaultValues()
            throws IllegalAccessException {
        return ReconstructorConfigurationCopyHelper.setNonDefaultValues(
                new KnownBaselineSparseReconstructorConfiguration());
    }
}
