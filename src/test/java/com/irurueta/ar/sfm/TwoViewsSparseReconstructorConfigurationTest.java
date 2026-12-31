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
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.mockito.MockMakers;

import java.io.IOException;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/** Tests for {@link TwoViewsSparseReconstructorConfiguration}. */
class TwoViewsSparseReconstructorConfigurationTest {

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

    /** Value of the fundamental matrix confidence of the serialized configuration. */
    private static final double SERIALIZED_FUNDAMENTAL_MATRIX_CONFIDENCE = 0.9;

    /** Value of the fundamental matrix max iterations of the serialized configuration. */
    private static final int SERIALIZED_FUNDAMENTAL_MATRIX_MAX_ITERATIONS = 500;

    /** Value of the fundamental matrix threshold of the serialized configuration. */
    private static final double SERIALIZED_FUNDAMENTAL_MATRIX_THRESHOLD = 0.8;

    /** Value of the initial cameras aspect ratio of the serialized configuration. */
    private static final double SERIALIZED_INITIAL_CAMERAS_ASPECT_RATIO = 0.99;

    /** Value of the principal point x of the serialized configuration. */
    private static final double SERIALIZED_PRINCIPAL_POINT_X = 1e-3;

    /** Value of the principal point y of the serialized configuration. */
    private static final double SERIALIZED_PRINCIPAL_POINT_Y = -1e-3;

    /** Value of the planar homography confidence of the serialized configuration. */
    private static final double SERIALIZED_PLANAR_HOMOGRAPHY_CONFIDENCE = 0.85;

    /** Value of the planar homography max iterations of the serialized configuration. */
    private static final int SERIALIZED_PLANAR_HOMOGRAPHY_MAX_ITERATIONS = 100;

    /** Value of the planar homography threshold of the serialized configuration. */
    private static final double SERIALIZED_PLANAR_HOMOGRAPHY_THRESHOLD = 1e-2;

    /** Verifies the values set by the constructor without arguments. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default values
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_NON_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getRobustFundamentalMatrixEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_FUNDAMENTAL_MATRIX,
                cfg.isFundamentalMatrixRefined());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_FUNDAMENTAL_MATRIX_COVARIANCE,
                cfg.isFundamentalMatrixCovarianceKept());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_CONFIDENCE,
                cfg.getFundamentalMatrixConfidence(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_MAX_ITERATIONS,
                cfg.getFundamentalMatrixMaxIterations());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_THRESHOLD,
                cfg.getFundamentalMatrixThreshold(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_INLIERS,
                cfg.getFundamentalMatrixComputeAndKeepInliers());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getFundamentalMatrixComputeAndKeepResiduals());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ESTIMATOR_METHOD,
                cfg.getInitialCamerasEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_DAQ_USE_HOMOGENEOUS_POINT_TRIANGULATOR,
                cfg.getDaqUseHomogeneousPointTriangulator());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ASPECT_RATIO,
                cfg.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_X,
                cfg.getPrincipalPointX(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_Y,
                cfg.getPrincipalPointY(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_CORRECTOR_TYPE,
                cfg.getInitialCamerasCorrectorType());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                cfg.getInitialCamerasMarkValidTriangulatedPoints());
        assertNull(cfg.getInitialIntrinsic1());
        assertNull(cfg.getInitialIntrinsic2());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE, cfg.isGeneralSceneAllowed());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE, cfg.isPlanarSceneAllowed());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ROBUST_PLANAR_HOMOGRAPHY_ESTIMATOR_METHOD,
                cfg.getRobustPlanarHomographyEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_CONFIDENCE,
                cfg.getPlanarHomographyConfidence(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_MAX_ITERATIONS,
                cfg.getPlanarHomographyMaxIterations());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_THRESHOLD,
                cfg.getPlanarHomographyThreshold(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getPlanarHomographyComputeAndKeepResiduals());
    }

    /** Verifies the values of the instance created by the factory method. */
    @Test
    void make_whenCalled_returnsInstanceWithDefaultValues() {
        final var cfg = TwoViewsSparseReconstructorConfiguration.make();

        // check default values
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_NON_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getRobustFundamentalMatrixEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_FUNDAMENTAL_MATRIX,
                cfg.isFundamentalMatrixRefined());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_FUNDAMENTAL_MATRIX_COVARIANCE,
                cfg.isFundamentalMatrixCovarianceKept());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_CONFIDENCE,
                cfg.getFundamentalMatrixConfidence(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_MAX_ITERATIONS,
                cfg.getFundamentalMatrixMaxIterations());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_THRESHOLD,
                cfg.getFundamentalMatrixThreshold(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_INLIERS,
                cfg.getFundamentalMatrixComputeAndKeepInliers());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getFundamentalMatrixComputeAndKeepResiduals());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ESTIMATOR_METHOD,
                cfg.getInitialCamerasEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_DAQ_USE_HOMOGENEOUS_POINT_TRIANGULATOR,
                cfg.getDaqUseHomogeneousPointTriangulator());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ASPECT_RATIO,
                cfg.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_X,
                cfg.getPrincipalPointX(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_Y,
                cfg.getPrincipalPointY(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_CORRECTOR_TYPE,
                cfg.getInitialCamerasCorrectorType());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                cfg.getInitialCamerasMarkValidTriangulatedPoints());
        assertNull(cfg.getInitialIntrinsic1());
        assertNull(cfg.getInitialIntrinsic2());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE, cfg.isGeneralSceneAllowed());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE, cfg.isPlanarSceneAllowed());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ROBUST_PLANAR_HOMOGRAPHY_ESTIMATOR_METHOD,
                cfg.getRobustPlanarHomographyEstimatorMethod());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_CONFIDENCE,
                cfg.getPlanarHomographyConfidence(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_MAX_ITERATIONS,
                cfg.getPlanarHomographyMaxIterations());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_THRESHOLD,
                cfg.getPlanarHomographyThreshold(), 0.0);
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getPlanarHomographyComputeAndKeepResiduals());
    }

    /** Verifies the default value returned by {@code getNonRobustFundamentalMatrixEstimatorMethod}. */
    @Test
    void getNonRobustFundamentalMatrixEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_NON_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getNonRobustFundamentalMatrixEstimatorMethod());
    }

    /**
     * Verifies that {@code setNonRobustFundamentalMatrixEstimatorMethod} returns the same instance and updates the
     * value.
     */
    @Test
    void setNonRobustFundamentalMatrixEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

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
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ROBUST_FUNDAMENTAL_MATRIX_ESTIMATOR_METHOD,
                cfg.getRobustFundamentalMatrixEstimatorMethod());
    }

    /**
     * Verifies that {@code setRobustFundamentalMatrixEstimatorMethod} returns the same instance and updates the
     * value.
     */
    @Test
    void setRobustFundamentalMatrixEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setRobustFundamentalMatrixEstimatorMethod(RobustEstimatorMethod.LMEDS));

        // check correctness
        assertEquals(RobustEstimatorMethod.LMEDS, cfg.getRobustFundamentalMatrixEstimatorMethod());
    }

    /** Verifies the default value returned by {@code isFundamentalMatrixRefined}. */
    @Test
    void isFundamentalMatrixRefined_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_FUNDAMENTAL_MATRIX,
                cfg.isFundamentalMatrixRefined());
    }

    /** Verifies that {@code setFundamentalMatrixRefined} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixRefined_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixRefined(false));

        // check correctness
        assertFalse(cfg.isFundamentalMatrixRefined());
    }

    /** Verifies the default value returned by {@code isFundamentalMatrixCovarianceKept}. */
    @Test
    void isFundamentalMatrixCovarianceKept_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_FUNDAMENTAL_MATRIX_COVARIANCE,
                cfg.isFundamentalMatrixCovarianceKept());
    }

    /** Verifies that {@code setFundamentalMatrixCovarianceKept} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixCovarianceKept_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixCovarianceKept(true));

        // check correctness
        assertTrue(cfg.isFundamentalMatrixCovarianceKept());
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixConfidence}. */
    @Test
    void getFundamentalMatrixConfidence_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_CONFIDENCE,
                cfg.getFundamentalMatrixConfidence(), 0.0);
    }

    /** Verifies that {@code setFundamentalMatrixConfidence} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixConfidence_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixConfidence(NEW_FUNDAMENTAL_MATRIX_CONFIDENCE));

        // check correctness
        assertEquals(NEW_FUNDAMENTAL_MATRIX_CONFIDENCE, cfg.getFundamentalMatrixConfidence(), 0.0);
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixMaxIterations}. */
    @Test
    void getFundamentalMatrixMaxIterations_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_MAX_ITERATIONS,
                cfg.getFundamentalMatrixMaxIterations());
    }

    /** Verifies that {@code setFundamentalMatrixMaxIterations} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixMaxIterations_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixMaxIterations(NEW_FUNDAMENTAL_MATRIX_MAX_ITERATIONS));

        // check correctness
        assertEquals(NEW_FUNDAMENTAL_MATRIX_MAX_ITERATIONS, cfg.getFundamentalMatrixMaxIterations());
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixThreshold}. */
    @Test
    void getFundamentalMatrixThreshold_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_THRESHOLD,
                cfg.getFundamentalMatrixThreshold(), 0.0);
    }

    /** Verifies that {@code setFundamentalMatrixThreshold} returns the same instance and updates the value. */
    @Test
    void setFundamentalMatrixThreshold_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixThreshold(2.0));

        // check correctness
        assertEquals(2.0, cfg.getFundamentalMatrixThreshold(), 0.0);
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixComputeAndKeepInliers}. */
    @Test
    void getFundamentalMatrixComputeAndKeepInliers_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_INLIERS,
                cfg.getFundamentalMatrixComputeAndKeepInliers());
    }

    /**
     * Verifies that {@code setFundamentalMatrixComputeAndKeepInliers} returns the same instance and updates the
     * value.
     */
    @Test
    void setFundamentalMatrixComputeAndKeepInliers_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixComputeAndKeepInliers(false));

        // check correctness
        assertFalse(cfg.getFundamentalMatrixComputeAndKeepInliers());
    }

    /** Verifies the default value returned by {@code getFundamentalMatrixComputeAndKeepResiduals}. */
    @Test
    void getFundamentalMatrixComputeAndKeepResiduals_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_FUNDAMENTAL_MATRIX_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getFundamentalMatrixComputeAndKeepResiduals());
    }

    /**
     * Verifies that {@code setFundamentalMatrixComputeAndKeepResiduals} returns the same instance and updates the
     * value.
     */
    @Test
    void setFundamentalMatrixComputeAndKeepResiduals_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setFundamentalMatrixComputeAndKeepResiduals(false));

        // check correctness
        assertFalse(cfg.getFundamentalMatrixComputeAndKeepResiduals());
    }

    /** Verifies the default value returned by {@code getInitialCamerasEstimatorMethod}. */
    @Test
    void getInitialCamerasEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ESTIMATOR_METHOD,
                cfg.getInitialCamerasEstimatorMethod());
    }

    /** Verifies that {@code setInitialCamerasEstimatorMethod} returns the same instance and updates the value. */
    @Test
    void setInitialCamerasEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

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
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_DAQ_USE_HOMOGENEOUS_POINT_TRIANGULATOR,
                cfg.getDaqUseHomogeneousPointTriangulator());
    }

    /** Verifies that {@code setDaqUseHomogeneousPointTriangulator} returns the same instance and updates the value. */
    @Test
    void setDaqUseHomogeneousPointTriangulator_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setDaqUseHomogeneousPointTriangulator(false));

        // check correctness
        assertFalse(cfg.getDaqUseHomogeneousPointTriangulator());
    }

    /** Verifies the default value returned by {@code getInitialCamerasAspectRatio}. */
    @Test
    void getInitialCamerasAspectRatio_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ASPECT_RATIO,
                cfg.getInitialCamerasAspectRatio(), 0.0);
    }

    /** Verifies that {@code setInitialCamerasAspectRatio} returns the same instance and updates the value. */
    @Test
    void setInitialCamerasAspectRatio_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setInitialCamerasAspectRatio(NEW_INITIAL_CAMERAS_ASPECT_RATIO));

        // check correctness
        assertEquals(NEW_INITIAL_CAMERAS_ASPECT_RATIO, cfg.getInitialCamerasAspectRatio(), 0.0);
    }

    /** Verifies the default value returned by {@code getPrincipalPointX}. */
    @Test
    void getPrincipalPointX_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(0.0, cfg.getPrincipalPointX(), 0.0);
    }

    /** Verifies that {@code setPrincipalPointX} returns the same instance and updates the value. */
    @Test
    void setPrincipalPointX_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPrincipalPointX(NEW_PRINCIPAL_POINT_X));

        // check correctness
        assertEquals(NEW_PRINCIPAL_POINT_X, cfg.getPrincipalPointX(), 0.0);
    }

    /** Verifies the default value returned by {@code getPrincipalPointY}. */
    @Test
    void getPrincipalPointY_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(0.0, cfg.getPrincipalPointY(), 0.0);
    }

    /** Verifies that {@code setPrincipalPointY} returns the same instance and updates the value. */
    @Test
    void setPrincipalPointY_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPrincipalPointY(NEW_PRINCIPAL_POINT_Y));

        // check correctness
        assertEquals(NEW_PRINCIPAL_POINT_Y, cfg.getPrincipalPointY(), 0.0);
    }

    /** Verifies the default value returned by {@code getInitialCamerasCorrectorType}. */
    @Test
    void getInitialCamerasCorrectorType_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_CORRECTOR_TYPE,
                cfg.getInitialCamerasCorrectorType());
    }

    /** Verifies that {@code setInitialCamerasCorrectorType} returns the same instance and updates the value. */
    @Test
    void setInitialCamerasCorrectorType_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setInitialCamerasCorrectorType(CorrectorType.GOLD_STANDARD));

        // check correctness
        assertEquals(CorrectorType.GOLD_STANDARD, cfg.getInitialCamerasCorrectorType());
    }

    /** Verifies the default value returned by {@code getInitialCamerasMarkValidTriangulatedPoints}. */
    @Test
    void getInitialCamerasMarkValidTriangulatedPoints_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                cfg.getInitialCamerasMarkValidTriangulatedPoints());
    }

    /**
     * Verifies that {@code setInitialCamerasMarkValidTriangulatedPoints} returns the same instance and updates the
     * value.
     */
    @Test
    void setInitialCamerasMarkValidTriangulatedPoints_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setInitialCamerasMarkValidTriangulatedPoints(false));

        // check correctness
        assertFalse(cfg.getInitialCamerasMarkValidTriangulatedPoints());
    }

    /** Verifies the default value returned by {@code getInitialIntrinsic1}. */
    @Test
    void getInitialIntrinsic1_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertNull(cfg.getInitialIntrinsic1());
    }

    /** Verifies that {@code setInitialIntrinsic1} returns the same instance and updates the value. */
    @Test
    void setInitialIntrinsic1_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        final var intrinsic = new PinholeCameraIntrinsicParameters();
        assertSame(cfg, cfg.setInitialIntrinsic1(intrinsic));

        // check correctness
        assertSame(intrinsic, cfg.getInitialIntrinsic1());
    }

    /** Verifies the default value returned by {@code getInitialIntrinsic2}. */
    @Test
    void getInitialIntrinsic2_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertNull(cfg.getInitialIntrinsic2());
    }

    /** Verifies that {@code setInitialIntrinsic2} returns the same instance and updates the value. */
    @Test
    void setInitialIntrinsic2_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        final var intrinsic = new PinholeCameraIntrinsicParameters();
        assertSame(cfg, cfg.setInitialIntrinsic2(intrinsic));

        // check correctness
        assertSame(intrinsic, cfg.getInitialIntrinsic2());
    }

    /** Verifies the default value returned by {@code isGeneralSceneAllowed}. */
    @Test
    void isGeneralSceneAllowed_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE, cfg.isGeneralSceneAllowed());
    }

    /** Verifies that {@code setGeneralSceneAllowed} returns the same instance and updates the value. */
    @Test
    void setGeneralSceneAllowed_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setGeneralSceneAllowed(
                !TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE));

        // check correctness
        assertEquals(!TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_GENERAL_SCENE,
                cfg.isGeneralSceneAllowed());
    }

    /** Verifies the default value returned by {@code isPlanarSceneAllowed}. */
    @Test
    void isPlanarSceneAllowed_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE, cfg.isPlanarSceneAllowed());
    }

    /** Verifies that {@code setPlanarSceneAllowed} returns the same instance and updates the value. */
    @Test
    void setPlanarSceneAllowed_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarSceneAllowed(
                !TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE));

        // check correctness
        assertEquals(!TwoViewsSparseReconstructorConfiguration.DEFAULT_ALLOW_PLANAR_SCENE, cfg.isPlanarSceneAllowed());
    }

    /** Verifies the default value returned by {@code getRobustPlanarHomographyEstimatorMethod}. */
    @Test
    void getRobustPlanarHomographyEstimatorMethod_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_ROBUST_PLANAR_HOMOGRAPHY_ESTIMATOR_METHOD,
                cfg.getRobustPlanarHomographyEstimatorMethod());
    }

    /**
     * Verifies that {@code setRobustPlanarHomographyEstimatorMethod} returns the same instance and updates the value.
     */
    @Test
    void setRobustPlanarHomographyEstimatorMethod_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setRobustPlanarHomographyEstimatorMethod(RobustEstimatorMethod.RANSAC));

        // check correctness
        assertEquals(RobustEstimatorMethod.RANSAC, cfg.getRobustPlanarHomographyEstimatorMethod());
    }

    /** Verifies the default value returned by {@code isPlanarHomographyRefined}. */
    @Test
    void isPlanarHomographyRefined_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
    }

    /** Verifies that {@code setPlanarHomographyRefined} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyRefined_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyRefined(
                !TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY));

        // check correctness
        assertEquals(!TwoViewsSparseReconstructorConfiguration.DEFAULT_REFINE_PLANAR_HOMOGRAPHY,
                cfg.isPlanarHomographyRefined());
    }

    /** Verifies the default value returned by {@code isPlanarHomographyCovarianceKept}. */
    @Test
    void isPlanarHomographyCovarianceKept_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
    }

    /** Verifies that {@code setPlanarHomographyCovarianceKept} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyCovarianceKept_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyCovarianceKept(
                !TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE));

        // check correctness
        assertEquals(!TwoViewsSparseReconstructorConfiguration.DEFAULT_KEEP_PLANAR_HOMOGRAPHY_COVARIANCE,
                cfg.isPlanarHomographyCovarianceKept());
    }

    /** Verifies the default value returned by {@code getPlanarHomographyConfidence}. */
    @Test
    void getPlanarHomographyConfidence_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_CONFIDENCE,
                cfg.getPlanarHomographyConfidence(), 0.0);
    }

    /** Verifies that {@code setPlanarHomographyConfidence} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyConfidence_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyConfidence(NEW_PLANAR_HOMOGRAPHY_CONFIDENCE));

        // check correctness
        assertEquals(NEW_PLANAR_HOMOGRAPHY_CONFIDENCE, cfg.getPlanarHomographyConfidence(), 0.0);
    }

    /** Verifies the default value returned by {@code getPlanarHomographyMaxIterations}. */
    @Test
    void getPlanarHomographyMaxIterations_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_MAX_ITERATIONS,
                cfg.getPlanarHomographyMaxIterations());
    }

    /** Verifies that {@code setPlanarHomographyMaxIterations} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyMaxIterations_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyMaxIterations(NEW_PLANAR_HOMOGRAPHY_MAX_ITERATIONS));

        // check correctness
        assertEquals(NEW_PLANAR_HOMOGRAPHY_MAX_ITERATIONS, cfg.getPlanarHomographyMaxIterations());
    }

    /** Verifies the default value returned by {@code getPlanarHomographyThreshold}. */
    @Test
    void getPlanarHomographyThreshold_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_THRESHOLD,
                cfg.getPlanarHomographyThreshold(), 0.0);
    }

    /** Verifies that {@code setPlanarHomographyThreshold} returns the same instance and updates the value. */
    @Test
    void setPlanarHomographyThreshold_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyThreshold(NEW_PLANAR_HOMOGRAPHY_THRESHOLD));

        // check correctness
        assertEquals(NEW_PLANAR_HOMOGRAPHY_THRESHOLD, cfg.getPlanarHomographyThreshold(), 0.0);
    }

    /** Verifies the default value returned by {@code getPlanarHomographyComputeAndKeepInliers}. */
    @Test
    void getPlanarHomographyComputeAndKeepInliers_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
    }

    /**
     * Verifies that {@code setPlanarHomographyComputeAndKeepInliers} returns the same instance and updates the value.
     */
    @Test
    void setPlanarHomographyComputeAndKeepInliers_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyComputeAndKeepInliers(
                !TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS));

        // check correctness
        assertEquals(!TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_INLIERS,
                cfg.getPlanarHomographyComputeAndKeepInliers());
    }

    /** Verifies the default value returned by {@code getPlanarHomographyComputeAndKeepResiduals}. */
    @Test
    void getPlanarHomographyComputeAndKeepResiduals_whenDefault_returnsDefaultValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                cfg.getPlanarHomographyComputeAndKeepResiduals());
    }

    /**
     * Verifies that {@code setPlanarHomographyComputeAndKeepResiduals} returns the same instance and updates the
     * value.
     */
    @Test
    void setPlanarHomographyComputeAndKeepResiduals_whenValid_updatesValue() {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setPlanarHomographyComputeAndKeepResiduals(
                !TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS));

        // check correctness
        assertEquals(TwoViewsSparseReconstructorConfiguration.DEFAULT_PLANAR_HOMOGRAPHY_COMPUTE_AND_KEEP_RESIDUALS,
                !cfg.getPlanarHomographyComputeAndKeepResiduals());
    }

    /**
     * Verifies that a configuration with custom values keeps them after being serialized and deserialized.
     *
     * @throws IOException if serialization fails.
     * @throws ClassNotFoundException if deserialization fails.
     */
    @Test
    void deserialize_whenSerializedWithCustomValues_restoresValues() throws IOException, ClassNotFoundException {
        final var cfg1 = new TwoViewsSparseReconstructorConfiguration();

        // set new values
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
        cfg1.setRobustPlanarHomographyEstimatorMethod(RobustEstimatorMethod.MSAC);
        cfg1.setPlanarHomographyRefined(false);
        cfg1.setPlanarHomographyCovarianceKept(true);
        cfg1.setPlanarHomographyConfidence(SERIALIZED_PLANAR_HOMOGRAPHY_CONFIDENCE);
        cfg1.setPlanarHomographyMaxIterations(SERIALIZED_PLANAR_HOMOGRAPHY_MAX_ITERATIONS);
        cfg1.setPlanarHomographyThreshold(SERIALIZED_PLANAR_HOMOGRAPHY_THRESHOLD);
        cfg1.setPlanarHomographyComputeAndKeepInliers(false);
        cfg1.setPlanarHomographyComputeAndKeepResiduals(false);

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
        assertEquals(RobustEstimatorMethod.MSAC, cfg1.getRobustPlanarHomographyEstimatorMethod());
        assertFalse(cfg1.isPlanarHomographyRefined());
        assertTrue(cfg1.isPlanarHomographyCovarianceKept());
        assertEquals(SERIALIZED_PLANAR_HOMOGRAPHY_CONFIDENCE, cfg1.getPlanarHomographyConfidence(), 0.0);
        assertEquals(SERIALIZED_PLANAR_HOMOGRAPHY_MAX_ITERATIONS, cfg1.getPlanarHomographyMaxIterations());
        assertEquals(SERIALIZED_PLANAR_HOMOGRAPHY_THRESHOLD, cfg1.getPlanarHomographyThreshold(), 0.0);
        assertFalse(cfg1.getPlanarHomographyComputeAndKeepInliers());
        assertFalse(cfg1.getPlanarHomographyComputeAndKeepResiduals());

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(cfg1);
        final var cfg2 = SerializationHelper.<TwoViewsSparseReconstructorConfiguration>deserialize(bytes);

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
        //noinspection EqualsWithItself
        assertEquals(cfg1.getInitialCamerasCorrectorType(), cfg1.getInitialCamerasCorrectorType());
        assertEquals(cfg1.getInitialCamerasMarkValidTriangulatedPoints(),
                cfg2.getInitialCamerasMarkValidTriangulatedPoints());
        assertEquals(cfg1.getInitialIntrinsic1().getInternalMatrix(), cfg2.getInitialIntrinsic1().getInternalMatrix());
        assertEquals(cfg1.getInitialIntrinsic2().getInternalMatrix(), cfg2.getInitialIntrinsic2().getInternalMatrix());
        assertEquals(cfg1.isGeneralSceneAllowed(), cfg2.isGeneralSceneAllowed());
        assertEquals(cfg1.isPlanarSceneAllowed(), cfg2.isPlanarSceneAllowed());
        assertEquals(cfg1.getRobustPlanarHomographyEstimatorMethod(), cfg2.getRobustPlanarHomographyEstimatorMethod());
        assertEquals(cfg1.isPlanarHomographyRefined(), cfg2.isPlanarHomographyRefined());
        assertEquals(cfg1.isPlanarHomographyCovarianceKept(), cfg2.isPlanarHomographyCovarianceKept());
        assertEquals(cfg1.getPlanarHomographyConfidence(), cfg2.getPlanarHomographyConfidence(), 0.0);
        assertEquals(cfg1.getPlanarHomographyMaxIterations(), cfg2.getPlanarHomographyMaxIterations());
        assertEquals(cfg1.getPlanarHomographyThreshold(), cfg2.getPlanarHomographyThreshold(), 0.0);
        assertEquals(cfg1.getPlanarHomographyComputeAndKeepInliers(), cfg2.getPlanarHomographyComputeAndKeepInliers());
        assertEquals(cfg1.getPlanarHomographyComputeAndKeepResiduals(),
                cfg2.getPlanarHomographyComputeAndKeepResiduals());
    }

    /**
     * Verifies that the copy constructor creates another configuration having the same values in every field.
     */
    @Test
    void constructor_whenCopy_copiesEveryField() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();

        final var result = new TwoViewsSparseReconstructorConfiguration(cfg);

        assertNotSame(cfg, result);
        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
    }

    /**
     * Verifies that copying a configuration having default values keeps them, including null ones.
     */
    @Test
    void constructor_whenCopyOfDefaultConfiguration_keepsDefaultValues() throws IllegalAccessException {
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        final var result = new TwoViewsSparseReconstructorConfiguration(cfg);

        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
    }

    /**
     * Verifies that the copy constructor throws when no configuration is provided.
     */
    @Test
    void constructor_whenCopyIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new TwoViewsSparseReconstructorConfiguration(null));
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
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

        cfg.copyFrom(source);

        ReconstructorConfigurationCopyHelper.assertSameState(source, cfg);
        ReconstructorConfigurationCopyHelper.assertNestedObjectsNotShared(source, cfg);
    }

    /**
     * Verifies that copyFrom also replaces values with default and null ones.
     */
    @Test
    void copyFrom_whenSourceHasDefaultValues_restoresDefaultValues() throws IllegalAccessException {
        final var source = new TwoViewsSparseReconstructorConfiguration();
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
        final var cfg = new TwoViewsSparseReconstructorConfiguration();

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
        final var other = mock(TwoViewsSparseReconstructorConfiguration.class,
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
        final var result = new TwoViewsSparseReconstructorConfiguration();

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
    private static TwoViewsSparseReconstructorConfiguration createWithNonDefaultValues() throws IllegalAccessException {
        return ReconstructorConfigurationCopyHelper.setNonDefaultValues(
                new TwoViewsSparseReconstructorConfiguration());
    }
}
