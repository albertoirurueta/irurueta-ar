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

/** Tests for {@link KnownBaselineTwoViewsSparseReconstructorConfiguration}. */
class KnownBaselineTwoViewsSparseReconstructorConfigurationTest {

    /** Value assigned to the baseline by its setter test. */
    private static final double NEW_BASELINE = 15.0;

    /** Value of the fundamental matrix confidence of the serialized configuration. */
    private static final double SERIALIZED_FUNDAMENTAL_MATRIX_CONFIDENCE = 0.8;

    /** Value of the fundamental matrix max iterations of the serialized configuration. */
    private static final int SERIALIZED_FUNDAMENTAL_MATRIX_MAX_ITERATIONS = 500;

    /** Value of the initial cameras aspect ratio of the serialized configuration. */
    private static final double SERIALIZED_INITIAL_CAMERAS_ASPECT_RATIO = 0.9;

    /** Value of the principal point x of the serialized configuration. */
    private static final double SERIALIZED_PRINCIPAL_POINT_X = 0.1;

    /** Value of the principal point y of the serialized configuration. */
    private static final double SERIALIZED_PRINCIPAL_POINT_Y = -0.1;

    /** Value of the planar homography confidence of the serialized configuration. */
    private static final double SERIALIZED_PLANAR_HOMOGRAPHY_CONFIDENCE = 0.8;

    /** Value of the planar homography max iterations of the serialized configuration. */
    private static final int SERIALIZED_PLANAR_HOMOGRAPHY_MAX_ITERATIONS = 500;

    /** Value of the planar homography threshold of the serialized configuration. */
    private static final double SERIALIZED_PLANAR_HOMOGRAPHY_THRESHOLD = 1e-3;

    /** Value of the baseline of the serialized configuration. */
    private static final double SERIALIZED_BASELINE = 0.5;

    /** Verifies the values set by the constructor without arguments. */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var cfg = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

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
        assertEquals(KnownBaselineTwoViewsSparseReconstructorConfiguration.DEFAULT_BASELINE, cfg.getBaseline(),
                0.0);
    }

    /** Verifies the values of the instance created by the factory method. */
    @Test
    void make_whenCalled_returnsInstanceWithDefaultValues() {
        final var cfg = KnownBaselineTwoViewsSparseReconstructorConfiguration.make();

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
        assertEquals(KnownBaselineTwoViewsSparseReconstructorConfiguration.DEFAULT_BASELINE, cfg.getBaseline(),
                0.0);
    }

    /** Verifies the default value returned by {@code getBaseline}. */
    @Test
    void getBaseline_whenDefault_returnsDefaultValue() {
        final var cfg = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        // check default value
        assertEquals(KnownBaselineTwoViewsSparseReconstructorConfiguration.DEFAULT_BASELINE, cfg.getBaseline(),
                0.0);
    }

    /** Verifies that {@code setBaseline} returns the same instance and updates the value. */
    @Test
    void setBaseline_whenValid_updatesValue() {
        final var cfg = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        // set new value
        assertSame(cfg, cfg.setBaseline(NEW_BASELINE));

        // check correctness
        assertEquals(NEW_BASELINE, cfg.getBaseline(), 0.0);
    }

    /**
     * Verifies that a configuration with custom values keeps them after being serialized and deserialized.
     *
     * @throws IOException if serialization fails.
     * @throws ClassNotFoundException if deserialization fails.
     */
    @Test
    void deserialize_whenSerializedWithCustomValues_restoresValues() throws IOException, ClassNotFoundException {
        final var cfg1 = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        // set new values
        cfg1.setNonRobustFundamentalMatrixEstimatorMethod(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM);
        cfg1.setRobustFundamentalMatrixEstimatorMethod(RobustEstimatorMethod.RANSAC);
        cfg1.setFundamentalMatrixRefined(true);
        cfg1.setFundamentalMatrixCovarianceKept(true);
        cfg1.setFundamentalMatrixConfidence(SERIALIZED_FUNDAMENTAL_MATRIX_CONFIDENCE);
        cfg1.setFundamentalMatrixMaxIterations(SERIALIZED_FUNDAMENTAL_MATRIX_MAX_ITERATIONS);
        cfg1.setFundamentalMatrixThreshold(1.0);
        cfg1.setFundamentalMatrixComputeAndKeepInliers(false);
        cfg1.setFundamentalMatrixComputeAndKeepResiduals(false);
        cfg1.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC);
        cfg1.setDaqUseHomogeneousPointTriangulator(false);
        cfg1.setInitialCamerasAspectRatio(SERIALIZED_INITIAL_CAMERAS_ASPECT_RATIO);
        cfg1.setPrincipalPointX(SERIALIZED_PRINCIPAL_POINT_X);
        cfg1.setPrincipalPointY(SERIALIZED_PRINCIPAL_POINT_Y);
        cfg1.setInitialCamerasCorrectorType(CorrectorType.GOLD_STANDARD);
        cfg1.setInitialCamerasMarkValidTriangulatedPoints(false);
        final var intrinsic1a = new PinholeCameraIntrinsicParameters();
        cfg1.setInitialIntrinsic1(intrinsic1a);
        final var intrinsic1b = new PinholeCameraIntrinsicParameters();
        cfg1.setInitialIntrinsic2(intrinsic1b);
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
        cfg1.setPlanarHomographyComputeAndKeepResiduals(false);
        cfg1.setBaseline(SERIALIZED_BASELINE);

        // check
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                cfg1.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(RobustEstimatorMethod.RANSAC, cfg1.getRobustFundamentalMatrixEstimatorMethod());
        assertTrue(cfg1.isFundamentalMatrixRefined());
        assertTrue(cfg1.isFundamentalMatrixCovarianceKept());
        assertEquals(SERIALIZED_FUNDAMENTAL_MATRIX_CONFIDENCE, cfg1.getFundamentalMatrixConfidence(), 0.0);
        assertEquals(SERIALIZED_FUNDAMENTAL_MATRIX_MAX_ITERATIONS, cfg1.getFundamentalMatrixMaxIterations());
        assertEquals(1.0, cfg1.getFundamentalMatrixThreshold(), 0.0);
        assertFalse(cfg1.getFundamentalMatrixComputeAndKeepInliers());
        assertFalse(cfg1.getFundamentalMatrixComputeAndKeepResiduals());
        assertEquals(InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC, cfg1.getInitialCamerasEstimatorMethod());
        assertFalse(cfg1.getDaqUseHomogeneousPointTriangulator());
        assertEquals(SERIALIZED_INITIAL_CAMERAS_ASPECT_RATIO, cfg1.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(SERIALIZED_PRINCIPAL_POINT_X, cfg1.getPrincipalPointX(), 0.0);
        assertEquals(SERIALIZED_PRINCIPAL_POINT_Y, cfg1.getPrincipalPointY(), 0.0);
        assertFalse(cfg1.getInitialCamerasMarkValidTriangulatedPoints());
        assertSame(intrinsic1a, cfg1.getInitialIntrinsic1());
        assertSame(intrinsic1b, cfg1.getInitialIntrinsic2());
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
        assertFalse(cfg1.getPlanarHomographyComputeAndKeepResiduals());
        assertEquals(SERIALIZED_BASELINE, cfg1.getBaseline(), 0.0);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(cfg1);
        final var cfg2 = SerializationHelper.<KnownBaselineTwoViewsSparseReconstructorConfiguration>deserialize(bytes);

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
        assertEquals(cfg1.getPlanarHomographyComputeAndKeepResiduals(),
                cfg2.getPlanarHomographyComputeAndKeepResiduals());
        assertEquals(cfg1.getBaseline(), cfg2.getBaseline(), 0.0);
    }

    /**
     * Verifies that the copy constructor creates another configuration having the same values in every field.
     */
    @Test
    void constructor_whenCopy_copiesEveryField() throws IllegalAccessException {
        final var cfg = createWithNonDefaultValues();

        final var result = new KnownBaselineTwoViewsSparseReconstructorConfiguration(cfg);

        assertNotSame(cfg, result);
        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
    }

    /**
     * Verifies that copying a configuration having default values keeps them, including null ones.
     */
    @Test
    void constructor_whenCopyOfDefaultConfiguration_keepsDefaultValues() throws IllegalAccessException {
        final var cfg = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        final var result = new KnownBaselineTwoViewsSparseReconstructorConfiguration(cfg);

        ReconstructorConfigurationCopyHelper.assertSameState(cfg, result);
    }

    /**
     * Verifies that the copy constructor throws when no configuration is provided.
     */
    @Test
    void constructor_whenCopyIsNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new KnownBaselineTwoViewsSparseReconstructorConfiguration(null));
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
        final var cfg = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

        cfg.copyFrom(source);

        ReconstructorConfigurationCopyHelper.assertSameState(source, cfg);
        ReconstructorConfigurationCopyHelper.assertNestedObjectsNotShared(source, cfg);
    }

    /**
     * Verifies that copyFrom also replaces values with default and null ones.
     */
    @Test
    void copyFrom_whenSourceHasDefaultValues_restoresDefaultValues() throws IllegalAccessException {
        final var source = new KnownBaselineTwoViewsSparseReconstructorConfiguration();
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
        final var cfg = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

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
        final var other = mock(KnownBaselineTwoViewsSparseReconstructorConfiguration.class,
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
        final var result = new KnownBaselineTwoViewsSparseReconstructorConfiguration();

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
    private static KnownBaselineTwoViewsSparseReconstructorConfiguration createWithNonDefaultValues()
            throws IllegalAccessException {
        return ReconstructorConfigurationCopyHelper.setNonDefaultValues(
                new KnownBaselineTwoViewsSparseReconstructorConfiguration());
    }
}
