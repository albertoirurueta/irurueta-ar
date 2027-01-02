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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.estimators.EPnPPointCorrespondencePinholeCameraEstimator;
import com.irurueta.geometry.estimators.PROSACEPnPPointCorrespondencePinholeCameraRobustEstimator;
import com.irurueta.geometry.estimators.PinholeCameraRobustEstimator;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.io.IOException;
import java.io.ObjectInputStream;
import java.io.Serial;

/**
 * Base class containing configuration for a sparse re-constructor supporting multiple views.
 *
 * @param <T> an actual implementation of a configuration class.
 */
public abstract class BaseSparseReconstructorConfiguration<T extends BaseSparseReconstructorConfiguration<T>>
        extends InitialCamerasReconstructorConfiguration<T> {

    /**
     * Default value indicating that additional cameras intrinsics are estimated using the
     * Dual Absolute Quadric (DAQ).
     */
    public static final boolean DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS = true;

    /**
     * Default value indicating that additional cameras intrinsics are estimated using
     * the Dual Image of Absolute Conic (DIAC).
     */
    public static final boolean DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS = false;

    /**
     * Default skewness for additional cameras when UPnP (Uncalibrated Perspective-n-Point)
     * method is used for additional cameras estimation and neither Dual Image of Absolute
     * Conic (DIAC) or Dual Absolute Quadric (DAQ) are estimated to find intrinsic
     * parameters when adding new cameras.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_SKEWNESS = 0.0;

    /**
     * Default horizontal coordinate of principal point for additional cameras when
     * UPnP (Uncalibrated Perspective-n-Point) method is used for additional cameras
     * estimation and neither Dual Image of Absolute Conic (DIAC) or Dual Absolute
     * Quadric (DAQ) are estimated to find intrinsic parameters when adding new
     * cameras.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT = 0.0;

    /**
     * Default vertical coordinate of principal point for additional cameras when
     * UPnP (Uncalibrated Perspective-n-Point) method is used for additional cameras
     * estimation and neither Dual Image of Absolute Conic (DIAC) or Dual Absolute
     * Quadric (DAQ) are estimated to find intrinsic parameters when adding new
     * cameras.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT = 0.0;

    /**
     * Default aspect ratio for additional cameras.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_ASPECT_RATIO = 1.0;

    /**
     * Indicates that by default EPnP (Efficient Perspective-n-Point) method is NOT
     * used for additional cameras' estimation.
     */
    public static final boolean DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION = false;

    /**
     * Indicates that by default UPnP (Uncalibrated Perspective-n-Point) method is
     * used for additional cameras' estimation.
     */
    public static final boolean DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION = true;

    /**
     * Default robust method to estimate additional cameras.
     */
    public static final RobustEstimatorMethod DEFAULT_ADDITIONAL_CAMERAS_ROBUST_ESTIMATION_METHOD =
            RobustEstimatorMethod.PROSAC;

    /**
     * Default value indicating that planar configuration is allowed for additional
     * cameras estimation using either EPnP or UPnP.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_ALLOW_PLANAR_CONFIGURATION =
            EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_CONFIGURATION_ALLOWED;

    /**
     * Default value indicating that dimension 2 null-space is allowed while estimating
     * additional cameras using either EPnP or UPnP.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_ALLOW_NULLSPACE_DIMENSION2 =
            EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION2_ALLOWED;

    /**
     * Default value indicating that dimension 3 null-space is allowed while estimating
     * additional cameras using EPnP.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_ALLOW_NULLSPACE_DIMENSION3 =
            EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_NULLSPACE_DIMENSION3_ALLOWED;

    /**
     * Default threshold to determine whether 3D matched points to estimate additional
     * cameras are in a planar configuration.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD =
            EPnPPointCorrespondencePinholeCameraEstimator.DEFAULT_PLANAR_THRESHOLD;

    /**
     * Default value indicating that additional cameras are refined to minimize overall
     * projection error among all found inliers.
     */
    public static final boolean DEFAULT_REFINE_ADDITIONAL_CAMERAS = PinholeCameraRobustEstimator.DEFAULT_REFINE_RESULT;

    /**
     * Default value indicating that the covariance of every additional camera is kept.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS = true;

    /**
     * Default value indicating that the covariance of reconstructed points is kept.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE_POINTS = true;

    /**
     * Default value indicating that the covariance of the initial cameras is kept.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE_INITIAL_CAMERAS = true;

    /**
     * Default value indicating that fast refinement is used for additional cameras'
     * estimation.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT = true;

    /**
     * Default confidence of estimated additional cameras, which is 99%. This means
     * that with a probability of 99% estimation will be accurate because chosen
     * sub-samples will be inliers.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_CONFIDENCE = PinholeCameraRobustEstimator.DEFAULT_CONFIDENCE;

    /**
     * Default maximum allowed number of iterations for additional cameras estimation.
     */
    public static final int DEFAULT_ADDITIONAL_CAMERAS_MAX_ITERATIONS =
            PinholeCameraRobustEstimator.DEFAULT_MAX_ITERATIONS;

    /**
     * Default threshold to determine whether samples for robust pinhole camera estimation are
     * inliers or not.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_THRESHOLD =
            PROSACEPnPPointCorrespondencePinholeCameraRobustEstimator.DEFAULT_THRESHOLD;

    /**
     * Default value indicating that inlier data is kept after additional camera estimation.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS = true;

    /**
     * Default value indicating that residual data is kept after additional camera estimation.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS = true;

    /**
     * Default value indicating that skewness is not suggested during additional cameras'
     * estimation.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_SKEWNESS_VALUE_ENABLED =
            PinholeCameraRobustEstimator.DEFAULT_SUGGEST_SKEWNESS_VALUE_ENABLED;

    /**
     * Default value of skewness to be suggested when suggestion is enabled during
     * additional cameras' estimation.
     * By default, suggested skewness is zero.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE =
            PinholeCameraRobustEstimator.DEFAULT_SUGGESTED_SKEWNESS_VALUE;

    /**
     * Default value indicating whether horizontal focal length value is suggested or not
     * during additional cameras' estimation. By default, this is disabled.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED =
            PinholeCameraRobustEstimator.DEFAULT_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED;

    /**
     * Default value indicating whether vertical focal length value is suggested or not
     * during additional cameras' estimation. By default, this is disabled.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED =
            PinholeCameraRobustEstimator.DEFAULT_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED;

    /**
     * Default value indicating whether aspect ratio is suggested or not. By default, this is
     * disabled.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_ASPECT_RATIO_ENABLED =
            PinholeCameraRobustEstimator.DEFAULT_SUGGEST_ASPECT_RATIO_ENABLED;

    /**
     * Default value of aspect ratio to be suggested when suggestion is enabled.
     * By default, suggested aspect ratio is 1.0, although also -1.0 is a typical value
     * when vertical coordinates increase downwards.
     */
    public static final double DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE =
            PinholeCameraRobustEstimator.DEFAULT_SUGGESTED_ASPECT_RATIO_VALUE;

    /**
     * Default value indicating whether principal point is suggested or not. By default,
     * this is disabled.
     */
    public static final boolean DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_PRINCIPAL_POINT_ENABLED =
            PinholeCameraRobustEstimator.DEFAULT_SUGGEST_PRINCIPAL_POINT_ENABLED;

    /**
     * Indicates that an homogeneous point triangulator will be used by default.
     */
    public static final boolean DEFAULT_USE_HOMOGENEOUS_POINT_TRIANGULATOR =
            RobustSinglePoint3DTriangulator.DEFAULT_USE_HOMOGENEOUS_SOLUTION;

    /**
     * Default robust point triangulator method.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_POINT_TRIANGULATOR_METHOD =
            RobustSinglePoint3DTriangulator.DEFAULT_ROBUST_METHOD;

    /**
     * Default confidence of robustly triangulated points. By default, this is 99%.
     */
    public static final double DEFAULT_POINT_TRIANGULATOR_CONFIDENCE =
            RobustSinglePoint3DTriangulator.DEFAULT_CONFIDENCE;

    /**
     * Default maximum number of iterations to make while robustly estimating
     * triangulated points. By default, this is 5000 iterations.
     */
    public static final int DEFAULT_POINT_TRIANGULATOR_MAX_ITERATIONS =
            RobustSinglePoint3DTriangulator.DEFAULT_MAX_ITERATIONS;

    /**
     * Default threshold to determine whether samples for robust point triangulator are
     * inliers or not.
     */
    public static final double DEFAULT_POINT_TRIANGULATOR_THRESHOLD =
            PROSACRobustSinglePoint3DTriangulator.DEFAULT_THRESHOLD;

    /**
     * Default value indicating that no local bundle adjustment is run after adding a view.
     */
    public static final boolean DEFAULT_LOCAL_ADJUSTMENT_ENABLED = false;

    /**
     * Default number of the most recent views whose cameras are refined by a local bundle adjustment.
     */
    public static final int DEFAULT_LOCAL_ADJUSTMENT_VIEWS = 5;

    /**
     * Default value indicating that no final bundle adjustment is run once there are no more views.
     */
    public static final boolean DEFAULT_FINAL_ADJUSTMENT_ENABLED = false;

    /**
     * Default maximum number of consecutive rejected views before tracking is considered lost. Number of views, 1
     * or greater. Integer.MAX_VALUE disables this setting.
     */
    public static final int DEFAULT_MAX_CONSECUTIVE_REJECTED_VIEWS = Integer.MAX_VALUE;

    /**
     * Default minimum number of inliers required to accept the camera of an additional view. Number of inliers, 0
     * or greater. 0 disables this setting.
     */
    public static final int DEFAULT_MIN_ADDITIONAL_CAMERA_INLIERS = 0;

    /**
     * Default minimum ratio of inliers over matches required to accept the camera of an additional view. Ratio
     * without units, from 0 to 1. 0 disables this setting.
     */
    public static final double DEFAULT_MIN_ADDITIONAL_CAMERA_INLIER_RATIO = 0.0;

    /**
     * Default maximum median reprojection error allowed to accept the camera of an additional view. Distance in
     * pixels, greater than 0. Double.POSITIVE_INFINITY disables this setting.
     */
    public static final double DEFAULT_MAX_ADDITIONAL_CAMERA_MEDIAN_REPROJECTION_ERROR = Double.POSITIVE_INFINITY;

    /**
     * Default minimum number of points required to accept an additional view. Number of points, 0 or greater. 0
     * disables this setting.
     */
    public static final int DEFAULT_MIN_ADDITIONAL_VIEW_POINTS = 0;

    /**
     * Default value indicating that the result of a bundle adjustment that did not converge is not discarded.
     * false disables this setting.
     */
    public static final boolean DEFAULT_NON_CONVERGED_ADJUSTMENT_DISCARDED = false;

    /**
     * Default maximum time that a local bundle adjustment can take. Time in milliseconds, 1 or greater.
     * Integer.MAX_VALUE disables this setting.
     */
    public static final int DEFAULT_MAX_LOCAL_ADJUSTMENT_MILLISECONDS = Integer.MAX_VALUE;

    /**
     * Default maximum time that a final bundle adjustment can take. Time in milliseconds, 1 or greater.
     * Integer.MAX_VALUE disables this setting.
     */
    public static final int DEFAULT_MAX_FINAL_ADJUSTMENT_MILLISECONDS = Integer.MAX_VALUE;

    /**
     * Default maximum number of consecutive failed local bundle adjustments before the last view is withdrawn.
     * Number of adjustments, 1 or greater. Integer.MAX_VALUE disables this setting.
     */
    public static final int DEFAULT_MAX_CONSECUTIVE_FAILED_LOCAL_ADJUSTMENTS = Integer.MAX_VALUE;

    /**
     * Default minimum median triangulation angle required to accept the initial pair of views. Angle in radians,
     * from 0 to pi/2. 0 disables this setting.
     */
    public static final double DEFAULT_MIN_INITIAL_TRIANGULATION_ANGLE = 0.0;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = -6342708750518706796L;

    /**
     * Minimum number of views of a local bundle adjustment.
     */
    private static final int MIN_LOCAL_ADJUSTMENT_VIEWS = 2;

    /**
     * Minimum value of the settings that count at least one element.
     */
    private static final int MIN_POSITIVE_COUNT = 1;

    /**
     * Maximum value of a ratio.
     */
    private static final double MAX_RATIO = 1.0;

    /**
     * Maximum value of a triangulation angle, in radians.
     */
    private static final double MAX_TRIANGULATION_ANGLE = Math.PI / 2.0;

    /**
     * Indicates that additional cameras intrinsics are estimated using the Dual Absolute
     * Quadric (DAQ).
     */
    private boolean useDAQForAdditionalCamerasIntrinsics = DEFAULT_USE_DAQ_FOR_ADDITIONAL_CAMERAS_INTRINSICS;

    /**
     * Indicates that additional cameras intrinsics are estimated using the Dual Image of Absolute
     * Conic (DIAC).
     */
    private boolean useDIACForAdditionalCamerasIntrinsics = DEFAULT_USE_DIAC_FOR_ADDITIONAL_CAMERAS_INTRINSICS;

    /**
     * Intrinsic parameters to use for additional cameras estimation when neither
     * Dual Image of Absolute Conic (DIAC) nor Dual Absolute Quadric (DAQ) are used
     * for intrinsic parameters' estimation.
     */
    private PinholeCameraIntrinsicParameters additionalCamerasIntrinsics;

    /**
     * Skewness for additional cameras when UPnP (Uncalibrated Perspective-n-Point) method
     * is used for additional cameras' estimation.
     */
    private double additionalCamerasSkewness = DEFAULT_ADDITIONAL_CAMERAS_SKEWNESS;

    /**
     * Horizontal coordinate of principal point for additional cameras when UPnP
     * (Uncalibrated Perspective-n-Point) method is used for additional cameras estimation
     * and neither Dual Image of Absolute Conic (DIAC) or Dual Absolute Quadric (DAQ) are
     * estimated to find intrinsic parameters when adding new cameras.
     */
    private double additionalCamerasHorizontalPrincipalPoint = DEFAULT_ADDITIONAL_CAMERAS_HORIZONTAL_PRINCIPAL_POINT;

    /**
     * Vertical coordinate of principal point for additional cameras when UPnP (Uncalibrated
     * Perspective-n-Point) method is used for additional cameras estimation and neither Dual
     * Image of Absolute Conic (DIAC) nor Dual Absolute Quadric (DAQ) are estimated to find
     * intrinsic parameters when adding new cameras.
     */
    private double additionalCamerasVerticalPrincipalPoint = DEFAULT_ADDITIONAL_CAMERAS_VERTICAL_PRINCIPAL_POINT;

    /**
     * Aspect ratio for additional cameras.
     */
    private double additionalCamerasAspectRatio = DEFAULT_ADDITIONAL_CAMERAS_ASPECT_RATIO;

    /**
     * Indicates whether EPnP (Efficient Perspective-n-Point) method is used for additional
     * cameras' estimation. Either EPnP or UPnP must be used for additional cameras'
     * estimation.
     */
    private boolean useEPnPForAdditionalCamerasEstimation = DEFAULT_USE_EPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION;

    /**
     * Indicates whether UPnP (Uncalibrated Perspective-n-Point) method is used for
     * additional cameras' estimation. Either EPnP or UPnP must be used for additional
     * cameras' estimation.
     */
    private boolean useUPnPForAdditionalCamerasEstimation = DEFAULT_USE_UPNP_FOR_ADDITIONAL_CAMERAS_ESTIMATION;

    /**
     * Robust method to estimate additional cameras.
     */
    private RobustEstimatorMethod additionalCamerasRobustEstimationMethod =
            DEFAULT_ADDITIONAL_CAMERAS_ROBUST_ESTIMATION_METHOD;

    /**
     * Indicates whether planar configuration is allowed for additional cameras
     * estimation using either EPnP or UPnP.
     */
    private boolean additionalCamerasAllowPlanarConfiguration = DEFAULT_ADDITIONAL_CAMERAS_ALLOW_PLANAR_CONFIGURATION;

    /**
     * Indicates whether dimension 2 null-space is allowed while estimating additional
     * cameras using either EPnP or UPnP.
     */
    private boolean additionalCamerasAllowNullspaceDimension2 = DEFAULT_ADDITIONAL_CAMERAS_ALLOW_NULLSPACE_DIMENSION2;

    /**
     * Indicates whether dimension 3 null-space is allowed while estimating additional
     * cameras using EPnP.
     */
    private boolean additionalCamerasAllowNullspaceDimension3 = DEFAULT_ADDITIONAL_CAMERAS_ALLOW_NULLSPACE_DIMENSION3;

    /**
     * Threshold to determine whether 3D matched points to estimate additional cameras
     * are in a planar configuration.
     */
    private double additionalCamerasPlanarThreshold = DEFAULT_ADDITIONAL_CAMERAS_PLANAR_THRESHOLD;

    /**
     * Indicates whether additional cameras are refined to minimize overall projection
     * error among all found inliers.
     */
    private boolean refineAdditionalCameras = DEFAULT_REFINE_ADDITIONAL_CAMERAS;

    /**
     * Indicates whether the covariance of every additional camera is kept.
     */
    private boolean keepCovarianceAdditionalCameras = DEFAULT_KEEP_COVARIANCE_ADDITIONAL_CAMERAS;

    /**
     * Indicates whether the covariance of reconstructed points is kept.
     */
    private boolean keepCovariancePoints = DEFAULT_KEEP_COVARIANCE_POINTS;

    /**
     * Indicates whether the covariance of the initial cameras is kept.
     */
    private boolean keepCovarianceInitialCameras = DEFAULT_KEEP_COVARIANCE_INITIAL_CAMERAS;

    /**
     * Value indicating whether fast refinement is used for additional cameras' estimation.
     */
    private boolean additionalCamerasUseFastRefinement = DEFAULT_ADDITIONAL_CAMERAS_USE_FAST_REFINEMENT;

    /**
     * Confidence of estimated additional cameras.
     */
    private double additionalCamerasConfidence = DEFAULT_ADDITIONAL_CAMERAS_CONFIDENCE;

    /**
     * Maximum allowed number of iterations for additional cameras estimation.
     */
    private int additionalCamerasMaxIterations = DEFAULT_ADDITIONAL_CAMERAS_MAX_ITERATIONS;

    /**
     * Threshold to determine whether samples for robust pinhole camera estimation are inliers or not.
     */
    private double additionalCamerasThreshold = DEFAULT_ADDITIONAL_CAMERAS_THRESHOLD;

    /**
     * Indicates whether inliers must be kept during additional camera estimation.
     */
    private boolean additionalCamerasComputeAndKeepInliers = DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_INLIERS;

    /**
     * Indicates whether residuals must be computed and kept during additional camera estimation.
     */
    private boolean additionalCamerasComputeAndKeepResiduals = DEFAULT_ADDITIONAL_CAMERAS_COMPUTE_AND_KEEP_RESIDUALS;

    /**
     * Value indicating whether skewness is not suggested during additional cameras'
     * estimation.
     */
    private boolean additionalCamerasSuggestSkewnessValueEnabled =
            DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_SKEWNESS_VALUE_ENABLED;

    /**
     * Value of skewness to be suggested when suggestion is enabled during additional
     * cameras' estimation.
     */
    private double additionalCamerasSuggestedSkewnessValue = DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_SKEWNESS_VALUE;

    /**
     * Value indicating whether horizontal focal length value is suggested or not
     * during additional cameras' estimation.
     */
    private boolean additionalCamerasSuggestHorizontalFocalLengthEnabled =
            DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_HORIZONTAL_FOCAL_LENGTH_ENABLED;

    /**
     * Value of suggested horizontal focal length during additional cameras' estimation.
     */
    private double additionalCamerasSuggestedHorizontalFocalLengthValue;

    /**
     * Value indicating whether vertical focal length value is suggested or not
     * during additional cameras' estimation.
     */
    private boolean additionalCamerasSuggestVerticalFocalLengthEnabled =
            DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_VERTICAL_FOCAL_LENGTH_ENABLED;

    /**
     * Value of suggested vertical focal length during additional cameras' estimation.
     */
    private double additionalCamerasSuggestedVerticalFocalLengthValue;

    /**
     * Value indicating whether aspect ratio is suggested or not during
     * additional cameras' estimation.
     */
    private boolean additionalCamerasSuggestAspectRatioEnabled =
            DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_ASPECT_RATIO_ENABLED;

    /**
     * Value of aspect ratio to be suggested when suggestion is enabled during
     * additional cameras' estimation.
     */
    private double additionalCamerasSuggestedAspectRatioValue =
            DEFAULT_ADDITIONAL_CAMERAS_SUGGESTED_ASPECT_RATIO_VALUE;

    /**
     * Value indicating whether principal point is suggested or not during
     * additional cameras' estimation.
     */
    private boolean additionalCamerasSuggestPrincipalPointEnabled =
            DEFAULT_ADDITIONAL_CAMERAS_SUGGEST_PRINCIPAL_POINT_ENABLED;

    /**
     * Value of principal point to be suggested when suggestion is enabled
     * during additional cameras' estimation.
     */
    private InhomogeneousPoint2D additionalCamerasSuggestedPrincipalPointValue;

    /**
     * Indicates whether homogeneous point triangulator must be used or not to
     * estimate 3D points when only two matches are available.
     */
    private boolean useHomogeneousPointTriangulator = DEFAULT_USE_HOMOGENEOUS_POINT_TRIANGULATOR;

    /**
     * Robust method for point triangulation when points are matched in more
     * than two views. {@code null} means that no robust method is used.
     */
    private RobustEstimatorMethod robustPointTriangulatorMethod = DEFAULT_ROBUST_POINT_TRIANGULATOR_METHOD;

    /**
     * Confidence of robustly triangulated points. By default, this is 99%.
     */
    private double pointTriangulatorConfidence = DEFAULT_POINT_TRIANGULATOR_CONFIDENCE;

    /**
     * Maximum number of iterations to make while robustly estimating
     * triangulated points. By default, this is 5000 iterations.
     */
    private int pointTriangulatorMaxIterations = DEFAULT_POINT_TRIANGULATOR_MAX_ITERATIONS;

    /**
     * Threshold to determine whether samples for robust point triangulator are
     * inliers or not. It also decides which samples are outliers: those whose
     * reprojection error exceeds it.
     */
    private double pointTriangulatorThreshold = DEFAULT_POINT_TRIANGULATOR_THRESHOLD;

    /**
     * Indicates whether a local bundle adjustment is run after adding a view.
     */
    private boolean localAdjustmentEnabled = DEFAULT_LOCAL_ADJUSTMENT_ENABLED;

    /**
     * Number of the most recent views whose cameras are refined by a local bundle adjustment.
     */
    private int localAdjustmentViews = DEFAULT_LOCAL_ADJUSTMENT_VIEWS;

    /**
     * Indicates whether a final bundle adjustment is run once there are no more views.
     */
    private boolean finalAdjustmentEnabled = DEFAULT_FINAL_ADJUSTMENT_ENABLED;

    /**
     * Maximum number of consecutive rejected views before tracking is considered lost.
     */
    private int maxConsecutiveRejectedViews = DEFAULT_MAX_CONSECUTIVE_REJECTED_VIEWS;

    /**
     * Minimum number of inliers required to accept the camera of an additional view.
     */
    private int minAdditionalCameraInliers = DEFAULT_MIN_ADDITIONAL_CAMERA_INLIERS;

    /**
     * Minimum ratio of inliers over matches required to accept the camera of an additional view.
     */
    private double minAdditionalCameraInlierRatio = DEFAULT_MIN_ADDITIONAL_CAMERA_INLIER_RATIO;

    /**
     * Maximum median reprojection error allowed to accept the camera of an additional view.
     */
    private double maxAdditionalCameraMedianReprojectionError = DEFAULT_MAX_ADDITIONAL_CAMERA_MEDIAN_REPROJECTION_ERROR;

    /**
     * Minimum number of points required to accept an additional view.
     */
    private int minAdditionalViewPoints = DEFAULT_MIN_ADDITIONAL_VIEW_POINTS;

    /**
     * Whether the result of a bundle adjustment that did not converge is discarded.
     */
    private boolean nonConvergedAdjustmentDiscarded = DEFAULT_NON_CONVERGED_ADJUSTMENT_DISCARDED;

    /**
     * Maximum time that a local bundle adjustment can take.
     */
    private int maxLocalAdjustmentMilliseconds = DEFAULT_MAX_LOCAL_ADJUSTMENT_MILLISECONDS;

    /**
     * Maximum time that a final bundle adjustment can take.
     */
    private int maxFinalAdjustmentMilliseconds = DEFAULT_MAX_FINAL_ADJUSTMENT_MILLISECONDS;

    /**
     * Maximum number of consecutive failed local bundle adjustments before the last view is withdrawn.
     */
    private int maxConsecutiveFailedLocalAdjustments = DEFAULT_MAX_CONSECUTIVE_FAILED_LOCAL_ADJUSTMENTS;

    /**
     * Minimum median triangulation angle required to accept the initial pair of views.
     */
    private double minInitialTriangulationAngle = DEFAULT_MIN_INITIAL_TRIANGULATION_ANGLE;

    /**
     * Constructor.
     */
    protected BaseSparseReconstructorConfiguration() {
    }

    /**
     * Copy constructor. Creates a deep copy of the provided configuration.
     *
     * @param other configuration to be copied.
     * @throws NullPointerException     if the provided configuration is null.
     * @throws IllegalArgumentException if the provided configuration is not of the same concrete class as the
     *                                  instance being created.
     */
    protected BaseSparseReconstructorConfiguration(final T other) {
        super(other);
        final BaseSparseReconstructorConfiguration<T> source = other;
        copyState(other, copyOf(source.additionalCamerasIntrinsics),
                copyOf(source.additionalCamerasSuggestedPrincipalPointValue));
    }

    /**
     * Indicates that additional cameras intrinsics are estimated using the Dual Absolute
     * Quadric (DAQ).
     *
     * @return true if additional cameras intrinsics are estimated using the Dual Absolute
     * Quadric (DAQ), false otherwise.
     */
    public boolean getUseDAQForAdditionalCamerasIntrinsics() {
        return useDAQForAdditionalCamerasIntrinsics;
    }

    /**
     * Specifies whether additional cameras intrinsics are estimated using the Dual Absolute
     * Quadric (DAQ).
     *
     * @param useDAQForAdditionalCamerasIntrinics true if additional cameras intrinsics
     *                                            are estimated using the Dual Absolute
     *                                            Quadric (DAQ), false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setUseDAQForAdditionalCamerasIntrinics(final boolean useDAQForAdditionalCamerasIntrinics) {
        useDAQForAdditionalCamerasIntrinsics = useDAQForAdditionalCamerasIntrinics;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates that additional cameras intrinsics are estimated using the Dual Image of Absolute
     * Conic (DIAC).
     *
     * @return true if additional cameras intrinsics are estimated using the Dual Image of Absolute Conic
     * (DIAC), false otherwise.
     */
    public boolean getUseDIACForAdditionalCamerasIntrinsics() {
        return useDIACForAdditionalCamerasIntrinsics;
    }

    /**
     * Specifies whether additional cameras intrinsics are estimated using the Dual Image of
     * Absolute Conic (DIAC).
     * It is not recommended to enable this setting as it has low accuracy.
     *
     * @param newUseDIACForAdditionalCamerasIntrinsics true if additional cameras intrinsics are
     *                                              estimated using the Dual Image of Absolute
     *                                              Conic (DIAC), false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setUseDIACForAdditionalCamerasIntrinsics(final boolean newUseDIACForAdditionalCamerasIntrinsics) {
        this.useDIACForAdditionalCamerasIntrinsics = newUseDIACForAdditionalCamerasIntrinsics;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets intrinsic parameters to use for additional cameras estimation when neither
     * Dual Image of Absolute Conic (DIAC) nor Dual Absolute Quadric (DAQ) are used for
     * estimation of intrinsic parameters.
     *
     * @return intrinsic parameters to use for additional estimation of cameras.
     */
    public PinholeCameraIntrinsicParameters getAdditionalCamerasIntrinsics() {
        return additionalCamerasIntrinsics;
    }

    /**
     * Sets intrinsic parameters to use for additional cameras estimation when neither
     * Dual Image of Absolute Conic (DIAC) nor Dual Absolute Quadric (DAQ) are used for
     * estimation of intrinsic parameters.
     *
     * @param newAdditionalCamerasIntrinsics intrinsic parameters to use for additional
     *                                    estimation of cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasIntrinsics(final PinholeCameraIntrinsicParameters newAdditionalCamerasIntrinsics) {
        this.additionalCamerasIntrinsics = newAdditionalCamerasIntrinsics;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets skewness for additional cameras when UPnP (Uncalibrated Perspective-n-Point)
     * method is used for additional estimation of cameras.
     *
     * @return skewness for additional cameras when UPnP method is used for additional
     * estimation of cameras.
     */
    public double getAdditionalCamerasSkewness() {
        return additionalCamerasSkewness;
    }

    /**
     * Sets skewness for additional cameras when UPnP (Uncalibrated Perspective-n-Point)
     * method is used for additional estimation of cameras.
     *
     * @param newAdditionalCamerasSkewness skewness for additional cameras when UPnP method is
     *                                  used for additional estimation of cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSkewness(final double newAdditionalCamerasSkewness) {
        this.additionalCamerasSkewness = newAdditionalCamerasSkewness;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets horizontal coordinate of principal point for additional cameras when UPnP
     * (Uncalibrated Perspective-n-Point) method is used for additional cameras
     * estimation and neither Dual Image of Absolute Conic (DIAC) or Dual Absolute
     * Quadric (DAQ) are estimated to find intrinsic parameters when adding new cameras.
     *
     * @return horizontal coordinate of principal point for additional cameras when
     * UPnP method is used for additional cameras estimation and neither DIAC nor DAQ
     * are estimated to find intrinsic parameters when adding new cameras.
     */
    public double getAdditionalCamerasHorizontalPrincipalPoint() {
        return additionalCamerasHorizontalPrincipalPoint;
    }

    /**
     * Sets horizontal coordinate of principal point for additional cameras when UPnP
     * (Uncalibrated Perspective-n-Point) method is used for additional cameras estimation
     * and neither Dual Image of Absolute Conic (DIAC) or Dual Absolute Quadric (DAQ) are
     * estimated to find intrinsic parameters when adding new cameras.
     *
     * @param newAdditionalCamerasHorizontalPrincipalPoint horizontal coordinate of principal point
     *                                                  for additional cameras when UPnP method is
     *                                                  used for additional cameras estimation and
     *                                                  neither DIAC nor DAQ are estimated to find
     *                                                  intrinsic parameters when adding new cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasHorizontalPrincipalPoint(final double newAdditionalCamerasHorizontalPrincipalPoint) {
        this.additionalCamerasHorizontalPrincipalPoint = newAdditionalCamerasHorizontalPrincipalPoint;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets vertical coordinate of principal point for additional cameras when UPnP
     * (Uncalibrated Perspective-n-Point) method is used for additional cameras estimation
     * and neither Dual Image of Absolute Conic (DIAC) or Dual Absolute Quadric (DAQ) are
     * estimated to find intrinsic parameters when adding new cameras.
     *
     * @return vertical coordinate of principal point for additional cameras when UPnP
     * method is used for additional cameras estimation and neither DIAC nor DAQ are
     * estimated to find intrinsic parameters when adding new cameras.
     */
    public double getAdditionalCamerasVerticalPrincipalPoint() {
        return additionalCamerasVerticalPrincipalPoint;
    }

    /**
     * Sets vertical coordinate of principal point for additional cameras when UPnP
     * (Uncalibrated Perspective-n-Point) method is used for additional cameras
     * estimation and neither Dual Image of Absolute Conic (DIAC) or Dual Absolute Quadric
     * (DAQ) are estimated to find intrinsic parameters when adding new cameras.
     *
     * @param newAdditionalCamerasVerticalPrincipalPoint vertical coordinate of principal
     *                                                point for additional cameras when UPnP
     *                                                method is used for additional cameras
     *                                                estimation and neither DIAC nor DAQ
     *                                                are estimated to find intrinsic
     *                                                parameters when adding new cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasVerticalPrincipalPoint(final double newAdditionalCamerasVerticalPrincipalPoint) {
        this.additionalCamerasVerticalPrincipalPoint = newAdditionalCamerasVerticalPrincipalPoint;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets aspect ratio for additional cameras estimation using DAQ or DIAC methods.
     *
     * @return aspect ratio for additional cameras using DAQ or DIAC methods.
     */
    public double getAdditionalCamerasAspectRatio() {
        return additionalCamerasAspectRatio;
    }

    /**
     * Sets aspect ratio for additional cameras using DAQ or DIAC methods.
     *
     * @param newAdditionalCamerasAspectRatio aspect ratio for additional cameras using DAQ or DIAC
     *                                     methods.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasAspectRatio(final double newAdditionalCamerasAspectRatio) {
        this.additionalCamerasAspectRatio = newAdditionalCamerasAspectRatio;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether EPnP (Efficient Perspective-n-Point) method is used for additional
     * estimation of cameras. Either EPnP or UPnP must be used for additional estimation
     * of cameras.
     *
     * @return true if EPnP method is used for additional cameras estimation, false
     * otherwise.
     */
    public boolean getUseEPnPForAdditionalCamerasEstimation() {
        return useEPnPForAdditionalCamerasEstimation;
    }

    /**
     * Specifies whether EPnP (Efficient Perspective-n-Point) method is used for additional
     * estimation of cameras. Either EPnP or UPnP must be used for additional estimation of cameras.
     *
     * @param newUseEPnPForAdditionalCamerasEstimation true if EPnP method is used for additional
     *                                              cameras estimation, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setUseEPnPForAdditionalCamerasEstimation(final boolean newUseEPnPForAdditionalCamerasEstimation) {
        this.useEPnPForAdditionalCamerasEstimation = newUseEPnPForAdditionalCamerasEstimation;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether UPnP (Uncalibrated Perspective-n-Point) method is used for
     * additional estimation of cameras. Either EPnP or UPnP must be used for additional
     * estimation of cameras.
     *
     * @return true if UPnP method is used for additional cameras estimation, false
     * otherwise.
     */
    public boolean getUseUPnPForAdditionalCamerasEstimation() {
        return useUPnPForAdditionalCamerasEstimation;
    }

    /**
     * Specifies whether UPnP (Uncalibrated Perspective-n-Point) method is used for
     * additional estimation of cameras. Either EPnP or UPnP must be used for additional
     * estimation of cameras.
     *
     * @param newUseUPnPForAdditionalCamerasEstimation true if UPnP method is used for
     *                                              additional cameras estimation, false
     *                                              otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setUseUPnPForAdditionalCamerasEstimation(final boolean newUseUPnPForAdditionalCamerasEstimation) {
        this.useUPnPForAdditionalCamerasEstimation = newUseUPnPForAdditionalCamerasEstimation;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets robust method to estimate additional cameras.
     *
     * @return robust method to estimate additional cameras.
     */
    public RobustEstimatorMethod getAdditionalCamerasRobustEstimationMethod() {
        return additionalCamerasRobustEstimationMethod;
    }

    /**
     * Sets robust method to estimate additional cameras.
     *
     * @param method robust method to estimate additional cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasRobustEstimationMethod(final RobustEstimatorMethod method) {
        additionalCamerasRobustEstimationMethod = method;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether planar configuration is allowed for additional cameras
     * estimation using either EPnP or UPnP.
     *
     * @return true if planar configuration is allowed, false otherwise.
     */
    public boolean getAdditionalCamerasAllowPlanarConfiguration() {
        return additionalCamerasAllowPlanarConfiguration;
    }

    /**
     * Specifies whether planar configuration is allowed for additional cameras
     * estimation using either EPnP or UPnP.
     *
     * @param allowPlanarConfiguration true if planar configuration is allowed, false
     *                                 otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasAllowPlanarConfiguration(final boolean allowPlanarConfiguration) {
        additionalCamerasAllowPlanarConfiguration = allowPlanarConfiguration;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether dimension 2 null-space is allowed while estimating additional
     * cameras using either EPnP or UPnP.
     *
     * @return true if dimension 2 null-space is allowed while estimating additional
     * cameras, false otherwise.
     */
    public boolean getAdditionalCamerasAllowNullspaceDimension2() {
        return additionalCamerasAllowNullspaceDimension2;
    }

    /**
     * Specifies whether dimension 2 null-space is allowed while estimating additional
     * cameras using either EPnP or UPnP.
     *
     * @param allowNullspaceDimension2 true if dimension 2 null-space is allowed while
     *                                 estimating additional cameras, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasAllowNullspaceDimension2(final boolean allowNullspaceDimension2) {
        additionalCamerasAllowNullspaceDimension2 = allowNullspaceDimension2;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether dimension 3 null-space is allowed while estimating additional
     * cameras using EPnP.
     *
     * @return true if dimension 3 null-space is allowed while estimating additional
     * cameras, false otherwise.
     */
    public boolean getAdditionalCamerasAllowNullspaceDimension3() {
        return additionalCamerasAllowNullspaceDimension3;
    }

    /**
     * Specifies whether dimension 3 null-space is allowed while estimating additional
     * cameras using either EPnP or UPnP.
     *
     * @param allowNullspaceDimension3 true if dimension 3 null-space is allowed while
     *                                 estimating additional cameras, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasAllowNullspaceDimension3(final boolean allowNullspaceDimension3) {
        additionalCamerasAllowNullspaceDimension3 = allowNullspaceDimension3;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets threshold to determine whether 3D matched points to estimate additional
     * cameras are in a planar configuration.
     *
     * @return threshold to determine whether 3D matched points to estimate additional
     * cameras are in a planar configuration.
     */
    public double getAdditionalCamerasPlanarThreshold() {
        return additionalCamerasPlanarThreshold;
    }

    /**
     * Specifies threshold to determine whether 3D matched points to estimate additional
     * cameras are in a planar configuration.
     *
     * @param newAdditionalCamerasPlanarThreshold threshold to determine whether 3D matched
     *                                         points to estimate additional cameras are
     *                                         in a planar configuration.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasPlanarThreshold(final double newAdditionalCamerasPlanarThreshold) {
        this.additionalCamerasPlanarThreshold = newAdditionalCamerasPlanarThreshold;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether additional cameras are refined to minimize overall projection
     * error among all found inliers.
     *
     * @return true if additional cameras are refined, false otherwise.
     */
    public boolean areAdditionalCamerasRefined() {
        return refineAdditionalCameras;
    }

    /**
     * Specifies whether additional cameras are refined to minimize overall projection
     * error among all found inliers.
     *
     * @param newRefineAdditionalCameras true if additional cameras are refined, false
     *                                otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasRefined(final boolean newRefineAdditionalCameras) {
        this.refineAdditionalCameras = newRefineAdditionalCameras;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether the covariance of every additional camera is kept. It applies to every additional camera,
     * whether it is refined or not, and also after a bundle adjustment. By default, it is kept.
     *
     * @return true if covariance is kept, false otherwise.
     */
    public boolean isAdditionalCamerasCovarianceKept() {
        return keepCovarianceAdditionalCameras;
    }

    /**
     * Specifies whether the covariance of every additional camera is kept. It applies to every additional camera,
     * whether it is refined or not, and also after a bundle adjustment. By default, it is kept.
     * <p>
     * A camera estimated with EPnP and no suggested value has a 6 x 6 covariance of its pose, which takes its intrinsic
     * parameters as exact, also when they have been estimated for that view from the fundamental matrix
     * ({@code useDAQForAdditionalCamerasIntrinsics} or {@code useDIACForAdditionalCamerasIntrinsics}). Their
     * uncertainty is not included.
     *
     * @param newKeepCovarianceAdditionalCameras true if covariance is kept, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasCovarianceKept(final boolean newKeepCovarianceAdditionalCameras) {
        this.keepCovarianceAdditionalCameras = newKeepCovarianceAdditionalCameras;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether the covariance of reconstructed points is kept. It also applies after a bundle adjustment.
     * By default, it is kept.
     *
     * @return true if covariance is kept, false otherwise.
     */
    public boolean isPointsCovarianceKept() {
        return keepCovariancePoints;
    }

    /**
     * Specifies whether the covariance of reconstructed points is kept. It also applies after a bundle adjustment.
     * By default, it is kept.
     *
     * @param newKeepCovariancePoints true if covariance is kept, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setPointsCovarianceKept(final boolean newKeepCovariancePoints) {
        keepCovariancePoints = newKeepCovariancePoints;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether the covariance of the initial cameras is kept. It also applies after a bundle adjustment.
     * By default, it is kept.
     *
     * @return true if covariance is kept, false otherwise.
     */
    public boolean isInitialCamerasCovarianceKept() {
        return keepCovarianceInitialCameras;
    }

    /**
     * Specifies whether the covariance of the initial cameras is kept. It also applies after a bundle adjustment.
     * By default, it is kept.
     *
     * @param newKeepCovarianceInitialCameras true if covariance is kept, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setInitialCamerasCovarianceKept(final boolean newKeepCovarianceInitialCameras) {
        keepCovarianceInitialCameras = newKeepCovarianceInitialCameras;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value indicating whether fast refinement is used for additional estimation
     * of cameras.
     *
     * @return true if fast refinement is used for additional cameras estimation,
     * false otherwise.
     */
    public boolean getAdditionalCamerasUseFastRefinement() {
        return additionalCamerasUseFastRefinement;
    }

    /**
     * Sets value indicating whether fast refinement is used for additional estimation
     * of cameras.
     *
     * @param newAdditionalCamerasUseFastRefinement true if fast refinement is used for
     *                                           additional cameras estimation, false
     *                                           otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasUseFastRefinement(final boolean newAdditionalCamerasUseFastRefinement) {
        this.additionalCamerasUseFastRefinement = newAdditionalCamerasUseFastRefinement;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets confidence of estimated additional cameras.
     *
     * @return confidence of estimated additional cameras.
     */
    public double getAdditionalCamerasConfidence() {
        return additionalCamerasConfidence;
    }

    /**
     * Sets confidence of estimated additional cameras.
     *
     * @param newAdditionalCamerasConfidence confidence of estimated additional cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasConfidence(final double newAdditionalCamerasConfidence) {
        this.additionalCamerasConfidence = newAdditionalCamerasConfidence;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets maximum allowed number of iterations for additional cameras estimation.
     *
     * @return maximum allowed number of iterations for additional cameras estimation.
     */
    public int getAdditionalCamerasMaxIterations() {
        return additionalCamerasMaxIterations;
    }

    /**
     * Sets maximum allowed number of iterations for additional cameras estimation.
     *
     * @param newAdditionalCamerasMaxIterations maximum allowed number of iterations for
     *                                       additional cameras estimation.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasMaxIterations(final int newAdditionalCamerasMaxIterations) {
        this.additionalCamerasMaxIterations = newAdditionalCamerasMaxIterations;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets threshold to determine whether samples for robust pinhole camera estimation are inliers or not.
     *
     * @return threshold to determine whether samples for robust pinhole camera estimation are inliers or
     * not.
     */
    public double getAdditionalCamerasThreshold() {
        return additionalCamerasThreshold;
    }

    /**
     * Sets threshold to determine whether samples for robust pinhole camera estimation are inliers or not.
     *
     * @param newAdditionalCamerasThreshold threshold to determine whether samples for robust pinhole camera
     *                                   estimation are inliers or not.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasThreshold(final double newAdditionalCamerasThreshold) {
        this.additionalCamerasThreshold = newAdditionalCamerasThreshold;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether inliers must be kept during additional camera estimation.
     *
     * @return true if inliers must be kept during additional camera estimation, false
     * otherwise.
     */
    public boolean getAdditionalCamerasComputeAndKeepInliers() {
        return additionalCamerasComputeAndKeepInliers;
    }

    /**
     * Specifies whether inliers must be kept during additional camera estimation.
     *
     * @param newAdditionalCamerasComputeAndKeepInliers true if inliers must be kept during additional camera
     *                                               estimation, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasComputeAndKeepInliers(final boolean newAdditionalCamerasComputeAndKeepInliers) {
        this.additionalCamerasComputeAndKeepInliers = newAdditionalCamerasComputeAndKeepInliers;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether residuals must be computed and kept during additional camera estimation.
     *
     * @return true if residuals must be computed and kept, false otherwise.
     */
    public boolean getAdditionalCamerasComputeAndKeepResiduals() {
        return additionalCamerasComputeAndKeepResiduals;
    }

    /**
     * Specifies whether residuals must be computed and kept during additional camera estimation.
     *
     * @param newAdditionalCamerasComputeAndKeepResiduals true if residuals must be computed and kept, false
     *                                                 otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasComputeAndKeepResiduals(final boolean newAdditionalCamerasComputeAndKeepResiduals) {
        this.additionalCamerasComputeAndKeepResiduals = newAdditionalCamerasComputeAndKeepResiduals;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value indicating whether skewness is not suggested during additional
     * estimation of cameras.
     *
     * @return true if skewness is suggested, false otherwise.
     */
    public boolean isAdditionalCamerasSuggestSkewnessValueEnabled() {
        return additionalCamerasSuggestSkewnessValueEnabled;
    }

    /**
     * Sets value indicating whether skewness is not suggested during additional
     * estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestSkewnessValueEnabled true if skewness is suggested,
     *                                                     false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestSkewnessValueEnabled(
            final boolean newAdditionalCamerasSuggestSkewnessValueEnabled) {
        this.additionalCamerasSuggestSkewnessValueEnabled = newAdditionalCamerasSuggestSkewnessValueEnabled;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value of skewness to be suggested when suggestion is enabled during
     * additional estimation of cameras.
     *
     * @return value of skewness to be suggested when suggestion is enabled during
     * additional estimation of cameras.
     */
    public double getAdditionalCamerasSuggestedSkewnessValue() {
        return additionalCamerasSuggestedSkewnessValue;
    }

    /**
     * Sets value of skewness to be suggested when suggestion is enabled during additional
     * estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestedSkewnessValue value of skewness to be suggested
     *                                                when suggestion is enabled during
     *                                                additional estimation of cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestedSkewnessValue(final double newAdditionalCamerasSuggestedSkewnessValue) {
        this.additionalCamerasSuggestedSkewnessValue = newAdditionalCamerasSuggestedSkewnessValue;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether horizontal focal length value is suggested or not during
     * additional estimation of cameras.
     *
     * @return true if horizontal focal length value is suggested, false otherwise.
     */
    public boolean isAdditionalCamerasSuggestHorizontalFocalLengthEnabled() {
        return additionalCamerasSuggestHorizontalFocalLengthEnabled;
    }

    /**
     * Specifies whether horizontal focal length value is suggested or not during additional
     * estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestHorizontalFocalLengthEnabled true if horizontal focal
     *                                                             length value is suggested, false
     *                                                             otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestHorizontalFocalLengthEnabled(
            final boolean newAdditionalCamerasSuggestHorizontalFocalLengthEnabled) {
        this.additionalCamerasSuggestHorizontalFocalLengthEnabled =
                newAdditionalCamerasSuggestHorizontalFocalLengthEnabled;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value of suggested horizontal focal length during additional estimation
     * of cameras.
     *
     * @return value of suggested horizontal focal length during additional estimation
     * of cameras.
     */
    public double getAdditionalCamerasSuggestedHorizontalFocalLengthValue() {
        return additionalCamerasSuggestedHorizontalFocalLengthValue;
    }

    /**
     * Sets value of suggested horizontal focal length during additional estimation
     * of cameras.
     *
     * @param newAdditionalCamerasSuggestedHorizontalFocalLengthValue value of suggested
     *                                                             horizontal focal length during
     *                                                             additional estimation of cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestedHorizontalFocalLengthValue(
            final double newAdditionalCamerasSuggestedHorizontalFocalLengthValue) {
        this.additionalCamerasSuggestedHorizontalFocalLengthValue =
                newAdditionalCamerasSuggestedHorizontalFocalLengthValue;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value indicating whether vertical focal length value is suggested or not
     * during additional estimation of cameras.
     *
     * @return true if vertical focal length value is suggested, false otherwise.
     */
    public boolean isAdditionalCamerasSuggestVerticalFocalLengthEnabled() {
        return additionalCamerasSuggestVerticalFocalLengthEnabled;
    }

    /**
     * Sets value indicating whether vertical focal length value is suggested or not
     * during additional estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestVerticalFocalLengthEnabled true if vertical focal
     *                                                           length is suggested, false
     *                                                           otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestVerticalFocalLengthEnabled(
            final boolean newAdditionalCamerasSuggestVerticalFocalLengthEnabled) {
        this.additionalCamerasSuggestVerticalFocalLengthEnabled = newAdditionalCamerasSuggestVerticalFocalLengthEnabled;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value of suggested vertical focal length during additional estimation of cameras.
     *
     * @return value of suggested vertical focal length during additional estimation of cameras.
     */
    public double getAdditionalCamerasSuggestedVerticalFocalLengthValue() {
        return additionalCamerasSuggestedVerticalFocalLengthValue;
    }

    /**
     * Sets value of suggested vertical focal length during additional estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestedVerticalFocalLengthValue value of suggested vertical
     *                                                           focal length during additional
     *                                                           estimation of cameras.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestedVerticalFocalLengthValue(
            final double newAdditionalCamerasSuggestedVerticalFocalLengthValue) {
        this.additionalCamerasSuggestedVerticalFocalLengthValue = newAdditionalCamerasSuggestedVerticalFocalLengthValue;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value indicating whether aspect ratio is suggested or not during additional
     * estimation of cameras.
     *
     * @return true if aspect ratio is suggested, false otherwise.
     */
    public boolean isAdditionalCamerasSuggestAspectRatioEnabled() {
        return additionalCamerasSuggestAspectRatioEnabled;
    }

    /**
     * Sets value indicating whether aspect ratio is suggested or not during additional
     * estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestAspectRatioEnabled true if aspect ratio is suggested,
     *                                                   false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestAspectRatioEnabled(
            final boolean newAdditionalCamerasSuggestAspectRatioEnabled) {
        this.additionalCamerasSuggestAspectRatioEnabled = newAdditionalCamerasSuggestAspectRatioEnabled;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value of aspect ratio to be suggested when suggestion is enabled during
     * additional estimation of cameras.
     *
     * @return value of aspect ratio to be suggested.
     */
    public double getAdditionalCamerasSuggestedAspectRatioValue() {
        return additionalCamerasSuggestedAspectRatioValue;
    }

    /**
     * Sets value of aspect ratio to be suggested when suggestion is enabled during
     * additional estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestedAspectRatioValue value of aspect ratio to be
     *                                                   suggested.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestedAspectRatioValue(final double newAdditionalCamerasSuggestedAspectRatioValue) {
        this.additionalCamerasSuggestedAspectRatioValue = newAdditionalCamerasSuggestedAspectRatioValue;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value indicating whether principal point is suggested or not during
     * additional estimation of cameras.
     *
     * @return true if principal point is suggested, false otherwise.
     */
    public boolean isAdditionalCamerasSuggestPrincipalPointEnabled() {
        return additionalCamerasSuggestPrincipalPointEnabled;
    }

    /**
     * Sets value indicating whether principal point is suggested or not during additional
     * estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestPrincipalPointEnabled true if principal point is
     *                                                      suggested, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestPrincipalPointEnabled(
            final boolean newAdditionalCamerasSuggestPrincipalPointEnabled) {
        this.additionalCamerasSuggestPrincipalPointEnabled = newAdditionalCamerasSuggestPrincipalPointEnabled;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets value of principal point to be suggested when suggestion is enabled during
     * additional estimation of cameras.
     *
     * @return principal point to be suggested.
     */
    public InhomogeneousPoint2D getAdditionalCamerasSuggestedPrincipalPointValue() {
        return additionalCamerasSuggestedPrincipalPointValue;
    }

    /**
     * Sets value of principal point to be suggested when suggestion is enabled during
     * additional estimation of cameras.
     *
     * @param newAdditionalCamerasSuggestedPrincipalPointValue principal point to be
     *                                                      suggested.
     * @return this instance so that method can be easily chained.
     */
    public T setAdditionalCamerasSuggestedPrincipalPointValue(
            final InhomogeneousPoint2D newAdditionalCamerasSuggestedPrincipalPointValue) {
        this.additionalCamerasSuggestedPrincipalPointValue = newAdditionalCamerasSuggestedPrincipalPointValue;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether homogeneous point triangulator must be used or not to estimate
     * 3D points when only two matches are available.
     *
     * @return true if homogeneous point triangulator must be used, false otherwise.
     */
    public boolean isHomogeneousPointTriangulatorUsed() {
        return useHomogeneousPointTriangulator;
    }

    /**
     * Specifies whether homogeneous point triangulator must be used or not to estimate
     * 3D points when only two matches are available.
     *
     * @param newUseHomogeneousPointTriangulator true if homogeneous point triangulator must
     *                                        be used, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setHomogeneousPointTriangulatorUsed(final boolean newUseHomogeneousPointTriangulator) {
        this.useHomogeneousPointTriangulator = newUseHomogeneousPointTriangulator;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets robust method for point triangulation when points are matched in more
     * than two views.
     *
     * @return robust method for point triangulation, or {@code null} if no robust
     * method is used.
     */
    public RobustEstimatorMethod getRobustPointTriangulatorMethod() {
        return robustPointTriangulatorMethod;
    }

    /**
     * Sets robust method for point triangulation when points are matched in more
     * than two views.
     *
     * @param newRobustPointTriangulatorMethod robust method for point triangulation, or
     *                                          {@code null} to use no robust method.
     * @return this instance so that method can be easily chained.
     */
    public T setRobustPointTriangulatorMethod(final RobustEstimatorMethod newRobustPointTriangulatorMethod) {
        this.robustPointTriangulatorMethod = newRobustPointTriangulatorMethod;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets confidence of robustly triangulated points. By default, this is 99%.
     *
     * @return confidence of robustly triangulated points.
     */
    public double getPointTriangulatorConfidence() {
        return pointTriangulatorConfidence;
    }

    /**
     * Sets confidence of robustly triangulated points. By default, this is 99%.
     *
     * @param newPointTriangulatorConfidence confidence of robustly triangulated points.
     * @return this instance so that method can be easily chained.
     */
    public T setPointTriangulatorConfidence(final double newPointTriangulatorConfidence) {
        this.pointTriangulatorConfidence = newPointTriangulatorConfidence;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets maximum number of iterations to make while robustly estimating triangulated
     * points. By default, this is 5000 iterations.
     *
     * @return maximum number of iterations to make while robustly estimating
     * triangulated points.
     */
    public int getPointTriangulatorMaxIterations() {
        return pointTriangulatorMaxIterations;
    }

    /**
     * Sets maximum number of iterations to make while robustly estimating triangulated
     * points. By default, this is 5000 iterations.
     *
     * @param newPointTriangulatorMaxIterations maximum number of iterations to make while
     *                                       robustly estimating triangulated points.
     * @return this instance so that method can be easily chained.
     */
    public T setPointTriangulatorMaxIterations(final int newPointTriangulatorMaxIterations) {
        this.pointTriangulatorMaxIterations = newPointTriangulatorMaxIterations;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets threshold to determine whether samples for robust point triangulator are
     * inliers or not. This threshold also decides which samples are outliers: those
     * whose reprojection error exceeds it.
     *
     * @return threshold to determine whether samples for robust point triangulator
     * are inliers or not.
     */
    public double getPointTriangulatorThreshold() {
        return pointTriangulatorThreshold;
    }

    /**
     * Sets threshold to determine whether samples for robust point triangulator are
     * inliers or not. This threshold also decides which samples are outliers: those
     * whose reprojection error exceeds it.
     *
     * @param newPointTriangulatorThreshold threshold to determine whether samples for
     *                                   robust point triangulator are inliers or not.
     * @return this instance so that method can be easily chained.
     */
    public T setPointTriangulatorThreshold(final double newPointTriangulatorThreshold) {
        this.pointTriangulatorThreshold = newPointTriangulatorThreshold;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether a local bundle adjustment is run after adding a view.
     *
     * @return true if local adjustments are run, false otherwise.
     */
    public boolean isLocalAdjustmentEnabled() {
        return localAdjustmentEnabled;
    }

    /**
     * Specifies whether a local bundle adjustment is run after adding a view.
     *
     * @param newLocalAdjustmentEnabled true to run local adjustments, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setLocalAdjustmentEnabled(final boolean newLocalAdjustmentEnabled) {
        localAdjustmentEnabled = newLocalAdjustmentEnabled;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the number of the most recent views whose cameras are refined by a local
     * bundle adjustment. By default, this is 5 views.
     *
     * @return number of views of a local adjustment.
     */
    public int getLocalAdjustmentViews() {
        return localAdjustmentViews;
    }

    /**
     * Sets the number of the most recent views whose cameras are refined by a local
     * bundle adjustment. By default, this is 5 views.
     *
     * @param newLocalAdjustmentViews number of views of a local adjustment, 2 or greater.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is less than 2.
     */
    public T setLocalAdjustmentViews(final int newLocalAdjustmentViews) {
        if (newLocalAdjustmentViews < MIN_LOCAL_ADJUSTMENT_VIEWS) {
            throw new IllegalArgumentException("localAdjustmentViews must be 2 or greater");
        }
        localAdjustmentViews = newLocalAdjustmentViews;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether a final bundle adjustment is run once there are no more views.
     *
     * @return true if the final adjustment is run, false otherwise.
     */
    public boolean isFinalAdjustmentEnabled() {
        return finalAdjustmentEnabled;
    }

    /**
     * Specifies whether a final bundle adjustment is run once there are no more views.
     *
     * @param newFinalAdjustmentEnabled true to run the final adjustment, false otherwise.
     * @return this instance so that method can be easily chained.
     */
    public T setFinalAdjustmentEnabled(final boolean newFinalAdjustmentEnabled) {
        finalAdjustmentEnabled = newFinalAdjustmentEnabled;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the maximum number of consecutive rejected views before tracking is considered lost. Number of views, 1
     * or greater. Integer.MAX_VALUE disables this setting.
     *
     * @return maximum number of consecutive rejected views before tracking is considered lost.
     */
    public int getMaxConsecutiveRejectedViews() {
        return maxConsecutiveRejectedViews;
    }

    /**
     * Sets the maximum number of consecutive rejected views before tracking is considered lost. Number of views, 1
     * or greater. Integer.MAX_VALUE disables this setting.
     *
     * @param newMaxConsecutiveRejectedViews maximum number of consecutive rejected views before tracking is
     *     considered lost.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not 1 or greater.
     */
    public T setMaxConsecutiveRejectedViews(final int newMaxConsecutiveRejectedViews) {
        if (newMaxConsecutiveRejectedViews < MIN_POSITIVE_COUNT) {
            throw new IllegalArgumentException("maxConsecutiveRejectedViews must be 1 or greater");
        }
        maxConsecutiveRejectedViews = newMaxConsecutiveRejectedViews;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the minimum number of inliers required to accept the camera of an additional view. Number of inliers, 0
     * or greater. 0 disables this setting.
     *
     * @return minimum number of inliers required to accept the camera of an additional view.
     */
    public int getMinAdditionalCameraInliers() {
        return minAdditionalCameraInliers;
    }

    /**
     * Sets the minimum number of inliers required to accept the camera of an additional view. Number of inliers, 0
     * or greater. 0 disables this setting.
     *
     * @param newMinAdditionalCameraInliers minimum number of inliers required to accept the camera of an additional
     *     view.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not 0 or greater.
     */
    public T setMinAdditionalCameraInliers(final int newMinAdditionalCameraInliers) {
        if (newMinAdditionalCameraInliers < 0) {
            throw new IllegalArgumentException("minAdditionalCameraInliers must be 0 or greater");
        }
        minAdditionalCameraInliers = newMinAdditionalCameraInliers;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the minimum ratio of inliers over matches required to accept the camera of an additional view. Ratio
     * without units, from 0 to 1. 0 disables this setting.
     *
     * @return minimum ratio of inliers over matches required to accept the camera of an additional view.
     */
    public double getMinAdditionalCameraInlierRatio() {
        return minAdditionalCameraInlierRatio;
    }

    /**
     * Sets the minimum ratio of inliers over matches required to accept the camera of an additional view. Ratio
     * without units, from 0 to 1. 0 disables this setting.
     *
     * @param newMinAdditionalCameraInlierRatio minimum ratio of inliers over matches required to accept the camera
     *     of an additional view.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not between 0 and 1.
     */
    public T setMinAdditionalCameraInlierRatio(final double newMinAdditionalCameraInlierRatio) {
        if (!(newMinAdditionalCameraInlierRatio >= 0.0 && newMinAdditionalCameraInlierRatio <= MAX_RATIO)) {
            throw new IllegalArgumentException("minAdditionalCameraInlierRatio must be between 0 and 1");
        }
        minAdditionalCameraInlierRatio = newMinAdditionalCameraInlierRatio;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the maximum median reprojection error allowed to accept the camera of an additional view. Distance in
     * pixels, greater than 0. Double.POSITIVE_INFINITY disables this setting.
     *
     * @return maximum median reprojection error allowed to accept the camera of an additional view.
     */
    public double getMaxAdditionalCameraMedianReprojectionError() {
        return maxAdditionalCameraMedianReprojectionError;
    }

    /**
     * Sets the maximum median reprojection error allowed to accept the camera of an additional view. Distance in
     * pixels, greater than 0. Double.POSITIVE_INFINITY disables this setting.
     *
     * @param newMaxAdditionalCameraMedianReprojectionError maximum median reprojection error allowed to accept the
     *     camera of an additional view.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not greater than 0.
     */
    public T setMaxAdditionalCameraMedianReprojectionError(final double newMaxAdditionalCameraMedianReprojectionError) {
        if (!(newMaxAdditionalCameraMedianReprojectionError > 0.0)) {
            throw new IllegalArgumentException("maxAdditionalCameraMedianReprojectionError must be greater than 0");
        }
        maxAdditionalCameraMedianReprojectionError = newMaxAdditionalCameraMedianReprojectionError;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the minimum number of points required to accept an additional view. Number of points, 0 or greater. 0
     * disables this setting.
     *
     * @return minimum number of points required to accept an additional view.
     */
    public int getMinAdditionalViewPoints() {
        return minAdditionalViewPoints;
    }

    /**
     * Sets the minimum number of points required to accept an additional view. Number of points, 0 or greater. 0
     * disables this setting.
     *
     * @param newMinAdditionalViewPoints minimum number of points required to accept an additional view.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not 0 or greater.
     */
    public T setMinAdditionalViewPoints(final int newMinAdditionalViewPoints) {
        if (newMinAdditionalViewPoints < 0) {
            throw new IllegalArgumentException("minAdditionalViewPoints must be 0 or greater");
        }
        minAdditionalViewPoints = newMinAdditionalViewPoints;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Indicates whether the result of a bundle adjustment that did not converge is discarded. false disables this
     * setting.
     *
     * @return true if it is discarded, false otherwise.
     */
    public boolean isNonConvergedAdjustmentDiscarded() {
        return nonConvergedAdjustmentDiscarded;
    }

    /**
     * Specifies whether the result of a bundle adjustment that did not converge is discarded. false disables this
     * setting.
     *
     * @param newNonConvergedAdjustmentDiscarded whether the result of a bundle adjustment that did not converge is
     *     discarded.
     * @return this instance so that method can be easily chained.
     */
    public T setNonConvergedAdjustmentDiscarded(final boolean newNonConvergedAdjustmentDiscarded) {
        nonConvergedAdjustmentDiscarded = newNonConvergedAdjustmentDiscarded;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the maximum time that a local bundle adjustment can take. Time in milliseconds, 1 or greater.
     * Integer.MAX_VALUE disables this setting.
     *
     * @return maximum time that a local bundle adjustment can take.
     */
    public int getMaxLocalAdjustmentMilliseconds() {
        return maxLocalAdjustmentMilliseconds;
    }

    /**
     * Sets the maximum time that a local bundle adjustment can take. Time in milliseconds, 1 or greater.
     * Integer.MAX_VALUE disables this setting.
     *
     * @param newMaxLocalAdjustmentMilliseconds maximum time that a local bundle adjustment can take.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not 1 or greater.
     */
    public T setMaxLocalAdjustmentMilliseconds(final int newMaxLocalAdjustmentMilliseconds) {
        if (newMaxLocalAdjustmentMilliseconds < MIN_POSITIVE_COUNT) {
            throw new IllegalArgumentException("maxLocalAdjustmentMilliseconds must be 1 or greater");
        }
        maxLocalAdjustmentMilliseconds = newMaxLocalAdjustmentMilliseconds;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the maximum time that a final bundle adjustment can take. Time in milliseconds, 1 or greater.
     * Integer.MAX_VALUE disables this setting.
     *
     * @return maximum time that a final bundle adjustment can take.
     */
    public int getMaxFinalAdjustmentMilliseconds() {
        return maxFinalAdjustmentMilliseconds;
    }

    /**
     * Sets the maximum time that a final bundle adjustment can take. Time in milliseconds, 1 or greater.
     * Integer.MAX_VALUE disables this setting.
     *
     * @param newMaxFinalAdjustmentMilliseconds maximum time that a final bundle adjustment can take.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not 1 or greater.
     */
    public T setMaxFinalAdjustmentMilliseconds(final int newMaxFinalAdjustmentMilliseconds) {
        if (newMaxFinalAdjustmentMilliseconds < MIN_POSITIVE_COUNT) {
            throw new IllegalArgumentException("maxFinalAdjustmentMilliseconds must be 1 or greater");
        }
        maxFinalAdjustmentMilliseconds = newMaxFinalAdjustmentMilliseconds;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the maximum number of consecutive failed local bundle adjustments before the last view is withdrawn.
     * Number of adjustments, 1 or greater. Integer.MAX_VALUE disables this setting.
     *
     * @return maximum number of consecutive failed local bundle adjustments before the last view is withdrawn.
     */
    public int getMaxConsecutiveFailedLocalAdjustments() {
        return maxConsecutiveFailedLocalAdjustments;
    }

    /**
     * Sets the maximum number of consecutive failed local bundle adjustments before the last view is withdrawn.
     * Number of adjustments, 1 or greater. Integer.MAX_VALUE disables this setting.
     *
     * @param newMaxConsecutiveFailedLocalAdjustments maximum number of consecutive failed local bundle adjustments
     *     before the last view is withdrawn.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not 1 or greater.
     */
    public T setMaxConsecutiveFailedLocalAdjustments(final int newMaxConsecutiveFailedLocalAdjustments) {
        if (newMaxConsecutiveFailedLocalAdjustments < MIN_POSITIVE_COUNT) {
            throw new IllegalArgumentException("maxConsecutiveFailedLocalAdjustments must be 1 or greater");
        }
        maxConsecutiveFailedLocalAdjustments = newMaxConsecutiveFailedLocalAdjustments;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Gets the minimum median triangulation angle required to accept the initial pair of views. Angle in radians,
     * from 0 to pi/2. 0 disables this setting.
     *
     * @return minimum median triangulation angle required to accept the initial pair of views.
     */
    public double getMinInitialTriangulationAngle() {
        return minInitialTriangulationAngle;
    }

    /**
     * Sets the minimum median triangulation angle required to accept the initial pair of views. Angle in radians,
     * from 0 to pi/2. 0 disables this setting.
     *
     * @param newMinInitialTriangulationAngle minimum median triangulation angle required to accept the initial pair
     *     of views.
     * @return this instance so that method can be easily chained.
     * @throws IllegalArgumentException if it is not between 0 and pi/2.
     */
    public T setMinInitialTriangulationAngle(final double newMinInitialTriangulationAngle) {
        if (!(newMinInitialTriangulationAngle >= 0.0 && newMinInitialTriangulationAngle <= MAX_TRIANGULATION_ANGLE)) {
            throw new IllegalArgumentException("minInitialTriangulationAngle must be between 0 and pi/2");
        }
        minInitialTriangulationAngle = newMinInitialTriangulationAngle;
        //noinspection unchecked
        return (T) this;
    }

    /**
     * Copies the whole state of the provided configuration into this instance. Nested objects are deep copied and
     * replace the ones held by this instance. Copying an instance into itself has no effect.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException     if the provided configuration is null.
     * @throws IllegalArgumentException if the provided configuration is not of the same concrete class as this
     *                                  instance.
     */
    @Override
    public void copyFrom(final T other) {
        // nested copies are built before the state of the parent classes changes, so that a failure leaves this
        // instance unmodified
        final BaseSparseReconstructorConfiguration<T> source = other;
        final var intrinsicsCopy = copyOf(source.additionalCamerasIntrinsics);
        final var principalPointCopy = copyOf(source.additionalCamerasSuggestedPrincipalPointValue);

        super.copyFrom(other);
        copyState(other, intrinsicsCopy, principalPointCopy);
    }

    /**
     * Copies intrinsic parameters.
     *
     * @param value value to copy, which can be null.
     * @return a new instance with the same values, or null if there is none.
     */
    private static PinholeCameraIntrinsicParameters copyOf(final PinholeCameraIntrinsicParameters value) {
        return value != null ? value.copy() : null;
    }

    /**
     * Copies a point.
     *
     * @param value value to copy, which can be null.
     * @return a new instance with the same values, or null if there is none.
     */
    private static InhomogeneousPoint2D copyOf(final InhomogeneousPoint2D value) {
        return value != null ? value.copy() : null;
    }

    /**
     * Copies the fields declared by this class. The class of the provided configuration must have already been checked
     * by the parent class.
     *
     * @param other configuration to copy from.
     * @param intrinsicsCopy     copy of the intrinsic parameters of additional cameras of the other configuration.
     * @param principalPointCopy copy of the suggested principal point of the other configuration.
     */
    private void copyState(final T other, final PinholeCameraIntrinsicParameters intrinsicsCopy,
                           final InhomogeneousPoint2D principalPointCopy) {
        if (other == this) {
            return;
        }

        // a supertype reference is needed because private fields are not accessible through a type variable
        final BaseSparseReconstructorConfiguration<T> source = other;
        useDAQForAdditionalCamerasIntrinsics = source.useDAQForAdditionalCamerasIntrinsics;
        useDIACForAdditionalCamerasIntrinsics = source.useDIACForAdditionalCamerasIntrinsics;
        additionalCamerasIntrinsics = intrinsicsCopy;
        additionalCamerasSkewness = source.additionalCamerasSkewness;
        additionalCamerasHorizontalPrincipalPoint = source.additionalCamerasHorizontalPrincipalPoint;
        additionalCamerasVerticalPrincipalPoint = source.additionalCamerasVerticalPrincipalPoint;
        additionalCamerasAspectRatio = source.additionalCamerasAspectRatio;
        useEPnPForAdditionalCamerasEstimation = source.useEPnPForAdditionalCamerasEstimation;
        useUPnPForAdditionalCamerasEstimation = source.useUPnPForAdditionalCamerasEstimation;
        additionalCamerasRobustEstimationMethod = source.additionalCamerasRobustEstimationMethod;
        additionalCamerasAllowPlanarConfiguration = source.additionalCamerasAllowPlanarConfiguration;
        additionalCamerasAllowNullspaceDimension2 = source.additionalCamerasAllowNullspaceDimension2;
        additionalCamerasAllowNullspaceDimension3 = source.additionalCamerasAllowNullspaceDimension3;
        additionalCamerasPlanarThreshold = source.additionalCamerasPlanarThreshold;
        refineAdditionalCameras = source.refineAdditionalCameras;
        keepCovarianceAdditionalCameras = source.keepCovarianceAdditionalCameras;
        keepCovariancePoints = source.keepCovariancePoints;
        keepCovarianceInitialCameras = source.keepCovarianceInitialCameras;
        additionalCamerasUseFastRefinement = source.additionalCamerasUseFastRefinement;
        additionalCamerasConfidence = source.additionalCamerasConfidence;
        additionalCamerasMaxIterations = source.additionalCamerasMaxIterations;
        additionalCamerasThreshold = source.additionalCamerasThreshold;
        additionalCamerasComputeAndKeepInliers = source.additionalCamerasComputeAndKeepInliers;
        additionalCamerasComputeAndKeepResiduals = source.additionalCamerasComputeAndKeepResiduals;
        additionalCamerasSuggestSkewnessValueEnabled = source.additionalCamerasSuggestSkewnessValueEnabled;
        additionalCamerasSuggestedSkewnessValue = source.additionalCamerasSuggestedSkewnessValue;
        additionalCamerasSuggestHorizontalFocalLengthEnabled =
                source.additionalCamerasSuggestHorizontalFocalLengthEnabled;
        additionalCamerasSuggestedHorizontalFocalLengthValue =
                source.additionalCamerasSuggestedHorizontalFocalLengthValue;
        additionalCamerasSuggestVerticalFocalLengthEnabled = source.additionalCamerasSuggestVerticalFocalLengthEnabled;
        additionalCamerasSuggestedVerticalFocalLengthValue = source.additionalCamerasSuggestedVerticalFocalLengthValue;
        additionalCamerasSuggestAspectRatioEnabled = source.additionalCamerasSuggestAspectRatioEnabled;
        additionalCamerasSuggestedAspectRatioValue = source.additionalCamerasSuggestedAspectRatioValue;
        additionalCamerasSuggestPrincipalPointEnabled = source.additionalCamerasSuggestPrincipalPointEnabled;
        additionalCamerasSuggestedPrincipalPointValue = principalPointCopy;
        useHomogeneousPointTriangulator = source.useHomogeneousPointTriangulator;
        robustPointTriangulatorMethod = source.robustPointTriangulatorMethod;
        pointTriangulatorConfidence = source.pointTriangulatorConfidence;
        pointTriangulatorMaxIterations = source.pointTriangulatorMaxIterations;
        pointTriangulatorThreshold = source.pointTriangulatorThreshold;
        localAdjustmentEnabled = source.localAdjustmentEnabled;
        localAdjustmentViews = source.localAdjustmentViews;
        finalAdjustmentEnabled = source.finalAdjustmentEnabled;
        maxConsecutiveRejectedViews = source.maxConsecutiveRejectedViews;
        minAdditionalCameraInliers = source.minAdditionalCameraInliers;
        minAdditionalCameraInlierRatio = source.minAdditionalCameraInlierRatio;
        maxAdditionalCameraMedianReprojectionError = source.maxAdditionalCameraMedianReprojectionError;
        minAdditionalViewPoints = source.minAdditionalViewPoints;
        nonConvergedAdjustmentDiscarded = source.nonConvergedAdjustmentDiscarded;
        maxLocalAdjustmentMilliseconds = source.maxLocalAdjustmentMilliseconds;
        maxFinalAdjustmentMilliseconds = source.maxFinalAdjustmentMilliseconds;
        maxConsecutiveFailedLocalAdjustments = source.maxConsecutiveFailedLocalAdjustments;
        minInitialTriangulationAngle = source.minInitialTriangulationAngle;
    }

    /**
     * Reads a serialized configuration. Data written by earlier versions of this class has no value for the newest
     * settings, which are then read as zero. Zero is not valid for the settings whose default is a maximum, so it
     * is replaced by their default value.
     *
     * @param stream stream to read from.
     * @throws IOException if the data cannot be read.
     * @throws ClassNotFoundException if the class of a serialized object cannot be found.
     */
    @Serial
    private void readObject(final ObjectInputStream stream) throws IOException, ClassNotFoundException {
        stream.defaultReadObject();

        if (maxConsecutiveRejectedViews == 0) {
            maxConsecutiveRejectedViews = DEFAULT_MAX_CONSECUTIVE_REJECTED_VIEWS;
        }
        if (maxAdditionalCameraMedianReprojectionError == 0.0) {
            maxAdditionalCameraMedianReprojectionError = DEFAULT_MAX_ADDITIONAL_CAMERA_MEDIAN_REPROJECTION_ERROR;
        }
        if (maxLocalAdjustmentMilliseconds == 0) {
            maxLocalAdjustmentMilliseconds = DEFAULT_MAX_LOCAL_ADJUSTMENT_MILLISECONDS;
        }
        if (maxFinalAdjustmentMilliseconds == 0) {
            maxFinalAdjustmentMilliseconds = DEFAULT_MAX_FINAL_ADJUSTMENT_MILLISECONDS;
        }
        if (maxConsecutiveFailedLocalAdjustments == 0) {
            maxConsecutiveFailedLocalAdjustments = DEFAULT_MAX_CONSECUTIVE_FAILED_LOCAL_ADJUSTMENTS;
        }
    }
}
