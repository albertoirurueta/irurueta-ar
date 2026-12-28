/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * This is an abstract class for algorithms to robustly find the best
 * DualAbsoluteQuadric (DAQ) for provided collection of cameras.
 * Implementations of this class should be able to detect and discard outliers
 * in order to find the best solution.
 */
@SuppressWarnings("DuplicatedCode")
public abstract class DualAbsoluteQuadricRobustEstimator
        extends RobustEstimatorBase<DualAbsoluteQuadricRobustEstimatorListener> {

    /**
     * Default robust estimator method when none is provided.
     */
    public static final RobustEstimatorMethod DEFAULT_ROBUST_METHOD = RobustEstimatorMethod.LMEDS;

    /**
     * Number of elements of a camera matrix, which is the number of rows and columns of its covariance.
     */
    private static final int CAMERA_ELEMENTS =
            PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS * PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS;

    /**
     * Cameras to estimate dual absolute quadric (DAQ).
     */
    protected List<PinholeCamera> cameras;

    /**
     * Internal non-robust estimator of DAQ.
     */
    protected final LMSEDualAbsoluteQuadricEstimator daqEstimator;

    /**
     * Covariances of the elements of each camera matrix, or null if not provided.
     */
    private List<Matrix> covariances;

    /**
     * Covariance of the intrinsic parameters of the last estimation, or null if it could not be computed.
     */
    private Matrix intrinsicParametersCovariance;

    /**
     * Constructor.
     */
    protected DualAbsoluteQuadricRobustEstimator() {
        super();
        daqEstimator = new LMSEDualAbsoluteQuadricEstimator();
    }

    /**
     * Constructor.
     *
     * @param listener listener to be notified of events such as when
     *                 estimation starts, ends or its progress significantly changes.
     */
    protected DualAbsoluteQuadricRobustEstimator(final DualAbsoluteQuadricRobustEstimatorListener listener) {
        this();
        this.listener = listener;
    }

    /**
     * Constructor.
     *
     * @param cameras list of cameras used to estimate the dual absolute
     *                quadric (DAQ), which can be used to obtain pinhole camera intrinsic
     *                parameters.
     * @throws IllegalArgumentException if not enough cameras are provided
     *                                  for default settings. Hence, at least 2 cameras must be provided.
     */
    protected DualAbsoluteQuadricRobustEstimator(final List<PinholeCamera> cameras) {
        this();
        internalSetCameras(cameras);
    }

    /**
     * Constructor.
     *
     * @param cameras  list of cameras used to estimate the dual absolute
     *                 quadric (DAQ), which can be used to obtain pinhole camera intrinsic
     *                 parameters.
     * @param listener listener to be notified of events such as when
     *                 estimation starts, ends or its progress significantly changes.
     * @throws IllegalArgumentException if not enough cameras are provided
     *                                  for default settings. Hence, at least 2 cameras must be provided.
     */
    protected DualAbsoluteQuadricRobustEstimator(
            final List<PinholeCamera> cameras, final DualAbsoluteQuadricRobustEstimatorListener listener) {
        this(listener);
        internalSetCameras(cameras);
    }

    /**
     * Returns boolean indicating whether camera skewness is assumed to be zero
     * or not.
     * Skewness determines whether LCD sensor cells are properly aligned or not,
     * where zero indicates perfect alignment.
     * Typically, skewness is a value equal or very close to zero.
     *
     * @return true if camera skewness is assumed to be zero, otherwise camera
     * skewness is estimated.
     */
    public boolean isZeroSkewness() {
        return daqEstimator.isZeroSkewness();
    }

    /**
     * Sets boolean indicating whether camera skewness is assumed to be zero or
     * not.
     * Skewness determines whether LCD sensor cells are properly aligned or not,
     * where zero indicates perfect alignment.
     * Typically, skewness is a value equal or very close to zero.
     *
     * @param zeroSkewness true if camera skewness is assumed to be zero,
     *                     otherwise camera skewness is estimated.
     * @throws LockedException if estimator is locked.
     */
    public void setZeroSkewness(final boolean zeroSkewness) throws LockedException {
        checkNotLocked();
        daqEstimator.setZeroSkewness(zeroSkewness);
    }

    /**
     * Returns boolean indicating whether principal point is assumed to be at
     * origin of coordinates or not.
     * Typically principal point is located at image center (origin of
     * coordinates), and usually matches the center of radial distortion if
     * it is taken into account.
     *
     * @return true if principal point is assumed to be at origin of
     * coordinates, false if principal point must be estimated
     */
    public boolean isPrincipalPointAtOrigin() {
        return daqEstimator.isPrincipalPointAtOrigin();
    }

    /**
     * Sets boolean indicating whether principal point is assumed to be at
     * origin of coordinates or not.
     * Typically principal point is located at image center (origin of
     * coordinates), and usually matches the center of radial distortion if it
     * is taken into account.
     *
     * @param principalPointAtOrigin true if principal point is assumed to be at
     *                               origin of coordinates, false if principal point must be estimated.
     * @throws LockedException if estimator is locked.
     */
    public void setPrincipalPointAtOrigin(final boolean principalPointAtOrigin) throws LockedException {
        checkNotLocked();
        daqEstimator.setPrincipalPointAtOrigin(principalPointAtOrigin);
    }

    /**
     * Returns boolean indicating whether aspect ratio of focal distances (i.e.
     * vertical focal distance divided by horizontal focal distance) is known or
     * not.
     * Notice that focal distance aspect ratio is not related to image size
     * aspect ratio. Typically, LCD sensor cells are square and hence aspect
     * ratio of focal distances is known and equal to 1.
     * This value is only taken into account if skewness is assumed to be zero,
     * otherwise it is ignored.
     *
     * @return true if focal distance aspect ratio is known, false otherwise.
     */
    public boolean isFocalDistanceAspectRatioKnown() {
        return daqEstimator.isFocalDistanceAspectRatioKnown();
    }

    /**
     * Sets value indicating whether aspect ratio of focal distances (i.e.
     * vertical focal distance divided by horizontal focal distance) is known or
     * not.
     * Notice that focal distance aspect ratio is not related to image size
     * aspect ratio. Typically, LCD sensor cells are square and hence aspect
     * ratio of focal distances is known and equal to 1.
     * This value is only taken into account if skewness is assumed to be zero,
     * otherwise it is ignored.
     *
     * @param focalDistanceAspectRatioKnown true if focal distance aspect ratio
     *                                      is known, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setFocalDistanceAspectRatioKnown(final boolean focalDistanceAspectRatioKnown) throws LockedException {
        checkNotLocked();
        daqEstimator.setFocalDistanceAspectRatioKnown(focalDistanceAspectRatioKnown);
    }

    /**
     * Returns aspect ratio of focal distances (i.e. vertical focal distance
     * divided by horizontal focal distance).
     * This value is only taken into account if skewness is assumed to be zero
     * and focal distance aspect ratio is marked as known, otherwise it is
     * ignored.
     * By default, this is 1.0, since it is taken into account that typically
     * LCD sensor cells are square and hence aspect ratio focal distances is
     * known and equal to 1.
     * Notice that focal distance aspect ratio is not related to image size
     * aspect ratio.
     * Notice that a negative aspect ratio indicates that vertical axis is
     * reversed. This can be useful in some situations where image vertical
     * coordinates are reversed respect to the physical world (i.e. in computer
     * graphics typically image vertical coordinates go downwards, while in
     * physical world they go upwards).
     *
     * @return aspect ratio of focal distances.
     */
    public double getFocalDistanceAspectRatio() {
        return daqEstimator.getFocalDistanceAspectRatio();
    }

    /**
     * Sets aspect ratio of focal distances (i.e. vertical focal distance
     * divided by horizontal focal distance).
     * This value is only taken into account if skewness is assumed to be zero
     * and focal distance aspect ratio is marked as known, otherwise it is
     * ignored.
     * By default, this is 1.0, since it is taken into account that typically
     * LCD sensor cells are square and hence aspect ratio focal distances is
     * known and equal to 1.
     * Notice that focal distance aspect ratio is not related to image size
     * aspect ratio
     * Notice that a negative aspect ratio indicates that vertical axis is
     * reversed. This can be useful in some situations where image vertical
     * coordinates are reversed respect to the physical world (i.e. in computer
     * graphics typically image vertical coordinates go downwards, while in
     * physical world they go upwards).
     *
     * @param focalDistanceAspectRatio aspect ratio of focal distances to be set.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if focal distance aspect ratio is too
     *                                  close to zero, as it might produce numerical instabilities.
     */
    public void setFocalDistanceAspectRatio(final double focalDistanceAspectRatio) throws LockedException {
        checkNotLocked();
        daqEstimator.setFocalDistanceAspectRatio(focalDistanceAspectRatio);
    }

    /**
     * Indicates whether a singular DAQ is enforced or not.
     * Dual Absolute Quadric is singular (has rank 3) in any projective space,
     * however, due to noise in samples, estimated DAQ might not be fully
     * singular.
     *
     * @return true when singular DAQ is enforced, false otherwise.
     */
    public boolean isSingularityEnforced() {
        return daqEstimator.isSingularityEnforced();
    }

    /**
     * Specifies whether a singular DAQ is enforced or not.
     * Dual Absolute Quadric is singular (has rank 3) in any projective space,
     * however, due to noise in samples, estimated DAQ might not be fully
     * singular.
     *
     * @param singularityEnforced true when singular DAQ is enforced, false
     *                            otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setSingularityEnforced(final boolean singularityEnforced) throws LockedException {
        checkNotLocked();
        daqEstimator.setSingularityEnforced(singularityEnforced);
    }

    /**
     * Indicates whether enforced singularity will be validated by checking that
     * determinant of estimated Dual Absolute Quadric (DAQ) is below a certain
     * threshold.
     *
     * @return true if enforced singularity is validated, false otherwise.
     */
    public boolean isEnforcedSingularityValidated() {
        return daqEstimator.isEnforcedSingularityValidated();
    }

    /**
     * Specifies whether enforced singularity will be validated by checking that
     * determinant of estimated Dual Absolute Quadric (DAQ) is below a certain
     * threshold.
     *
     * @param validateEnforcedSingularity true if enforced singularity is
     *                                    validated, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setEnforcedSingularityValidated(final boolean validateEnforcedSingularity) throws LockedException {
        checkNotLocked();
        daqEstimator.setEnforcedSingularityValidated(validateEnforcedSingularity);
    }

    /**
     * Returns threshold to determine whether estimated Dual Absolute Quadric
     * (DAQ) has rank 3 or not when validation is enabled.
     *
     * @return threshold to determine whether estimated DAQ has rank 3 or not.
     */
    public double getDeterminantThreshold() {
        return daqEstimator.getDeterminantThreshold();
    }

    /**
     * Sets threshold to determine whether estimated Dual Absolute Quadric (DAQ)
     * has rank 3 or not when validation is enabled.
     *
     * @param determinantThreshold threshold to determine whether estimated DAQ
     *                             has rank 3 or not.
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws LockedException          if estimator is locked.
     */
    public void setDeterminantThreshold(final double determinantThreshold) throws LockedException {
        checkNotLocked();
        daqEstimator.setDeterminantThreshold(determinantThreshold);
    }

    /**
     * Obtains the list of cameras used to estimate the Dual Absolute Quadric
     * (DAQ).
     *
     * @return list of cameras to estimate the DAQ.
     */
    public List<PinholeCamera> getCameras() {
        return cameras;
    }

    /**
     * Sets the list of cameras used to estimate the Dual Absolute Quadric
     * (DAQ).
     *
     * @param cameras list of cameras used to estimate the DAQ.
     * @throws IllegalArgumentException if list is null.
     * @throws LockedException          if estimator is locked.
     */
    public final void setCameras(final List<PinholeCamera> cameras) throws LockedException {
        checkNotLocked();
        internalSetCameras(cameras);
    }

    /**
     * Gets the covariances of the elements of each camera matrix.
     *
     * @return covariances of the cameras, or null if not provided.
     */
    public List<Matrix> getCovariances() {
        return covariances;
    }

    /**
     * Sets the covariances of the elements of each camera matrix, used to compute the covariance of the estimated
     * intrinsic parameters.
     * <p>
     * The list is parallel to the list of cameras. Each covariance is a 12 x 12 matrix respect to the elements of
     * the camera matrix in the order of {@code camera.getInternalMatrix().toArray(false)}, which is by rows (m11, m12,
     * m13, m14, m21, ...). Elements are taken as they are when the estimation starts. The covariance of the intrinsic
     * parameters is only computed if there is one covariance for every camera.
     *
     * @param covariances covariances of the cameras. Both the list and its elements can be null.
     * @throws LockedException          if estimator is locked.
     * @throws IllegalArgumentException if a non-null covariance is not 12 x 12.
     */
    public void setCovariances(final List<Matrix> covariances) throws LockedException {
        checkNotLocked();
        IntrinsicCovariancePropagation.checkCovariances(covariances, CAMERA_ELEMENTS);
        this.covariances = covariances;
    }

    /**
     * Gets the covariance of the intrinsic parameters of the last estimation, which are those of the dual image of
     * the absolute conic of the estimated quadric.
     * <p>
     * A robust estimation returns the solution of the best minimal subset of cameras, hence this is the covariance of
     * that solution and it only accounts for the covariances of the cameras of that subset. It is a symmetric 5 x 5
     * matrix respect to the horizontal focal length, the vertical focal length, the horizontal principal point, the
     * vertical principal point and the skewness, in that order. Parameters fixed by the constraints have zero
     * covariance.
     *
     * @return covariance of the intrinsic parameters, or null if nothing has been estimated, if the covariance of
     * some camera was missing, or if it could not be computed. It is always null when the rank-3 constraint is enforced (see
     * {@link #isSingularityEnforced()}), which is the default, because the estimation cannot then be differentiated
     * reliably.
     */
    public Matrix getIntrinsicParametersCovariance() {
        return intrinsicParametersCovariance;
    }

    /**
     * Returns minimum number of required cameras needed to estimate the
     * Dual Absolute Quadric (DAQ).
     * At least 8 equations are needed to solve the DAQ
     * For each imposed constraint, one less equation is required.
     * Depending on the number of constraints more or less cameras will be
     * required.
     * If zero skewness is enforced, a solution is available with 8 cameras.
     * If zero skewness and focal distance aspect ratio is known, then a
     * solution is available with 4 cameras.
     * If principal point is located at origin, then a solution is available
     * with 4 cameras.
     * If zero skewness and principal point at origin are enforced, then a
     * solution is available with 3 cameras
     * If zero skewness is enforced, focal distance aspect ratio is known and
     * principal point is at origin, then a solution is available with 2
     * cameras.
     * NOTE: minimum number of cameras considers only the cameras providing
     * additional information. If a camera is equivalent to another one or does
     * not provide additional information (such as a camera at the origin with
     * no rotation), then more cameras will be needed.
     *
     * @return minimum number of required cameras needed to estimate the Dual
     * Absolute Quadric (DAQ) or -1 if constraints configurations is not valid.
     */
    public int getMinNumberOfRequiredCameras() {
        return daqEstimator.getMinNumberOfRequiredCameras();
    }

    /**
     * Indicates whether current constraints are enough to start the estimation.
     * In order to obtain a linear solution for the DAQ estimation, we need at
     * least the principal point at origin constraint.
     *
     * @return true if constraints are valid, false otherwise.
     */
    public boolean areValidConstraints() {
        return daqEstimator.areValidConstraints();
    }

    /**
     * Returns value indicating whether required data has been provided so that
     * DAQ estimation can start.
     * If true, estimator is ready to compute the DAQ, otherwise more data needs
     * to be provided.
     *
     * @return true if estimator is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return cameras != null && cameras.size() >= getMinNumberOfRequiredCameras() && areValidConstraints();
    }

    /**
     * Returns quality scores corresponding to each camera.
     * The larger the score value the better the quality of the camera.
     * This implementation always returns null.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @return quality scores corresponding to each camera.
     */
    public double[] getQualityScores() {
        return null;
    }

    /**
     * Sets quality scores corresponding to each camera.
     * The larger the score value the better the quality of the camera.
     * This implementation makes no action.
     * Subclasses using quality scores must implement proper behaviour.
     *
     * @param qualityScores quality scores corresponding to each camera.
     * @throws LockedException          if robust estimator is locked because an
     *                                  estimation is already in progress.
     * @throws IllegalArgumentException if provided quality scores length is
     *                                  smaller than minimum required number of cameras.
     */
    public void setQualityScores(final double[] qualityScores) throws LockedException {
    }

    /**
     * Estimates the Dual Absolute Quadric using provided cameras.
     *
     * @return estimated Dual Absolute Quadric (DAQ).
     * @throws LockedException          if robust estimator is locked.
     * @throws NotReadyException        if no valid input data has already been
     *                                  provided.
     * @throws RobustEstimatorException if estimation fails for any reason
     *                                  (i.e. numerical instability, no solution available, etc).
     */
    public abstract DualAbsoluteQuadric estimate() throws LockedException, NotReadyException, RobustEstimatorException;

    /**
     * Returns method being used for robust estimation.
     *
     * @return method being used for robust estimation.
     */
    public abstract RobustEstimatorMethod getMethod();

    /**
     * Creates a dual absolute quadric robust estimator using provided method.
     *
     * @param method method of a robust estimator algorithm to estimate best
     *               DAQ.
     * @return an instance of a dual absolute quadric robust estimator.
     */
    public static DualAbsoluteQuadricRobustEstimator create(final RobustEstimatorMethod method) {
        return switch (method) {
            case MSAC -> new MSACDualAbsoluteQuadricRobustEstimator();
            case RANSAC -> new RANSACDualAbsoluteQuadricRobustEstimator();
            case PROSAC -> new PROSACDualAbsoluteQuadricRobustEstimator();
            case PROMEDS -> new PROMedSDualAbsoluteQuadricRobustEstimator();
            default -> new LMedSDualAbsoluteQuadricRobustEstimator();
        };
    }

    /**
     * Creates a dual absolute quadric robust estimator using provided
     * cameras.
     *
     * @param cameras       list of cameras.
     * @param qualityScores quality scores corresponding to each camera.
     * @param method        method of a robust estimator algorithm to estimate best
     *                      DAQ.
     * @return an instance of a dual absolute quadric robust estimator.
     * @throws IllegalArgumentException if provided list of cameras and quality
     *                                  scores don't have the same size or size is too short.
     */
    public static DualAbsoluteQuadricRobustEstimator create(
            final List<PinholeCamera> cameras, final double[] qualityScores, final RobustEstimatorMethod method) {
        return switch (method) {
            case MSAC -> new MSACDualAbsoluteQuadricRobustEstimator(cameras);
            case RANSAC -> new RANSACDualAbsoluteQuadricRobustEstimator(cameras);
            case PROSAC -> new PROSACDualAbsoluteQuadricRobustEstimator(cameras, qualityScores);
            case PROMEDS -> new PROMedSDualAbsoluteQuadricRobustEstimator(cameras, qualityScores);
            default -> new LMedSDualAbsoluteQuadricRobustEstimator(cameras);
        };
    }

    /**
     * Creates a dual absolute quadric robust estimator using provided
     * cameras.
     *
     * @param cameras list of cameras.
     * @param method  method of a robust estimator algorithm to estimate
     *                best DAQ.
     * @return an instance of a dual absolute quadric robust estimator.
     * @throws IllegalArgumentException if provided list of cameras is too
     *                                  short.
     */
    public static DualAbsoluteQuadricRobustEstimator create(
            final List<PinholeCamera> cameras, final RobustEstimatorMethod method) {
        return switch (method) {
            case MSAC -> new MSACDualAbsoluteQuadricRobustEstimator(cameras);
            case RANSAC -> new RANSACDualAbsoluteQuadricRobustEstimator(cameras);
            case PROSAC -> new PROSACDualAbsoluteQuadricRobustEstimator(cameras);
            case PROMEDS -> new PROMedSDualAbsoluteQuadricRobustEstimator(cameras);
            default -> new LMedSDualAbsoluteQuadricRobustEstimator(cameras);
        };
    }

    /**
     * Creates a dual absolute quadric robust estimator using default method.
     *
     * @return an instance of a dual absolute quadric robust estimator.
     */
    public static DualAbsoluteQuadricRobustEstimator create() {
        return create(DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a dual absolute quadric robust estimator using provided
     * cameras.
     *
     * @param cameras       list of cameras.
     * @param qualityScores quality scores corresponding to each camera.
     * @return an instance of a dual absolute quadric robust estimator.
     * @throws IllegalArgumentException if provided list of cameras and quality
     *                                  scores don't have the same size or size is too short.
     */
    public static DualAbsoluteQuadricRobustEstimator create(
            final List<PinholeCamera> cameras, final double[] qualityScores) {
        return create(cameras, qualityScores, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Creates a dual absolute quadric robust estimator using provided
     * cameras.
     *
     * @param cameras list of cameras.
     * @return an instance of a dual absolute quadric robust estimator.
     * @throws IllegalArgumentException if provided list of cameras is too
     *                                  short.
     */
    public static DualAbsoluteQuadricRobustEstimator create(final List<PinholeCamera> cameras) {
        return create(cameras, DEFAULT_ROBUST_METHOD);
    }

    /**
     * Computes the residual between a dual absolute quadric (DAQ) and a pinhole
     * camera.
     *
     * @param daq    a dual absolute quadric (DAQ).
     * @param camera a camera.
     * @return residual.
     */
    protected double residual(final DualAbsoluteQuadric daq, final PinholeCamera camera) {

        daq.normalize();
        final var e = DualAbsoluteQuadricEquations.CameraElements.of(camera);

        var residual = 0.0;
        if (isPrincipalPointAtOrigin()) {
            if (isZeroSkewness()) {
                if (isFocalDistanceAspectRatioKnown()) {
                    // p2T*daq*p1 = 0
                    residual += residual2ndRowAnd1stRow(daq, e);

                    // p3T*daq*p1 = 0
                    residual += residual3rdRowAnd1stRow(daq, e);

                    // p3T*daw*p2 = 0
                    residual += residual3rdRowAnd2ndRow(daq, e);

                    // p1T*daq*p1*aspectRatio^2 = p2T*daq*p1
                    residual += residual1stRowEqualTo2ndRow(daq, e);
                } else {
                    // p2T*daq*p1 = 0
                    residual += residual2ndRowAnd1stRow(daq, e);

                    // p3T*daq*p1 = 0
                    residual += residual3rdRowAnd1stRow(daq, e);

                    //p3T*daq*p2 = 0
                    residual += residual3rdRowAnd2ndRow(daq, e);
                }
            } else {
                // p3T*daq*p1 = 0
                residual += residual3rdRowAnd1stRow(daq, e);

                // p3T*daq*p2 = 0
                residual += residual3rdRowAnd2ndRow(daq, e);
            }
        } else {
            return Double.MAX_VALUE;
        }

        return residual;
    }

    /**
     * Runs a robust estimation while this instance is locked and computes the covariance of the intrinsic
     * parameters of the solution of the winning subset of cameras, if there is one covariance for every camera.
     *
     * @param innerListener listener used by the underlying robust estimator.
     * @param estimation    estimation to be run.
     * @return estimated Dual Absolute Quadric (DAQ).
     * @throws LockedException          if this estimator is already locked because an estimation is in progress.
     * @throws NotReadyException        if provided input data is not enough to start the estimation.
     * @throws RobustEstimatorException if estimation fails for any reason.
     */
    final DualAbsoluteQuadric estimateWithCovariance(
            final DualAbsoluteQuadricInnerListener innerListener, final Estimation<DualAbsoluteQuadric> estimation)
            throws LockedException, NotReadyException, RobustEstimatorException {
        return estimateLocked(() -> {
            intrinsicParametersCovariance = null;

            // cameras are copied before the estimation, which normalizes them
            final var matrices = IntrinsicCovariancePropagation.areUsable(covariances, cameras.size())
                    ? copyCameraMatrices() : null;

            final var result = estimation.estimate();

            if (matrices != null) {
                intrinsicParametersCovariance = subsetCovariance(matrices, innerListener.subsetOf(result));
            }
            return result;
        });
    }

    /**
     * Computes residual for the equation p2T*daq*p1.
     *
     * @param daq estimated DAQ.
     * @param e   elements of the normalized camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual2ndRowAnd1stRow(final DualAbsoluteQuadric daq,
            final DualAbsoluteQuadricEquations.CameraElements e) {

        final var q = QuadricCoefficients.of(daq);

        return q.a() * e.p21() * e.p11() + q.b() * e.p22() * e.p12() + q.c() * e.p23() * e.p13()
                + q.d() * (e.p22() * e.p11() + e.p21() * e.p12())
                + q.e() * (e.p23() * e.p12() + e.p22() * e.p13()) + q.f() * (e.p23() * e.p11() + e.p21() * e.p13())
                + q.g() * (e.p24() * e.p11() + e.p21() * e.p14()) + q.h() * (e.p24() * e.p12() + e.p22() * e.p14())
                + q.i() * (e.p24() * e.p13() + e.p23() * e.p14()) + q.j() * e.p24() * e.p14();
    }

    /**
     * Computes residual for the equation p3T*daq*p1.
     *
     * @param daq estimated DAQ.
     * @param e   elements of the normalized camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual3rdRowAnd1stRow(final DualAbsoluteQuadric daq,
            final DualAbsoluteQuadricEquations.CameraElements e) {

        final var q = QuadricCoefficients.of(daq);

        return q.a() * e.p31() * e.p11() + q.b() * e.p32() * e.p12() + q.c() * e.p33() * e.p13()
                + q.d() * (e.p32() * e.p11() + e.p32() * e.p12())
                + q.e() * (e.p33() * e.p12() + e.p32() * e.p13()) + q.f() * (e.p33() * e.p11() + e.p31() * e.p13())
                + q.g() * (e.p34() * e.p11() + e.p31() * e.p14()) + q.h() * (e.p34() * e.p12() + e.p32() * e.p14())
                + q.i() * (e.p34() * e.p13() + e.p13() * e.p14()) + q.j() * e.p34() * e.p14();
    }

    /**
     * Computes residual for the equation p3T*daq*p2.
     *
     * @param daq estimated DAQ.
     * @param e   elements of the normalized camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual3rdRowAnd2ndRow(final DualAbsoluteQuadric daq,
            final DualAbsoluteQuadricEquations.CameraElements e) {

        final var q = QuadricCoefficients.of(daq);

        return q.a() * e.p31() * e.p21() + q.b() * e.p32() * e.p22() + q.c() * e.p33() * e.p23()
                + q.d() * (e.p32() * e.p21() + e.p31() * e.p22())
                + q.e() * (e.p33() * e.p22() + e.p32() * e.p23()) + q.f() * (e.p33() * e.p21() + e.p31() * e.p23())
                + q.g() * (e.p34() * e.p21() + e.p31() * e.p24()) + q.h() * (e.p34() * e.p22() + e.p32() * e.p24())
                + q.i() * (e.p34() * e.p23() + e.p33() * e.p24()) + q.j() * e.p34() * e.p24();
    }

    /**
     * Computes residual for the equation p1T*daq*p1 = r^2*p2T*daq*p2.
     *
     * @param daq estimated DAQ.
     * @param e   elements of the normalized camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual1stRowEqualTo2ndRow(final DualAbsoluteQuadric daq,
            final DualAbsoluteQuadricEquations.CameraElements e) {

        final var r = getFocalDistanceAspectRatio();
        final var r2 = r * r;

        final var q = QuadricCoefficients.of(daq);

        return q.a() * (e.p11() * e.p11() * r2 - e.p21() * e.p21()) + q.b() * (e.p12() * e.p12() * r2
                - e.p22() * e.p22())
                + q.c() * (e.p13() * e.p13() * r2 - e.p23() * e.p23()) + q.d() * 2.0 * (e.p12() * e.p11() * r2
                - e.p22() * e.p21())
                + q.e() * 2.0 * (e.p13() * e.p12() * r2 - e.p23() * e.p22())
                + q.f() * 2.0 * (e.p13() * e.p11() * r2 - e.p23() * e.p21())
                + q.g() * 2.0 * (e.p14() * e.p11() * r2 - e.p24() * e.p21())
                + q.h() * 2.0 * (e.p14() * e.p12() * r2 - e.p24() * e.p22())
                + q.i() * 2.0 * (e.p14() * e.p13() * r2 - e.p24() * e.p23()) + q.j() * (e.p14() * e.p14() * r2
                - e.p24() * e.p24());
    }

    /**
     * Copies the matrices of the cameras.
     *
     * @return copies of the matrices of the cameras.
     */
    private List<Matrix> copyCameraMatrices() {
        final var result = new ArrayList<Matrix>(cameras.size());
        for (final var camera : cameras) {
            result.add(new Matrix(camera.getInternalMatrix()));
        }
        return result;
    }

    /**
     * Computes the covariance of the intrinsic parameters estimated from a subset of cameras, using the inner
     * estimator.
     *
     * @param matrices matrices of all the cameras as they were when the estimation started.
     * @param subset   indices of the cameras of the subset.
     * @return covariance of the intrinsic parameters, or null if it cannot be computed.
     * @throws com.irurueta.numerical.LockedException if the inner estimator is locked.
     */
    private Matrix subsetCovariance(final List<Matrix> matrices, final int[] subset)
            throws com.irurueta.numerical.LockedException {
        final var subsetCameras = new ArrayList<PinholeCamera>(subset.length);
        final var subsetCovariances = new ArrayList<Matrix>(subset.length);
        try {
            for (final var index : subset) {
                subsetCameras.add(new PinholeCamera(matrices.get(index)));
                subsetCovariances.add(covariances.get(index));
            }

            daqEstimator.setCameras(subsetCameras);
            daqEstimator.setCovariances(subsetCovariances);
            try {
                daqEstimator.estimate();
                return daqEstimator.getIntrinsicParametersCovariance();
            } finally {
                daqEstimator.setCovariances(null);
            }
        } catch (final LockedException e) {
            throw new com.irurueta.numerical.LockedException(e);
        } catch (final AlgebraException | NotReadyException | DualAbsoluteQuadricEstimatorException e) {
            return null;
        }
    }

    /**
     * Sets list of newCameras.
     * This method does not check whether estimator is locked.
     *
     * @param newCameras list of newCameras to estimate DAQ.
     * @throws IllegalArgumentException if provided list of newCameras is null
     *                                  or too small.
     */
    private void internalSetCameras(final List<PinholeCamera> newCameras) {
        if (newCameras == null || newCameras.size() < getMinNumberOfRequiredCameras()) {
            throw new IllegalArgumentException();
        }
        this.cameras = newCameras;
    }

    /**
     * Coefficients of a dual absolute quadric, read once to evaluate the residuals of the constraints.
     *
     * @param a a coefficient.
     * @param b b coefficient.
     * @param c c coefficient.
     * @param d d coefficient.
     * @param e e coefficient.
     * @param f f coefficient.
     * @param g g coefficient.
     * @param h h coefficient.
     * @param i i coefficient.
     * @param j j coefficient.
     */
    private record QuadricCoefficients(
            double a, double b, double c, double d, double e, double f, double g, double h, double i, double j) {

        /**
         * Reads the coefficients of provided dual absolute quadric.
         *
         * @param daq dual absolute quadric.
         * @return coefficients of the dual absolute quadric.
         */
        static QuadricCoefficients of(final DualAbsoluteQuadric daq) {
            return new QuadricCoefficients(daq.getA(), daq.getB(), daq.getC(), daq.getD(), daq.getE(), daq.getF(),
                    daq.getG(), daq.getH(), daq.getI(), daq.getJ());
        }
    }
}
