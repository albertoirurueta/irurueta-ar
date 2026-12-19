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

import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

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
     * Cameras to estimate dual absolute quadric (DAQ).
     */
    protected List<PinholeCamera> cameras;

    /**
     * Internal non-robust estimator of DAQ.
     */
    protected final LMSEDualAbsoluteQuadricEstimator daqEstimator;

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
        camera.normalize();
        final var cameraMatrix = camera.getInternalMatrix();

        final var p11 = cameraMatrix.getElementAt(0, 0);
        final var p21 = cameraMatrix.getElementAt(1, 0);
        final var p31 = cameraMatrix.getElementAt(2, 0);

        final var p12 = cameraMatrix.getElementAt(0, 1);
        final var p22 = cameraMatrix.getElementAt(1, 1);
        final var p32 = cameraMatrix.getElementAt(2, 1);

        final var p13 = cameraMatrix.getElementAt(0, 2);
        final var p23 = cameraMatrix.getElementAt(1, 2);
        final var p33 = cameraMatrix.getElementAt(2, 2);

        final var p14 = cameraMatrix.getElementAt(0, 3);
        final var p24 = cameraMatrix.getElementAt(1, 3);
        final var p34 = cameraMatrix.getElementAt(2, 3);

        var residual = 0.0;
        if (isPrincipalPointAtOrigin()) {
            if (isZeroSkewness()) {
                if (isFocalDistanceAspectRatioKnown()) {
                    // p2T*daq*p1 = 0
                    residual += residual2ndRowAnd1stRow(daq, p11, p21, p12, p22, p13, p23, p14, p24);

                    // p3T*daq*p1 = 0
                    residual += residual3rdRowAnd1stRow(daq, p11, p31, p12, p32, p13, p33, p14, p34);

                    // p3T*daw*p2 = 0
                    residual += residual3rdRowAnd2ndRow(daq, p21, p31, p22, p32, p23, p33, p24, p34);

                    // p1T*daq*p1*aspectRatio^2 = p2T*daq*p1
                    residual += residual1stRowEqualTo2ndRow(daq, p11, p21, p12, p22, p13, p23, p14, p24);
                } else {
                    // p2T*daq*p1 = 0
                    residual += residual2ndRowAnd1stRow(daq, p11, p21, p12, p22, p13, p23, p14, p24);

                    // p3T*daq*p1 = 0
                    residual += residual3rdRowAnd1stRow(daq, p11, p31, p12, p32, p13, p33, p14, p34);

                    //p3T*daq*p2 = 0
                    residual += residual3rdRowAnd2ndRow(daq, p21, p31, p22, p32, p23, p33, p24, p34);
                }
            } else {
                // p3T*daq*p1 = 0
                residual += residual3rdRowAnd1stRow(daq, p11, p31, p12, p32, p13, p33, p14, p34);

                // p3T*daq*p2 = 0
                residual += residual3rdRowAnd2ndRow(daq, p21, p31, p22, p32, p23, p33, p24, p34);
            }
        } else {
            return Double.MAX_VALUE;
        }

        return residual;
    }

    /**
     * Computes residual for the equation p2T*daq*p1.
     *
     * @param daq estimated DAQ.
     * @param p11 element (1,1) of camera matrix.
     * @param p21 element (2,1) of camera matrix.
     * @param p12 element (1,2) of camera matrix.
     * @param p22 element (2,2) of camera matrix.
     * @param p13 element (1,3) of camera matrix.
     * @param p23 element (2,3) of camera matrix.
     * @param p14 element (1,4) of camera matrix.
     * @param p24 element (2,4) of camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual2ndRowAnd1stRow(
            final DualAbsoluteQuadric daq, final double p11, final double p21, final double p12, final double p22,
            final double p13, final double p23, final double p14, final double p24) {

        final var q = QuadricCoefficients.of(daq);

        return q.a() * p21 * p11 + q.b() * p22 * p12 + q.c() * p23 * p13 + q.d() * (p22 * p11 + p21 * p12)
                + q.e() * (p23 * p12 + p22 * p13) + q.f() * (p23 * p11 + p21 * p13)
                + q.g() * (p24 * p11 + p21 * p14) + q.h() * (p24 * p12 + p22 * p14)
                + q.i() * (p24 * p13 + p23 * p14) + q.j() * p24 * p14;
    }

    /**
     * Computes residual for the equation p3T*daq*p1.
     *
     * @param daq estimated DAQ.
     * @param p11 element (1,1) of camera matrix.
     * @param p31 element (3,1) of camera matrix.
     * @param p12 element (1,2) of camera matrix.
     * @param p32 element (3,2) of camera matrix.
     * @param p13 element (1,3) of camera matrix.
     * @param p33 element (3,3) of camera matrix.
     * @param p14 element (1,4) of camera matrix.
     * @param p34 element (3,4) of camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual3rdRowAnd1stRow(
            final DualAbsoluteQuadric daq, final double p11, final double p31, final double p12, final double p32,
            final double p13, final double p33, final double p14, final double p34) {

        final var q = QuadricCoefficients.of(daq);

        return q.a() * p31 * p11 + q.b() * p32 * p12 + q.c() * p33 * p13 + q.d() * (p32 * p11 + p32 * p12)
                + q.e() * (p33 * p12 + p32 * p13) + q.f() * (p33 * p11 + p31 * p13)
                + q.g() * (p34 * p11 + p31 * p14) + q.h() * (p34 * p12 + p32 * p14)
                + q.i() * (p34 * p13 + p13 * p14) + q.j() * p34 * p14;
    }

    /**
     * Computes residual for the equation p3T*daq*p2.
     *
     * @param daq estimated DAQ.
     * @param p21 element (2,1) of camera matrix.
     * @param p31 element (3,1) of camera matrix.
     * @param p22 element (2,2) of camera matrix.
     * @param p32 element (3,2) of camera matrix.
     * @param p23 element (2,3) of camera matrix.
     * @param p33 element (3,3) of camera matrix.
     * @param p24 element (2,4) of camera matrix.
     * @param p34 element (3,4) of camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual3rdRowAnd2ndRow(
            final DualAbsoluteQuadric daq, final double p21, final double p31, final double p22, final double p32,
            final double p23, final double p33, final double p24, final double p34) {

        final var q = QuadricCoefficients.of(daq);

        return q.a() * p31 * p21 + q.b() * p32 * p22 + q.c() * p33 * p23 + q.d() * (p32 * p21 + p31 * p22)
                + q.e() * (p33 * p22 + p32 * p23) + q.f() * (p33 * p21 + p31 * p23)
                + q.g() * (p34 * p21 + p31 * p24) + q.h() * (p34 * p22 + p32 * p24)
                + q.i() * (p34 * p23 + p33 * p24) + q.j() * p34 * p24;
    }

    /**
     * Computes residual for the equation p1T*daq*p1 = r^2*p2T*daq*p2.
     *
     * @param daq estimated DAQ.
     * @param p11 element (1,1) of camera matrix.
     * @param p21 element (2,1) of camera matrix.
     * @param p12 element (1,2) of camera matrix.
     * @param p22 element (2,2) of camera matrix.
     * @param p13 element (1,3) of camera matrix.
     * @param p23 element (2,3) of camera matrix.
     * @param p14 element (1,4) of camera matrix.
     * @param p24 element (2,4) of camera matrix.
     * @return obtained residual (ideally should be zero).
     */
    private double residual1stRowEqualTo2ndRow(
            final DualAbsoluteQuadric daq, final double p11, final double p21, final double p12, final double p22,
            final double p13, final double p23, final double p14, final double p24) {

        final var r = getFocalDistanceAspectRatio();
        final var r2 = r * r;

        final var q = QuadricCoefficients.of(daq);

        return q.a() * (p11 * p11 * r2 - p21 * p21) + q.b() * (p12 * p12 * r2 - p22 * p22)
                + q.c() * (p13 * p13 * r2 - p23 * p23) + q.d() * 2.0 * (p12 * p11 * r2 - p22 * p21)
                + q.e() * 2.0 * (p13 * p12 * r2 - p23 * p22) + q.f() * 2.0 * (p13 * p11 * r2 - p23 * p21)
                + q.g() * 2.0 * (p14 * p11 * r2 - p24 * p21) + q.h() * 2.0 * (p14 * p12 * r2 - p24 * p22)
                + q.i() * 2.0 * (p14 * p13 * r2 - p24 * p23) + q.j() * (p14 * p14 * r2 - p24 * p24);
    }

    /**
     * Sets list of cameras.
     * This method does not check whether estimator is locked.
     *
     * @param cameras list of cameras to estimate DAQ.
     * @throws IllegalArgumentException if provided list of cameras is null
     *                                  or too small.
     */
    private void internalSetCameras(final List<PinholeCamera> cameras) {
        if (cameras == null || cameras.size() < getMinNumberOfRequiredCameras()) {
            throw new IllegalArgumentException();
        }
        this.cameras = cameras;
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
