/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.calibration;

import com.irurueta.algebra.Matrix;
import com.irurueta.ar.calibration.estimators.ImageOfAbsoluteConicRobustEstimator;
import com.irurueta.ar.calibration.estimators.ImageOfAbsoluteConicRobustEstimatorListener;
import com.irurueta.ar.calibration.estimators.LMedSImageOfAbsoluteConicRobustEstimator;
import com.irurueta.ar.calibration.estimators.MSACImageOfAbsoluteConicRobustEstimator;
import com.irurueta.ar.calibration.estimators.PROMedSImageOfAbsoluteConicRobustEstimator;
import com.irurueta.ar.calibration.estimators.PROSACImageOfAbsoluteConicRobustEstimator;
import com.irurueta.ar.calibration.estimators.RANSACImageOfAbsoluteConicRobustEstimator;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.estimators.*;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.Collections;
import java.util.List;
import java.util.logging.Level;
import java.util.logging.Logger;

/**
 * Calibrates a camera in order to find its intrinsic parameters and other
 * parameters such as radial distortion.
 * Instances are not thread-safe: they are meant to be confined to a single thread, so their settings and progress
 * counters are not published to other threads.
 */
public abstract class CameraCalibrator {

    /**
     * Default robust estimator method to be used for homography estimations.
     */
    public static final RobustEstimatorMethod DEFAULT_HOMOGRAPHY_METHOD = RobustEstimatorMethod.PROSAC;

    /**
     * Default robust estimator method to be used for IAC estimation.
     */
    public static final RobustEstimatorMethod DEFAULT_IAC_METHOD = RobustEstimatorMethod.PROSAC;

    /**
     * Indicates whether radial distortion must be estimated or not by default.
     */
    public static final boolean DEFAULT_ESTIMATE_RADIAL_DISTORTION = true;

    /**
     * Default amount of progress variation before notifying a change in
     * estimation progress. By default, this is set to 5%.
     */
    public static final float DEFAULT_PROGRESS_DELTA = 0.05f;

    /**
     * Minimum allowed value for progress delta.
     */
    public static final float MIN_PROGRESS_DELTA = 0.0f;

    /**
     * Maximum allowed value for progress delta.
     */
    public static final float MAX_PROGRESS_DELTA = 1.0f;

    /**
     * Indicates whether the covariance of the estimated parameters is kept by default.
     */
    public static final boolean DEFAULT_KEEP_COVARIANCE = true;

    /**
     * Default method used for camera calibration.
     * The default method uses an alternating technique where first intrinsic
     * parameters and camera pose are estimated without accounting for
     * distortion and then the results are used to obtain an initial guess
     * for distortion, which is then used to correct initially sampled points
     * and repeat the whole process until convergence is achieved.
     */
    public static final CameraCalibratorMethod DEFAULT_METHOD = CameraCalibratorMethod.ERROR_OPTIMIZATION;

    /**
     * Weight of each one of the two halves (homographies and image of absolute conic) of the
     * intrinsic estimation progress.
     */
    private static final float HALF_PROGRESS_WEIGHT = 0.5f;

    /**
     * Number of iterations of the least squares fit of each homography, which starts at the robust estimate.
     */
    private static final int HOMOGRAPHY_FIT_ITERATIONS = 10;

    /**
     * Number of times the markers of a view are selected again with its fitted homography, fitting it again.
     */
    private static final int HOMOGRAPHY_SELECTIONS = 2;

    /**
     * Number of standard deviations of the distance of a marker above which it is not used to fit a homography.
     */
    private static final double OUTLIER_FACTOR = 3.0;

    /**
     * Factor to convert the median of absolute values into a standard deviation.
     */
    private static final double MEDIAN_TO_STD = 1.4826;

    /**
     * Pattern used for camera calibration. Each pattern contains a unique
     * combination of 2D points that must be sampled using the camera to be
     * calibrated.
     */
    protected Pattern2D pattern;

    /**
     * List of samples obtained from different pictures using the same camera
     * device (or same camera model). Several samples can be used to calibrate
     * the camera. The more samples are used, typically the better the results.
     */
    protected List<CameraCalibratorSample> samples;

    /**
     * Quality scores for samples. This can be used on certain
     * robust estimation methods of the IAC such as PROSAC and PROMedS.
     * If not provided, homography quality scores will be estimated based on
     * re-projection error and this value will be ignored.
     * Typically, this will not be provided, but it can be used in case that it
     * can be assured by some means that one sample is better than another.
     */
    protected double[] samplesQualityScores;

    /**
     * Estimated homographies from provided list of samples respect to provided
     * pattern.
     */
    protected List<Transformation2D> homographies;

    /**
     * Quality scores for estimated homographies to be used during IAC
     * estimation when PROSAC or PROMedS robust method is used. This value
     * is only computed when no samples quality scores are provided.
     * Homography quality scores are obtained based on re-projection error of
     * marker coordinates.
     */
    protected double[] homographyQualityScores;

    /**
     * Indicates whether homography quality scores need to be estimated if
     * samples quality scores are not provided.
     */
    protected boolean homographyQualityScoresRequired;

    /**
     * Estimated image of absolute conic. This can be used to obtain intrinsic
     * pinhole camera intrinsic parameters.
     */
    protected ImageOfAbsoluteConic iac;

    /**
     * Estimated intrinsic pinhole camera parameters. Intrinsic parameters
     * contain data related to the camera sensor such as focal length,
     * skewness or principal point. Except focal length, typically intrinsic
     * parameters are fixed, and even in some situations such as when camera
     * lens is fixed, focal length also remains constant. Because the latter is
     * true in most phone cameras, it can be considered that intrinsic
     * parameters remain constant for all phones of the same maker and model,
     * and for that reason a calibrator can be used with pictures taken from
     * different phones as long as they are the same phone model.
     */
    protected PinholeCameraIntrinsicParameters intrinsic;

    /**
     * Covariance of the estimated parameters, or null if it is not available.
     */
    protected Matrix covariance;

    /**
     * Estimated radial distortion. Radial distortion is inherent to the camera
     * lens, and remains constant as long as the lens doesn't change.
     * Because in most phone cameras the lens remains constant, lens distortion
     * can be modeled once for each phone model, and for that reason a single
     * calibrator can be used with pictures taken from different phones as long
     * as they are the same phone model.
     */
    protected RadialDistortion distortion;

    /**
     * Indicates whether radial distortion must be estimated or not.
     */
    protected boolean estimateRadialDistortion;

    /**
     * Robust estimator method to be used during homography estimation.
     * This will only be taken into account if more than 4 markers are detected
     * on a single sample, otherwise no robust method is used and a single LMSE
     * solution for the homography is found.
     */
    protected RobustEstimatorMethod homographyMethod;

    /**
     * Robust estimator method to be used during IAC estimation.
     * This will only be taken into account if more than 1 sample is provided,
     * otherwise no robust method is used and a single LMSE solution for the
     * IAC is found.
     */
    protected RobustEstimatorMethod imageOfAbsoluteConicMethod;

    /**
     * Robust estimator of homographies between sampled markers and ideal
     * pattern markers.
     */
    protected PointCorrespondenceProjectiveTransformation2DRobustEstimator homographyEstimator;

    /**
     * Robust estimator of the Image of Absolute Conic (IAC).
     */
    protected ImageOfAbsoluteConicRobustEstimator iacEstimator;

    /**
     * Listener for homography estimator.
     */
    protected ProjectiveTransformation2DRobustEstimatorListener homographyEstimatorListener;

    /**
     * Listener for image of absolute conic estimator.
     */
    protected ImageOfAbsoluteConicRobustEstimatorListener iacEstimatorListener;

    /**
     * Seed of the random sampling of the robust estimators used by this calibrator, or null (default) for
     * unseeded sampling.
     */
    protected Long seed;

    /**
     * Indicates whether this instance is locked because calibration is in
     * progress.
     */
    protected volatile boolean locked;

    /**
     * Amount of progress variation before notifying a progress change during
     * estimation.
     */
    protected float progressDelta;

    /**
     * Listener to notify when calibration starts, finishes or its progress
     * significantly changes.
     */
    protected CameraCalibratorListener listener;

    /**
     * Indicates progress of homography estimation.
     */
    protected float homographyProgress;

    /**
     * Indicates progress of homography estimation for all samples.
     */
    protected float sampleProgress;

    /**
     * Indicates progress of IAC estimation.
     */
    protected float iacProgress;

    /**
     * Indicates progress of estimation of intrinsic parameters.
     */
    protected float intrinsicProgress;

    /**
     * Indicates whether the covariance of the estimated parameters must be kept.
     */
    private volatile boolean covarianceKept = DEFAULT_KEEP_COVARIANCE;

    /**
     * Indicates whether the homography of the robust estimator is replaced by its least squares fit. It is only set to
     * false for measurements.
     */
    private volatile boolean homographyFitted = true;

    /**
     * Least squares fit of the homography of each sample made by the last estimation of the intrinsic parameters. It
     * has one element per sample, which is null when the sample has no homography or the fit is not determined.
     */
    private List<HomographyFit> homographyFits;

    /**
     * Markers of each sample used by its homography fit. It has one element per sample, which is null when all of
     * them are used.
     */
    private List<BitSet> homographyInliers;

    /**
     * Estimated camera of the calibrated device followed by the radial distortion of the lens in normalised
     * coordinates. It is only set once a calibration succeeds.
     */
    private DistortedPinholeCamera estimatedDistortedCamera;

    /**
     * Constructor.
     */
    protected CameraCalibrator() {
        pattern = null;
        homographies = null;
        homographyQualityScores = null;
        iac = null;
        intrinsic = null;
        distortion = null;
        estimateRadialDistortion = DEFAULT_ESTIMATE_RADIAL_DISTORTION;

        internalSetHomographyMethod(DEFAULT_HOMOGRAPHY_METHOD);
        internalSetImageOfAbsoluteConicMethod(DEFAULT_IAC_METHOD);

        samples = null;
        samplesQualityScores = null;

        progressDelta = DEFAULT_PROGRESS_DELTA;
    }

    /**
     * Constructor.
     *
     * @param pattern 2D pattern to use for calibration.
     * @param samples samples of the pattern taken with the camera to calibrate.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    protected CameraCalibrator(final Pattern2D pattern, final List<CameraCalibratorSample> samples) {
        this.pattern = pattern;
        homographies = null;
        homographyQualityScores = null;
        iac = null;
        intrinsic = null;
        distortion = null;
        estimateRadialDistortion = DEFAULT_ESTIMATE_RADIAL_DISTORTION;

        internalSetHomographyMethod(DEFAULT_HOMOGRAPHY_METHOD);
        internalSetImageOfAbsoluteConicMethod(DEFAULT_IAC_METHOD);

        internalSetSamples(samples);
        samplesQualityScores = null;

        progressDelta = DEFAULT_PROGRESS_DELTA;
    }

    /**
     * Constructor.
     *
     * @param pattern              2D pattern to use for calibration.
     * @param samples              samples of the pattern taken with the camera to calibrate.
     * @param samplesQualityScores quality scores for each sample.
     * @throws IllegalArgumentException if not enough samples are provided or if
     *                                  both samples and quality scores do not have the same size.
     */
    protected CameraCalibrator(final Pattern2D pattern, final List<CameraCalibratorSample> samples,
                               final double[] samplesQualityScores) {
        if (samples.size() != samplesQualityScores.length) {
            throw new IllegalArgumentException();
        }

        this.pattern = pattern;
        homographies = null;
        homographyQualityScores = null;
        iac = null;
        intrinsic = null;
        distortion = null;
        estimateRadialDistortion = DEFAULT_ESTIMATE_RADIAL_DISTORTION;

        internalSetHomographyMethod(DEFAULT_HOMOGRAPHY_METHOD);
        internalSetImageOfAbsoluteConicMethod(DEFAULT_IAC_METHOD);

        internalSetSamples(samples);
        internalSetSamplesQualityScores(samplesQualityScores);

        progressDelta = DEFAULT_PROGRESS_DELTA;
    }

    /**
     * Returns pattern used for camera calibration. Each pattern contain a
     * unique combination of 2D points that must be sampled using the camera to
     * be calibrated.
     *
     * @return pattern used for camera calibration.
     */
    public Pattern2D getPattern() {
        return pattern;
    }

    /**
     * Sets pattern used for camera calibration. Each pattern contains a unique
     * combination of 2D points that must be sampled using the camera to be
     * calibrated.
     *
     * @param pattern pattern used for camera calibration.
     * @throws LockedException if this instance is locked.
     */
    public void setPattern(final Pattern2D pattern) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.pattern = pattern;
    }

    /**
     * Returns list of samples obtained from different pictures using the same
     * camera device (or same camera model). Several samples can be used to
     * calibrate the camera (a pinhole camera can be estimated for each sample).
     * The more samples are used, typically the better the results.
     *
     * @return list of samples.
     */
    public List<CameraCalibratorSample> getSamples() {
        return samples;
    }

    /**
     * Sets list of samples obtained from different pictures using the same
     * camera device (or same camera model). Several samples can be used to
     * calibrate the camera (a pinhole camera can be estimated for each sample).
     * The more samples are used, typically the better the results.
     *
     * @param samples list of samples.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if not enough samples are provided to
     *                                  estimate the intrinsic parameters. By default, the minimum is 1,
     *                                  but depending on the settings at least 3 samples might be required.
     */
    public void setSamples(final List<CameraCalibratorSample> samples) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetSamples(samples);
    }

    /**
     * Returns quality scores assigned to each provided sample. This can be used
     * on certain robust estimation methods of the IAC such as PROSAC and
     * PROMedS. If not provided, homography quality scores will be estimated
     * based on re-projection error and this value will be ignored.
     * Typically, this will not be provided, but it can be used in case that it
     * can be assured by some means that one sample is better than another
     *
     * @return quality scores assigned to each provided sample.
     */
    public double[] getSamplesQualityScores() {
        return samplesQualityScores;
    }

    /**
     * Sets quality scores assigned to each provided sample. This can be used on
     * certain robust estimation methods of the IAC such as PROSAC and PROMedS.
     * If not provided, homography quality scores will be estimated based on
     * re-projection error and this value will be ignored.
     *
     * @param samplesQualityScores quality scores assigned to each provided
     *                             sample.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if not enough quality scores are
     *                                  provided for the corresponding samples to estimate the intrinsic
     *                                  parameters. By default, the minimum is 1, but depending on the
     *                                  settings at least 3 samples might be required.
     */
    public void setSamplesQualityScores(final double[] samplesQualityScores) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetSamplesQualityScores(samplesQualityScores);
    }

    /**
     * Returns quality scores for estimated homographies.
     * If samples quality scores were provided, these will be equal
     * to those provided. If no samples quality scores were provided,
     * these scores will be related to the estimated homography
     * estimation error based on sampled data and ideal data.
     * This should rarely be used. It can be used for debugging purposes
     * teo determine whether homographies used for calibration are
     * reliable or not.
     *
     * @return estimated quality scores for homographies.
     */
    public double[] getHomographyQualityScores() {
        return homographyQualityScores;
    }

    /**
     * Returns estimated image of absolute conic. This can be used to obtain
     * intrinsic pinhole camera intrinsic parameters.
     *
     * @return estimated image of absolute conic or null if estimation has not
     * been completed.
     */
    public ImageOfAbsoluteConic getEstimatedImageOfAbsoluteConic() {
        return iac;
    }

    /**
     * Returns estimated pinhole camera intrinsic parameters.
     *
     * @return estimated pinhole camera intrinsic parameters or null if
     * estimation has not been completed.
     */
    public PinholeCameraIntrinsicParameters getEstimatedIntrinsicParameters() {
        return intrinsic;
    }

    /**
     * Returns estimated radial distortion due to camera lens.
     *
     * @return estimated radial distortion or null if estimation has not
     * completed or radial distortion was not requested.
     */
    public RadialDistortion getDistortion() {
        return distortion;
    }

    /**
     * Returns the estimated camera of the calibrated device followed by the radial distortion of the lens, which is
     * expressed in normalised coordinates. Its linear camera has the estimated intrinsic parameters, an identity
     * rotation and is centred at the origin, so that it projects points expressed in the coordinates of the device
     * into distorted pixels. When radial distortion is not estimated, all distortion coefficients are zero.
     * <p>
     * It is null before calibrating, while calibrating and after a calibration that fails. It is kept when a call to
     * calibrate is rejected because this instance is locked or not ready. Each call returns a new independent
     * instance, so changing it does not change the results of the calibration.
     *
     * @return a copy of the distorted camera of the device, or null.
     */
    public DistortedPinholeCamera getEstimatedDistortedCamera() {
        return estimatedDistortedCamera != null ? estimatedDistortedCamera.copy() : null;
    }

    /**
     * Returns the covariance of the estimated parameters, obtained from the residuals of the markers. Its rows and
     * columns correspond to the horizontal focal length, vertical focal length, horizontal principal point, vertical
     * principal point and skewness, followed by one row and column per distortion parameter when the calibrator
     * estimates the covariance of radial distortion. Hence it is a 5 x 5 matrix without distortion, and a
     * (5 + d) x (5 + d) matrix with d distortion parameters.
     * <p>
     * It is null before calibrating, when it is not kept, and when it cannot be computed, e.g. when patterns only
     * have 4 markers, so that the noise of the markers cannot be estimated. With an
     * {@link ErrorOptimizationCameraCalibrator} estimating radial distortion, it is also null when the fit converges but
     * the system giving the covariance is singular, because the data does not determine the parameters well enough, or
     * when the fit had to be continued without covariance after a singular system.
     *
     * @return covariance of the estimated parameters, or null.
     */
    public Matrix getCovariance() {
        return covariance;
    }

    /**
     * Indicates whether the covariance of the estimated parameters is computed and kept.
     *
     * @return true if the covariance is kept, false otherwise.
     */
    public boolean isCovarianceKept() {
        return covarianceKept;
    }

    /**
     * Specifies whether the covariance of the estimated parameters must be computed and kept.
     *
     * @param covarianceKept true to keep the covariance, false otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setCovarianceKept(final boolean covarianceKept) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.covarianceKept = covarianceKept;
    }

    /**
     * Returns boolean indicating whether radial distortion must be estimated or
     * not during calibration.
     *
     * @return true if radial distortion must be estimated, false otherwise.
     */
    public boolean getEstimateRadialDistortion() {
        return estimateRadialDistortion;
    }

    /**
     * Sets boolean indicating whether radial distortion must be estimated or
     * not during calibration.
     *
     * @param estimateRadialDistortion true if radial distortion must be
     *                                 estimated, false otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setEstimateRadialDistortion(final boolean estimateRadialDistortion) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.estimateRadialDistortion = estimateRadialDistortion;
    }

    /**
     * Returns robust estimator method to be used during homography estimation.
     * This will only be taken into account if more than 4 markers are detected
     * on a single sample, otherwise no robust method is used and a single LMSE
     * solution for the homography is found.
     *
     * @return robust estimator method to be used during homography estimation.
     */
    public RobustEstimatorMethod getHomographyMethod() {
        return homographyMethod;
    }

    /**
     * Sets robust estimator method to be used during homography estimation.
     * This will only be taken into account if more than 4 markers are detected
     * on a single sample, otherwise no robust method is used and a single LMSE
     * solution for the homography is found.
     *
     * @param homographyMethod robust estimator method to be used during
     *                         homography estimation.
     * @throws LockedException if this instance is locked.
     */
    public void setHomographyMethod(final RobustEstimatorMethod homographyMethod) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetHomographyMethod(homographyMethod);
    }

    /**
     * Returns robust estimator method to be used during IAC estimation.
     * This will only be taken into account if more than 1 sample is provided,
     * otherwise no robust method is used and a single LMSE solution for the
     * IAC is found
     *
     * @return robust estimator method to be used during IAC estimation
     */
    public RobustEstimatorMethod getImageOfAbsoluteConicMethod() {
        return imageOfAbsoluteConicMethod;
    }

    /**
     * Sets robust estimator method to be used during IAC estimation.
     * This will only be taken into account if more than 1 sample is provided,
     * otherwise no robust method is used and a single LMSE solution for the
     * IAC is found.
     *
     * @param imageOfAbsoluteConicMethod robust estimator method to be used
     *                                   during IAC estimation.
     * @throws LockedException if this instance is locked.
     */
    public void setImageOfAbsoluteConicMethod(final RobustEstimatorMethod imageOfAbsoluteConicMethod)
            throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetImageOfAbsoluteConicMethod(imageOfAbsoluteConicMethod);
    }

    /**
     * Returns homography estimator, which can be retrieved in case that some
     * additional parameter needed to be adjusted.
     * It is discouraged to directly access the homography estimator during
     * camera calibration, as it might interfere with the results.
     *
     * @return homography estimator.
     */
    public PointCorrespondenceProjectiveTransformation2DRobustEstimator getHomographyEstimator() {
        return homographyEstimator;
    }

    /**
     * Returns IAC estimator, which can be retrieved in case that some
     * additional parameter needed to be adjusted.
     * It is discouraged to directly access the homography estimator during
     * camera calibration, as it might interfere with the results.
     *
     * @return IAC estimator.
     */
    public ImageOfAbsoluteConicRobustEstimator getIACEstimator() {
        return iacEstimator;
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
        return iacEstimator.isZeroSkewness();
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
     * @throws LockedException if this instance is locked.
     */
    public void setZeroSkewness(final boolean zeroSkewness) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        iacEstimator.setZeroSkewness(zeroSkewness);
    }

    /**
     * Returns boolean indicating whether principal point is assumed to be at
     * origin of coordinates or not.
     * Typically principal point is located at image center (origin of
     * coordinates), and usually matches the center of radial distortion if it
     * is taken into account.
     *
     * @return true if principal point is assumed to be at origin of
     * coordinates, false if principal point must be estimated.
     */
    public boolean isPrincipalPointAtOrigin() {
        return iacEstimator.isPrincipalPointAtOrigin();
    }

    /**
     * Sets boolean indicating whether principal point is assumed to be at
     * origin of coordinates or not.
     * Typically principal point is located at image center (origin of
     * coordinates), and usually matches the center of radial distortion if it
     * is taken into account.
     *
     * @param principalPointAtOrigin true if principal point is assumed to bet
     *                               at origin of coordinates, false if principal point must be estimated.
     * @throws LockedException if estimator is locked.
     */
    public void setPrincipalPointAtOrigin(final boolean principalPointAtOrigin) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        iacEstimator.setPrincipalPointAtOrigin(principalPointAtOrigin);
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
        return iacEstimator.isFocalDistanceAspectRatioKnown();
    }

    /**
     * Sets boolean indicating whether aspect ratio of focal distances (i.e.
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
        if (isLocked()) {
            throw new LockedException();
        }

        iacEstimator.setFocalDistanceAspectRatioKnown(focalDistanceAspectRatioKnown);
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
        return iacEstimator.getFocalDistanceAspectRatio();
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
     * aspect ratio.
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
        if (isLocked()) {
            throw new LockedException();
        }

        iacEstimator.setFocalDistanceAspectRatio(focalDistanceAspectRatio);
    }

    /**
     * Returns the seed of the random sampling of the robust estimators used by this calibrator.
     * A null value (default) means unseeded sampling.
     *
     * @return seed or null if sampling is not seeded.
     */
    public Long getSeed() {
        return seed;
    }

    /**
     * Sets the seed of the random sampling of the robust estimators used by this calibrator.
     * The same seed is set on the homography estimator and on the image of absolute conic estimator (and, in
     * subclasses that estimate radial distortion, on the radial distortion estimator). A null value (default)
     * means unseeded sampling. A seeded calibration repeated on the same data gives the same result.
     *
     * @param seed seed to be set or null to disable seeding.
     * @throws LockedException if this instance is locked.
     */
    public void setSeed(final Long seed) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.seed = seed;
        homographyEstimator.setSeed(seed);
        iacEstimator.setSeed(seed);
    }

    /**
     * Indicates whether this instance is locked because calibration is in
     * progress.
     *
     * @return true if this instance, false otherwise.
     */
    public boolean isLocked() {
        return locked;
    }

    /**
     * Returns amount of progress variation before notifying a progress change
     * during estimation.
     *
     * @return amount of progress variation before notifying a progress change
     * during estimation.
     */
    public float getProgressDelta() {
        return progressDelta;
    }

    /**
     * Sets amount of progress variation before notifying a progress change
     * during estimation.
     *
     * @param progressDelta amount of progress variation before notifying a
     *                      progress change during estimation.
     * @throws IllegalArgumentException if progress delta is less than zero or
     *                                  greater than 1.
     * @throws LockedException          if this estimator is locked because an estimation
     *                                  is being computed.
     */
    public void setProgressDelta(final float progressDelta) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (progressDelta < MIN_PROGRESS_DELTA || progressDelta > MAX_PROGRESS_DELTA) {
            throw new IllegalArgumentException();
        }
        this.progressDelta = progressDelta;
    }

    /**
     * Indicates whether this instance is ready to start camera calibration.
     *
     * @return true if this instance has enough data to start camera
     * calibration, false otherwise.
     */
    public boolean isReady() {
        return pattern != null && samples != null
                && samples.size() >= iacEstimator.getMinNumberOfRequiredHomographies();
    }

    /**
     * Returns threshold to robustly estimate homographies between ideal pattern
     * markers and sampled pattern markers.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments
     *
     * @return threshold to robustly estimate homographies between ideal pattern
     * markers and sampled pattern markers.
     */
    public double getHomographyEstimatorThreshold() {
        return switch (homographyEstimator.getMethod()) {
            case LMEDS -> ((LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                    .getStopThreshold();
            case MSAC -> ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                    .getThreshold();
            case PROSAC -> ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                    .getThreshold();
            case PROMEDS -> ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                    .getStopThreshold();
            default -> ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                    .getThreshold();
        };
    }

    /**
     * Sets threshold to robustly estimate homographies between ideal pattern
     * markers and sampled pattern markers.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @param homographyEstimatorThreshold threshold to robustly estimate
     *                                     homographies between ideal pattern markers and sampled pattern markers.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    public void setHomographyEstimatorThreshold(final double homographyEstimatorThreshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        switch (homographyEstimator.getMethod()) {
            case LMEDS -> ((LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator).
                    setStopThreshold(homographyEstimatorThreshold);
            case MSAC -> ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator).
                    setThreshold(homographyEstimatorThreshold);
            case PROSAC -> ((PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator).
                    setThreshold(homographyEstimatorThreshold);
            case PROMEDS -> ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator).
                    setStopThreshold(homographyEstimatorThreshold);
            default -> ((RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator).
                    setThreshold(homographyEstimatorThreshold);
        }
    }

    /**
     * Returns confidence to robustly estimate homographies between ideal
     * pattern markers and sampled pattern markers.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     * Confidence is expressed as a value between 0.0 (0%) and 1.0 (100%). The
     * amount of confidence indicates the probability that the estimated
     * homography is correct (i.e. no outliers were used for the estimation,
     * because they were successfully discarded).
     * Typically, this value will be close to 1.0, but not exactly 1.0, because
     * a 100% confidence would require an infinite number of iterations.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @return confidence to robustly estimate homographies.
     */
    public double getHomographyEstimatorConfidence() {
        return homographyEstimator.getConfidence();
    }

    /**
     * Sets confidence to robustly estimate homographies between ideal pattern
     * markers and sampled pattern markers.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     * Confidence is expressed as a value between 0.0 (0%) and 1.0 (100%). The
     * amount of confidence indicates the probability that the estimated
     * homography is correct (i.e. no outliers were used for the estimation,
     * because they were successfully discarded).
     * Typically, this value will be close to 1.0, but not exactly 1.0, because
     * a 100% confidence would require an infinite number of iterations.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @param homographyEstimatorConfidence confidence to robustly estimate
     *                                      homographies.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is not between 0.0 and
     *                                  1.0.
     */
    public void setHomographyEstimatorConfidence(final double homographyEstimatorConfidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        homographyEstimator.setConfidence(homographyEstimatorConfidence);
    }

    /**
     * Returns the maximum number of iterations to be done when estimating
     * the homographies between ideal pattern markers and sampled pattern
     * markers.
     * If the maximum allowed number of iterations is reached, resulting
     * estimation might not have desired confidence.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @return maximum number of iterations to be done when estimating the
     * homographies.
     */
    public int getHomographyEstimatorMaxIterations() {
        return homographyEstimator.getMaxIterations();
    }

    /**
     * Sets the maximum number of iterations to be done when estimating the
     * homographies between ideal pattern markers and sampled pattern markers.
     * If the maximum allowed number of iterations is reached, resulting
     * estimation might not have desired confidence.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @param homographyEstimatorMaxIterations maximum number of iterations to
     *                                         be done when estimating the homographies between ideal
     *                                         pattern markers and sampled pattern markers.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is negative or zero.
     */
    public void setHomographyEstimatorMaxIterations(final int homographyEstimatorMaxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        homographyEstimator.setMaxIterations(homographyEstimatorMaxIterations);
    }

    /**
     * Returns threshold to robustly estimate the image of absolute conic.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @return threshold to robustly estimate the image of absolute conic.
     */
    public double getIACEstimatorThreshold() {
        return switch (iacEstimator.getMethod()) {
            case LMEDS -> ((LMedSImageOfAbsoluteConicRobustEstimator) iacEstimator).getStopThreshold();
            case MSAC -> ((MSACImageOfAbsoluteConicRobustEstimator) iacEstimator).getThreshold();
            case PROSAC -> ((PROSACImageOfAbsoluteConicRobustEstimator) iacEstimator).getThreshold();
            case PROMEDS -> ((PROMedSImageOfAbsoluteConicRobustEstimator) iacEstimator).getStopThreshold();
            default -> ((RANSACImageOfAbsoluteConicRobustEstimator) iacEstimator).getThreshold();
        };
    }

    /**
     * Sets threshold to robustly estimate the image of absolute conic.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @param iacEstimatorThreshold threshold to robustly estimate the image of
     *                              absolute conic.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    public void setIACEstimatorThreshold(final double iacEstimatorThreshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        switch (iacEstimator.getMethod()) {
            case LMEDS -> ((LMedSImageOfAbsoluteConicRobustEstimator) iacEstimator)
                    .setStopThreshold(iacEstimatorThreshold);
            case MSAC -> ((MSACImageOfAbsoluteConicRobustEstimator) iacEstimator).setThreshold(iacEstimatorThreshold);
            case PROSAC -> ((PROSACImageOfAbsoluteConicRobustEstimator) iacEstimator)
                    .setThreshold(iacEstimatorThreshold);
            case PROMEDS -> ((PROMedSImageOfAbsoluteConicRobustEstimator) iacEstimator)
                    .setStopThreshold(iacEstimatorThreshold);
            default -> ((RANSACImageOfAbsoluteConicRobustEstimator) iacEstimator).setThreshold(iacEstimatorThreshold);
        }
    }

    /**
     * Returns confidence to robustly estimate image of absolute conic
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     * Confidence is expressed as a value between 0.0 (0%) and 1.0 (100%). The
     * amount of confidence indicates the probability that the estimated
     * homography is correct (i.e. no outliers were used for the estimation,
     * because they were successfully discarded).
     * Typically, this value will be close to 1.0, but not exactly 1.0, because
     * a 100% confidence would require an infinite number of iterations.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @return confidence to robustly estimate the IAC.
     */
    public double getIACEstimatorConfidence() {
        return iacEstimator.getConfidence();
    }

    /**
     * Sets confidence to robustly estimate image of absolute conic.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     * Confidence is expressed as a value between 0.0 (0%) and 1.0 (100%). The
     * amount of confidence indicates the probability that the estimated
     * homography is correct (i.e. no outliers were used for the estimation,
     * because they were successfully discarded).
     * Typically, this value will be close to 1.0, but not exactly 1.0, because
     * a 100% confidence would require an infinite number of iterations.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @param iacEstimatorConfidence confidence to robustly estimate the IAC.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is not between 0.0 and
     *                                  1.0.
     */
    public void setIACEstimatorConfidence(final double iacEstimatorConfidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        iacEstimator.setConfidence(iacEstimatorConfidence);
    }

    /**
     * Returns the maximum number of iterations to be done when estimating
     * the image of absolute conic.
     * If the maximum allowed number of iterations is reached, resulting
     * estimation might not have desired confidence.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @return maximum number of iterations to be done when estimating the
     * image of absolute conic.
     */
    public int getIACEstimatorMaxIterations() {
        return iacEstimator.getMaxIterations();
    }

    /**
     * Sets the maximum number of iterations to be done when estimating the
     * image of absolute conic.
     * If the maximum allowed number of iterations is reached, resulting
     * estimation might not have desired confidence.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @param iacEstimatorMaxIterations maximum number of iterations to be done
     *                                  when estimating the image of absolute conic.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is negative or zero.
     */
    public void setIACEstimatorMaxIterations(final int iacEstimatorMaxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        iacEstimator.setMaxIterations(iacEstimatorMaxIterations);
    }

    /**
     * Returns listener to notify when calibration starts, finishes or its
     * progress significantly changes.
     *
     * @return listener to notify when calibration starts, finishes or its
     * progress significantly changes.
     */
    public CameraCalibratorListener getListener() {
        return listener;
    }

    /**
     * Sets listener to notify when calibration starts, finishes or its progress
     * significantly changes.
     *
     * @param listener listener to notify when calibration starts, finishes or
     *                 its progress significantly changes.
     * @throws LockedException if this instance is locked.
     */
    public void setListener(final CameraCalibratorListener listener) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        this.listener = listener;
    }

    /**
     * Creates a camera calibrator using provided method.
     *
     * @param method a camera calibrator method.
     * @return a camera calibrator.
     */
    public static CameraCalibrator create(final CameraCalibratorMethod method) {
        return method == CameraCalibratorMethod.ERROR_OPTIMIZATION
                ? new ErrorOptimizationCameraCalibrator() : new AlternatingCameraCalibrator();
    }

    /**
     * Creates a camera calibrator using provided pattern, samples and
     * method.
     *
     * @param pattern a 2D pattern to use for calibration.
     * @param samples samples of the 2D pattern taken with the camera to be
     *                calibrated.
     * @param method  a camera calibrator method.
     * @return a camera calibrator.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    public static CameraCalibrator create(final Pattern2D pattern, final List<CameraCalibratorSample> samples,
                                          final CameraCalibratorMethod method) {
        return method == CameraCalibratorMethod.ERROR_OPTIMIZATION
                ? new ErrorOptimizationCameraCalibrator(pattern, samples)
                : new AlternatingCameraCalibrator(pattern, samples);
    }

    /**
     * Creates a camera calibrator using provided pattern, samples and method.
     *
     * @param pattern              a 2D pattern to use for calibration.
     * @param samples              samples of the 2D pattern taken with the camera to be
     *                             calibrated.
     * @param samplesQualityScores quality scores for each sample.
     * @param method               a camera calibrator method.
     * @return a camera calibrator.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    public static CameraCalibrator create(
            final Pattern2D pattern, final List<CameraCalibratorSample> samples, final double[] samplesQualityScores,
            final CameraCalibratorMethod method) {
        return method == CameraCalibratorMethod.ERROR_OPTIMIZATION
                ? new ErrorOptimizationCameraCalibrator(pattern, samples, samplesQualityScores)
                : new AlternatingCameraCalibrator(pattern, samples, samplesQualityScores);
    }

    /**
     * Creates a camera calibrator using default method.
     *
     * @return a camera calibrator.
     */
    public static CameraCalibrator create() {
        return create(DEFAULT_METHOD);
    }

    /**
     * Creates a camera calibrator using provided pattern, samples and
     * default method.
     *
     * @param pattern a 2D pattern to use for calibration.
     * @param samples samples of the 2D pattern taken with the camera to be
     *                calibrated.
     * @return a camera calibrator.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    public static CameraCalibrator create(final Pattern2D pattern, final List<CameraCalibratorSample> samples) {
        return create(pattern, samples, DEFAULT_METHOD);
    }

    /**
     * Creates a camera calibrator using provided pattern, samples and default
     * method.
     *
     * @param pattern              a 2D pattern to use for calibration.
     * @param samples              samples of the 2D pattern taken with the camera to be
     *                             calibrated.
     * @param samplesQualityScores quality scores for each sample.
     * @return a camera calibrator.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    public static CameraCalibrator create(
            final Pattern2D pattern, final List<CameraCalibratorSample> samples, final double[] samplesQualityScores) {
        return create(pattern, samples, samplesQualityScores, DEFAULT_METHOD);
    }

    /**
     * Starts the calibration process.
     * Depending on the settings the following will be estimated:
     * intrinsic pinhole camera parameters, radial distortion of lens,
     * camera pose (rotation and translation) for each sample, and the
     * associated homobraphy of sampled points respect to the ideal pattern
     * samples.
     *
     * @throws CalibrationException if calibration fails for some reason.
     * @throws LockedException      if this instance is locked because calibration is
     *                              already in progress.
     * @throws NotReadyException    if this instance does not have enough data to
     *                              start camera calibration.
     */
    public abstract void calibrate() throws CalibrationException, LockedException, NotReadyException;

    /**
     * Returns the camera calibrator method used by this instance.
     *
     * @return the camera calibrator method.
     */
    public abstract CameraCalibratorMethod getMethod();

    /**
     * Notifies progress to current listener, if needed.
     */
    protected abstract void notifyProgress();

    /**
     * Computes intrinsic estimation progress.
     */
    protected void computeIntrinsicProgress() {
        final var lambda = 1.0f / samples.size();
        intrinsicProgress = HALF_PROGRESS_WEIGHT * (sampleProgress + lambda * homographyProgress)
                + HALF_PROGRESS_WEIGHT * iacProgress;
    }

    /**
     * Resets estimated value to their initial values.
     */
    protected void reset() {
        homographies = null;
        for (final var sample : samples) {
            sample.setUndistortedMarkers(null);
            sample.setHomography(null);
            sample.setRotation(null);
            sample.setCameraCenter(null);
            sample.setCamera(null);
        }
        homographyQualityScores = null;
        iac = null;
        intrinsic = null;
        distortion = null;
        covariance = null;
        homographyFits = null;
        homographyInliers = null;
    }

    /**
     * Estimates pinhole camera intrinsic parameters without accounting for
     * lens radial distortion.
     * The homography of each sample having more than 4 markers is fitted by least squares to the inlier markers, and
     * the image of absolute conic is fitted to all inlier homographies. Also computes the covariance of the
     * intrinsic parameters, if it is kept.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers coordinates used
     *                                    as fallback if pattern is not provided for a given sample.
     * @throws CalibrationException if calibration fails for some reason.
     */
    protected void estimateIntrinsicParameters(final List<Point2D> idealFallbackPatternMarkers)
            throws CalibrationException {

        homographyProgress = sampleProgress = iacProgress = intrinsicProgress = 0.0f;

        if (listener != null) {
            listener.onIntrinsicParametersEstimationStarts(this);
        }

        // for each sample estimate the homography between the ideal pattern
        // markers and the sampled ones
        List<Point2D> sampledPatternMarkers;
        final var sampleSize = samples.size();
        covariance = null;
        homographies = new ArrayList<>(sampleSize);
        homographyFits = new ArrayList<>(Collections.nCopies(sampleSize, null));
        homographyInliers = new ArrayList<>(Collections.nCopies(sampleSize, null));
        // fit of each element of homographies
        final var fits = new ArrayList<HomographyFit>(sampleSize);
        final var tmpHomographyQualityScores = new double[sampleSize];
        var index = 0;
        var counter = 0;
        double error;
        for (final var sample : samples) {
            try {
                // reset homography before estimation in case that estimation
                // fails on current iteration
                sample.setHomography(null);
                final List<Point2D> idealPatternMarkers;
                if (sample.getPattern() != null) {
                    // use sample pattern for homography estimation
                    idealPatternMarkers = sample.getPattern().getIdealPoints();
                } else {
                    // use fallback pattern common to all samples
                    idealPatternMarkers = idealFallbackPatternMarkers;
                }
                var homography = sample.estimateHomography(homographyEstimator, idealPatternMarkers);
                sampledPatternMarkers = sample.getUndistortedMarkers() != null
                        ? sample.getUndistortedMarkers() : sample.getSampledMarkers();
                final var selection = fitAndSelectMarkers(homography, idealPatternMarkers, sampledPatternMarkers,
                        robustHomographyInliers(sampledPatternMarkers));
                final var fit = selection.fit();
                // a homography obtained from the minimum number of markers is exact and already the least squares one.
                // It is kept, since the fit of the distortion is sensitive to the rounding errors of the fit
                if (homographyFitted && fit != null
                        && sampledPatternMarkers.size() > CameraCalibratorSample.MIN_REQUIRED_SAMPLED_MARKERS) {
                    homography = fit.getHomography();
                }
                homographyFits.set(index, fit);
                homographyInliers.set(index, selection.inliers());
                fits.add(fit);
                sample.setHomography(homography);
                homographies.add(homography);

                if (iacEstimator.getMethod() == RobustEstimatorMethod.PROSAC
                        || iacEstimator.getMethod() == RobustEstimatorMethod.PROMEDS
                        || homographyQualityScoresRequired) {
                    if (samplesQualityScores != null) {
                        // pick corresponding quality score
                        tmpHomographyQualityScores[counter] = samplesQualityScores[index];
                    } else {
                        // compute re-projection error
                        error = homographyTransformationError(homography, idealPatternMarkers, sampledPatternMarkers);
                        tmpHomographyQualityScores[counter] = 1.0 / (1.0 + error);
                    }
                }
                // counter of homography estimation successes
                counter++;
            } catch (final NumericalException | GeometryException ignored) {
                // homographies are attempted to be estimated. It's ok if some fail
            }

            // position index (regardless of homography estimation success)
            index++;

            homographyProgress = 0.0f;
            sampleProgress = (float) index / (float) sampleSize;
            computeIntrinsicProgress();
            notifyProgress();
        }

        if (iacEstimator.getMethod() == RobustEstimatorMethod.PROSAC
                || iacEstimator.getMethod() == RobustEstimatorMethod.PROMEDS || homographyQualityScoresRequired) {

            // truncate tmpHomographyQualityScores to contain only actual number of
            // successfully estimated homographies
            homographyQualityScores = Arrays.copyOf(tmpHomographyQualityScores, counter);
        }

        // estimate IAC using estimated homographies
        try {
            iacEstimator.setHomographies(homographies);
            iacEstimator.setQualityScores(homographyQualityScores);
            iacEstimator.setCovariances(covarianceKept ? homographyCovariances(homographies, fits) : null);
            iac = iacEstimator.estimate();

            intrinsic = iac.getIntrinsicParameters();
            covariance = covarianceKept ? iacEstimator.getIntrinsicParametersCovariance() : null;
        } catch (final GeometryException | NumericalException e) {
            throw new CalibrationException(e);
        }

        if (listener != null) {
            listener.onIntrinsicParametersEstimationEnds(this, intrinsic);
        }
    }

    /**
     * Computes average transformation error as a result of comparing sampled
     * pattern markers against the transformation of ideal pattern markers using
     * the estimated homography.
     *
     * @param homography            estimated homography.
     * @param idealPatternMarkers   ideal pattern markers.
     * @param sampledPatternMarkers sampled pattern markers.
     * @return average re-projection error.
     */
    protected static double homographyTransformationError(
            final Transformation2D homography, final List<Point2D> idealPatternMarkers,
            final List<Point2D> sampledPatternMarkers) {

        final var transformedPoint = new HomogeneousPoint2D();
        Point2D idealPatternMarker;
        Point2D sampledPatternMarker;
        var avgError = 0.0;
        double distance;
        final var size = sampledPatternMarkers.size();
        for (var i = 0; i < size; i++) {
            idealPatternMarker = idealPatternMarkers.get(i);
            sampledPatternMarker = sampledPatternMarkers.get(i);

            homography.transform(idealPatternMarker, transformedPoint);
            distance = transformedPoint.distanceTo(sampledPatternMarker);
            avgError += distance;
        }

        avgError /= size;

        return avgError;
    }

    /**
     * Refreshes listener of homography estimator.
     */
    protected void refreshHomographyEstimatorListener() {
        if (homographyEstimatorListener == null) {
            homographyEstimatorListener = new ProjectiveTransformation2DRobustEstimatorListener() {

                @Override
                public void onEstimateStart(final ProjectiveTransformation2DRobustEstimator estimator) {
                    homographyProgress = 0.0f;
                    computeIntrinsicProgress();
                    notifyProgress();
                }

                @Override
                public void onEstimateEnd(final ProjectiveTransformation2DRobustEstimator estimator) {
                    homographyProgress = 1.0f;
                    computeIntrinsicProgress();
                    notifyProgress();
                }

                @Override
                public void onEstimateNextIteration(
                        final ProjectiveTransformation2DRobustEstimator estimator, final int iteration) {
                    // not used
                }

                @Override
                public void onEstimateProgressChange(
                        final ProjectiveTransformation2DRobustEstimator estimator, final float progress) {
                    homographyProgress = progress;
                    computeIntrinsicProgress();
                    notifyProgress();
                }
            };
        }

        try {
            homographyEstimator.setListener(homographyEstimatorListener);
        } catch (final LockedException e) {
            Logger.getLogger(CameraCalibrator.class.getName()).log(Level.WARNING,
                    "Could not set homography estimator listener", e);
        }
    }

    /**
     * Refreshes listener of IAC estimator.
     */
    protected void refreshIACEstimatorListener() {
        if (iacEstimatorListener == null) {
            iacEstimatorListener = new ImageOfAbsoluteConicRobustEstimatorListener() {

                @Override
                public void onEstimateStart(final ImageOfAbsoluteConicRobustEstimator estimator) {
                    iacProgress = 0.0f;
                    computeIntrinsicProgress();
                    notifyProgress();
                }

                @Override
                public void onEstimateEnd(final ImageOfAbsoluteConicRobustEstimator estimator) {
                    iacProgress = 1.0f;
                    computeIntrinsicProgress();
                    notifyProgress();
                }

                @Override
                public void onEstimateNextIteration(
                        final ImageOfAbsoluteConicRobustEstimator estimator, final int iteration) {
                    // not used
                }

                @Override
                public void onEstimateProgressChange(
                        final ImageOfAbsoluteConicRobustEstimator estimator, final float progress) {
                    iacProgress = progress;
                    computeIntrinsicProgress();
                    notifyProgress();
                }
            };
        }

        try {
            iacEstimator.setListener(iacEstimatorListener);
        } catch (final LockedException e) {
            Logger.getLogger(CameraCalibrator.class.getName()).log(Level.WARNING,
                    "Could not set IAC estimator listener", e);
        }
    }

    /**
     * Specifies whether the homography of each sample having more than the minimum number of markers is replaced by its
     * least squares fit, which is done by default. When false, the homography of the robust estimator is kept. It is
     * only intended for measurements.
     *
     * @param homographyFitted true to replace the homography by its fit, false otherwise.
     */
    void setHomographyFitted(final boolean homographyFitted) {
        this.homographyFitted = homographyFitted;
    }

    /**
     * Indicates whether the homography of each view is replaced by its least squares fit.
     *
     * @return true if homographies are fitted, false if the ones of the robust estimator are kept.
     */
    boolean isHomographyFitted() {
        return homographyFitted;
    }

    /**
     * Sets the estimated camera of the calibrated device followed by the radial distortion of the lens.
     *
     * @param estimatedDistortedCamera distorted camera of the device, or null.
     */
    void setEstimatedDistortedCamera(final DistortedPinholeCamera estimatedDistortedCamera) {
        this.estimatedDistortedCamera = estimatedDistortedCamera;
    }

    /**
     * Sets to null the distorted camera of the device and the ones of all the samples.
     */
    void clearDistortedCameras() {
        estimatedDistortedCamera = null;
        for (final var sample : samples) {
            sample.setDistortedCamera(null);
        }
    }

    /**
     * Gets the least squares fit of the homography of each sample made by the last estimation of the intrinsic
     * parameters.
     *
     * @return a list having one element per sample, which is null when the sample has no homography or the fit is not
     * determined, or null if nothing has been estimated.
     */
    List<HomographyFit> getHomographyFits() {
        return homographyFits;
    }

    /**
     * Gets the markers of each sample used by its homography fit.
     *
     * @return a list having one element per sample, which is null when all markers are used, or null if nothing has
     * been estimated.
     */
    List<BitSet> getHomographyInliers() {
        return homographyInliers;
    }

    /**
     * Fits a homography by least squares to the inlier markers of a view, and then selects the markers close to the
     * fitted homography and fits it again, {@code HOMOGRAPHY_SELECTIONS} times.
     *
     * @param homography          initial homography. It is not modified.
     * @param idealPatternMarkers ideal pattern markers.
     * @param markers             markers of the view.
     * @param inliers             initial inliers, or null to use all the markers.
     * @return the last fit, which is null if it is not determined, and the markers used by it.
     */
    HomographySelection fitAndSelectMarkers(
            final Transformation2D homography, final List<Point2D> idealPatternMarkers, final List<Point2D> markers,
            final BitSet inliers) {
        var selected = inliers;
        var fit = HomographyFit.fit(homography, idealPatternMarkers, markers, selected, HOMOGRAPHY_FIT_ITERATIONS);
        for (var i = 0; i < HOMOGRAPHY_SELECTIONS && fit != null; i++) {
            selected = selectMarkers(fit.getHomography(), idealPatternMarkers, markers);
            fit = HomographyFit.fit(fit.getHomography(), idealPatternMarkers, markers, selected,
                    HOMOGRAPHY_FIT_ITERATIONS);
        }
        return new HomographySelection(fit, selected);
    }

    /**
     * Gets the inliers of the homography that has just been estimated.
     *
     * @param markers markers used to estimate the homography.
     * @return the inliers, or null if all markers must be used because the robust estimator was not run or it keeps
     * no inlier data.
     */
    private BitSet robustHomographyInliers(final List<Point2D> markers) {
        // with the minimum number of markers the homography is exact and the robust estimator is not run
        if (markers.size() == CameraCalibratorSample.MIN_REQUIRED_SAMPLED_MARKERS) {
            return null;
        }

        final var inliersData = homographyEstimator.getInliersData();
        return inliersData != null ? inliersData.getInliers() : null;
    }

    /**
     * Selects the markers close to a fitted homography: those whose distance to their transformed ideal point is at
     * most the largest of the threshold of the homography estimator and three times the standard deviation of the
     * distances, estimated from their median. The inliers of the robust estimator are not enough, because they are
     * measured against the solution of a minimal subset of markers, which discards many correct ones.
     *
     * @param homography          fitted homography. It is not modified.
     * @param idealPatternMarkers ideal pattern markers.
     * @param markers             markers of the view.
     * @return selected markers.
     */
    private BitSet selectMarkers(final ProjectiveTransformation2D homography,
                                 final List<Point2D> idealPatternMarkers, final List<Point2D> markers) {
        // transforming points normalizes the homography, hence a copy is used
        final var copy = new ProjectiveTransformation2D();
        copy.setT(homography.asMatrix());

        final var transformed = new HomogeneousPoint2D();
        final var distances = new double[markers.size()];
        for (var i = 0; i < distances.length; i++) {
            copy.transform(idealPatternMarkers.get(i), transformed);
            distances[i] = transformed.distanceTo(markers.get(i));
        }

        final var sorted = distances.clone();
        Arrays.sort(sorted);
        final var limit = Math.max(getHomographyEstimatorThreshold(),
                OUTLIER_FACTOR * MEDIAN_TO_STD * sorted[sorted.length / 2]);

        final var result = new BitSet(distances.length);
        for (var i = 0; i < distances.length; i++) {
            result.set(i, distances[i] <= limit);
        }
        return result;
    }

    /**
     * Gets the covariance of each homography, using the noise variance of the markers pooled over all the fits.
     * Homographies are normalised in place when they transform points, hence each covariance is expressed in the
     * scale its homography currently has, while fits have the last element of their matrices equal to 1.
     *
     * @param homographies homographies, fitted or not.
     * @param fits         fit of each homography, or null for homographies that could not be fitted.
     * @return a list parallel to the fits, having a null element where there is no fit, or null if the noise cannot
     * be estimated because the fits have no degrees of freedom.
     */
    private static List<Matrix> homographyCovariances(
            final List<Transformation2D> homographies, final List<HomographyFit> fits) {
        var sumOfSquares = 0.0;
        var degreesOfFreedom = 0;
        for (final var fit : fits) {
            if (fit != null) {
                sumOfSquares += fit.getSumOfSquares();
                degreesOfFreedom += fit.getDegreesOfFreedom();
            }
        }
        if (degreesOfFreedom <= 0) {
            return null;
        }

        final var variance = sumOfSquares / degreesOfFreedom;
        final var result = new ArrayList<Matrix>(fits.size());
        for (var i = 0; i < fits.size(); i++) {
            final var fit = fits.get(i);
            if (fit == null) {
                result.add(null);
                continue;
            }

            final var last = homographies.get(i).asMatrix().getElementAt(2, 2);
            result.add(fit.getUnscaledCovariance().multiplyByScalarAndReturnNew(variance * last * last));
        }
        return result;
    }

    /**
     * Internal method to set list of newSamples obtained from different pictures
     * using the same camera device (or same camera model). Several newSamples can
     * be used to calibrate the camera (a pinhole camera can be estimated for
     * each sample). The more newSamples are used, typically the better the
     * results.
     * This method is for internal use only and does not check whether this
     * instance is locked or not.
     *
     * @param newSamples list of newSamples.
     * @throws IllegalArgumentException if not enough newSamples are provided to
     *                                  estimate the intrinsic parameters. By default, the minimum is 1,
     *                                  but depending on the settings at least 3 newSamples might be required.
     */
    private void internalSetSamples(final List<CameraCalibratorSample> newSamples) {
        if (newSamples.size() < iacEstimator.getMinNumberOfRequiredHomographies()) {
            throw new IllegalArgumentException();
        }

        this.samples = newSamples;
    }

    /**
     * Sets quality scores assigned to each provided sample. This can be used on
     * certain robust estimation methods of the IAC such as PROSAC and PROMedS.
     * If not provided, homography quality scores will be estimated based on
     * re-projection error and this value will be ignored.
     * This method is for internal use only and does not check whether this
     * instance is locked or not.
     *
     * @param newSamplesQualityScores quality scores assigned to each provided
     *                             sample.
     * @throws IllegalArgumentException if not enough quality scores are
     *                                  provided for the corresponding samples to estimate the intrinsic
     *                                  parameters. By default, the minimum is 1, but depending on the
     *                                  settings at least 3 samples might be required.
     */
    private void internalSetSamplesQualityScores(final double[] newSamplesQualityScores) {
        if (newSamplesQualityScores.length < iacEstimator.getMinNumberOfRequiredHomographies()) {
            throw new IllegalArgumentException();
        }

        this.samplesQualityScores = newSamplesQualityScores;
    }

    /**
     * Sets robust homography estimation method.
     * If method changes, then a new homography robust estimator is created and
     * configured.
     *
     * @param newHomographyMethod robust homography estimation method to be set.
     */
    private void internalSetHomographyMethod(final RobustEstimatorMethod newHomographyMethod) {
        // if method changes, homography estimator must be recreated
        if (newHomographyMethod != this.homographyMethod) {
            final var previousAvailable = homographyEstimator != null;
            var threshold = 0.0;
            var confidence = 0.0;
            var maxIterations = 0;
            Long previousSeed = null;
            if (previousAvailable) {
                previousSeed = homographyEstimator.getSeed();
                threshold = getHomographyEstimatorThreshold();
                confidence = getHomographyEstimatorConfidence();
                maxIterations = getHomographyEstimatorMaxIterations();
            }

            homographyEstimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create(
                    newHomographyMethod);

            // configure new estimator
            refreshHomographyEstimatorListener();
            if (previousAvailable) {
                try {
                    setHomographyEstimatorThreshold(threshold);
                    setHomographyEstimatorConfidence(confidence);
                    setHomographyEstimatorMaxIterations(maxIterations);
                    homographyEstimator.setSeed(previousSeed);
                } catch (final LockedException e) {
                    Logger.getLogger(CameraCalibrator.class.getName()).log(Level.WARNING,
                            "Could not reconfigure homography estimator", e);
                }
            }
        }
        this.homographyMethod = newHomographyMethod;
    }

    /**
     * Sets robust IAC estimation method.
     * IF method changes, then a new IAC robust estimator is created and
     * configured
     *
     * @param newImageOfAbsoluteConicMethod robust IAC estimation method to be set
     */
    private void internalSetImageOfAbsoluteConicMethod(final RobustEstimatorMethod newImageOfAbsoluteConicMethod) {
        // if method changes, iac estimator must be recreated
        if (newImageOfAbsoluteConicMethod != this.imageOfAbsoluteConicMethod) {
            final var previousAvailable = iacEstimator != null;
            var threshold = 0.0;
            var confidence = 0.0;
            var maxIterations = 0;
            var zeroSkewness = false;
            var principalPointAtOrigin = false;
            var focalDistanceAspectRatioKnown = false;
            var focalDistanceAspectRatio = 0.0;
            Long previousSeed = null;
            if (previousAvailable) {
                previousSeed = iacEstimator.getSeed();
                threshold = getIACEstimatorThreshold();
                confidence = getIACEstimatorConfidence();
                maxIterations = getIACEstimatorMaxIterations();
                zeroSkewness = isZeroSkewness();
                principalPointAtOrigin = isPrincipalPointAtOrigin();
                focalDistanceAspectRatioKnown = isFocalDistanceAspectRatioKnown();
                focalDistanceAspectRatio = getFocalDistanceAspectRatio();
            }

            iacEstimator = ImageOfAbsoluteConicRobustEstimator.create(newImageOfAbsoluteConicMethod);

            // configure new estimator
            refreshIACEstimatorListener();
            try {
                // the conic is fitted to all inlier homographies instead of keeping the one of a minimal subset
                iacEstimator.setResultRefined(true);
            } catch (final LockedException e) {
                Logger.getLogger(CameraCalibrator.class.getName()).log(Level.WARNING,
                        "Could not enable IAC refinement", e);
            }
            if (previousAvailable) {
                try {
                    setIACEstimatorThreshold(threshold);
                    setIACEstimatorConfidence(confidence);
                    setIACEstimatorMaxIterations(maxIterations);
                    setZeroSkewness(zeroSkewness);
                    setPrincipalPointAtOrigin(principalPointAtOrigin);
                    setFocalDistanceAspectRatioKnown(focalDistanceAspectRatioKnown);
                    setFocalDistanceAspectRatio(focalDistanceAspectRatio);
                    iacEstimator.setSeed(previousSeed);
                } catch (final LockedException e) {
                    Logger.getLogger(CameraCalibrator.class.getName()).log(Level.WARNING,
                            "Could not reconfigure IAC estimator", e);
                }
            }
        }
        this.imageOfAbsoluteConicMethod = newImageOfAbsoluteConicMethod;
    }

    /**
     * Least squares fit of the homography of a view, along with the markers used by it.
     *
     * @param fit     the fit, or null if it is not determined.
     * @param inliers markers used by the fit, or null if all of them are used.
     */
    record HomographySelection(HomographyFit fit, BitSet inliers) {
    }
}
