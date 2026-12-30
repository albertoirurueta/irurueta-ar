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
import com.irurueta.algebra.WrongSizeException;
import com.irurueta.geometry.HomogeneousPoint2D;
import com.irurueta.geometry.HomogeneousPoint3D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Quaternion;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.RadialDistortionException;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.JacobianEstimator;
import com.irurueta.numerical.MultiVariateFunctionEvaluatorListener;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.BlockLevenbergMarquardtMultiDimensionFunctionEvaluator;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Calibrates a camera in order to find its intrinsic parameters and radial distortion by first estimating the intrinsic
 * parameters without accounting for radial distortion and then use an optimization algorithm to minimize error and
 * adjust estimated camera pose, intrinsic parameters and radial distortion parameters.
 * <p>
 * The optimization is a Levenberg-Marquardt fit, where the rotation of each view is parametrized as a 3-component
 * rotation vector. If the fit does not converge (e.g. the maximum number of iterations is reached or a matrix is
 * singular), calibration does not fail. Instead, the initial parameters or the best parameters reached by the fit are
 * kept, whichever have the lower sum of squared re-projection distances over the fitted markers (the quantity minimized
 * by the solver). The re-projection error reported by the calibrator is the mean distance, so in rare cases it can be
 * slightly higher after the fit. Use {@link #isFitConverged()} to know whether the fit converged.
 * <p>
 * A converged fit may have no covariance. It is obtained from the system without damping at the solution, which is
 * singular when the data does not determine all the parameters well enough. In that case the fit is continued
 * without covariance from the parameters it reached, so it is still reported as converged, and {@link #getCovariance()}
 * is null. The same is done when a system solved before converging is singular, so the covariance is also null if the
 * continued fit then converges.
 * <p>
 * Each marker only depends on the common parameters (intrinsic and distortion parameters) and on the pose of its own
 * view, so the fit eliminates the views with the Schur complement. The cost of each iteration grows linearly with the
 * number of views, and no matrix having the size of all the parameters is built. Each coordinate of a marker is fitted
 * as a separate sample, and there must be more samples than parameters.
 * <p>
 * Views with fewer than 3 usable markers (e.g. because the others are outliers) do not determine their own pose, so
 * they are left out of the fit and keep their initial pose.
 * <p>
 * When radial distortion is estimated, {@link #getCovariance()} is obtained from the last fit: it is the covariance of
 * the estimated intrinsic and distortion parameters, taking into account that the poses of the views are also
 * estimated, scaled by the noise variance found in the residuals of the fitted markers. It is a square matrix whose
 * rows and columns correspond to the horizontal focal length, vertical focal length, horizontal principal point,
 * vertical principal point, skewness and distortion parameters. Rows and columns of parameters that are fixed are zero.
 * It is null when the last fit does not provide it (e.g. it does not converge or the system without damping is singular)
 * or its parameters are discarded. Without
 * radial distortion estimation, it is the 5 x 5 covariance described at {@link CameraCalibrator#getCovariance()}.
 * <p>
 * This class is based on technique described at:
 * Zhengyou Zhang. A Flexible New Technique for Camera Calibration. Technical
 * Report. MSR-TR-98-71. December 2, 1998.
 */
@SuppressWarnings("DuplicatedCode")
public class ErrorOptimizationCameraCalibrator extends RadialDistortionCameraCalibrator {

    /**
     * Indicates whether an initial radial distortion guess is estimated based
     * on sampled data and estimated camera poses before starting the actual
     * radial distortion optimization process.
     */
    public static final boolean DEFAULT_ESTIMATE_INITIAL_RADIAL_DISTORTION = true;

    /**
     * Default maximum number of iterations to be used when adjusting parameters
     * using Levenberg-Marquardt algorithm.
     */
    public static final int DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS = 1000;

    /**
     * Default tolerance to assume that Levenberg-Marquardt algorithm has
     * reached convergence when adjusting parameters. Measured against tighter tolerances (down to 1e-12),
     * this value gave the same accuracy with about a quarter fewer passes.
     */
    public static final double DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE = 1e-4;

    /**
     * Number of stages (radial distortion, intrinsic parameters and fitting) whose progress is
     * averaged when initial radial distortion is estimated.
     */
    private static final float PROGRESS_STAGES = 3.0f;

    /**
     * Weight of each one of the two stages (intrinsic parameters and fitting) whose progress is
     * averaged when initial radial distortion is not estimated.
     */
    private static final float HALF_PROGRESS_WEIGHT = 0.5f;

    /**
     * Share of the fitting stage given to the first fit, when it is followed by a second fit that ignores
     * the outliers found by the first one.
     */
    private static final float FIRST_FIT_PROGRESS_WEIGHT = 0.7f;

    /**
     * Maximum progress of a fit while it is running, so that 1.0 is only reached when it ends.
     */
    private static final double MAX_RUNNING_FIT_PROGRESS = 0.99;

    /**
     * Number of rotation parameters of each homography (rotation vector, which is the rotation axis
     * multiplied by the rotation angle).
     */
    private static final int ROTATION_PARAMETERS = 3;

    /**
     * Number of translation parameters of each homography.
     */
    private static final int TRANSLATION_PARAMETERS = 3;

    /**
     * Number of parameters of the cost function for each homography.
     */
    private static final int PARAMETERS_PER_HOMOGRAPHY = ROTATION_PARAMETERS + TRANSLATION_PARAMETERS;

    /**
     * Minimum number of usable markers (having 2 coordinates each) needed to determine the pose of a view.
     */
    private static final int MIN_MARKERS_PER_VIEW = 3;

    /**
     * Number of intrinsic parameters when no constraints are assumed (horizontal and vertical focal
     * length, skewness, and horizontal and vertical principal point).
     */
    private static final int MAX_INTRINSIC_PARAMETERS = 5;

    /**
     * Residual, on each coordinate, of a marker that cannot be evaluated for the parameters being tried by the
     * fit although it could be evaluated for the initial ones. It is large enough to make the fit reject such
     * parameters.
     */
    private static final double UNEVALUABLE_RESIDUAL = 1e6;

    /**
     * Minimum step used to estimate the derivatives of the function being fitted. The step is otherwise relative to the
     * value of the parameter, so for a parameter that is almost zero (such as the initial distortion coefficients of a
     * view set whose homographies absorb the distortion) it underflows and the derivative is exactly zero, which makes
     * the first system of the fit singular.
     */
    private static final double MIN_DERIVATIVE_STEP = 1e-8;

    /**
     * Number of robust standard deviations of the re-projection error above which a marker is considered an
     * outlier after the first fit.
     */
    private static final double OUTLIER_FACTOR = 3.0;

    /**
     * Factor to convert the median of absolute values into a standard deviation.
     */
    private static final double MEDIAN_TO_STD = 1.4826;

    /**
     * Median re-projection error below which data is considered exact and outliers are not searched.
     */
    private static final double MIN_MEDIAN_ERROR = 1e-9;

    /**
     * Maximum number of iterations to be used when adjusting parameters using
     * Levenberg-Marquardt algorithm.
     */
    private int levenbergMarquardtMaxIters;

    /**
     * Tolerance to assume that Levenberg-Marquardt algorithm has reached
     * convergence when adjusting parameters.
     */
    private double levenbergMarquardtTolerance;

    /**
     * Indicates whether an initial radial distortion guess is estimated based
     * on sampled data and estimated camera poses before starting the actual
     * radial distortion optimization process.
     */
    private final boolean estimateInitialRadialDistortion;

    /**
     * Indicates progress of Levenberg-Marquardt fitting.
     */
    private float fittingProgress;

    /**
     * Indicates whether the Levenberg-Marquardt fit of the last calibration converged.
     */
    private boolean fitConverged;

    /**
     * Covariance of the common parameters of the last fit, scaled by the noise variance of its residuals, or null if
     * the fit did not provide it or its parameters were discarded.
     */
    private Matrix fitCovariance;

    /**
     * Number of evaluation passes of the function being fitted during the current fit.
     */
    private int fitPasses;

    /**
     * Total number of evaluation passes of all the fits of the last calibration.
     */
    private int totalFitPasses;

    /**
     * Time spent by the solver in all the fits of the last calibration, in nanoseconds.
     */
    private long fitTimeNanos;

    /**
     * Number of parameters (unknowns) of the last fit.
     */
    private int numFitParameters;

    /**
     * Message of the exception that stopped the last fit, or null if it did not fail.
     */
    private String fitFailureMessage;

    /**
     * Sum of squared residuals of the evaluation pass being accumulated.
     */
    private double fitChiSq;

    /**
     * Lowest sum of squared residuals reached by the passes of the current fit.
     */
    private double fitBestChiSq = Double.POSITIVE_INFINITY;

    /**
     * Relative decrease of the sum of squared residuals obtained by the first improving pass of the
     * current fit, or 0.0 if there was none yet.
     */
    private double fitFirstDecrease;

    /**
     * Fraction of the way to convergence reached by the current fit, between 0.0 and 1.0.
     */
    private double fitConvergenceProgress;

    /**
     * Fitting progress at which the current fit starts.
     */
    private float fitProgressBase;

    /**
     * Part of the fitting progress covered by the current fit.
     */
    private float fitProgressSpan = 1.0f;

    /**
     * Average re-projection error of the initial estimate used by the last fit.
     */
    private double initialReprojectionError;

    /**
     * Average re-projection error of the parameters kept by the last fit.
     */
    private double fittedReprojectionError;

    /**
     * Array to keep a relation between each point at index i-th and the sample
     * (i.e. view) where it belongs to.
     */
    private int[] indexToView;

    /**
     * Array containing, for each sample (i.e. view), the block of parameters of that view. Blocks follow the common
     * parameters in the parameters array. Samples without an estimated homography have a negative block.
     */
    private int[] viewBlock;

    /**
     * Number of common parameters (intrinsic and distortion parameters) of the function being fitted.
     */
    private int numCommonParameters;

    /**
     * Indicates the points that are not used by the fit: sampled markers that are not finite, markers that
     * cannot be evaluated for the initial parameters, the outliers found for the current parameters, and the
     * remaining markers of the views left with too few of them. It is null when no fit is being run.
     */
    private boolean[] ignoredPoints;

    /**
     * Indicates the points that can never be used by the fit: sampled markers that are not finite and markers
     * that cannot be evaluated for the initial parameters. Outliers are not included, because they are searched
     * again every time the parameters change.
     */
    private boolean[] unusablePoints;

    /**
     * Constructor.
     */
    public ErrorOptimizationCameraCalibrator() {
        super();
        levenbergMarquardtMaxIters = DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS;
        levenbergMarquardtTolerance = DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE;
        internalSetDistortionMethod(DEFAULT_RADIAL_DISTORTION_METHOD);
        estimateInitialRadialDistortion = DEFAULT_ESTIMATE_INITIAL_RADIAL_DISTORTION;
    }

    /**
     * Constructor.
     *
     * @param pattern 2D pattern to use for calibration.
     * @param samples samples of the pattern taken with the camera to calibrate.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    public ErrorOptimizationCameraCalibrator(final Pattern2D pattern, final List<CameraCalibratorSample> samples) {
        super(pattern, samples);
        levenbergMarquardtMaxIters = DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS;
        levenbergMarquardtTolerance = DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE;
        internalSetDistortionMethod(DEFAULT_RADIAL_DISTORTION_METHOD);
        estimateInitialRadialDistortion = DEFAULT_ESTIMATE_INITIAL_RADIAL_DISTORTION;
    }

    /**
     * Constructor.
     *
     * @param pattern              2D pattern to use for calibration.
     * @param samples              samples of the pattern taken with the camera to calibrate.
     * @param samplesQualityScores quality scores for each sample.
     * @throws IllegalArgumentException if not enough samples are provided or
     *                                  both samples and quality scores do not have the same size.
     */
    public ErrorOptimizationCameraCalibrator(
            final Pattern2D pattern, final List<CameraCalibratorSample> samples, final double[] samplesQualityScores) {
        super(pattern, samples, samplesQualityScores);
        levenbergMarquardtMaxIters = DEFAULT_LEVENBERG_MARQUARDT_MAX_ITERS;
        levenbergMarquardtTolerance = DEFAULT_LEVENBERG_MARQUARDT_TOLERANCE;
        internalSetDistortionMethod(DEFAULT_RADIAL_DISTORTION_METHOD);
        estimateInitialRadialDistortion = DEFAULT_ESTIMATE_INITIAL_RADIAL_DISTORTION;
    }

    /**
     * Returns maximum number of iterations to be used when adjusting parameters
     * using Levenberg-Marquardt algorithm.
     *
     * @return maximum number of iterations to be used when adjusting parameters
     * using Levenberg-Marquardt algorithm.
     */
    public int getLevenbergMarquardtMaxIters() {
        return levenbergMarquardtMaxIters;
    }

    /**
     * Sets maximum number of iterations to be used when adjusting parameters
     * using Levenberg-Marquardt algorithm. If the fit does not reach convergence within this number of
     * iterations, the best parameters are kept and {@link #isFitConverged()} returns false.
     *
     * @param levenbergMarquardtMaxIters maximum number of iterations to be used
     *                                   when adjusting parameters using Levenberg-Marquardt algorithm.
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws LockedException          if this instance is locked.
     */
    public void setLevenbergMarquardtMaxIters(final int levenbergMarquardtMaxIters) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (levenbergMarquardtMaxIters <= 0) {
            throw new IllegalArgumentException();
        }
        this.levenbergMarquardtMaxIters = levenbergMarquardtMaxIters;
    }

    /**
     * Returns tolerance to assume that Levenberg-Marquardt algorithm has
     * reached convergence when adjusting parameters.
     *
     * @return tolerance to assume that Levenberg-Marquardt algorithm has
     * reached convergence when adjusting parameters.
     */
    public double getLevenbergMarquardtTolerance() {
        return levenbergMarquardtTolerance;
    }

    /**
     * Indicates whether the Levenberg-Marquardt fit of the last calibration converged. When it does not converge, the
     * calibrator keeps the initial or the best fitted parameters, whichever has the lower sum of squared re-projection
     * distances over the fitted markers (the quantity the solver minimizes). The re-projection error reported by the
     * calibrator is the mean distance, so it can in rare cases be slightly higher after the fit.
     * <p>
     * Measured with the default settings (1000 iterations and a tolerance of 1e-4) and 0.5 px noise on simulations of
     * the circles pattern, the fit converged in all of 100 calibrations with 12 views and in all of 100 with 20 views.
     * When a fit reaches the iteration limit because it starts from a poor initial estimate coming from the randomized
     * robust estimators, the caller may calibrate again. A calibrator with a seed set always gives the same result for
     * the same data, so to try again, set another seed, or null, with {@link #setSeed(Long)} before calibrating.
     * <p>
     * With harder data, it converged in 97 of 100 calibrations with a QR pattern (4 markers per view, a QR code 0.4 m
     * wide, 20 views, 0.5 px of noise), and in 99 of 100 with 20 to 29 random views of the circles pattern taken from
     * very far and without noise (the other calibration failed before the fit). In 61 of those 99 the system giving the
     * covariance was singular, so {@link #getCovariance()} was null. Such scenes do not determine the focal length
     * well: a converged fit does not imply an accurate one.
     * <p>
     * Previously, those two scenes converged in 66 and 11 of 100 calibrations, because of two limitations of the fit.
     * The derivatives were estimated with a step relative to the value of each parameter only, so the derivatives of
     * almost null parameters (such as the initial distortion coefficients when the homographies absorb the distortion)
     * were exactly zero and the first system was singular. And a converged fit was reported as failed when only the
     * system solved to obtain its covariance was singular.
     * <p>
     * The fit is not run, and this method returns false, when there are not more marker coordinates (2 per marker) than
     * parameters, e.g. with a QR pattern seen in only 2 views and the default settings.
     * <p>
     * This value is only meaningful after calling {@link #calibrate()} with radial distortion estimation enabled.
     *
     * @return true if the fit converged, false otherwise or if it was not run.
     */
    public boolean isFitConverged() {
        return fitConverged;
    }

    /**
     * Sets tolerance to assume that Levenberg-Marquardt algorithm has reached
     * convergence when adjusting parameters.
     *
     * @param levenbergMarquardtTolerance tolerance to assume that
     *                                    Levenberg-Marquardt algorithm has reached convergence when
     *                                    adjusting parameter.
     * @throws IllegalArgumentException if provided value is zero or negative.
     * @throws LockedException          if this instance is locked.
     */
    public void setLevenbergMarquardtTolerance(final double levenbergMarquardtTolerance) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (levenbergMarquardtTolerance <= 0.0) {
            throw new IllegalArgumentException();
        }
        this.levenbergMarquardtTolerance = levenbergMarquardtTolerance;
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
    @Override
    public void calibrate() throws CalibrationException, LockedException, NotReadyException {

        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        locked = true;
        clearDistortedCameras();

        homographyQualityScoresRequired = (distortionEstimator.getMethod() == RobustEstimatorMethod.PROSAC
                || distortionEstimator.getMethod() == RobustEstimatorMethod.PROMEDS);

        if (listener != null) {
            listener.onCalibrateStart(this);
        }

        reset();
        radialDistortionProgress = fittingProgress = previousNotifiedProgress = 0.0f;
        fitConverged = false;
        totalFitPasses = 0;
        fitTimeNanos = 0L;
        fitFailureMessage = null;

        final var idealFallbackPatternMarkers = pattern.getIdealPoints();

        try {
            // estimate intrinsic parameters
            estimateIntrinsicParameters(idealFallbackPatternMarkers);

            if (estimateRadialDistortion) {
                // estimate radial distortion
                estimateRadialDistortion(idealFallbackPatternMarkers);
            } else {
                computePoses();
            }

            publishDistortedCameras();

            if (listener != null) {
                listener.onCalibrateEnd(this);
            }
        } finally {
            locked = false;
        }
    }

    /**
     * Returns the camera calibrator method used by this instance.
     *
     * @return the camera calibrator method.
     */
    @Override
    public CameraCalibratorMethod getMethod() {
        return CameraCalibratorMethod.ERROR_OPTIMIZATION;
    }

    /**
     * Notifies progress to current listener, if needed.
     */
    @Override
    protected void notifyProgress() {
        final float progress;
        if (estimateInitialRadialDistortion) {
            progress = (radialDistortionProgress + intrinsicProgress + fittingProgress) / PROGRESS_STAGES;
        } else {
            progress = HALF_PROGRESS_WEIGHT * intrinsicProgress + HALF_PROGRESS_WEIGHT * fittingProgress;
        }

        if (listener != null && (progress - previousNotifiedProgress) > progressDelta) {
            listener.onCalibrateProgressChange(this, progress);
            previousNotifiedProgress = progress;
        }
    }

    /**
     * Estimates radial distortion by minimizing the re-projection error by
     * adjusting the camera pose and radial distortion parameters using an
     * optimization algorithm.
     * The initial solution for the optimization algorithm is the estimated
     * camera pose and intrinsic parameters without accounting for radial
     * distortion and radial distortion parameters equal to 0.0.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers coordinates.
     *                                    These coordinates are used as fallback when a given sample
     *                                    does not have an associated pattern.
     * @return average re-projection error, obtained after projecting ideal
     * pattern markers using estimated camera poses and then doing a comparison
     * with sampled points taking into account estimated distortion to undo
     * their corresponding distortion.
     * @throws CalibrationException if anything fails.
     */
    protected double estimateRadialDistortion(final List<Point2D> idealFallbackPatternMarkers)
            throws CalibrationException {

        radialDistortionProgress = 0.0f;
        // the covariance found without distortion no longer applies
        covariance = null;

        if (listener != null) {
            listener.onRadialDistortionEstimationStarts(this);
        }

        // compute total points for samples where homography could be estimated
        var totalPoints = 0;
        var totalHomographies = 0;
        for (final var sample : samples) {
            if (sample.getHomography() != null) {
                totalPoints += sample.getSampledMarkers().size();
                totalHomographies++;
            }
        }

        indexToView = new int[totalPoints];

        if (estimateInitialRadialDistortion) {
            final var distortedPoints = new ArrayList<Point2D>();
            final var undistortedPoints = new ArrayList<Point2D>();

            final var qualityScores = gatherPoints(idealFallbackPatternMarkers, distortedPoints, undistortedPoints,
                    totalPoints, indexToView);

            // estimate radial distortion
            try {
                distortionEstimator.setIntrinsic(intrinsic);
                distortionEstimator.setPoints(distortedPoints, undistortedPoints);
                distortionEstimator.setQualityScores(qualityScores);

                distortion = distortionEstimator.estimate();
            } catch (final Exception e) {
                throw new CalibrationException(e);
            }
        } else {

            // estimate camera pose for each sample
            var pointCounter = 0;
            var view = -1;
            for (final var sample : samples) {
                view++;
                if (sample.getHomography() == null) {
                    // homography computation failed, so we cannot compute camera
                    // pose for this sample
                    continue;
                }
                sample.computeCameraPose(intrinsic);

                final var markersSize = sample.getSampledMarkers().size();
                Arrays.fill(indexToView, pointCounter, pointCounter + markersSize, view);
                pointCounter += markersSize;
            }

            // set initial radial distortion as if there was no distortion
            try {
                distortion = new RadialDistortion(0.0, 0.0);
                distortion.setIntrinsic(intrinsic);
            } catch (final RadialDistortionException e) {
                throw new CalibrationException(e);
            }
        }

        // optimize cost function to refine camera poses and radial distortion

        try {
            // compute x data (input points)
            final var x = dataXToMatrix(idealFallbackPatternMarkers);
            // compute y data (output points)
            final var y = dataYToMatrix();

            ignoredPoints = null;
            var evaluator = createEvaluator(totalHomographies, y);

            // sampled markers that are not finite and markers that cannot be evaluated are not fitted
            unusablePoints = findIgnoredPoints(evaluator, x, y);
            ignoredPoints = unusablePoints.clone();
            initialReprojectionError = computeReprojectionError(idealFallbackPatternMarkers);

            // outliers are also looked for before the first fit: the solver minimizes the sum of squared distances,
            // so with outliers it can move away from the initial parameters, and the residuals of the fitted
            // parameters would then not be a reliable reference to detect them. The initial parameters can be
            // poor, so this selection is provisional: it is made again from scratch after the fit
            ignoreOutliers(idealFallbackPatternMarkers);

            // fits function
            fitProgressBase = 0.0f;
            fitProgressSpan = FIRST_FIT_PROGRESS_WEIGHT;
            fitConverged = fit(evaluator, x, y, idealFallbackPatternMarkers);

            if (ignoreOutliers(idealFallbackPatternMarkers)) {
                // least squares are not robust, so the fit is repeated without the outliers found for the fitted
                // parameters (which can differ from the ones found for the initial parameters), starting from the
                // parameters that have just been fitted
                evaluator = createEvaluator(totalHomographies, y);
                fitProgressBase = FIRST_FIT_PROGRESS_WEIGHT;
                fitProgressSpan = 1.0f - FIRST_FIT_PROGRESS_WEIGHT;
                fitConverged = fit(evaluator, x, y, idealFallbackPatternMarkers);
            }

            final var error = computeReprojectionError(idealFallbackPatternMarkers);
            fittedReprojectionError = error;
            covariance = isCovarianceKept() ? CalibrationCovariance.expand(fitCovariance, isZeroSkewness(),
                    isPrincipalPointAtOrigin(), isFocalDistanceAspectRatioKnown(), getFocalDistanceAspectRatio(),
                    distortion.getKParams().length) : null;

            fittingProgress = 1.0f;
            notifyProgress();

            if (listener != null) {
                listener.onRadialDistortionEstimationEnds(this, distortion);
            }

            return error;

        } catch (Exception e) {
            throw new CalibrationException(e);
        }
    }

    /**
     * Gets the number of evaluation passes of the function being fitted (solver iterations, including the ones
     * that were rejected) in all the fits of the last calibration.
     *
     * @return number of passes.
     */
    int getFitPasses() {
        return totalFitPasses;
    }

    /**
     * Gets the number of parameters (unknowns) of the last fit: intrinsic and distortion parameters plus 6 per
     * view. The solver eliminates the views with the Schur complement, so it never builds a matrix of this size.
     *
     * @return number of parameters.
     */
    int getNumFitParameters() {
        return numFitParameters;
    }

    /**
     * Gets the time spent by the solver in the fits of the last calibration.
     *
     * @return fit time in nanoseconds.
     */
    long getFitTimeNanos() {
        return fitTimeNanos;
    }

    /**
     * Gets the message of the exception that stopped the last fit, which tells whether the iteration limit was
     * reached or the solver found a singular matrix.
     *
     * @return failure message, or null if the last fit did not fail.
     */
    String getFitFailureMessage() {
        return fitFailureMessage;
    }

    /**
     * Gets the average re-projection error of the initial estimate, before the fit.
     *
     * @return average re-projection error before fitting.
     */
    double getInitialReprojectionError() {
        return initialReprojectionError;
    }

    /**
     * Gets the average re-projection error of the parameters kept after the fit.
     *
     * @return average re-projection error after fitting.
     */
    double getFittedReprojectionError() {
        return fittedReprojectionError;
    }

    /**
     * Fits the function of provided evaluator and keeps the fitted parameters, unless the initial ones have a lower sum
     * of squared re-projection distances over the fitted markers (the quantity the solver minimizes). Reported
     * re-projection errors remain mean distances, so they can in rare cases be slightly higher after the fit.
     * <p>
     * Each coordinate of a marker is a separate sample of the solver, and the parameters of each view are a block of
     * it. If the fitter cannot be created because the block structure is not valid (e.g. there are no views) or the fit
     * fails (e.g. there are not more samples than parameters), the reason is kept in {@link #getFitFailureMessage()}.
     * <p>
     * The covariance of the common parameters is kept when the fitter provides it and the fitted parameters are kept.
     * It is not provided when the system without damping, solved to obtain it, is singular: the fit is then continued
     * without covariance from the parameters it reached. Neither is it provided when the fit is continued because a
     * system solved before converging was singular.
     *
     * @param evaluator                   evaluator of the function to be fitted.
     * @param x                           ideal markers, having one marker on each row.
     * @param y                           sampled markers, having one marker on each row.
     * @param idealFallbackPatternMarkers ideal pattern markers coordinates used as fallback.
     * @return true if the fit converged and its parameters were kept, false otherwise.
     * @throws com.irurueta.numerical.NotReadyException if the fitter is not ready.
     * @throws EvaluationException                      if the initial parameters cannot be restored.
     */
    boolean fit(final BlockLevenbergMarquardtMultiDimensionFunctionEvaluator evaluator, final Matrix x,
                final Matrix y, final List<Point2D> idealFallbackPatternMarkers)
            throws com.irurueta.numerical.NotReadyException, EvaluationException {
        fitPasses = 0;
        fitChiSq = 0.0;
        fitBestChiSq = Double.POSITIVE_INFINITY;
        fitFirstDecrease = 0.0;
        fitConvergenceProgress = 0.0;
        fitFailureMessage = null;
        fitCovariance = null;

        final BlockLevenbergMarquardtMultiDimensionFitter fitter;
        try {
            fitter = createFitter(evaluator, x, y);
        } catch (final IllegalArgumentException | WrongSizeException e) {
            fitFailureMessage = e.getMessage();
            return false;
        }

        // the fitter modifies the initial parameters while fitting, so they are copied first
        final var startParams = fitter.getA().clone();
        final var startCost = computeSquaredReprojectionError(idealFallbackPatternMarkers);

        var converged = true;
        final var fitStart = System.nanoTime();
        try {
            runFitter(fitter);
            fitTimeNanos += System.nanoTime() - fitStart;
        } catch (final FittingException e) {
            fitTimeNanos += System.nanoTime() - fitStart;
            fitFailureMessage = e.getMessage();
            // fit did not converge (too many iterations or numerical instability). Solver only accepts
            // steps lowering the error, so its parameters are the best ones reached
            converged = false;
        }

        // updates camera poses from the parameters reached by the fit
        var cost = Double.NaN;
        try {
            dataFromParams(fitter.getA());
            cost = computeSquaredReprojectionError(idealFallbackPatternMarkers);
        } catch (final EvaluationException e) {
            // parameters reached by the fit are not valid (e.g. non-finite intrinsic parameters)
            converged = false;
        }

        if (!(cost <= startCost)) {
            // fit made things worse (or produced invalid values), so initial parameters are restored
            converged = false;
            dataFromParams(startParams);
        } else {
            fitCovariance = commonCovariance(fitter, cost);
        }

        return converged;
    }

    /**
     * Runs the fitter. The system without damping that the solver solves after converging, only to obtain the
     * covariance, can be singular although the fit converged. Hence, when a fit computing the covariance stops for a
     * reason other than the iteration limit, it is continued without covariance from the parameters it reached, which
     * are the best ones found because the solver only accepts steps lowering the error. A fit that had converged then
     * converges again in a few passes, so that it is not reported as failed.
     * <p>
     * The cause of the failure is not known here, so a fit stopped by a singular system before converging is continued
     * in the same way. If it then converges, it has no covariance either.
     *
     * @param fitter fitter to be run.
     * @throws FittingException                         if fitting fails.
     * @throws com.irurueta.numerical.NotReadyException if the fitter is not ready.
     */
    private void runFitter(final BlockLevenbergMarquardtMultiDimensionFitter fitter)
            throws FittingException, com.irurueta.numerical.NotReadyException {
        try {
            fitter.fit();
        } catch (final FittingException e) {
            // a fit stopped by the iteration limit does one pass more than that limit
            if (!fitter.isCovarianceEnabled() || fitPasses > levenbergMarquardtMaxIters) {
                throw e;
            }
            fitter.setCovarianceEnabled(false);
            fitter.fit();
        }
    }

    /**
     * Sets the view of each point. Only intended to evaluate the function to be fitted without running a full
     * radial distortion estimation.
     *
     * @param indexToView index of the sample (i.e. view) each point belongs to.
     */
    void setIndexToView(final int[] indexToView) {
        this.indexToView = indexToView;
    }

    /**
     * Sets parameters of function to be fitted using Levenberg-Marquardt
     * algorithm.
     * These parameters will be used as an initial solution and on each
     * iteration of the Levenberg-Marquardt algorithm.
     *
     * @param params arrays where parameters will be set using current data.
     */
    void paramsFromData(final double[] params) {
        var pos = 0;
        final var quaternion = new Quaternion();
        final var rotationVector = new double[ROTATION_PARAMETERS];

        // common parameters (intrinsic camera parameters and radial distortion
        // parameters)

        // intrinsic parameters
        if (!isZeroSkewness()) {
            // aspect ratio is not known (2 different focal distances) and
            // skewness is not zero
            params[pos] = intrinsic.getHorizontalFocalLength();
            pos++;
            params[pos] = intrinsic.getVerticalFocalLength();
            pos++;
            params[pos] = intrinsic.getSkewness();
            pos++;
        } else {
            // skewness is always zero (so it is not stored in vector)
            params[pos] = intrinsic.getHorizontalFocalLength();
            pos++;

            if (!isFocalDistanceAspectRatioKnown()) {
                // focal distances are different, so we also store vertical
                // one
                params[pos] = intrinsic.getVerticalFocalLength();
                pos++;
            }
        }

        if (!isPrincipalPointAtOrigin()) {
            // principal point is not zero
            params[pos] = intrinsic.getHorizontalPrincipalPoint();
            pos++;
            params[pos] = intrinsic.getVerticalPrincipalPoint();
            pos++;
        }

        // radial distortion parameters
        final var kParams = distortion.getKParams();
        for (final var kParam : kParams) {
            params[pos] = kParam;
            pos++;
        }


        // parameters for each sample (camera rotation and translation)
        for (final var sample : samples) {
            if (sample.getHomography() == null) {
                continue;
            }

            // 3 rotation parameters (rotation vector)
            sample.getRotation().toQuaternion(quaternion);
            quaternion.toRotationVector(rotationVector);
            for (final var component : rotationVector) {
                params[pos] = component;
                pos++;
            }

            // 3 translation parameters (camera center)
            final var center = sample.getCameraCenter();
            params[pos] = center.getInhomX();
            pos++;
            params[pos] = center.getInhomY();
            pos++;
            params[pos] = center.getInhomZ();
            pos++;
        }
    }

    /**
     * Sets data in samples from parameters values fitted by the
     * Levenberg-Marquardt algorithm.
     * This updates the intrinsic parameters, the radial distortion and the camera of every view.
     *
     * @param params vector containing estimated parameters .
     * @throws EvaluationException if the distortion cannot be updated from the intrinsic parameters.
     */
    void dataFromParams(final double[] params) throws EvaluationException {
        var pos = commonDataFromParams(params);

        // sample parameters
        for (final var sample : samples) {
            if (sample.getHomography() == null) {
                continue;
            }

            viewDataFromParams(params, pos, sample);
            pos += PARAMETERS_PER_HOMOGRAPHY;
        }
    }

    /**
     * Creates the evaluator of the function to be fitted by the Levenberg-Marquardt algorithm, using current data to
     * obtain its initial parameters. Sample {@code r} of the evaluator is coordinate {@code r % 2} of marker
     * {@code r / 2}. Markers that cannot be evaluated for some parameters, such as the ones projected at infinity,
     * are ignored instead of making the fitting fail.
     *
     * @param totalHomographies number of samples where homography could be estimated.
     * @param y                 sampled markers of those samples, having one marker on each row.
     * @return evaluator of the function to be fitted.
     */
    BlockLevenbergMarquardtMultiDimensionFunctionEvaluator createEvaluator(
            final int totalHomographies, final Matrix y) {
        // compute initial parameters to fit a function using
        // Levenberg-Marquardt
        final var initParams = new double[numParameters(totalHomographies)];
        paramsFromData(initParams);
        numFitParameters = initParams.length;

        // block of parameters of each view
        numCommonParameters = numIntrinsicParameters() + distortion.getKParams().length;
        viewBlock = new int[samples.size()];
        var nextBlock = 0;
        for (var v = 0; v < viewBlock.length; v++) {
            if (samples.get(v).getHomography() == null) {
                viewBlock[v] = -1;
            } else {
                viewBlock[v] = nextBlock;
                nextBlock++;
            }
        }
        final var commonParamsLength = numCommonParameters;
        final var compactLength = commonParamsLength + PARAMETERS_PER_HOMOGRAPHY;

        // Evaluator for Levenberg-Marquardt fitter. This is in charge of
        // evaluating function to be fitted using current parameters and
        // also in charge of estimating function Jacobian for each point
        // where the function is evaluated
        return new BlockLevenbergMarquardtMultiDimensionFunctionEvaluator() {

            // marker being evaluated
            private int marker;

            // input point of the marker being evaluated
            private double[] point;

            // last evaluated marker, or -1 if none has been evaluated yet
            private int lastMarker = -1;

            // copy of the common parameters used to evaluate the last marker
            private final double[] lastCommonParams = new double[commonParamsLength];

            // copy of the view parameters used to evaluate the last marker
            private final double[] lastBlockParams = new double[PARAMETERS_PER_HOMOGRAPHY];

            // result of the evaluation of the last marker
            private final double[] result = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];

            // compact parameters (common parameters and parameters of the view of the point)
            private final double[] compactParams = new double[compactLength];

            // compact Jacobian (common parameters and parameters of the view of the point) of the last marker
            private final Matrix compactJacobian = createCompactJacobian();

            // Instance in charge of estimating Jacobian of function being
            // fitted at current point and for provided parameters. Jacobian
            // is computed by keeping point constant and computing the
            // partial derivatives for each parameter
            private final JacobianEstimator jacobianEstimator = new JacobianEstimator(
                    new MultiVariateFunctionEvaluatorListener() {

                        // We provide params so that jacobian is computed as the
                        // partial derivatives respect parameters
                        @Override
                        public void evaluate(final double[] params, final double[] result)
                                throws EvaluationException {
                            // params is the compact vector (common parameters followed by the parameters of
                            // the view of the point being evaluated)
                            evaluateFunction(marker, point, params, commonParamsLength, result);
                        }

                        // Function being fitted is multi variate returning 2D points
                        // (having horizontal and vertical inhomogeneous coordinates)
                        @Override
                        public int getNumberOfVariables() {
                            return Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
                        }
                    }, JacobianEstimator.EPS, MIN_DERIVATIVE_STEP);

            // Function being fitted has as input data 2D points (having
            // horizontal and vertical inhomogeneous coordinates)
            @Override
            public int getNumberOfDimensions() {
                return Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
            }

            // Creates array where parameters are stored. This array is
            // initialized with the parameter values initially used by the
            // Levenberg-Marquardt algorithm
            @Override
            public double[] createInitialParametersArray() {
                return initParams;
            }

            // Evaluates one coordinate of a marker and computes its derivatives
            @Override
            public double evaluate(final int r, final int block, final double[] point, final double[] commonParams,
                                   final double[] blockParams, final double[] commonDerivatives,
                                   final double[] blockDerivatives) {
                final var index = r / Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
                final var coordinate = r % Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
                if (r == 0) {
                    // each pass of the solver over all samples evaluates the first one once
                    closeFitPass();
                }
                if (ignoredPoints != null && ignoredPoints[index]) {
                    // point is not fitted, so it provides no error and no dependency on the parameters
                    Arrays.fill(commonDerivatives, 0.0);
                    Arrays.fill(blockDerivatives, 0.0);
                    return y.getElementAt(index, coordinate);
                }

                // both coordinates of a marker come from a single evaluation. The solver reuses its arrays, so the
                // values of the parameters are compared against a copy
                if (index != lastMarker || !Arrays.equals(commonParams, lastCommonParams)
                        || !Arrays.equals(blockParams, lastBlockParams)) {
                    evaluateMarker(index, point, commonParams, blockParams);
                }
                if (coordinate == 0) {
                    accumulateChiSq(index);
                }

                for (var col = 0; col < commonDerivatives.length; col++) {
                    commonDerivatives[col] = compactJacobian.getElementAt(coordinate, col);
                }
                for (var col = 0; col < blockDerivatives.length; col++) {
                    blockDerivatives[col] = compactJacobian.getElementAt(coordinate, commonParamsLength + col);
                }
                return result[coordinate];
            }

            // Evaluates a marker and its compact Jacobian, and keeps them
            private void evaluateMarker(final int index, final double[] markerPoint, final double[] commonParams,
                                        final double[] blockParams) {
                marker = index;
                point = markerPoint;
                lastMarker = index;
                System.arraycopy(commonParams, 0, lastCommonParams, 0, commonParamsLength);
                System.arraycopy(blockParams, 0, lastBlockParams, 0, PARAMETERS_PER_HOMOGRAPHY);
                System.arraycopy(commonParams, 0, compactParams, 0, commonParamsLength);
                System.arraycopy(blockParams, 0, compactParams, commonParamsLength, PARAMETERS_PER_HOMOGRAPHY);
                try {
                    evaluateFunction(index, markerPoint, compactParams, commonParamsLength, result);
                    if (!Double.isFinite(result[0]) || !Double.isFinite(result[1])) {
                        throw new EvaluationException();
                    }

                    // The point only depends on the common parameters and on the parameters of its own view, so
                    // only those partial derivatives are computed
                    jacobianEstimator.jacobian(compactParams, compactJacobian);
                } catch (final EvaluationException e) {
                    // marker cannot be evaluated (i.e. it is projected at infinity). When no fit is running it is
                    // ignored by providing no error. During a fit the marker could be evaluated for the initial
                    // parameters, so a large error is provided to make the fit reject the parameters being tried
                    final var residual = ignoredPoints != null ? UNEVALUABLE_RESIDUAL : 0.0;
                    result[0] = y.getElementAt(index, 0) + residual;
                    result[1] = y.getElementAt(index, 1) + residual;
                    compactJacobian.initialize(0.0);
                }
            }

            private void accumulateChiSq(final int index) {
                final var dx = y.getElementAt(index, 0) - result[0];
                final var dy = y.getElementAt(index, 1) - result[1];
                fitChiSq += dx * dx + dy * dy;
            }

            private Matrix createCompactJacobian() {
                try {
                    return new Matrix(Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH, compactLength);
                } catch (final WrongSizeException e) {
                    // never thrown because sizes are always positive
                    throw new IllegalStateException(e);
                }
            }
        };
    }

    /**
     * Computes re-projection error taking into account ideal pattern marker
     * points, transforming them using estimated homography, adding to them
     * distortion and comparing them with sampled points.
     *
     * @param idealFallbackPatternMarkers ideal 2D pattern marker points used
     *                                    as fallback in case that a given sample does not have an
     *                                    associated pattern.
     * @return average re-projection error. Markers whose projection cannot be distorted, such as the ones projected at
     * infinity, are ignored.
     */
    double computeReprojectionError(final List<Point2D> idealFallbackPatternMarkers) {
        var totalPoints = 0;
        var avgError = 0.0;
        for (final var error : computePointErrors(idealFallbackPatternMarkers)) {
            if (Double.isFinite(error)) {
                avgError += error;
                totalPoints++;
            }
        }

        if (totalPoints == 0) {
            avgError = Double.MAX_VALUE;
        } else {
            avgError /= totalPoints;
        }

        return avgError;
    }

    /**
     * Computes the sum of squared re-projection distances of the fitted markers, which is the quantity minimized
     * by the solver (apart from its constant factor). Ignored markers, sampled markers that are not finite and
     * markers whose projection cannot be distorted are skipped.
     *
     * @param idealFallbackPatternMarkers ideal 2D pattern marker points used
     *                                    as fallback in case that a given sample does not have an
     *                                    associated pattern.
     * @return sum of squared re-projection distances, or {@link Double#MAX_VALUE} if no marker can be used.
     */
    double computeSquaredReprojectionError(final List<Point2D> idealFallbackPatternMarkers) {
        var used = 0;
        var sum = 0.0;
        for (final var error : computePointErrors(idealFallbackPatternMarkers)) {
            if (Double.isFinite(error)) {
                sum += error * error;
                used++;
            }
        }
        return used == 0 ? Double.MAX_VALUE : sum;
    }

    /**
     * Creates the fitter of the function of provided evaluator, where each coordinate of each marker is a sample and
     * the parameters of each view with an estimated homography are a block.
     *
     * @param evaluator evaluator of the function to be fitted.
     * @param x         ideal markers, having one marker on each row.
     * @param y         sampled markers, having one marker on each row.
     * @return a fitter.
     * @throws IllegalArgumentException if the block structure is not valid.
     * @throws WrongSizeException       if there are no markers.
     */
    private BlockLevenbergMarquardtMultiDimensionFitter createFitter(
            final BlockLevenbergMarquardtMultiDimensionFunctionEvaluator evaluator, final Matrix x, final Matrix y)
            throws WrongSizeException {
        final var coordinates = Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH;
        final var numMarkers = y.getRows();
        final var sampleX = new Matrix(numMarkers * coordinates, coordinates);
        final var sampleY = new double[numMarkers * coordinates];
        final var sampleBlocks = new int[numMarkers * coordinates];
        var r = 0;
        for (var i = 0; i < numMarkers; i++) {
            for (var coordinate = 0; coordinate < coordinates; coordinate++) {
                sampleX.setElementAt(r, 0, x.getElementAt(i, 0));
                sampleX.setElementAt(r, 1, x.getElementAt(i, 1));
                sampleY[r] = y.getElementAt(i, coordinate);
                sampleBlocks[r] = viewBlock[indexToView[i]];
                r++;
            }
        }

        final var blockSizes = new int[(int) Arrays.stream(viewBlock).filter(block -> block >= 0).count()];
        Arrays.fill(blockSizes, PARAMETERS_PER_HOMOGRAPHY);

        final var fitter = new BlockLevenbergMarquardtMultiDimensionFitter(evaluator, sampleX, sampleY, 1.0,
                numCommonParameters, blockSizes, sampleBlocks);
        fitter.setItmax(levenbergMarquardtMaxIters);
        // the covariance is scaled with the noise variance of the fitted markers instead
        fitter.setCovarianceAdjusted(false);
        // otherwise the solver solves once more without damping after converging only to obtain it
        fitter.setCovarianceEnabled(isCovarianceKept());
        // the solver compares chi square divided by (samples - parameters) with its tolerance. There are as many
        // samples as coordinates, instead of as markers, so that value is about that many times smaller for the same
        // data, and the tolerance is reduced accordingly to keep its meaning
        fitter.setTol(Math.max(Double.MIN_VALUE, levenbergMarquardtTolerance / coordinates));
        holdUnusedViews(fitter);
        return fitter;
    }

    /**
     * Gets the covariance of the common parameters of a fit, scaled by the noise variance of each marker coordinate,
     * which is estimated as the sum of squared residuals of the fitted markers divided by the number of their
     * coordinates minus the number of parameters fitted to them.
     *
     * @param fitter       fitter that has been run.
     * @param sumOfSquares sum of squared residuals of the fitted markers for the parameters of the fitter.
     * @return covariance of the common parameters, or null if the fitter does not provide it or the noise cannot be
     * estimated because there are not more marker coordinates than parameters.
     */
    private Matrix commonCovariance(final BlockLevenbergMarquardtMultiDimensionFitter fitter,
                                    final double sumOfSquares) {
        final var result = fitter.getCommonCovar();
        if (result == null) {
            return null;
        }

        var degreesOfFreedom = -numCommonParameters;
        for (final var usedMarkers : countUsedMarkers()) {
            // the parameters of views having no used markers are held
            if (usedMarkers > 0) {
                degreesOfFreedom += Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH * usedMarkers
                        - PARAMETERS_PER_HOMOGRAPHY;
            }
        }
        return degreesOfFreedom > 0 ? result.multiplyByScalarAndReturnNew(sumOfSquares / degreesOfFreedom) : null;
    }

    /**
     * Holds the parameters of the views whose points are all ignored. Nothing depends on them, so their system would be
     * singular otherwise.
     *
     * @param fitter fitter whose parameters are held.
     */
    private void holdUnusedViews(final BlockLevenbergMarquardtMultiDimensionFitter fitter) {
        final var usedMarkers = countUsedMarkers();
        final var params = fitter.getA();
        for (var v = 0; v < viewBlock.length; v++) {
            if (viewBlock[v] >= 0 && usedMarkers[v] == 0) {
                final var viewPos = numCommonParameters + viewBlock[v] * PARAMETERS_PER_HOMOGRAPHY;
                for (var pos = viewPos; pos < viewPos + PARAMETERS_PER_HOMOGRAPHY; pos++) {
                    fitter.hold(pos, params[pos]);
                }
            }
        }
    }

    /**
     * Closes the evaluation pass of the solver that has just finished (if any) and starts a new one, updating
     * the fitting progress. Progress is the largest of the fraction of iterations used and the fraction of the
     * way to convergence (logarithmic in the relative decrease of the sum of squared residuals, which is the
     * quantity the solver compares with its tolerance), so a fit that converges well before the maximum number
     * of iterations still shows a steady advance. Progress never decreases and stays below 1.0 until the fit ends.
     */
    private void closeFitPass() {
        if (fitPasses > 0 && fitChiSq < fitBestChiSq) {
            if (Double.isFinite(fitBestChiSq)) {
                final var decrease = (fitBestChiSq - fitChiSq) / Math.max(1.0, fitChiSq);
                if (fitFirstDecrease <= 0.0) {
                    fitFirstDecrease = decrease;
                }
                final var range = Math.log(fitFirstDecrease / levenbergMarquardtTolerance);
                if (decrease > 0.0 && range > 0.0) {
                    final var reached = Math.log(fitFirstDecrease / decrease) / range;
                    fitConvergenceProgress = Math.max(fitConvergenceProgress, Math.min(1.0, Math.max(0.0, reached)));
                }
            }
            fitBestChiSq = fitChiSq;
        }
        fitChiSq = 0.0;
        fitPasses++;
        totalFitPasses++;

        final var iterations = fitPasses / (double) (levenbergMarquardtMaxIters + 1);
        final var local = Math.min(MAX_RUNNING_FIT_PROGRESS, Math.max(iterations, fitConvergenceProgress));
        fittingProgress = Math.max(fittingProgress, fitProgressBase + fitProgressSpan * (float) local);
        notifyProgress();
    }

    /**
     * Finds the points that the fit must not use: sampled markers that are not finite (their coordinates are
     * replaced by zero in provided matrix, so that they produce no error) and markers that cannot be evaluated
     * for the initial parameters, such as the ones projected at infinity.
     *
     * @param evaluator evaluator of the function to be fitted.
     * @param x         ideal markers, having one marker on each row.
     * @param y         sampled markers, having one marker on each row.
     * @return array indicating the points to be ignored.
     */
    private boolean[] findIgnoredPoints(final BlockLevenbergMarquardtMultiDimensionFunctionEvaluator evaluator,
                                        final Matrix x, final Matrix y) {
        final var numPoints = y.getRows();
        final var ignored = new boolean[numPoints];
        final var params = evaluator.createInitialParametersArray();
        final var point = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
        final var result = new double[Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH];
        for (var i = 0; i < numPoints; i++) {
            if (!Double.isFinite(y.getElementAt(i, 0)) || !Double.isFinite(y.getElementAt(i, 1))) {
                y.setElementAt(i, 0, 0.0);
                y.setElementAt(i, 1, 0.0);
                ignored[i] = true;
                continue;
            }

            point[0] = x.getElementAt(i, 0);
            point[1] = x.getElementAt(i, 1);
            try {
                final var viewPos = numCommonParameters + viewBlock[indexToView[i]] * PARAMETERS_PER_HOMOGRAPHY;
                evaluateFunction(i, point, params, viewPos, result);
                ignored[i] = !Double.isFinite(result[0]) || !Double.isFinite(result[1]);
            } catch (final EvaluationException e) {
                ignored[i] = true;
            }
        }
        return ignored;
    }

    /**
     * Selects again, from scratch, the points whose re-projection error for current parameters is much larger than
     * the typical one, using the median of the errors as a robust estimation of their deviation. All usable
     * markers are evaluated, so a marker taken as an outlier for previous parameters is used again if its error
     * is no longer large. Views left with too few markers are then left out of the fit.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers coordinates used as fallback.
     * @return true if the points being ignored have changed, false otherwise.
     */
    private boolean ignoreOutliers(final List<Point2D> idealFallbackPatternMarkers) {
        final var previous = ignoredPoints;
        ignoredPoints = unusablePoints.clone();

        final var errors = computePointErrors(idealFallbackPatternMarkers);
        final var sorted = Arrays.stream(errors).filter(Double::isFinite).sorted().toArray();
        if (sorted.length > 0) {
            final var median = sorted[sorted.length / 2];
            if (median >= MIN_MEDIAN_ERROR) {
                final var threshold = OUTLIER_FACTOR * MEDIAN_TO_STD * median;
                final var numPoints = Math.min(errors.length, ignoredPoints.length);
                for (var i = 0; i < numPoints; i++) {
                    if (errors[i] > threshold) {
                        ignoredPoints[i] = true;
                    }
                }
            }
        }
        ignoreUnderdeterminedViews();
        return !Arrays.equals(previous, ignoredPoints);
    }

    /**
     * Ignores all the points of the views that have fewer than {@link #MIN_MARKERS_PER_VIEW} points left. Such points
     * do not determine the pose of their view, so they can always be fitted by it and provide no information about the
     * common parameters, but they would make the system of the view singular.
     */
    private void ignoreUnderdeterminedViews() {
        final var usedMarkers = countUsedMarkers();
        for (var i = 0; i < ignoredPoints.length; i++) {
            if (usedMarkers[indexToView[i]] < MIN_MARKERS_PER_VIEW) {
                ignoredPoints[i] = true;
            }
        }
    }

    /**
     * Counts the points of each view that are not ignored.
     *
     * @return number of points used by the fit for each sample (i.e. view).
     */
    private int[] countUsedMarkers() {
        final var usedMarkers = new int[samples.size()];
        for (var i = 0; i < indexToView.length; i++) {
            if (ignoredPoints == null || !ignoredPoints[i]) {
                usedMarkers[indexToView[i]]++;
            }
        }
        return usedMarkers;
    }

    /**
     * Evaluates provided point and parameters to obtain the distorted points
     * that would be obtained. Levenberg-Marquardt algorithm will iteratively
     * change parameters until the obtained result approximates sampled Y data
     *
     * @param i       index of point among all provided data.
     * @param point   input point to be evaluated.
     * @param params  parameters to evaluate function: the common parameters first, and the parameters of the view of
     *                the point starting at {@code viewPos}. They can be all the parameters or only those ones.
     * @param viewPos position in {@code params} of the first parameter of the view of the point.
     * @param result  result of evaluation.
     * @throws EvaluationException if the distortion of the projected point cannot be computed.
     */
    private void evaluateFunction(final int i, final double[] point, final double[] params, final int viewPos,
                                  final double[] result) throws EvaluationException {
        final var numView = indexToView[i];

        // obtain camera pose for numView
        final var sample = samples.get(numView);

        // set data from current params. Only intrinsic parameters, distortion and the view of the point are
        // updated, since the evaluated point does not depend on anything else
        commonDataFromParams(params);
        viewDataFromParams(params, viewPos, sample);
        final var camera = sample.getCamera();

        final var idealPoint3D = new HomogeneousPoint3D();
        // ideal 3D point is the marker point assumed to be at plane z = 0
        idealPoint3D.setInhomogeneousCoordinates(point[0], point[1], 0.0);

        // project ideal point using estimated camera
        final var undistortedPoint = camera.project(idealPoint3D);

        // add distortion
        final var distortedPoint = new HomogeneousPoint2D();
        try {
            distortion.distort(undistortedPoint, distortedPoint);
        } catch (final DistortionException e) {
            throw new EvaluationException(e);
        }

        result[0] = distortedPoint.getInhomX();
        result[1] = distortedPoint.getInhomY();
    }

    /**
     * Converts undistorted points corresponding to ideal pattern markers into
     * a matrix to be used by Levenberg-Marquardt as the input data to be used
     * by the function being fitted.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers coordinates.
     *                                    These coordinates are used as fallback when a given sample
     *                                    does not have an associated pattern.
     * @return a matrix.
     * @throws WrongSizeException if no undistorted points are available.
     */
    private Matrix dataXToMatrix(final List<Point2D> idealFallbackPatternMarkers) throws WrongSizeException {
        final var idealPoints = new ArrayList<Point2D>();
        for (final var sample : samples) {
            if (sample.getHomography() == null) {
                // points of this sample are not used, as its camera pose is not available
                continue;
            }

            final List<Point2D> idealPatternMarkers;
            if (sample.getPattern() != null) {
                // use points generated by pattern in sample
                idealPatternMarkers = sample.getPattern().getIdealPoints();
            } else {
                // use fallback pattern points
                idealPatternMarkers = idealFallbackPatternMarkers;
            }

            idealPoints.addAll(idealPatternMarkers);
        }

        final var nPoints = idealPoints.size();

        final var m = new Matrix(nPoints, Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH);
        var i = 0;
        for (final var sample : samples) {
            if (sample.getHomography() == null) {
                // points of this sample are not used, as its camera pose is not available
                continue;
            }

            final List<Point2D> idealPatternMarkers;
            if (sample.getPattern() != null) {
                // use points generated by pattern in sample
                idealPatternMarkers = sample.getPattern().getIdealPoints();
            } else {
                // use fallback pattern points
                idealPatternMarkers = idealFallbackPatternMarkers;
            }

            for (final var point : idealPatternMarkers) {
                m.setElementAt(i, 0, point.getInhomX());
                m.setElementAt(i, 1, point.getInhomY());
                i++;
            }
        }

        return m;
    }

    /**
     * Converts sampled distorted points into a matrix to be used by
     * Levenberg-Marquardt algorithm as the sampled function evaluations.
     *
     * @return a matrix.
     * @throws WrongSizeException if no sampled points are available.
     */
    private Matrix dataYToMatrix() throws WrongSizeException {
        var nPoints = 0;
        for (final var sample : samples) {
            if (sample.getHomography() == null) {
                // points of this sample are not used, as its camera pose is not available
                continue;
            }

            nPoints += sample.getSampledMarkers().size();
        }

        final var m = new Matrix(nPoints, Point2D.POINT2D_INHOMOGENEOUS_COORDINATES_LENGTH);
        var i = 0;
        for (final var sample : samples) {
            if (sample.getHomography() == null) {
                // points of this sample are not used, as its camera pose is not available
                continue;
            }

            for (final var point : sample.getSampledMarkers()) {
                m.setElementAt(i, 0, point.getInhomX());
                m.setElementAt(i, 1, point.getInhomY());
                i++;
            }
        }

        return m;
    }

    /**
     * Sets the intrinsic parameters and the radial distortion from parameters values fitted by the
     * Levenberg-Marquardt algorithm. The intrinsic parameters of the distortion are also updated so that it
     * remains consistent with them.
     *
     * @param params vector containing estimated parameters.
     * @return position of the first parameter of the first view.
     * @throws EvaluationException if the distortion cannot be updated from the intrinsic parameters.
     */
    private int commonDataFromParams(final double[] params) throws EvaluationException {
        var pos = 0;

        // intrinsic parameters
        double horizontalFocalLength;
        double verticalFocalLength;
        double skewness;
        double horizontalPrincipalPoint;
        double verticalPrincipalPoint;
        if (!isZeroSkewness()) {
            // aspect ratio is not known (2 different focal distances) and
            // skewness is not zero
            horizontalFocalLength = params[pos];
            pos++;
            verticalFocalLength = params[pos];
            pos++;
            skewness = params[pos];
            pos++;
        } else {
            // skewness is always zero (so it is not stored in vector)
            skewness = 0.0;
            horizontalFocalLength = params[pos];
            pos++;

            if (!isFocalDistanceAspectRatioKnown()) {
                // focal distances are different
                verticalFocalLength = params[pos];
                pos++;
            } else {
                // vertical focal distance is related to horizontal one
                // through aspect ratio
                verticalFocalLength = horizontalFocalLength * getFocalDistanceAspectRatio();
            }
        }

        if (!isPrincipalPointAtOrigin()) {
            // principal point is not zero
            horizontalPrincipalPoint = params[pos];
            pos++;
            verticalPrincipalPoint = params[pos];
            pos++;
        } else {
            // principal point is zero
            horizontalPrincipalPoint = verticalPrincipalPoint = 0.0;
        }

        // update intrinsic parameters
        intrinsic.setHorizontalFocalLength(horizontalFocalLength);
        intrinsic.setVerticalFocalLength(verticalFocalLength);
        intrinsic.setSkewness(skewness);
        intrinsic.setHorizontalPrincipalPoint(horizontalPrincipalPoint);
        intrinsic.setVerticalPrincipalPoint(verticalPrincipalPoint);

        // radial distortion parameters
        final var kParams = distortion.getKParams();
        for (var i = 0; i < kParams.length; i++) {
            kParams[i] = params[pos];
            pos++;
        }

        // distortion must normalize points using the same intrinsic parameters
        try {
            distortion.setIntrinsic(intrinsic);
        } catch (final RadialDistortionException e) {
            throw new EvaluationException(e);
        }

        return pos;
    }

    /**
     * Sets the camera rotation, center and camera of a single view from parameters values fitted by the
     * Levenberg-Marquardt algorithm. Intrinsic parameters must have already been updated.
     *
     * @param params  vector containing estimated parameters.
     * @param viewPos position of the first parameter of the view.
     * @param sample  sample (i.e. view) to be updated.
     */
    private void viewDataFromParams(final double[] params, final int viewPos, final CameraCalibratorSample sample) {
        var pos = viewPos;

        // 3 rotation parameters (rotation vector)
        final Quaternion rot;
        if (sample.getRotation() instanceof Quaternion quaternion) {
            rot = quaternion;
        } else {
            rot = new Quaternion();
            // update sample
            sample.setRotation(rot);
        }

        final var rotationVector = new double[ROTATION_PARAMETERS];
        System.arraycopy(params, pos, rotationVector, 0, ROTATION_PARAMETERS);
        pos += ROTATION_PARAMETERS;
        rot.setFromRotationVector(rotationVector);

        // 3 translation parameters (camera center)
        final var inhomX = params[pos];
        pos++;
        final var inhomY = params[pos];
        pos++;
        final var inhomZ = params[pos];
        final var center = sample.getCameraCenter();
        center.setInhomogeneousCoordinates(inhomX, inhomY, inhomZ);

        // update camera
        final var camera = sample.getCamera();
        camera.setIntrinsicAndExtrinsicParameters(intrinsic, rot, center);
    }

    /**
     * Computes the re-projection error of each marker of the samples having a camera, in the same order used by
     * the fit: ideal pattern markers are projected using estimated cameras, distorted and compared with sampled
     * points.
     *
     * @param idealFallbackPatternMarkers ideal 2D pattern marker points used
     *                                    as fallback in case that a given sample does not have an
     *                                    associated pattern.
     * @return re-projection error of each marker. It is NaN for markers that are not used: the ones ignored by the
     * fit, sampled markers that are not finite and markers whose projection cannot be distorted.
     */
    private double[] computePointErrors(final List<Point2D> idealFallbackPatternMarkers) {
        var numPoints = 0;
        for (final var sample : samples) {
            if (sample.getCamera() != null) {
                numPoints += markersOf(sample, idealFallbackPatternMarkers).size();
            }
        }

        final var errors = new double[numPoints];
        Arrays.fill(errors, Double.NaN);

        // distorted points are the sampled points
        // undistorted points are the ideal pattern marker points projected
        // using current camera pose
        final var marker3D = Point3D.create();
        final var undistortedPoint = Point2D.create();
        final var distortedPoint = Point2D.create();
        var index = -1;
        for (final var sample : samples) {
            final var camera = sample.getCamera();
            if (camera == null) {
                continue;
            }

            final var idealPatternMarkers = markersOf(sample, idealFallbackPatternMarkers);
            final var pointsPerSample = idealPatternMarkers.size();
            for (var i = 0; i < pointsPerSample; i++) {
                index++;
                if (ignoredPoints != null && index < ignoredPoints.length && ignoredPoints[index]) {
                    continue;
                }

                final var marker2D = idealPatternMarkers.get(i);
                final var sampledPoint = sample.getSampledMarkers().get(i);
                if (!Double.isFinite(sampledPoint.getInhomX()) || !Double.isFinite(sampledPoint.getInhomY())) {
                    continue;
                }

                // convert ideal marker point into a 3D point placed in plane
                // z = 0
                marker3D.setInhomogeneousCoordinates(marker2D.getInhomX(), marker2D.getInhomY(), 0.0);

                // project 3D marker point using estimated camera on current
                // sample (i.e. view)
                camera.project(marker3D, undistortedPoint);

                // add distortion to ideal projected point
                if (!distortIfPossible(distortion, undistortedPoint, distortedPoint)) {
                    continue;
                }

                // obtain distance between sampled point and ideal projected
                // point with added distortion
                errors[index] = sampledPoint.distanceTo(distortedPoint);
            }
        }

        return errors;
    }

    /**
     * Gets the ideal markers of a sample.
     *
     * @param sample                      a sample.
     * @param idealFallbackPatternMarkers markers to be used when the sample has no pattern.
     * @return ideal markers of the sample.
     */
    private static List<Point2D> markersOf(
            final CameraCalibratorSample sample, final List<Point2D> idealFallbackPatternMarkers) {
        return sample.getPattern() != null ? sample.getPattern().getIdealPoints() : idealFallbackPatternMarkers;
    }

    /**
     * Returns number of parameters of cost function.
     *
     * @param numHomographies number of valid estimated homographies.
     * @return number of parameters of cost function.
     */
    private int numParameters(final int numHomographies) {
        // For each homography there are:
        // - 3 rotation parameters (rotation vector)
        // - 3 translation parameters
        // - x intrinsic parameters (depending on settings)
        // - x radial distortion parameters (K params length)

        return PARAMETERS_PER_HOMOGRAPHY * numHomographies + numIntrinsicParameters() + distortion.getKParams().length;
    }

    /**
     * Returns number of intrinsic parameters to be taken into account in
     * cost function.
     *
     * @return number of intrinsic parameters to be taken into account in
     * cost function.
     */
    private int numIntrinsicParameters() {
        // if no constraints, there are 5 intrinsic parameters (horizontal
        // focal length, vertical focal length, skewness, horizontal principal
        // point and vertical principal point
        var num = MAX_INTRINSIC_PARAMETERS;
        if (isZeroSkewness()) {
            if (isFocalDistanceAspectRatioKnown()) {
                num--;
            }
            num--;
        }
        if (isPrincipalPointAtOrigin()) {
            num -= 2;
        }

        return num;
    }
}
