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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.Utils;
import com.irurueta.ar.calibration.estimators.ImageOfAbsoluteConicEstimatorException;
import com.irurueta.ar.calibration.estimators.LMSEImageOfAbsoluteConicEstimator;
import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.estimators.LMSERadialDistortionEstimator;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.BitSet;
import java.util.List;

/**
 * Calibrates a camera in order to find its intrinsic parameters and radial distortion by using an alternating technique
 * where first an initial guess of the intrinsic parameters, rotation and translation is obtained to model the camera
 * used to sample the calibration pattern, and then the result is used to find the best possible radial distortion to
 * account for all remaining errors. The result is then used to undo the distortion effect and calibrate again to
 * estimate the intrinsic parameters and camera pose. This alternating process is repeated until convergence is reached.
 * <p>
 * Each of those iterations uses random minimal subsets of the data. For that reason, when radial distortion is
 * estimated, the result is polished afterwards: the markers and views found to be inliers are frozen, and the same
 * alternation is repeated from no distortion using least squares solutions over all of them, until the intrinsic and
 * distortion parameters stop changing (see {@link #isPolishingConverged()}). If the polishing is not done, fails or does not
 * converge, the intrinsic and distortion parameters of the robust iterations are kept, and the results of each view
 * (homography and camera pose) are computed again to match them: each homography is fitted by least squares to the
 * inlier markers of the view undistorted with the final distortion (views with 4 markers use the exact homography),
 * and each pose is obtained from it and the final intrinsic parameters. A view whose homography or pose cannot be
 * computed is left without them.
 * <p>
 * The covariance returned by {@link #getCovariance()} when radial distortion is estimated is the one of the polished
 * parameters, obtained by propagating the noise of the markers, estimated from their residuals, through the point where
 * the polishing converged. It has the 5 rows and columns of the intrinsic parameters followed by the ones of the
 * distortion parameters, and it is null if the polishing does not converge or the covariance cannot be computed at
 * the point where it converged, in which case the polished parameters are still the result.
 * <p>
 * This class is based on technique described at:
 * Zhengyou Zhang. A Flexible New Technique for Camera Calibration. Technical
 * Report. MSR-TR-98-71. December 2, 1998
 */
@SuppressWarnings("DuplicatedCode")
public class AlternatingCameraCalibrator extends RadialDistortionCameraCalibrator {

    /**
     * Default maximum number of times to do an alternating iteration to refine
     * the results.
     */
    public static final int DEFAULT_MAX_ITERATIONS = 20;

    /**
     * Minimum allowed value to be set as max iterations.
     */
    public static final int MIN_MAX_ITERATIONS = 1;

    /**
     * Default threshold to determine that convergence of the result has been
     * reached.
     */
    public static final double DEFAULT_CONVERGENCE_THRESHOLD = 1e-8;

    /**
     * Minimum allowed value to be set as convergence threshold.
     */
    public static final double MIN_CONVERGENCE_THRESHOLD = 0.0;

    /**
     * Default maximum number of iterations of the polishing of the result when radial distortion is estimated.
     */
    public static final int DEFAULT_MAX_POLISHING_ITERATIONS = 1000;

    /**
     * Minimum allowed value to be set as max polishing iterations.
     */
    public static final int MIN_MAX_POLISHING_ITERATIONS = 1;

    /**
     * Fraction of the progress taken by the robust iterations when radial distortion is estimated. The rest is taken
     * by the polishing.
     */
    private static final float ROBUST_PROGRESS_FRACTION = 0.5f;

    /**
     * The polishing has converged when no parameter changes more than this value relative to its scale, which is the
     * horizontal focal length for intrinsic parameters and 1 (or its absolute value if larger) for distortion ones.
     */
    private static final double POLISHING_TOLERANCE = 1e-8;

    /**
     * Number of iterations of the least squares fit of each homography while polishing.
     */
    private static final int POLISHING_FIT_ITERATIONS = 5;

    /**
     * Maximum number of iterations to undo the distortion of a marker while polishing.
     */
    private static final int UNDISTORT_ITERATIONS = 200;

    /**
     * Tolerance to undo the distortion of a marker while polishing, small enough for the result to be a smooth
     * function of the parameters.
     */
    private static final double UNDISTORT_TOLERANCE = 1e-14;

    /**
     * Step, relative to the horizontal focal length, to differentiate respect to intrinsic parameters.
     */
    private static final double INTRINSIC_STEP = 1e-4;

    /**
     * Step, relative to the horizontal focal length, to differentiate respect to marker coordinates.
     */
    private static final double MARKER_STEP = 6e-5;

    /**
     * Step to differentiate respect to distortion parameters.
     */
    private static final double DISTORTION_STEP = 1e-4;

    /**
     * Number of parameters of each homography.
     */
    private static final int HOMOGRAPHY_PARAMETERS = 8;

    /**
     * Maximum number of times to do an alternating iteration to refine the
     * results.
     */
    private int maxIterations;

    /**
     * Default threshold to determine that convergence of the result has been
     * reached.
     */
    private double convergenceThreshold;

    /**
     * Overall progress taking into account current number of iteration.
     */
    private float iterProgress;

    /**
     * Maximum number of iterations of the polishing of the result.
     */
    private int maxPolishingIterations = DEFAULT_MAX_POLISHING_ITERATIONS;

    /**
     * Indicates whether the polishing of the last calibration converged.
     */
    private boolean polishingConverged;

    /**
     * Progress of the polishing of the result.
     */
    private float polishingProgress;

    /**
     * Constructor.
     */
    public AlternatingCameraCalibrator() {
        super();
        maxIterations = DEFAULT_MAX_ITERATIONS;
        convergenceThreshold = DEFAULT_CONVERGENCE_THRESHOLD;

        internalSetDistortionMethod(DEFAULT_RADIAL_DISTORTION_METHOD);
    }

    /**
     * Constructor.
     *
     * @param pattern 2D pattern to use for calibration.
     * @param samples samples of the pattern taken with the camera to calibrate.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    public AlternatingCameraCalibrator(final Pattern2D pattern, final List<CameraCalibratorSample> samples) {
        super(pattern, samples);
        maxIterations = DEFAULT_MAX_ITERATIONS;
        convergenceThreshold = DEFAULT_CONVERGENCE_THRESHOLD;

        internalSetDistortionMethod(DEFAULT_RADIAL_DISTORTION_METHOD);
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
    public AlternatingCameraCalibrator(
            final Pattern2D pattern, final List<CameraCalibratorSample> samples, final double[] samplesQualityScores) {
        super(pattern, samples, samplesQualityScores);
        maxIterations = DEFAULT_MAX_ITERATIONS;
        convergenceThreshold = DEFAULT_CONVERGENCE_THRESHOLD;

        internalSetDistortionMethod(DEFAULT_RADIAL_DISTORTION_METHOD);
    }

    /**
     * Returns maximum number of times to do an alternating iteration to refine
     * the results.
     *
     * @return maximum number of times to do an alternating iteration.
     */
    public int getMaxIterations() {
        return maxIterations;
    }

    /**
     * Sets maximum number of times to do an alternating iteration to refine the
     * results.
     *
     * @param maxIterations maximum number of times to do an alternating
     *                      iteration.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    public void setMaxIterations(final int maxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxIterations < MIN_MAX_ITERATIONS) {
            throw new IllegalArgumentException();
        }

        this.maxIterations = maxIterations;
    }

    /**
     * Returns threshold to determine that convergence of the result has been
     * reached.
     *
     * @return threshold to determine that convergence of the result has been
     * reached.
     */
    public double getConvergenceThreshold() {
        return convergenceThreshold;
    }

    /**
     * Sets threshold to determine that convergence of the result has been
     * reached.
     *
     * @param convergenceThreshold threshold to determine that convergence of
     *                             the result has been reached.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is negative.
     */
    public void setConvergenceThreshold(final double convergenceThreshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (convergenceThreshold < MIN_CONVERGENCE_THRESHOLD) {
            throw new IllegalArgumentException();
        }

        this.convergenceThreshold = convergenceThreshold;
    }

    /**
     * Returns maximum number of iterations of the polishing of the result, which is done when radial distortion is
     * estimated.
     *
     * @return maximum number of polishing iterations.
     */
    public int getMaxPolishingIterations() {
        return maxPolishingIterations;
    }

    /**
     * Sets maximum number of iterations of the polishing of the result, which is done when radial distortion is
     * estimated. If the polishing does not converge within them, the intrinsic and distortion parameters of the
     * robust iterations are kept, and the results of each view are computed again to match them.
     *
     * @param maxPolishingIterations maximum number of polishing iterations.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    public void setMaxPolishingIterations(final int maxPolishingIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxPolishingIterations < MIN_MAX_POLISHING_ITERATIONS) {
            throw new IllegalArgumentException();
        }

        this.maxPolishingIterations = maxPolishingIterations;
    }

    /**
     * Indicates whether the polishing of the last calibration converged, in which case the estimated parameters are
     * the polished ones. Otherwise, the intrinsic and distortion parameters are the ones of the robust iterations,
     * and the results of each view are computed again to match them.
     *
     * @return true if the polishing converged, false if radial distortion was not estimated, if the polishing failed
     * or did not converge, if it could not be done because there are not enough markers to estimate their noise, or
     * if no calibration has been done.
     */
    public boolean isPolishingConverged() {
        return polishingConverged;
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
        polishingConverged = false;
        radialDistortionProgress = iterProgress = polishingProgress = previousNotifiedProgress = 0.0f;

        final var idealFallbackPatternMarkers = pattern.getIdealPoints();

        try {
            double errorDiff;
            double previousError;
            var currentError = Double.MAX_VALUE;
            var bestError = Double.MAX_VALUE;
            PinholeCameraIntrinsicParameters bestIntrinsic = null;
            RadialDistortion bestDistortion = null;
            ImageOfAbsoluteConic bestIac = null;

            // iterate until error converges
            var iter = 0;
            do {
                previousError = currentError;

                // estimate intrinsic parameters
                estimateIntrinsicParameters(idealFallbackPatternMarkers);

                if (!estimateRadialDistortion) {
                    computePoses();
                    break;
                }

                // estimate radial distortion using estimated intrinsic
                // parameters and camera poses and obtain average re-projection
                // error
                currentError = estimateRadialDistortion(idealFallbackPatternMarkers);

                if (currentError < bestError) {
                    bestError = currentError;
                    bestIntrinsic = intrinsic;
                    bestDistortion = distortion;
                    bestIac = iac;
                }

                errorDiff = Math.abs(previousError - currentError);
                iter++;
                iterProgress = (float) iter / (float) maxIterations;
                notifyProgress();

            } while (errorDiff > convergenceThreshold && iter < maxIterations);

            if (bestIntrinsic != null) {
                intrinsic = bestIntrinsic;
                iac = bestIac;
            }
            if (bestDistortion != null) {
                distortion = bestDistortion;
            }

            if (estimateRadialDistortion && distortion != null) {
                // the covariance obtained while estimating the intrinsic parameters ignores the distortion
                covariance = null;
                polish(idealFallbackPatternMarkers);
                if (!polishingConverged) {
                    refreshViews(idealFallbackPatternMarkers);
                }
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
        return CameraCalibratorMethod.ALTERNATING_CALIBRATOR;
    }

    /**
     * Estimates radial distortion using estimated intrinsic parameters among
     * all samples to estimate their camera poses to find non-distorted points
     * and compare them with the sampled ones.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers coordinates
     *                                    These coordinates are used as fallback when a given sample does
     *                                    not have an associated pattern.
     * @return average re-projection error, obtained after projecting ideal
     * pattern markers using estimated camera poses and then doing a comparison
     * with sampled points taking into account estimated distortion to undo
     * their corresponding distortion.
     * @throws CalibrationException if anything fails.
     */
    protected double estimateRadialDistortion(final List<Point2D> idealFallbackPatternMarkers)
            throws CalibrationException {

        radialDistortionProgress = 0.0f;

        if (listener != null) {
            listener.onRadialDistortionEstimationStarts(this);
        }

        final var distortedPoints = new ArrayList<Point2D>();
        final var undistortedPoints = new ArrayList<Point2D>();
        // compute total points for samples where homography could be estimated
        var totalPoints = 0;
        for (final var sample : samples) {
            if (sample.getHomography() != null) {
                totalPoints += sample.getSampledMarkers().size();
            }
        }

        final var qualityScores = gatherPoints(idealFallbackPatternMarkers, distortedPoints, undistortedPoints,
                totalPoints, null);

        // estimate radial distortion
        var avgError = 0.0;
        try {
            distortionEstimator.setIntrinsic(intrinsic);
            distortionEstimator.setPoints(distortedPoints, undistortedPoints);
            distortionEstimator.setQualityScores(qualityScores);

            final var distortion = distortionEstimator.estimate();

            // set undistorted points obtained after un-distorting sampled points
            // to refine homography on next iteration
            for (final var sample : samples) {
                if (sample.getHomography() == null) {
                    continue;
                }

                // undo distortion of distorted (sampled) points using estimated
                // distortion
                final var undistortedPoints2 = new ArrayList<Point2D>();
                for (final var sampledMarker : sample.getSampledMarkers()) {
                    undistortedPoints2.add(undistortIfPossible(distortion, sampledMarker));
                }

                sample.setUndistortedMarkers(undistortedPoints2);
            }

            // compare distortedPoints (obtained by using sampled data)
            // with distortedPoint2 (obtained after applying homography to
            // ideal marker points and applying distortion with estimated
            // distortion)
            Point2D distortedPoint1;
            final var distortedPoint2 = Point2D.create();
            totalPoints = distortedPoints.size();
            var inlierCount = 0;
            for (var i = 0; i < totalPoints; i++) {
                distortedPoint1 = distortedPoints.get(i);
                if (!distortIfPossible(distortion, undistortedPoints.get(i), distortedPoint2)) {
                    // point is not an inlier
                    continue;
                }

                final var distance = distortedPoint1.distanceTo(distortedPoint2);
                if (distance < getDistortionEstimatorThreshold()) {
                    avgError += distance;
                    inlierCount++;
                }
            }

            if (inlierCount == 0) {
                throw new CalibrationException();
            }

            avgError /= inlierCount;

            this.distortion = distortion;

        } catch (final GeometryException | NumericalException e) {
            throw new CalibrationException(e);
        }

        if (listener != null) {
            listener.onRadialDistortionEstimationEnds(this, distortion);
        }

        return avgError;
    }

    /**
     * Notifies progress to current listener, if needed.
     */
    @Override
    protected void notifyProgress() {
        final var lambda = 1.0f / maxIterations;
        final var partial = 0.5f * intrinsicProgress + 0.5f * radialDistortionProgress;

        final float progress;
        if (!estimateRadialDistortion) {
            // we do not iterate if there is no need to
            // estimate radial distortion
            progress = partial;
        } else {
            progress = ROBUST_PROGRESS_FRACTION * (iterProgress + lambda * partial)
                    + (1.0f - ROBUST_PROGRESS_FRACTION) * polishingProgress;
        }

        if (listener != null && (progress - previousNotifiedProgress) > progressDelta) {
            listener.onCalibrateProgressChange(this, progress);
            previousNotifiedProgress = progress;
        }
    }

    /**
     * Polishes the estimated intrinsic and distortion parameters, keeping the selection of markers and views made by
     * the robust iterations. If the polishing converges, the results of this instance and of its samples are replaced
     * by the polished ones, and the covariance is computed when it must be kept. Otherwise, nothing is changed: the
     * intrinsic and distortion parameters of the robust iterations are kept, and the view results must then be
     * computed again to match them.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers used by samples not having a pattern.
     * @throws CalibrationException if the camera pose of a sample cannot be computed.
     */
    private void polish(final List<Point2D> idealFallbackPatternMarkers) throws CalibrationException {
        final var views = polishingViews(idealFallbackPatternMarkers);
        final var polishing = new Polishing(views, distortion.getKParams().length);
        // without redundancy any distortion fits the markers, hence there is nothing to polish
        if (views.size() < iacEstimator.getMinNumberOfRequiredHomographies() || polishing.degreesOfFreedom() <= 0) {
            finishPolishingProgress();
            return;
        }

        PolishingState converged = null;
        try {
            var state = polishing.initialState();
            for (var iteration = 0; iteration < maxPolishingIterations && !polishingConverged; iteration++) {
                final var next = polishing.step(state);
                polishingConverged = polishing.change(state, next) <= POLISHING_TOLERANCE;
                state = next;

                polishingProgress = (float) (iteration + 1) / (float) maxPolishingIterations;
                notifyProgress();
            }

            if (polishingConverged) {
                converged = state;
            }
        } catch (final GeometryException | NumericalException | ImageOfAbsoluteConicEstimatorException e) {
            // the intrinsic and distortion parameters of the robust iterations are kept
            polishingConverged = false;
        }

        if (converged != null) {
            // the covariance is computed before replacing any result, and its failure only leaves it unavailable
            final var polishedCovariance = isCovarianceKept() ? covarianceOrNull(polishing, converged) : null;
            apply(polishing, converged, idealFallbackPatternMarkers);
            covariance = polishedCovariance;
        }

        finishPolishingProgress();
    }

    /**
     * Computes the covariance of the polished parameters.
     *
     * @param polishing polishing that has converged.
     * @param state     state where it converged.
     * @return the covariance, or null if it cannot be computed.
     */
    private static Matrix covarianceOrNull(final Polishing polishing, final PolishingState state) {
        try {
            return polishing.covariance(state);
        } catch (final GeometryException | NumericalException | AlgebraException
                | ImageOfAbsoluteConicEstimatorException e) {
            return null;
        }
    }

    /**
     * Marks the polishing as finished, whether it was done or not, and notifies the progress.
     */
    private void finishPolishingProgress() {
        polishingProgress = 1.0f;
        notifyProgress();
    }

    /**
     * Gets the data of the views taking part in the polishing: those having a fitted homography which were used to
     * estimate the image of absolute conic, with their inlier markers.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers used by samples not having a pattern.
     * @return views to be polished.
     */
    private List<PolishingView> polishingViews(final List<Point2D> idealFallbackPatternMarkers) {
        final var fits = getHomographyFits();
        final var selections = getHomographyInliers();
        final var conicInliers = iacEstimator.getInliers();

        final var result = new ArrayList<PolishingView>();
        // position of each sample within the homographies given to the conic estimator
        var homographyIndex = -1;
        for (var s = 0; s < samples.size(); s++) {
            final var sample = samples.get(s);
            if (sample.getHomography() == null) {
                continue;
            }

            homographyIndex++;
            if (fits.get(s) == null || (conicInliers != null && !conicInliers.get(homographyIndex))) {
                continue;
            }

            final var view = polishingView(sample, idealMarkersOf(sample, idealFallbackPatternMarkers),
                    selections.get(s));
            if (view.idealMarkers().size() >= CameraCalibratorSample.MIN_REQUIRED_SAMPLED_MARKERS) {
                result.add(view);
            }
        }
        return result;
    }

    /**
     * Gets the inlier markers of a view whose coordinates are finite.
     *
     * @param sample       sample of the view.
     * @param idealMarkers ideal pattern markers of the sample.
     * @param selection    inlier markers, or null to use all of them.
     * @return the view.
     */
    private static PolishingView polishingView(
            final CameraCalibratorSample sample, final List<Point2D> idealMarkers, final BitSet selection) {
        final var sampledMarkers = sample.getSampledMarkers();
        final var ideal = new ArrayList<Point2D>();
        final var sampled = new ArrayList<Point2D>();
        for (var i = 0; i < sampledMarkers.size(); i++) {
            final var x = sampledMarkers.get(i).getInhomX();
            final var y = sampledMarkers.get(i).getInhomY();
            if ((selection == null || selection.get(i)) && Double.isFinite(x) && Double.isFinite(y)) {
                ideal.add(idealMarkers.get(i));
                sampled.add(new InhomogeneousPoint2D(x, y));
            }
        }
        return new PolishingView(sample, ideal, sampled);
    }

    /**
     * Gets the ideal markers of a sample.
     *
     * @param sample                      a sample.
     * @param idealFallbackPatternMarkers ideal pattern markers used by samples not having a pattern.
     * @return ideal markers.
     */
    private static List<Point2D> idealMarkersOf(
            final CameraCalibratorSample sample, final List<Point2D> idealFallbackPatternMarkers) {
        return sample.getPattern() != null ? sample.getPattern().getIdealPoints() : idealFallbackPatternMarkers;
    }

    /**
     * Replaces the results of this instance and of its samples by the polished ones.
     *
     * @param polishing                   polishing that has converged.
     * @param state                       state where it converged.
     * @param idealFallbackPatternMarkers ideal pattern markers used by samples not having a pattern.
     * @throws CalibrationException if the camera pose of a sample cannot be computed.
     */
    private void apply(final Polishing polishing, final PolishingState state,
                       final List<Point2D> idealFallbackPatternMarkers) throws CalibrationException {
        intrinsic = state.intrinsic();
        distortion = state.distortion();
        iac = state.iac();

        for (var v = 0; v < polishing.views.size(); v++) {
            polishing.views.get(v).sample().setHomography(state.homographies().get(v));
        }

        for (final var sample : samples) {
            if (sample.getHomography() == null) {
                continue;
            }

            final var idealMarkers = idealMarkersOf(sample, idealFallbackPatternMarkers);
            final var undistortedMarkers = new ArrayList<Point2D>(idealMarkers.size());
            for (final var sampledMarker : sample.getSampledMarkers()) {
                undistortedMarkers.add(undistortIfPossible(distortion, sampledMarker));
            }
            sample.setUndistortedMarkers(undistortedMarkers);
            sample.computeCameraPose(intrinsic);
        }
    }

    /**
     * Computes again the homography and camera pose of every sample having a homography, so that they match the final
     * intrinsic parameters and radial distortion. It is used when the polishing does not replace them. Samples whose
     * homography or pose cannot be computed are left without them.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers used by samples not having a pattern.
     */
    private void refreshViews(final List<Point2D> idealFallbackPatternMarkers) {
        for (var s = 0; s < samples.size(); s++) {
            final var sample = samples.get(s);
            if (sample.getHomography() == null) {
                continue;
            }

            if (!refreshHomography(s, idealMarkersOf(sample, idealFallbackPatternMarkers))
                    || !computePoseIfPossible(sample)) {
                sample.setHomography(null);
                sample.setRotation(null);
                sample.setCameraCenter(null);
                sample.setCamera(null);
            }
        }
    }

    /**
     * Computes again the homography of a sample from its markers undistorted with the final distortion. Markers that
     * cannot be undistorted are kept as sampled, and are not used by the fit.
     *
     * @param index        position of the sample, which must have a homography.
     * @param idealMarkers ideal pattern markers of the sample.
     * @return true if the homography was computed, false otherwise.
     */
    private boolean refreshHomography(final int index, final List<Point2D> idealMarkers) {
        final var sample = samples.get(index);
        final var sampledMarkers = sample.getSampledMarkers();
        final var undistortedMarkers = new ArrayList<Point2D>(sampledMarkers.size());
        final var fitMarkers = new ArrayList<Point2D>(sampledMarkers.size());
        for (final var sampledMarker : sampledMarkers) {
            final var undistorted = new InhomogeneousPoint2D();
            try {
                distortion.undistort(sampledMarker, undistorted, UNDISTORT_ITERATIONS, UNDISTORT_TOLERANCE);
                undistortedMarkers.add(undistorted);
                fitMarkers.add(undistorted);
            } catch (final DistortionException e) {
                undistortedMarkers.add(sampledMarker);
                // a point that is not finite is never used by the fit
                fitMarkers.add(new InhomogeneousPoint2D(Double.NaN, Double.NaN));
            }
        }
        sample.setUndistortedMarkers(undistortedMarkers);

        try {
            var homography = sample.getHomography();
            final HomographySelection selection;
            if (sampledMarkers.size() > CameraCalibratorSample.MIN_REQUIRED_SAMPLED_MARKERS) {
                selection = fitAndSelectMarkers(
                        homography, idealMarkers, fitMarkers, getHomographyInliers().get(index));
                if (selection.fit() == null) {
                    return false;
                }
                if (isHomographyFitted()) {
                    homography = selection.fit().getHomography();
                }
            } else {
                // the homography of the minimum number of markers is exact and no robust estimator is run
                homography = sample.estimateHomography(homographyEstimator, idealMarkers);
                selection = fitAndSelectMarkers(homography, idealMarkers, fitMarkers, null);
            }

            getHomographyFits().set(index, selection.fit());
            getHomographyInliers().set(index, selection.inliers());
            sample.setHomography(homography);
            return true;
        } catch (final NumericalException | GeometryException e) {
            return false;
        }
    }

    /**
     * Inlier data of a view taking part in the polishing.
     *
     * @param sample         sample of the view.
     * @param idealMarkers   ideal pattern markers that are inliers.
     * @param sampledMarkers sampled markers that are inliers, in the same order.
     */
    private record PolishingView(
            CameraCalibratorSample sample, List<Point2D> idealMarkers, List<Point2D> sampledMarkers) {
    }

    /**
     * State of the polishing.
     *
     * @param parameters   free intrinsic parameters followed by the distortion ones.
     * @param intrinsic    intrinsic parameters.
     * @param distortion   radial distortion.
     * @param iac          image of absolute conic.
     * @param homographies homography of each polished view.
     */
    private record PolishingState(
            double[] parameters, PinholeCameraIntrinsicParameters intrinsic, RadialDistortion distortion,
            ImageOfAbsoluteConic iac, List<Transformation2D> homographies) {
    }

    /**
     * Polishing of the intrinsic and distortion parameters. A step of it is a map {@code x = G(x, m)} of the
     * parameters {@code x}, which also depends on the sampled markers {@code m}, and the polished parameters are its
     * fixed point.
     */
    private final class Polishing {

        /**
         * Views being polished.
         */
        private final List<PolishingView> views;

        /**
         * Number of distortion parameters.
         */
        private final int distortionParameters;

        /**
         * Number of free intrinsic parameters.
         */
        private final int intrinsicParameters;

        /**
         * Constructor.
         *
         * @param views                views being polished.
         * @param distortionParameters number of distortion parameters.
         */
        private Polishing(final List<PolishingView> views, final int distortionParameters) {
            this.views = views;
            this.distortionParameters = distortionParameters;
            intrinsicParameters = CalibrationCovariance.freeParameters(isZeroSkewness(), isPrincipalPointAtOrigin(),
                    isFocalDistanceAspectRatioKnown(), 0);
        }

        /**
         * Gets the number of residuals of the markers minus the number of parameters fitted to them.
         *
         * @return degrees of freedom.
         */
        private int degreesOfFreedom() {
            var markers = 0;
            for (final var view : views) {
                markers += view.sampledMarkers().size();
            }
            return 2 * markers - HOMOGRAPHY_PARAMETERS * views.size() - distortionParameters;
        }

        /**
         * Gets the state where the polishing starts: the intrinsic parameters and homographies given by the robust
         * iterations, and no distortion. The distortion of the robust iterations is not used because, being estimated
         * from a minimal subset of markers, it can be so wrong that the polishing diverges from it.
         *
         * @return initial state.
         * @throws DistortionException if the distortion cannot use the intrinsic parameters.
         */
        private PolishingState initialState() throws DistortionException {
            final var homographies = new ArrayList<Transformation2D>(views.size());
            for (final var view : views) {
                homographies.add(view.sample().getHomography());
            }
            final var noDistortion = distortionOf(new double[distortionParameters], intrinsic);
            return new PolishingState(
                    parametersOf(intrinsic, noDistortion), intrinsic, noDistortion, iac, homographies);
        }

        /**
         * Does one step of the polishing.
         *
         * @param state current state.
         * @return new state.
         * @throws GeometryException                      if a homography cannot be fitted or a distortion cannot be
         *                                                applied.
         * @throws NumericalException                     if intrinsic parameters cannot be obtained.
         * @throws LockedException                        never, since estimators are new.
         * @throws NotReadyException                      if there is not enough data.
         * @throws ImageOfAbsoluteConicEstimatorException if the image of absolute conic cannot be estimated.
         */
        private PolishingState step(final PolishingState state) throws GeometryException, NumericalException,
                LockedException, NotReadyException, ImageOfAbsoluteConicEstimatorException {
            final var homographies = new ArrayList<Transformation2D>(views.size());
            final var predicted = new ArrayList<List<Point2D>>(views.size());
            final var sampled = new ArrayList<Point2D>();
            for (var v = 0; v < views.size(); v++) {
                final var view = views.get(v);
                final var homography = fit(view, undistort(state.distortion(), view.sampledMarkers()),
                        state.homographies().get(v)).getHomography();
                homographies.add(homography);
                predicted.add(transform(homography, view.idealMarkers()));
                sampled.addAll(view.sampledMarkers());
            }

            return estimate(homographies, predicted, sampled);
        }

        /**
         * Estimates intrinsic parameters from the homographies, and then the distortion transforming the predicted
         * markers into the sampled ones.
         *
         * @param homographies homography of each view.
         * @param predicted    ideal markers of each view transformed by its homography.
         * @param sampled      sampled markers of all views.
         * @return new state.
         * @throws GeometryException                      if the distortion cannot be estimated.
         * @throws NumericalException                     if intrinsic parameters cannot be obtained.
         * @throws LockedException                        never, since estimators are new.
         * @throws NotReadyException                      if there is not enough data.
         * @throws ImageOfAbsoluteConicEstimatorException if the image of absolute conic cannot be estimated.
         */
        private PolishingState estimate(
                final List<Transformation2D> homographies, final List<List<Point2D>> predicted,
                final List<Point2D> sampled) throws GeometryException, NumericalException, LockedException,
                NotReadyException, ImageOfAbsoluteConicEstimatorException {
            final var conicEstimator = new LMSEImageOfAbsoluteConicEstimator();
            conicEstimator.setLMSESolutionAllowed(true);
            conicEstimator.setZeroSkewness(isZeroSkewness());
            conicEstimator.setPrincipalPointAtOrigin(isPrincipalPointAtOrigin());
            conicEstimator.setFocalDistanceAspectRatioKnown(isFocalDistanceAspectRatioKnown());
            conicEstimator.setFocalDistanceAspectRatio(getFocalDistanceAspectRatio());
            conicEstimator.setHomographies(homographies);
            final var conic = conicEstimator.estimate();
            final var newIntrinsic = conic.getIntrinsicParameters();

            final var undistorted = new ArrayList<Point2D>(sampled.size());
            predicted.forEach(undistorted::addAll);

            final var estimator = new LMSERadialDistortionEstimator();
            estimator.setLMSESolutionAllowed(true);
            estimator.setNumKParams(distortionParameters);
            estimator.setIntrinsic(newIntrinsic);
            estimator.setPoints(sampled, undistorted);
            final var newDistortion = estimator.estimate();

            return new PolishingState(parametersOf(newIntrinsic, newDistortion), newIntrinsic, newDistortion, conic,
                    homographies);
        }

        /**
         * Gets the largest change of the parameters between two states, relative to the scale of each one.
         *
         * @param previous previous state.
         * @param next     new state.
         * @return largest relative change.
         */
        private double change(final PolishingState previous, final PolishingState next) {
            var result = 0.0;
            for (var i = 0; i < next.parameters().length; i++) {
                final var scale = i < intrinsicParameters
                        ? Math.abs(next.intrinsic().getHorizontalFocalLength())
                        : Math.max(1.0, Math.abs(next.parameters()[i]));
                final var change = Math.abs(next.parameters()[i] - previous.parameters()[i]) / scale;
                // a non finite value never converges
                result = Math.max(result, change);
            }
            return result;
        }

        /**
         * Computes the covariance of the parameters at the fixed point {@code x = G(x, m)}. With
         * {@code A = dG/dx} and {@code B = dG/dm}, the covariance is
         * {@code variance (I - A)^-1 B B' (I - A)^-T}, where the variance of the noise of each coordinate of the
         * markers is estimated from their residuals.
         *
         * @param state state where the polishing converged.
         * @return covariance of all the intrinsic and distortion parameters, or null if it is not finite.
         * @throws GeometryException                      if a homography cannot be fitted or a distortion cannot be
         *                                                applied.
         * @throws NumericalException                     if intrinsic parameters cannot be obtained.
         * @throws AlgebraException                       if the fixed point is degenerate.
         * @throws LockedException                        never, since estimators are new.
         * @throws NotReadyException                      if there is not enough data.
         * @throws ImageOfAbsoluteConicEstimatorException if the image of absolute conic cannot be estimated.
         */
        private Matrix covariance(final PolishingState state) throws GeometryException, NumericalException,
                AlgebraException, LockedException, NotReadyException, ImageOfAbsoluteConicEstimatorException {
            final var size = state.parameters().length;
            final var focalLength = Math.abs(state.intrinsic().getHorizontalFocalLength());

            // I - A, where A is obtained by central differences
            final var system = Matrix.identity(size, size);
            for (var j = 0; j < size; j++) {
                final var delta = j < intrinsicParameters ? INTRINSIC_STEP * focalLength : DISTORTION_STEP;
                final var forward = step(withParameter(state, j, delta)).parameters();
                final var backward = step(withParameter(state, j, -delta)).parameters();
                for (var i = 0; i < size; i++) {
                    system.setElementAt(i, j,
                            system.getElementAt(i, j) - (forward[i] - backward[i]) / (2.0 * delta));
                }
            }

            final var inverse = Utils.inverse(system);
            final var free = inverse.multiplyAndReturnNew(markerProducts(state, MARKER_STEP * focalLength));
            free.multiply(inverse.transposeAndReturnNew());
            free.multiplyByScalar(variance(state));

            return CalibrationCovariance.expand(free, isZeroSkewness(), isPrincipalPointAtOrigin(),
                    isFocalDistanceAspectRatioKnown(), getFocalDistanceAspectRatio(), distortionParameters);
        }

        /**
         * Computes {@code B B'}, with {@code B = dG/dm}. A sampled marker takes part in a step in two ways: through
         * the homography of its view, and as an observation of the least squares estimation of the distortion, which
         * is linear on it. The former is differentiated with the chain rule, so that the cost of the whole matrix
         * grows with the number of views instead of with the number of markers: the parameters are differentiated
         * respect to the elements of the homography of the view, and these respect to the coordinates of the marker.
         * The latter is obtained exactly from the normal equations of the distortion.
         *
         * @param state state where the polishing converged.
         * @param delta step to differentiate respect to marker coordinates.
         * @return the matrix.
         * @throws GeometryException                      if a homography cannot be fitted or a distortion cannot be
         *                                                applied.
         * @throws NumericalException                     if intrinsic parameters cannot be obtained.
         * @throws AlgebraException                       if the distortion is degenerate.
         * @throws LockedException                        never, since estimators are new.
         * @throws NotReadyException                      if there is not enough data.
         * @throws ImageOfAbsoluteConicEstimatorException if the image of absolute conic cannot be estimated.
         */
        private Matrix markerProducts(final PolishingState state, final double delta) throws GeometryException,
                NumericalException, AlgebraException, LockedException, NotReadyException,
                ImageOfAbsoluteConicEstimatorException {
            final var size = state.parameters().length;

            // fits at the fixed point, and the data needed to estimate from them
            final var fits = new ArrayList<HomographyFit>(views.size());
            final var homographies = new ArrayList<Transformation2D>(views.size());
            final var predicted = new ArrayList<List<Point2D>>(views.size());
            final var sampled = new ArrayList<Point2D>();
            for (var v = 0; v < views.size(); v++) {
                final var view = views.get(v);
                final var fit = fit(view, undistort(state.distortion(), view.sampledMarkers()),
                        state.homographies().get(v));
                fits.add(fit);
                homographies.add(fit.getHomography());
                predicted.add(transform(fit.getHomography(), view.idealMarkers()));
                sampled.addAll(view.sampledMarkers());
            }

            // derivatives of the distortion of each predicted marker respect to the distortion parameters, which are
            // the rows of the linear system of the distortion, and the inverse of its normal matrix
            final var rows = new ArrayList<Matrix>(views.size());
            final var normal = new Matrix(distortionParameters, distortionParameters);
            for (final var points : predicted) {
                final var viewRows = distortionRows(state.intrinsic(), points);
                rows.add(viewRows);
                normal.add(viewRows.transposeAndReturnNew().multiplyAndReturnNew(viewRows));
            }
            final var inverseNormal = Utils.inverse(normal);

            final var products = new Matrix(size, size);
            for (var v = 0; v < views.size(); v++) {
                final var sensitivity = homographySensitivity(
                        fits.get(v), v, homographies, predicted, sampled, delta);
                final var direct = rows.get(v).multiplyAndReturnNew(inverseNormal);
                final var view = views.get(v);
                final var undistorted = undistort(state.distortion(), view.sampledMarkers());
                for (var i = 0; i < 2 * view.sampledMarkers().size(); i++) {
                    final var forward = elementsWithMovedMarker(
                            state.distortion(), view, undistorted, homographies.get(v), i, delta);
                    final var backward = elementsWithMovedMarker(
                            state.distortion(), view, undistorted, homographies.get(v), i, -delta);
                    final var derivative = new Matrix(HOMOGRAPHY_PARAMETERS, 1);
                    for (var k = 0; k < HOMOGRAPHY_PARAMETERS; k++) {
                        derivative.setElementAtIndex(k, (forward[k] - backward[k]) / (2.0 * delta));
                    }

                    final var column = sensitivity.multiplyAndReturnNew(derivative);
                    for (var k = 0; k < distortionParameters; k++) {
                        final var index = intrinsicParameters + k;
                        column.setElementAtIndex(index,
                                column.getElementAtIndex(index) + direct.getElementAt(i, k));
                    }
                    products.add(column.multiplyAndReturnNew(column.transposeAndReturnNew()));
                }
            }
            return products;
        }

        /**
         * Computes the derivatives of the parameters given by a step respect to the elements of the homography of a
         * view, by central differences.
         *
         * @param fit          fit of the homography of the view.
         * @param view         position of the view.
         * @param homographies homography of each view.
         * @param predicted    ideal markers of each view transformed by its homography.
         * @param sampled      sampled markers of all views.
         * @param delta        size of the change of the markers which gives the steps of the elements.
         * @return a matrix with one row per parameter and one column per element of the homography.
         * @throws GeometryException                      if the distortion cannot be estimated.
         * @throws NumericalException                     if intrinsic parameters cannot be obtained.
         * @throws AlgebraException                       if a matrix cannot be created.
         * @throws LockedException                        never, since estimators are new.
         * @throws NotReadyException                      if there is not enough data.
         * @throws ImageOfAbsoluteConicEstimatorException if the image of absolute conic cannot be estimated.
         */
        private Matrix homographySensitivity(
                final HomographyFit fit, final int view, final List<Transformation2D> homographies,
                final List<List<Point2D>> predicted, final List<Point2D> sampled, final double delta)
                throws GeometryException, NumericalException, AlgebraException, LockedException, NotReadyException,
                ImageOfAbsoluteConicEstimatorException {
            final var elements = elements(fit.getHomography());
            final var covariance = fit.getUnscaledCovariance();

            final var result = new Matrix(intrinsicParameters + distortionParameters, HOMOGRAPHY_PARAMETERS);
            final var movedHomographies = new ArrayList<>(homographies);
            final var movedPredicted = new ArrayList<>(predicted);
            for (var e = 0; e < HOMOGRAPHY_PARAMETERS; e++) {
                // change of the element produced by a change of the markers of size delta
                final var step = delta * Math.sqrt(covariance.getElementAt(e, e));
                final var parameters = new double[2][];
                for (var side = 0; side < 2; side++) {
                    final var moved = elements.clone();
                    moved[e] += side == 0 ? step : -step;
                    final var homography = homographyOf(moved);
                    movedHomographies.set(view, homography);
                    movedPredicted.set(view, transform(homography, views.get(view).idealMarkers()));
                    parameters[side] = estimate(movedHomographies, movedPredicted, sampled).parameters();
                }
                for (var i = 0; i < result.getRows(); i++) {
                    result.setElementAt(i, e, (parameters[0][i] - parameters[1][i]) / (2.0 * step));
                }
            }
            return result;
        }

        /**
         * Computes the elements of the homography of a view after moving one coordinate of one of its sampled
         * markers.
         *
         * @param radialDistortion distortion.
         * @param view             view of the marker.
         * @param undistorted      undistorted markers of the view.
         * @param initial          homography of the view.
         * @param coordinate       coordinate to be moved within the ones of the view.
         * @param delta            amount to move it.
         * @return the elements of the fitted homography.
         * @throws GeometryException if the homography cannot be fitted or the marker cannot be undistorted.
         */
        private double[] elementsWithMovedMarker(
                final RadialDistortion radialDistortion, final PolishingView view, final List<Point2D> undistorted,
                final Transformation2D initial, final int coordinate, final double delta) throws GeometryException {
            final var marker = coordinate / 2;
            final var original = view.sampledMarkers().get(marker);
            final var moved = new InhomogeneousPoint2D(
                    original.getInhomX() + (coordinate % 2 == 0 ? delta : 0.0),
                    original.getInhomY() + (coordinate % 2 == 0 ? 0.0 : delta));

            final var movedUndistorted = new ArrayList<>(undistorted);
            movedUndistorted.set(marker, undistort(radialDistortion, List.<Point2D>of(moved)).getFirst());

            return elements(fit(view, movedUndistorted, initial).getHomography());
        }

        /**
         * Computes the derivatives of the distortion of some points respect to each distortion parameter. Since the
         * model is linear on them, each derivative is the displacement produced by a unit value of the parameter.
         *
         * @param cameraIntrinsics intrinsic parameters of the camera.
         * @param points              undistorted points.
         * @return a matrix with two rows per point and one column per distortion parameter.
         * @throws DistortionException if a point cannot be distorted.
         * @throws AlgebraException    if the matrix cannot be created.
         */
        private Matrix distortionRows(
                final PinholeCameraIntrinsicParameters cameraIntrinsics, final List<Point2D> points)
                throws DistortionException, AlgebraException {
            final var result = new Matrix(2 * points.size(), distortionParameters);
            final var distorted = new InhomogeneousPoint2D();
            for (var k = 0; k < distortionParameters; k++) {
                final var unit = new double[distortionParameters];
                unit[k] = 1.0;
                final var unitDistortion = distortionOf(unit, cameraIntrinsics);
                for (var i = 0; i < points.size(); i++) {
                    final var point = points.get(i);
                    unitDistortion.distort(point, distorted);
                    result.setElementAt(2 * i, k, distorted.getInhomX() - point.getInhomX());
                    result.setElementAt(2 * i + 1, k, distorted.getInhomY() - point.getInhomY());
                }
            }
            return result;
        }

        /**
         * Estimates the variance of the noise of each coordinate of the markers from their residuals.
         *
         * @param state state where the polishing converged.
         * @return the variance.
         * @throws DistortionException if a marker cannot be distorted.
         */
        private double variance(final PolishingState state) throws DistortionException {
            var sumOfSquares = 0.0;
            final var distorted = new InhomogeneousPoint2D();
            for (var v = 0; v < views.size(); v++) {
                final var view = views.get(v);
                final var predicted = transform(state.homographies().get(v), view.idealMarkers());
                for (var i = 0; i < predicted.size(); i++) {
                    state.distortion().distort(predicted.get(i), distorted);
                    final var distance = distorted.distanceTo(view.sampledMarkers().get(i));
                    sumOfSquares += distance * distance;
                }
            }
            return sumOfSquares / degreesOfFreedom();
        }

        /**
         * Gets the elements of a homography, in row order, divided by the last one, which is excluded.
         *
         * @param homography a homography.
         * @return the 8 elements.
         */
        private double[] elements(final ProjectiveTransformation2D homography) {
            final var matrix = homography.asMatrix();
            final var size = matrix.getRows();
            final var last = matrix.getElementAt(size - 1, size - 1);
            final var result = new double[HOMOGRAPHY_PARAMETERS];
            for (var i = 0; i < HOMOGRAPHY_PARAMETERS; i++) {
                result[i] = matrix.getElementAt(i / size, i % size) / last;
            }
            return result;
        }

        /**
         * Creates a homography from its elements.
         *
         * @param elements elements in row order, excluding the last one, which is 1.
         * @return the homography.
         * @throws AlgebraException if the matrix cannot be created.
         */
        private ProjectiveTransformation2D homographyOf(final double[] elements) throws AlgebraException {
            final var size = ProjectiveTransformation2D.HOM_COORDS;
            final var matrix = new Matrix(size, size);
            for (var i = 0; i < HOMOGRAPHY_PARAMETERS; i++) {
                matrix.setElementAt(i / size, i % size, elements[i]);
            }
            matrix.setElementAt(size - 1, size - 1, 1.0);

            // the matrix is set afterwards because the constructor taking a matrix normalizes it
            final var result = new ProjectiveTransformation2D();
            result.setT(matrix);
            return result;
        }

        /**
         * Gets a copy of a state having one parameter moved.
         *
         * @param state     a state.
         * @param parameter position of the parameter.
         * @param delta     amount to move it.
         * @return the moved state.
         * @throws DistortionException if the distortion cannot use the moved intrinsic parameters.
         */
        private PolishingState withParameter(final PolishingState state, final int parameter, final double delta)
                throws DistortionException {
            final var parameters = state.parameters().clone();
            parameters[parameter] += delta;

            final var movedIntrinsic = intrinsicOf(parameters);
            final var movedDistortion = distortionOf(
                    Arrays.copyOfRange(parameters, intrinsicParameters, parameters.length), movedIntrinsic);

            return new PolishingState(parameters, movedIntrinsic, movedDistortion, state.iac(),
                    state.homographies());
        }

        /**
         * Creates a radial distortion.
         *
         * @param kParams             distortion parameters.
         * @param cameraIntrinsics intrinsic parameters of the camera.
         * @return radial distortion.
         * @throws DistortionException if the distortion cannot use the intrinsic parameters.
         */
        private RadialDistortion distortionOf(
                final double[] kParams, final PinholeCameraIntrinsicParameters cameraIntrinsics)
                throws DistortionException {
            final var result = new RadialDistortion();
            result.setKParams(kParams);
            result.setIntrinsic(cameraIntrinsics);
            return result;
        }

        /**
         * Gets the free intrinsic parameters followed by the distortion ones.
         *
         * @param cameraIntrinsics intrinsic parameters.
         * @param radialDistortion    radial distortion.
         * @return parameters.
         */
        private double[] parametersOf(final PinholeCameraIntrinsicParameters cameraIntrinsics,
                                      final RadialDistortion radialDistortion) {
            final var result = new double[intrinsicParameters + distortionParameters];
            var pos = 0;
            result[pos++] = cameraIntrinsics.getHorizontalFocalLength();
            if (!isZeroSkewness()) {
                result[pos++] = cameraIntrinsics.getVerticalFocalLength();
                result[pos++] = cameraIntrinsics.getSkewness();
            } else if (!isFocalDistanceAspectRatioKnown()) {
                result[pos++] = cameraIntrinsics.getVerticalFocalLength();
            }
            if (!isPrincipalPointAtOrigin()) {
                result[pos++] = cameraIntrinsics.getHorizontalPrincipalPoint();
                result[pos++] = cameraIntrinsics.getVerticalPrincipalPoint();
            }
            System.arraycopy(radialDistortion.getKParams(), 0, result, pos, distortionParameters);
            return result;
        }

        /**
         * Gets the intrinsic parameters given by some free parameters.
         *
         * @param parameters free intrinsic parameters followed by the distortion ones.
         * @return intrinsic parameters.
         */
        private PinholeCameraIntrinsicParameters intrinsicOf(final double[] parameters) {
            var pos = 0;
            final var horizontalFocalLength = parameters[pos++];
            final double verticalFocalLength;
            var skewness = 0.0;
            if (!isZeroSkewness()) {
                verticalFocalLength = parameters[pos++];
                skewness = parameters[pos++];
            } else if (!isFocalDistanceAspectRatioKnown()) {
                verticalFocalLength = parameters[pos++];
            } else {
                verticalFocalLength = getFocalDistanceAspectRatio() * horizontalFocalLength;
            }
            var horizontalPrincipalPoint = 0.0;
            var verticalPrincipalPoint = 0.0;
            if (!isPrincipalPointAtOrigin()) {
                horizontalPrincipalPoint = parameters[pos++];
                verticalPrincipalPoint = parameters[pos];
            }
            return new PinholeCameraIntrinsicParameters(horizontalFocalLength, verticalFocalLength,
                    horizontalPrincipalPoint, verticalPrincipalPoint, skewness);
        }

        /**
         * Undoes the distortion of some markers.
         *
         * @param radialDistortion distortion.
         * @param markers          distorted markers.
         * @return undistorted markers.
         * @throws DistortionException if a result is not finite.
         */
        private List<Point2D> undistort(final RadialDistortion radialDistortion, final List<Point2D> markers)
                throws DistortionException {
            final var result = new ArrayList<Point2D>(markers.size());
            for (final var marker : markers) {
                final var undistorted = new InhomogeneousPoint2D();
                radialDistortion.undistort(marker, undistorted, UNDISTORT_ITERATIONS, UNDISTORT_TOLERANCE);
                result.add(undistorted);
            }
            return result;
        }

        /**
         * Fits the homography of a view.
         *
         * @param view    view.
         * @param markers undistorted markers of the view.
         * @param initial initial guess.
         * @return the fit of the homography.
         * @throws GeometryException if the markers do not determine the homography.
         */
        private HomographyFit fit(
                final PolishingView view, final List<Point2D> markers, final Transformation2D initial)
                throws GeometryException {
            final var result = HomographyFit.fit(initial, view.idealMarkers(), markers, null,
                    POLISHING_FIT_ITERATIONS);
            if (result == null) {
                throw new GeometryException("homography cannot be fitted");
            }
            return result;
        }

        /**
         * Transforms some points.
         *
         * @param homography homography.
         * @param points     points.
         * @return transformed points.
         */
        private List<Point2D> transform(final Transformation2D homography, final List<Point2D> points) {
            return homography.transformPointsAndReturnNew(points);
        }
    }

}
