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

import com.irurueta.geometry.GeometryException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.NumericalException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;

/**
 * Calibrates a camera in order to find its intrinsic parameters and radial
 * distortion by using an alternating technique where first an initial guess
 * of the intrinsic parameters, rotation and translation is obtained to model
 * the camera used to sample the calibration pattern, and then the result is
 * used to find the best possible radial distortion to account for all remaining
 * errors. The result is then used to undo the distortion effect and calibrate
 * again to estimate the intrinsic parameters and camera pose. This alternating
 * process is repeated until convergence is reached.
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

        homographyQualityScoresRequired = (distortionEstimator.getMethod() == RobustEstimatorMethod.PROSAC
                || distortionEstimator.getMethod() == RobustEstimatorMethod.PROMEDS);

        if (listener != null) {
            listener.onCalibrateStart(this);
        }

        reset();
        radialDistortionProgress = iterProgress = previousNotifiedProgress = 0.0f;

        final var idealFallbackPatternMarkers = pattern.getIdealPoints();

        try {
            double errorDiff;
            double previousError;
            var currentError = Double.MAX_VALUE;
            var bestError = Double.MAX_VALUE;
            PinholeCameraIntrinsicParameters bestIntrinsic = null;
            RadialDistortion bestDistortion = null;

            // iterate until error converges
            var iter = 0;
            do {
                previousError = currentError;

                // estimate intrinsic parameters
                estimateIntrinsicParameters(idealFallbackPatternMarkers);

                if (!estimateRadialDistortion) {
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
                }

                errorDiff = Math.abs(previousError - currentError);
                iter++;
                iterProgress = (float) iter / (float) maxIterations;
                notifyProgress();

            } while (errorDiff > convergenceThreshold && iter < maxIterations);

            if (bestIntrinsic != null) {
                intrinsic = bestIntrinsic;
            }
            if (bestDistortion != null) {
                distortion = bestDistortion;
            }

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
            progress = iterProgress + lambda * partial;
        }

        if (listener != null && (progress - previousNotifiedProgress) > progressDelta) {
            listener.onCalibrateProgressChange(this, progress);
            previousNotifiedProgress = progress;
        }
    }

}
