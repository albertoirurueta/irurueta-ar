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

import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.MatrixRotation3D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.distortion.DistortedPinholeCamera;
import com.irurueta.geometry.distortion.DistortionException;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.geometry.distortion.estimators.LMedSRadialDistortionRobustEstimator;
import com.irurueta.geometry.distortion.estimators.MSACRadialDistortionRobustEstimator;
import com.irurueta.geometry.distortion.estimators.PROMedSRadialDistortionRobustEstimator;
import com.irurueta.geometry.distortion.estimators.PROSACRadialDistortionRobustEstimator;
import com.irurueta.geometry.distortion.estimators.RANSACRadialDistortionRobustEstimator;
import com.irurueta.geometry.distortion.estimators.RadialDistortionRobustEstimator;
import com.irurueta.geometry.distortion.estimators.RadialDistortionRobustEstimatorListener;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.Arrays;
import java.util.List;
import java.util.logging.Level;
import java.util.logging.Logger;

/**
 * Base class of the camera calibrators that estimate radial distortion using a robust estimator.
 * It holds the radial distortion estimator and the settings shared by those calibrators.
 * This class is not part of the public API: its public and protected members are exposed through the calibrators
 * extending it.
 */
abstract class RadialDistortionCameraCalibrator extends CameraCalibrator {

    /**
     * Default robust estimator method to be used for radial distortion
     * estimation.
     */
    public static final RobustEstimatorMethod DEFAULT_RADIAL_DISTORTION_METHOD = RobustEstimatorMethod.PROSAC;

    /**
     * Robust estimator method to be used for radial distortion estimation.
     */
    protected RobustEstimatorMethod distortionMethod;

    /**
     * Robust estimator of radial distortion.
     * By default, the estimator refines the result over the inliers.
     */
    protected RadialDistortionRobustEstimator distortionEstimator;

    /**
     * Listener for robust estimator of radial distortion.
     */
    protected RadialDistortionRobustEstimatorListener distortionEstimatorListener;

    /**
     * Indicates progress of radial distortion estimation.
     */
    protected float radialDistortionProgress;

    /**
     * Previously notified progress.
     */
    protected float previousNotifiedProgress;

    /**
     * Constructor.
     */
    protected RadialDistortionCameraCalibrator() {
        super();
    }

    /**
     * Constructor.
     *
     * @param pattern 2D pattern to use for calibration.
     * @param samples samples of the pattern taken with the camera to calibrate.
     * @throws IllegalArgumentException if not enough samples are provided.
     */
    protected RadialDistortionCameraCalibrator(final Pattern2D pattern, final List<CameraCalibratorSample> samples) {
        super(pattern, samples);
    }

    /**
     * Constructor.
     *
     * @param pattern              2D pattern to use for calibration.
     * @param samples              samples of the pattern taken with the camera to calibrate.
     * @param samplesQualityScores quality scores for each sample.
     * @throws IllegalArgumentException if not enough samples are provided or both samples and quality scores do not
     *                                  have the same size.
     */
    protected RadialDistortionCameraCalibrator(
            final Pattern2D pattern, final List<CameraCalibratorSample> samples, final double[] samplesQualityScores) {
        super(pattern, samples, samplesQualityScores);
    }

    /**
     * Returns robust estimator method to be used for radial distortion
     * estimation.
     *
     * @return robust estimator method to be used for radial distortion
     * estimation.
     */
    public RobustEstimatorMethod getDistortionMethod() {
        return distortionMethod;
    }

    /**
     * Sets robust estimator method to be used for radial distortion
     * estimation.
     *
     * @param distortionMethod robust estimator method to be used for
     *                         radial distortion estimation.
     * @throws LockedException if this instance is locked.
     */
    public void setDistortionMethod(final RobustEstimatorMethod distortionMethod) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        internalSetDistortionMethod(distortionMethod);
    }

    /**
     * Sets the seed of the random sampling of the robust estimators used by this calibrator.
     * The same seed is set on the homography estimator, on the image of absolute conic estimator and on the radial
     * distortion estimator. A null value (default) means unseeded sampling. A seeded calibration repeated on the
     * same data gives the same result.
     *
     * @param seed seed to be set or null to disable seeding.
     * @throws LockedException if this instance is locked.
     */
    @Override
    public void setSeed(final Long seed) throws LockedException {
        super.setSeed(seed);
        distortionEstimator.setSeed(seed);
    }

    /**
     * Returns radial distortion estimator, which can be retrieved in case
     * that some additional parameter needed to be adjusted.
     * It is discouraged to directly access the distortion estimator during
     * camera calibration, as it might interfere with the results.
     *
     * @return radial distortion estimator.
     */
    public RadialDistortionRobustEstimator getDistortionEstimator() {
        return distortionEstimator;
    }

    /**
     * Returns threshold to robustly estimate radial distortion.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @return threshold to robustly estimate radial distortion.
     */
    public double getDistortionEstimatorThreshold() {
        return switch (distortionEstimator.getMethod()) {
            case LMEDS -> ((LMedSRadialDistortionRobustEstimator) distortionEstimator).getStopThreshold();
            case MSAC -> ((MSACRadialDistortionRobustEstimator) distortionEstimator).getThreshold();
            case PROSAC -> ((PROSACRadialDistortionRobustEstimator) distortionEstimator).getThreshold();
            case PROMEDS -> ((PROMedSRadialDistortionRobustEstimator) distortionEstimator).getStopThreshold();
            default -> ((RANSACRadialDistortionRobustEstimator) distortionEstimator).getThreshold();
        };
    }

    /**
     * Sets threshold to robustly estimate radial distortion.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finder adjustments.
     *
     * @param distortionEstimatorThreshold threshold to robustly estimate
     *                                     radial distortion .
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is zero or negative.
     */
    public void setDistortionEstimatorThreshold(final double distortionEstimatorThreshold) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        switch (distortionEstimator.getMethod()) {
            case LMEDS -> ((LMedSRadialDistortionRobustEstimator) distortionEstimator)
                    .setStopThreshold(distortionEstimatorThreshold);
            case MSAC -> ((MSACRadialDistortionRobustEstimator) distortionEstimator)
                    .setThreshold(distortionEstimatorThreshold);
            case PROSAC -> ((PROSACRadialDistortionRobustEstimator) distortionEstimator)
                    .setThreshold(distortionEstimatorThreshold);
            case PROMEDS -> ((PROMedSRadialDistortionRobustEstimator) distortionEstimator)
                    .setStopThreshold(distortionEstimatorThreshold);
            default -> ((RANSACRadialDistortionRobustEstimator) distortionEstimator)
                    .setThreshold(distortionEstimatorThreshold);
        }
    }

    /**
     * Returns confidence to robustly estimate radial distortion.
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
    public double getDistortionEstimatorConfidence() {
        return distortionEstimator.getConfidence();
    }

    /**
     * Sets confidence to robustly estimate radial distortion.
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
     * @param distortionEstimatorConfidence confidence to robustly estimate
     *                                      radial distortion.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is not between 0.0 and
     *                                  1.0.
     */
    public void setDistortionEstimatorConfidence(final double distortionEstimatorConfidence) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        distortionEstimator.setConfidence(distortionEstimatorConfidence);
    }

    /**
     * Returns the maximum number of iterations to be done when estimating
     * the radial distortion.
     * If the maximum allowed number of iterations is reached, resulting
     * estimation might not have desired confidence.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @return maximum number of iterations to be done when estimating the
     * homographies.
     */
    public int getDistortionEstimatorMaxIterations() {
        return distortionEstimator.getMaxIterations();
    }

    /**
     * Sets the maximum number of iterations to be done when estimating the
     * radial distortion.
     * If the maximum allowed number of iterations is reached, resulting
     * estimation might not have desired confidence.
     * Usually the default value is good enough for most situations, but this
     * setting can be changed for finer adjustments.
     *
     * @param distortionEstimatorMaxIterations maximum number of iterations to
     *                                         be done when estimating radial distortion.
     * @throws LockedException          if this instance is locked.
     * @throws IllegalArgumentException if provided value is negative or zero.
     */
    public void setDistortionEstimatorMaxIterations(final int distortionEstimatorMaxIterations) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }

        distortionEstimator.setMaxIterations(distortionEstimatorMaxIterations);
    }

    /**
     * Refreshes listener of distortion estimator.
     */
    protected void refreshDistortionEstimatorListener() {
        if (distortionEstimatorListener == null) {
            distortionEstimatorListener = new RadialDistortionRobustEstimatorListener() {

                @Override
                public void onEstimateStart(final RadialDistortionRobustEstimator estimator) {
                    radialDistortionProgress = 0.0f;
                    notifyProgress();
                }

                @Override
                public void onEstimateEnd(final RadialDistortionRobustEstimator estimator) {
                    radialDistortionProgress = 1.0f;
                    notifyProgress();
                }

                @Override
                public void onEstimateNextIteration(
                        final RadialDistortionRobustEstimator estimator, final int iteration) {
                    // not needed
                }

                @Override
                public void onEstimateProgressChange(
                        final RadialDistortionRobustEstimator estimator, final float progress) {
                    radialDistortionProgress = progress;
                    notifyProgress();
                }
            };
        }

        try {
            distortionEstimator.setListener(distortionEstimatorListener);
        } catch (final LockedException e) {
            Logger.getLogger(getClass().getName()).log(Level.WARNING,
                    "Could not set radial distortion estimator listener", e);
        }
    }

    /**
     * Sets robust estimator method to be used for radial distortion estimation.
     * If method changes, then a new radial distortion estimator is created and
     * configured.
     *
     * @param newDistortionMethod robust estimator method to be used for
     *                         radial distortion estimation.
     */
    void internalSetDistortionMethod(final RobustEstimatorMethod newDistortionMethod) {
        // if method changes, recreate estimator
        if (newDistortionMethod != this.distortionMethod) {
            final var previousAvailable = this.distortionMethod != null;
            var threshold = 0.0;
            var confidence = 0.0;
            var maxIters = 0;
            Long previousSeed = null;
            if (previousAvailable) {
                previousSeed = distortionEstimator.getSeed();
                threshold = getDistortionEstimatorThreshold();
                confidence = getDistortionEstimatorConfidence();
                maxIters = getDistortionEstimatorMaxIterations();
            }

            distortionEstimator = RadialDistortionRobustEstimator.create(newDistortionMethod);

            // configure new estimator
            refreshDistortionEstimatorListener();
            if (previousAvailable) {
                try {
                    setDistortionEstimatorThreshold(threshold);
                    setDistortionEstimatorConfidence(confidence);
                    setDistortionEstimatorMaxIterations(maxIters);
                    distortionEstimator.setSeed(previousSeed);
                } catch (final LockedException e) {
                    Logger.getLogger(getClass().getName()).log(Level.WARNING,
                            "Could not reconfigure distortion estimator", e);
                }
            }
        }

        this.distortionMethod = newDistortionMethod;
    }

    /**
     * Computes the camera pose of a sample having a homography, using the estimated intrinsic parameters. If it
     * cannot be computed, the rotation, center and camera of the sample are set to null.
     *
     * @param sample sample whose pose is computed. It must have a homography.
     * @return true if the pose was computed, false otherwise.
     */
    boolean computePoseIfPossible(final CameraCalibratorSample sample) {
        try {
            sample.computeCameraPose(intrinsic);
            return true;
        } catch (final CalibrationException e) {
            // an override might fail before clearing the previous pose
            sample.setRotation(null);
            sample.setCameraCenter(null);
            sample.setCamera(null);
            return false;
        }
    }

    /**
     * Computes the camera pose of every sample having a homography. It is used when radial distortion is not
     * estimated, since otherwise poses are computed while estimating it. Samples whose pose cannot be computed are
     * left without it.
     */
    void computePoses() {
        for (final var sample : samples) {
            if (sample.getHomography() != null) {
                computePoseIfPossible(sample);
            }
        }
    }

    /**
     * Builds the distorted cameras of the calibrated device and of every sample having a homography and a camera, from
     * the estimated intrinsic parameters, radial distortion and cameras. It must be called once all of them are final.
     */
    void publishDistortedCameras() {
        final var coefficients = distortion != null
                ? distortion.getKParams() : new double[distortionEstimator.getNumKParams()];

        final var deviceCamera = new PinholeCamera(new PinholeCameraIntrinsicParameters(intrinsic),
                new MatrixRotation3D(), new InhomogeneousPoint3D());
        setEstimatedDistortedCamera(createDistortedCamera(deviceCamera, coefficients));

        for (final var sample : samples) {
            // a sample that lost its homography can keep the pose of an earlier iteration, which is not a result
            final var camera = sample.getHomography() != null ? sample.getCamera() : null;
            sample.setDistortedCamera(camera != null
                    ? createDistortedCamera(new PinholeCamera(camera), coefficients) : null);
        }
    }

    /**
     * Distorts a point, if possible. Distortion cannot be computed for points that are not finite, such as the pattern
     * markers that an inaccurate homography or camera transforms into points at infinity. A few of them are expected
     * when samples contain outliers, so they must be skipped instead of making the calibration fail.
     *
     * @param distortion       radial distortion to apply.
     * @param undistortedPoint point to be distorted.
     * @param distortedPoint   point where the result is stored. It must not be used if this method returns false.
     * @return true if the point was distorted, false if its distortion cannot be computed.
     */
    static boolean distortIfPossible(
            final RadialDistortion distortion, final Point2D undistortedPoint, final Point2D distortedPoint) {
        try {
            distortion.distort(undistortedPoint, distortedPoint);
            return true;
        } catch (final DistortionException e) {
            return false;
        }
    }

    /**
     * Undoes the distortion of a sampled marker, if possible. It cannot be done for markers that are not finite, such
     * as the ones that could not be detected. They must be kept instead of making the calibration fail, because robust
     * estimators discard them.
     *
     * @param distortion    radial distortion to undo.
     * @param sampledMarker sampled marker.
     * @return undistorted marker, or the sampled marker if its distortion cannot be undone.
     */
    static Point2D undistortIfPossible(final RadialDistortion distortion, final Point2D sampledMarker) {
        try {
            final var undistortedMarker = Point2D.create();
            distortion.undistort(sampledMarker, undistortedMarker);
            return undistortedMarker;
        } catch (final DistortionException e) {
            return sampledMarker;
        }
    }

    /**
     * Gathers the distorted points (sampled markers) and undistorted points (ideal pattern markers transformed using
     * the homography of each sample) of all the samples where a homography could be estimated, computing the camera
     * pose of each of them using the estimated intrinsic parameters.
     *
     * @param idealFallbackPatternMarkers ideal pattern markers coordinates. These coordinates are used as fallback
     *                                    when a given sample does not have an associated pattern.
     * @param distortedPoints             list where distorted points are stored.
     * @param undistortedPoints           list where undistorted points are stored.
     * @param totalPoints                 total number of points of the samples where a homography could be
     *                                    estimated.
     * @param indexToView                 array indicating to which sample (i.e. view) each point belongs to. It is
     *                                    filled only if it is not null.
     * @return quality scores of the points if the distortion estimator requires them, or null otherwise.
     * @throws CalibrationException if the camera pose of a sample cannot be computed.
     */
    double[] gatherPoints(
            final List<Point2D> idealFallbackPatternMarkers, final List<Point2D> distortedPoints,
            final List<Point2D> undistortedPoints, final int totalPoints, final int[] indexToView)
            throws CalibrationException {
        double[] qualityScores = null;
        if (distortionMethod == RobustEstimatorMethod.PROSAC || distortionMethod == RobustEstimatorMethod.PROMEDS) {
            qualityScores = new double[totalPoints];
        }

        // estimate camera pose for each sample
        var pointCounter = 0;
        // position of each sample, including the ones without homography
        var view = -1;
        // number of samples having a homography, which are the ones having a quality score
        var homographyCounter = 0;
        for (final var sample : samples) {
            view++;
            if (sample.getHomography() == null) {
                // homography computation failed, so we cannot compute camera pose for this sample, or use this sample
                // for radial distortion estimation
                continue;
            }
            sample.computeCameraPose(intrinsic);

            // transform ideal pattern markers using estimated homography
            final List<Point2D> idealPatternMarkers;
            if (sample.getPattern() != null) {
                // use points generated by pattern in sample
                idealPatternMarkers = sample.getPattern().getIdealPoints();
            } else {
                // use fallback pattern points
                idealPatternMarkers = idealFallbackPatternMarkers;
            }

            final var transformedIdealPatternMarkers = sample.getHomography()
                    .transformPointsAndReturnNew(idealPatternMarkers);

            // transformedIdealPatternMarkers are considered the undistorted points, because camera follows a pure
            // pinhole model without distortion, and we have transformed the ideal points using a pure projective
            // homography without distortion.
            // sample.getSampledMarkers() contains the sampled coordinates using the actual camera, which will be
            // distorted

            // the sampled markers are the ones considered to be distorted for radial distortion estimation purposes,
            // because they are obtained directly from the camera

            // stack together all distorted and undistorted points from all samples
            distortedPoints.addAll(sample.getSampledMarkers());
            undistortedPoints.addAll(transformedIdealPatternMarkers);

            final var markersSize = transformedIdealPatternMarkers.size();

            if (indexToView != null) {
                // fills array indicating to which sample (i.e. view) each point belongs to
                Arrays.fill(indexToView, pointCounter, pointCounter + markersSize, view);
            }

            // if distortion estimator requires quality scores, set them
            if (qualityScores != null && (distortionMethod == RobustEstimatorMethod.PROSAC
                    || distortionMethod == RobustEstimatorMethod.PROMEDS)) {

                final var sampleQuality = homographyQualityScores[homographyCounter];

                // assign to all points (markers) in the sample the same sample quality
                for (var i = pointCounter; i < pointCounter + markersSize; i++) {
                    qualityScores[i] = sampleQuality;
                }
            }

            pointCounter += markersSize;
            homographyCounter++;
        }

        return qualityScores;
    }

    /**
     * Creates a distorted camera. The distortion keeps its default focal lengths, skew and center, so that it is
     * expressed in normalised coordinates, and it has its own copy of the coefficients.
     *
     * @param camera       linear camera, which is owned by the returned instance.
     * @param coefficients radial distortion coefficients.
     * @return a distorted camera.
     */
    private static DistortedPinholeCamera createDistortedCamera(
            final PinholeCamera camera, final double[] coefficients) {
        return new DistortedPinholeCamera(camera, new RadialDistortion(coefficients.clone()));
    }
}
