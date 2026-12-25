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

import com.irurueta.geometry.*;
import com.irurueta.geometry.distortion.RadialDistortion;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Simulates a pattern (circles by default) observed from several views with known intrinsic parameters and distortion.
 */
class CalibrationSimulation {

    /**
     * Focal length of the simulated camera, in pixels.
     */
    static final double FOCAL_LENGTH = 800.0;

    /**
     * Horizontal principal point of the simulated camera, in pixels.
     */
    static final double PRINCIPAL_POINT_X = 320.0;

    /**
     * Vertical principal point of the simulated camera, in pixels.
     */
    static final double PRINCIPAL_POINT_Y = 240.0;

    /**
     * First radial distortion coefficient.
     */
    static final double K1 = -0.2;

    /**
     * Second radial distortion coefficient.
     */
    static final double K2 = 0.05;

    /**
     * Threshold of the image of absolute conic estimator.
     */
    private static final double IAC_ESTIMATOR_THRESHOLD = 1e-6;

    /**
     * Pattern observed by all the views.
     */
    final Pattern2D pattern;

    /**
     * Noisy samples, one per view.
     */
    final List<CameraCalibratorSample> samples = new ArrayList<>();

    /**
     * Intrinsic parameters of the calibrator right before fitting.
     */
    PinholeCameraIntrinsicParameters initialIntrinsic;

    /**
     * First distortion coefficient of the calibrator right before fitting.
     */
    double initialK1;

    /**
     * Creates a simulation of the circles pattern.
     *
     * @param seed     seed of the random generator, so that the simulation is reproducible.
     * @param numViews number of views of the pattern.
     * @param noiseStd standard deviation of the gaussian noise added to each marker, in pixels.
     * @throws Exception if the simulation cannot be built.
     */
    CalibrationSimulation(final long seed, final int numViews, final double noiseStd) throws Exception {
        this(seed, numViews, noiseStd, Pattern2D.create(Pattern2DType.CIRCLES));
    }

    /**
     * Creates a simulation.
     *
     * @param seed     seed of the random generator, so that the simulation is reproducible.
     * @param numViews number of views of the pattern.
     * @param noiseStd standard deviation of the gaussian noise added to each marker, in pixels.
     * @param pattern  pattern observed by all the views.
     * @throws Exception if the simulation cannot be built.
     */
    CalibrationSimulation(final long seed, final int numViews, final double noiseStd, final Pattern2D pattern)
            throws Exception {
        this.pattern = pattern;
        final var random = new Random(seed);
        final var intrinsic = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH,
                PRINCIPAL_POINT_X, PRINCIPAL_POINT_Y, 0.0);
        final var distortion = new RadialDistortion(K1, K2);
        distortion.setIntrinsic(intrinsic);

        final var points3D = new ArrayList<Point3D>();
        for (final var marker : pattern.getIdealPoints()) {
            points3D.add(new HomogeneousPoint3D(marker.getInhomX(), marker.getInhomY(), 0.0, 1.0));
        }

        for (var v = 0; v < numViews; v++) {
            final var rotation = new MatrixRotation3D(Math.toRadians(random.nextDouble() * 30.0 - 15.0),
                    Math.toRadians(random.nextDouble() * 30.0 - 15.0),
                    Math.toRadians(random.nextDouble() * 30.0 - 15.0));
            final var center = new InhomogeneousPoint3D(0.15 + random.nextDouble() * 0.1 - 0.05,
                    0.2 + random.nextDouble() * 0.1 - 0.05, -(1.0 + random.nextDouble() * 0.5));
            final var camera = new PinholeCamera(intrinsic, rotation, center);
            camera.normalize();

            final var distorted = distortion.distort(camera.project(points3D));
            final var noisy = new ArrayList<Point2D>();
            for (final var point : distorted) {
                noisy.add(new InhomogeneousPoint2D(point.getInhomX() + random.nextGaussian() * noiseStd,
                        point.getInhomY() + random.nextGaussian() * noiseStd));
            }
            samples.add(new CameraCalibratorSample(noisy));
        }
    }

    /**
     * Gets the number of markers (points) of all the views.
     *
     * @return number of markers.
     */
    int numMarkers() {
        return pattern.getIdealPoints().size() * samples.size();
    }

    /**
     * Creates a calibrator for the simulated samples, which records its initial estimate.
     *
     * @return configured calibrator.
     * @throws Exception if the calibrator cannot be configured.
     */
    ErrorOptimizationCameraCalibrator createCalibrator() throws Exception {
        final var calibrator = new ErrorOptimizationCameraCalibrator(pattern, samples) {
            /**
             * Records the initial estimate before notifying progress.
             */
            @Override
            protected void notifyProgress() {
                if (initialIntrinsic == null && getDistortion() != null) {
                    // first notification once the initial estimate is available
                    initialIntrinsic = new PinholeCameraIntrinsicParameters(getEstimatedIntrinsicParameters());
                    initialK1 = getDistortion().getK1();
                }
                super.notifyProgress();
            }
        };
        calibrator.setZeroSkewness(true);
        calibrator.setPrincipalPointAtOrigin(false);
        calibrator.setFocalDistanceAspectRatioKnown(true);
        calibrator.setFocalDistanceAspectRatio(1.0);
        calibrator.setHomographyMethod(RobustEstimatorMethod.LMEDS);
        calibrator.setImageOfAbsoluteConicMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setDistortionMethod(RobustEstimatorMethod.PROSAC);
        calibrator.setIACEstimatorThreshold(IAC_ESTIMATOR_THRESHOLD);
        return calibrator;
    }
}
