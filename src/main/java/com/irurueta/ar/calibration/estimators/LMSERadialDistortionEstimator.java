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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.ar.calibration.RadialDistortion;
import com.irurueta.ar.calibration.RadialDistortionException;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.List;

/**
 * This class defines an LMSE (the Least Mean Square Error) estimator of radial
 * distortion.
 * Equations to determine a RadialDistortion instance for a single point are
 * linear dependent, for that reason, at least 2 points are required for the
 * estimation.
 * Even though x and y equations are linear dependent, both equations are taken
 * into account in case that sampled data contains errors, so that an LMSE error
 * can be obtained.
 */
public class LMSERadialDistortionEstimator extends RadialDistortionEstimator {
    /**
     * Indicates if by default an LMSE (the Least Mean Square Error) solution is
     * allowed if more correspondences than the minimum are provided.
     */
    public static final boolean DEFAULT_ALLOW_LMSE_SOLUTION = false;

    /**
     * Indicates if an LMSE (the Least Mean Square Error) solution is allowed if
     * more correspondences than the minimum are provided. If false, the
     * exceeding correspondences will be ignored and only the 6 first
     * correspondences will be used.
     */
    private boolean allowLMSESolution;

    /**
     * Constructor.
     */
    public LMSERadialDistortionEstimator() {
        super();
        allowLMSESolution = DEFAULT_ALLOW_LMSE_SOLUTION;
    }

    /**
     * Constructor with listener.
     *
     * @param listener listener to be notified of events such as when estimation
     *                 starts, ends or estimation progress changes.
     */
    public LMSERadialDistortionEstimator(final RadialDistortionEstimatorListener listener) {
        super(listener);
        allowLMSESolution = DEFAULT_ALLOW_LMSE_SOLUTION;
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public LMSERadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints) {
        super(distortedPoints, undistortedPoints);
        allowLMSESolution = DEFAULT_ALLOW_LMSE_SOLUTION;
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param listener          listener to be notified of events such as when estimation
     *                          starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */

    public LMSERadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                         final RadialDistortionEstimatorListener listener) {
        super(distortedPoints, undistortedPoints, listener);
        allowLMSESolution = DEFAULT_ALLOW_LMSE_SOLUTION;
    }

    /**
     * Constructor with distortion center.
     *
     * @param distortionCenter Distortion center. This is usually equal to the
     *                         principal point of an estimated camera. If not set it is assumed to be at
     *                         the origin of coordinates (0,0).
     */
    public LMSERadialDistortionEstimator(final Point2D distortionCenter) {
        super(distortionCenter);
    }

    /**
     * Constructor with listener and distortion center.
     *
     * @param distortionCenter Distortion center. This is usually equal to the
     *                         principal point of an estimated camera. If not set it is assumed to be at
     *                         the origin of coordinates (0,0).
     * @param listener         listener to be notified of events such as when estimation
     *                         starts, ends or estimation progress changes.
     */
    public LMSERadialDistortionEstimator(
            final Point2D distortionCenter, final RadialDistortionEstimatorListener listener) {
        super(distortionCenter, listener);
    }

    /**
     * Constructor with points and distortion center.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public LMSERadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                         final Point2D distortionCenter) {
        super(distortedPoints, undistortedPoints, distortionCenter);
    }

    /**
     * Constructor.
     *
     * @param distortedPoints   list of distorted points. Distorted points are
     *                          obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param distortionCenter  Distortion center. This is usually equal to the
     *                          principal point of an estimated camera. If not set it is assumed to be at
     *                          the origin of coordinates (0,0).
     * @param listener          listener to be notified of events such as when estimation
     *                          starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if provided lists of points don't have
     *                                  the same size.
     */
    public LMSERadialDistortionEstimator(
            final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints, final Point2D distortionCenter,
            final RadialDistortionEstimatorListener listener) {
        super(distortedPoints, undistortedPoints, distortionCenter, listener);
    }

    /**
     * Indicates if an LMSE (the Least Mean Square Error) solution is allowed if
     * more correspondences than the minimum are provided. If false, the
     * exceeding correspondences will be ignored and only the 6 first
     * correspondences will be used.
     *
     * @return true if LMSE solution is allowed, false otherwise.
     */
    public boolean isLMSESolutionAllowed() {
        return allowLMSESolution;
    }

    /**
     * Specifies if an LMSE (the Least Mean Square Error) solution is allowed if
     * more correspondences than the minimum are provided. If false, the
     * exceeding correspondences will be ignored and only the 6 first
     * correspondences will be used.
     *
     * @param allowed true if LMSE solution is allowed, false otherwise.
     * @throws LockedException if estimator is locked.
     */
    public void setLMSESolutionAllowed(final boolean allowed) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        allowLMSESolution = allowed;
    }

    /**
     * Estimates a radial distortion.
     *
     * @return estimated radial distortion.
     * @throws LockedException                    if estimator is loked.
     * @throws NotReadyException                  if input has not yet been provided.
     * @throws RadialDistortionEstimatorException if an error occurs during
     *                                            estimation, usually because input data is not valid.
     */
    @Override
    public RadialDistortion estimate() throws LockedException, NotReadyException, RadialDistortionEstimatorException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (!isReady()) {
            throw new NotReadyException();
        }

        try {
            locked = true;
            if (listener != null) {
                listener.onEstimateStart(this);
            }

            final var nPoints = distortedPoints.size();

            int numRows;
            if (isLMSESolutionAllowed()) {
                // initialize new matrix having two rows per point
                numRows = 2 * nPoints;
            } else {
                // when LMSE is not allowed, restrict matrix to two rows (minimum
                // value required for a solution)
                numRows = 2 * getMinNumberOfMatchedPoints();
            }

            final var aMatrix = new Matrix(numRows, numKParams);
            final var b = new double[numRows];

            final var equations = new RadialDistortionEquations(this, aMatrix, b);
            final var iteratorDistorted = distortedPoints.iterator();
            final var iteratorUndistorted = undistortedPoints.iterator();

            var counter = 0;
            while (iteratorDistorted.hasNext() && iteratorUndistorted.hasNext()) {
                equations.fill(iteratorDistorted.next(), iteratorUndistorted.next(), counter);

                counter++;

                if (!isLMSESolutionAllowed() && (counter >= getMinNumberOfMatchedPoints())) {
                    break;
                }
            }

            final var distortion = equations.solve();

            if (listener != null) {
                listener.onEstimateEnd(this);
            }

            return distortion;
        } catch (final AlgebraException | RadialDistortionException e) {
            throw new RadialDistortionEstimatorException(e);
        } finally {
            locked = false;
        }
    }

    /**
     * Returns type of radial distortion estimator.
     *
     * @return type of radial distortion estimator.
     */
    @Override
    public RadialDistortionEstimatorType getType() {
        return RadialDistortionEstimatorType.LMSE_RADIAL_DISTORTION_ESTIMATOR;
    }
}
