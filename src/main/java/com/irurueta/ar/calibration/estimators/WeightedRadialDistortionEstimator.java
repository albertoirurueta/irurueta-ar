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
import com.irurueta.numerical.robust.WeightSelection;
import com.irurueta.sorting.SortingException;

import java.util.List;

/**
 * This class implements a radial distortion estimator using a weighted 
 * algorithm and correspondences.
 * Weights can be used so that correspondences assumed to have a better quality
 * are considered to be more relevant.
 */
public class WeightedRadialDistortionEstimator extends RadialDistortionEstimator {
    /**
     * Default number of points (i.e. correspondences) to be weighted and taken
     * into account.
     */
    public static final int DEFAULT_MAX_POINTS = 50;
    
    /**
     * Indicates if weights are sorted by default so that largest weighted
     * correspondences are used first.
     */
    public static final boolean DEFAULT_SORT_WEIGHTS = true;
    
    /**
     * Maximum number of points (i.e. correspondences) to be weighted and taken
     * into account.
     */
    private int maxPoints;
    
    /**
     * Indicates if weights are sorted by default so that largest weighted
     * correspondences are used first.
     */
    private boolean sortWeights;
    
    /**
     * Array containing weights for all point correspondences.
     */
    private double[] weights;
    
    /**
     * Constructor.
     */
    public WeightedRadialDistortionEstimator() {
        super();
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }
    
    /**
     * Constructor with listener.
     * @param listener listener to be notified of events such as when estimation
     * starts, ends or estimation progress changes.
     */
    public WeightedRadialDistortionEstimator(final RadialDistortionEstimatorListener listener) {
        super(listener);
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }
    
    /**
     * Constructor.
     * @param distortedPoints list of distorted points. Distorted points are
     * obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param weights array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @throws IllegalArgumentException if provided lists of points don't have 
     * the same size or their size is smaller than 
     * MIN_NUMBER_OF_POINT_CORRESPONDENCES.
     */
    public WeightedRadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                             final double[] weights) {
        super();
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, weights);
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }
   
    /**
     * Constructor.
     * @param distortedPoints list of distorted points. Distorted points are
     * obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param weights array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @param listener listener to be notified of events such as when estimation
     * starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if provided lists of points don't have 
     * the same size or their size is smaller than
     * MIN_NUMBER_OF_POINT_CORRESPONDENCES.
     */
    
    public WeightedRadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                             final double[] weights, final RadialDistortionEstimatorListener listener) {
        super(listener);
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, weights);
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }

    /**
     * Constructor with distortion center.
     * @param distortionCenter Distortion center. This is usually equal to the 
     * principal point of an estimated camera. If not set it is assumed to be at
     * the origin of coordinates (0,0).
     */
    public WeightedRadialDistortionEstimator(final Point2D distortionCenter) {
        super(distortionCenter);
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }
    
    /**
     * Constructor with listener and distortion center.
     * @param distortionCenter Distortion center. This is usually equal to the 
     * principal point of an estimated camera. If not set it is assumed to be at
     * the origin of coordinates (0,0).
     * @param listener listener to be notified of events such as when estimation
     * starts, ends or estimation progress changes.
     */
    public WeightedRadialDistortionEstimator(final Point2D distortionCenter,
                                             final RadialDistortionEstimatorListener listener) {
        super(distortionCenter, listener);
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }
    
    /**
     * Constructor with points and distortion center.
     * @param distortedPoints list of distorted points. Distorted points are
     * obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param weights array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @param distortionCenter Distortion center. This is usually equal to the 
     * principal point of an estimated camera. If not set it is assumed to be at
     * the origin of coordinates (0,0).
     * @throws IllegalArgumentException if provided lists of points don't have 
     * the same size or their size is smaller than 
     * MIN_NUMBER_OF_POINT_CORRESPONDENCES.
     */
    public WeightedRadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                             final double[] weights, final Point2D distortionCenter) {
        super(distortionCenter);
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, weights);
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }
   
    /**
     * Constructor.
     * @param distortedPoints list of distorted points. Distorted points are
     * obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param weights array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @param distortionCenter Distortion center. This is usually equal to the 
     * principal point of an estimated camera. If not set it is assumed to be at
     * the origin of coordinates (0,0).
     * @param listener listener to be notified of events such as when estimation
     * starts, ends or estimation progress changes.
     * @throws IllegalArgumentException if provided lists of points don't have 
     * the same size or their size is smaller than
     * MIN_NUMBER_OF_POINT_CORRESPONDENCES.
     */ 
    public WeightedRadialDistortionEstimator(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                             final double[] weights, final Point2D distortionCenter,
                                             final RadialDistortionEstimatorListener listener) {
        super(distortionCenter, listener);
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, weights);
        maxPoints = DEFAULT_MAX_POINTS;
        sortWeights = DEFAULT_SORT_WEIGHTS;
    }
    
    /**
     * Sets lists of corresponding distorted and undistorted points.
     * @param distortedPoints list of distorted points. Distorted points are
     * obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param newWeights array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @throws LockedException if estimator is locked.
     * @throws IllegalArgumentException if any of the lists or arrays are null 
     * or if provided lists of points don't have the same size and enough points 
     * or if the length of the newWeights array is not equal to the number of point 
     * correspondences.
     */
    public void setPointsAndWeights(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                    final double[] newWeights) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        
        internalSetPointsAndWeights(distortedPoints, undistortedPoints, newWeights);
    }       
    
    /**
     * Indicates if lists of corresponding distorted and undistorted points are
     * valid.
     * Lists are considered valid if they have the same number of points and
     * both have more than the required minimum of correspondences (which is 2).
     * @param distortedPoints list of distorted points. Distorted points are
     * obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param newWeights array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @return true if lists of points are valid, false otherwise.
     */
    public boolean areValidPointsAndWeights(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                            final double[] newWeights) {
        if (distortedPoints == null || undistortedPoints == null || newWeights == null) {
            return false;
        }
        
        return distortedPoints.size() == undistortedPoints.size() && distortedPoints.size() == newWeights.length
                && distortedPoints.size() >= getMinNumberOfMatchedPoints();
    }    
    
    /**
     * Returns array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @return array containing weights for each correspondence.
     */
    public double[] getWeights() {
        return weights;
    }
    
    /**
     * Returns boolean indicating whether weights have been provided and are
     * available for retrieval.
     * @return true if weights are available, false otherwise.
     */
    public boolean areWeightsAvailable() {
        return weights != null;
    }    
    
    /**
     * Returns maximum number of points (i.e. correspondences) to be weighted 
     * and taken into account.
     * @return maximum number of points to be weighted.
     */
    public int getMaxPoints() {
        return maxPoints;
    }
    
    /**
     * Sets maximum number of points (i.e. correspondences) to be weighted and
     * taken into account.
     * @param maxPoints maximum number of points to be weighted.
     * @throws IllegalArgumentException if provided value is less than the 
     * minimum allowed number of point correspondences.
     * @throws LockedException if this instance is locked.
     */
    public void setMaxPoints(final int maxPoints) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        if (maxPoints < getMinNumberOfMatchedPoints()) {
            throw new IllegalArgumentException();
        }
        
        this.maxPoints = maxPoints;
    }
    
    /**
     * Indicates if weights are sorted by so that largest weighted
     * correspondences are used first.
     * @return true if weights are sorted, false otherwise.
     */
    public boolean isSortWeightsEnabled() {
        return sortWeights;
    }
    
    /**
     * Specifies whether weights are sorted by so that largest weighted
     * correspondences are used first.
     * @param newSortWeights true if weights are sorted, false otherwise.
     * @throws LockedException if this instance is locked.
     */
    public void setSortWeightsEnabled(final boolean newSortWeights) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        
        this.sortWeights = newSortWeights;
    }
    
    /**
     * Indicates if this estimator is ready to start the estimation.
     * Estimator will be ready once both lists and weights are available.
     * @return true if estimator is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return arePointsAvailable() && areWeightsAvailable();
    }    
    
    /**
     * Estimates a radial distortion.
     * @return estimated radial distortion.
     * @throws LockedException if estimator is locked.
     * @throws NotReadyException if input has not yet been provided.
     * @throws RadialDistortionEstimatorException if an error occurs during
     * estimation, usually because input data is not valid.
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
            
            final var selection = WeightSelection.selectWeights(weights, sortWeights, maxPoints);
            final var selected = selection.getSelected();
            
            final var nPoints = distortedPoints.size();
            
            final var aMatrix = new Matrix(2 * nPoints, numKParams);
            final var b = new double[2 * nPoints];
            
            final var equations = new RadialDistortionEquations(this, aMatrix, b);
            final var iteratorDistorted = distortedPoints.iterator();
            final var iteratorUndistorted = undistortedPoints.iterator();

            var index = 0;
            var counter = 0;
            while (iteratorDistorted.hasNext() && iteratorUndistorted.hasNext()) {
                final var distorted = iteratorDistorted.next();
                final var undistorted = iteratorUndistorted.next();

                if (selected[index]) {
                    equations.fillWeighted(distorted, undistorted, counter, weights[index]);

                    counter++;
                }

                index++;
            }

            final var distortion = equations.solve();

            if (listener != null) {
                listener.onEstimateEnd(this);
            }
            
            return distortion;
        } catch (final AlgebraException | SortingException | RadialDistortionException e) {
            throw new RadialDistortionEstimatorException(e);
        } finally {
            locked = false;
        }
    }    
    
    /**
     * Returns type of radial distortion estimator.
     * @return type of radial distortion estimator.
     */    
    @Override
    public RadialDistortionEstimatorType getType() {
        return RadialDistortionEstimatorType.WEIGHTED_RADIAL_DISTORTION_ESTIMATOR;
    }  
            
    /**
     * Internal method to set list of corresponding points (it does not check
     * if estimator is locked).
     * @param distortedPoints list of distorted points. Distorted points are
     * obtained after radial distortion is applied to an undistorted point.
     * @param undistortedPoints list of undistorted points.
     * @param newWeights array containing a weight amount for each correspondence.
     * The larger the value of a weight, the most significant the
     * correspondence will be.
     * @throws IllegalArgumentException if any of the lists or arrays are null 
     * or if provided lists of points don't have the same size and enough points 
     * or if the length of the newWeights array is not equal to the number of point 
     * correspondences.
     */
    private void internalSetPointsAndWeights(final List<Point2D> distortedPoints, final List<Point2D> undistortedPoints,
                                             final double[] newWeights) {
        
        if (distortedPoints == null || undistortedPoints == null || newWeights == null) {
            throw new IllegalArgumentException();
        }
        
        if (!areValidPointsAndWeights(distortedPoints, undistortedPoints, newWeights)) {
            throw new IllegalArgumentException();
        }
        
        this.distortedPoints = distortedPoints;
        this.undistortedPoints = undistortedPoints;
        this.weights = newWeights;
    }        
}
