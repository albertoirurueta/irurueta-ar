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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.algebra.WrongSizeException;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.ar.epipolar.InvalidFundamentalMatrixException;
import com.irurueta.ar.epipolar.InvalidPairOfCamerasException;
import com.irurueta.geometry.*;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.GaussianRandomizer;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.util.ArrayList;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;

/**
 * Tests for {@link PROSACFundamentalMatrixRobustEstimator}.
 */
@ExtendWith(MockitoExtension.class)
class PROSACFundamentalMatrixRobustEstimatorTest {

    /** Points required by the affine algorithm. */
    private static final int MIN_REQUIRED_POINTS_AFFINE = 4;

    /** Points required by the seven points algorithm. */
    private static final int MIN_REQUIRED_POINTS_7 = 7;

    /** Points required by the eight points algorithm. */
    private static final int MIN_REQUIRED_POINTS_8 = 8;

    /** Minimum number of random points of a scene. */
    private static final int MIN_POINTS = 100;

    /** Maximum number of random points of a scene. */
    private static final int MAX_POINTS = 500;

    /** Tolerance of the estimated geometry. */
    private static final double ABSOLUTE_ERROR = 5e-6;

    /** Larger tolerance of the epipoles. */
    private static final double LARGE_ABSOLUTE_ERROR = 1e-5;

    /** Minimum value of random coordinates. */
    private static final double MIN_RANDOM_VALUE = -100.0;

    /** Maximum value of random coordinates. */
    private static final double MAX_RANDOM_VALUE = -50.0;

    /** Minimum random focal length. */
    private static final double MIN_FOCAL_LENGTH = 110.0;

    /** Maximum random focal length. */
    private static final double MAX_FOCAL_LENGTH = 130.0;

    /** Minimum random skewness. */
    private static final double MIN_SKEWNESS = -0.001;

    /** Maximum random skewness. */
    private static final double MAX_SKEWNESS = 0.001;

    /** Minimum random principal point coordinate. */
    private static final double MIN_PRINCIPAL_POINT = 90.0;

    /** Maximum random principal point coordinate. */
    private static final double MAX_PRINCIPAL_POINT = 100.0;

    /** Minimum random rotation angle in degrees. */
    private static final double MIN_ANGLE_DEGREES = 10.0;

    /** Maximum random rotation angle in degrees. */
    private static final double MAX_ANGLE_DEGREES = 15.0;

    /** Minimum random separation between cameras. */
    private static final double MIN_CAMERA_SEPARATION = 130.0;

    /** Maximum random separation between cameras. */
    private static final double MAX_CAMERA_SEPARATION = 150.0;

    /** Maximum number of attempts of randomized tests. */
    private static final int TIMES = 100;

    /** Percentage of outliers. */
    private static final int PERCENTAGE_OUTLIERS = 20;

    /** Standard deviation of the error of outliers. */
    private static final double STD_ERROR = 10.0;

    /** Threshold used to determine inliers. */
    private static final double THRESHOLD = 1e-6;

    /** Upper bound, exclusive, of random percentages. */
    private static final int MAX_PERCENTAGE = 100;

    /** Percentage of outliers of the seeded test. */
    private static final int SEED_PERCENTAGE_OUTLIERS = 30;

    /** Quality score of the corrupted points of the seeded test. */
    private static final double OUTLIER_QUALITY_SCORE = 0.1;

    /** Seed of the random generator of the estimator. */
    private static final long SEED = 1234L;

    /** Valid value set as threshold. */
    private static final double NEW_THRESHOLD = 0.5;

    /** Valid value set as confidence. */
    private static final double NEW_CONFIDENCE = 0.5;

    /** Valid value set as progress delta. */
    private static final float NEW_PROGRESS_DELTA = 0.5f;

    /** Valid value set as maximum number of iterations. */
    private static final int NEW_MAX_ITERATIONS = 10;

    /** Listener notified by the estimators under test. */
    @Mock
    private FundamentalMatrixRobustEstimatorListener listener;

    /**
     * Checks that the constructor without arguments sets default values.
     */
    @Test
    void constructor_whenNoArguments_returnsDefaultValues() {
        // test constructor without arguments
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertNull(estimator.getQualityScores());
    }

    /**
     * Checks that the constructor with a listener sets it and keeps defaults.
     */
    @Test
    void constructor_whenListener_setsListener() {
        // test constructor with listener
        final var estimator = new PROSACFundamentalMatrixRobustEstimator(listener);

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertNull(estimator.getQualityScores());
    }

    /**
     * Checks that the constructor with points sets them and keeps defaults.
     */
    @Test
    void constructor_whenPoints_setsPoints() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);

        // test constructor with left and right points
        final var estimator = new PROSACFundamentalMatrixRobustEstimator(leftPoints, rightPoints);

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertNull(estimator.getQualityScores());
    }

    /**
     * Checks that the constructor rejects empty points.
     */
    @Test
    void constructor_whenEmptyPoints_throwsIllegalArgumentException() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var emptyPoints = new ArrayList<Point2D>();

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyPoints, rightPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(leftPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyPoints, emptyPoints));
    }

    /**
     * Checks that the constructor with points and listener sets them.
     */
    @Test
    void constructor_whenPointsAndListener_setsPointsAndListener() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);

        // test constructor with left and right points and listener
        final var estimator = new PROSACFundamentalMatrixRobustEstimator(leftPoints, rightPoints, listener);

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertNull(estimator.getQualityScores());
    }

    /**
     * Checks that the constructor with a listener rejects empty points.
     */
    @Test
    void constructor_whenEmptyPointsAndListener_throwsIllegalArgumentException() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var emptyPoints = new ArrayList<Point2D>();

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyPoints, rightPoints, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(leftPoints, emptyPoints, listener));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyPoints, emptyPoints, listener));
    }

    /**
     * Checks that the constructor with quality scores sets them.
     */
    @Test
    void constructor_whenQualityScores_setsQualityScores() {
        final var qualityScores = new double[MIN_REQUIRED_POINTS_7];

        // test constructor with quality scores
        final var estimator = new PROSACFundamentalMatrixRobustEstimator(qualityScores);

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertSame(estimator.getQualityScores(), qualityScores);
    }

    /**
     * Checks that the constructor rejects empty quality scores.
     */
    @Test
    void constructor_whenEmptyQualityScores_throwsIllegalArgumentException() {
        final var emptyScores = new double[0];

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores));
    }

    /**
     * Checks that the constructor with quality scores and listener sets them.
     */
    @Test
    void constructor_whenQualityScoresAndListener_setsQualityScoresAndListener() {
        final var qualityScores = new double[MIN_REQUIRED_POINTS_7];

        // test constructor with listener
        final var estimator = new PROSACFundamentalMatrixRobustEstimator(qualityScores, listener);

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertFalse(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks that the constructor with a listener rejects empty quality scores.
     */
    @Test
    void constructor_whenEmptyQualityScoresAndListener_throwsIllegalArgumentException() {
        final var emptyScores = new double[0];

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores, listener));
    }

    /**
     * Checks that the constructor with quality scores and points sets them.
     */
    @Test
    void constructor_whenQualityScoresAndPoints_setsQualityScoresAndPoints() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var qualityScores = new double[MIN_REQUIRED_POINTS_7];

        // test constructor with left and right points and quality scores
        final var estimator = new PROSACFundamentalMatrixRobustEstimator(qualityScores, leftPoints, rightPoints);

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertTrue(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks that the constructor rejects empty quality scores or points.
     */
    @Test
    void constructor_whenEmptyQualityScoresOrPoints_throwsIllegalArgumentException() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyScores = new double[0];

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores, leftPoints, rightPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores, emptyPoints, rightPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores, leftPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class,
                () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores, emptyPoints, emptyPoints));
    }

    /**
     * Checks that the constructor with quality scores, points and listener sets them.
     */
    @Test
    void constructor_whenQualityScoresPointsAndListener_setsAllValues() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var qualityScores = new double[MIN_REQUIRED_POINTS_7];

        // test constructor with left and right points, listener and quality
        // scores
        final var estimator = new PROSACFundamentalMatrixRobustEstimator(qualityScores, leftPoints, rightPoints,
                listener);

        // check correctness
        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
        assertEquals(RobustEstimatorMethod.PROSAC, estimator.getMethod());
        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
        assertFalse(estimator.isLocked());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
        assertNull(estimator.getInliersData());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
        assertNull(estimator.getCovariance());
        assertTrue(estimator.isReady());
        assertFalse(estimator.isComputeAndKeepInliersEnabled());
        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks that the constructor with a listener rejects empty quality scores or points.
     */
    @Test
    void constructor_whenEmptyQualityScoresOrPointsAndListener_throwsIllegalArgumentException() {
        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var emptyPoints = new ArrayList<Point2D>();
        final var emptyScores = new double[0];

        // Force IllegalArgumentException
        assertThrows(IllegalArgumentException.class, () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores,
                leftPoints, rightPoints, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores,
                emptyPoints, rightPoints, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores,
                leftPoints, emptyPoints, listener));
        assertThrows(IllegalArgumentException.class, () -> new PROSACFundamentalMatrixRobustEstimator(emptyScores,
                emptyPoints, emptyPoints, listener));
    }

    /**
     * Checks the default non-robust method.
     */
    @Test
    void getNonRobustFundamentalMatrixEstimatorMethod_whenDefault_returnsSevenPoints() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(MIN_REQUIRED_POINTS_7, estimator.getMinRequiredPoints());
    }

    /**
     * Checks that the non-robust method is set.
     */
    @Test
    void setNonRobustFundamentalMatrixEstimatorMethod_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setNonRobustFundamentalMatrixEstimatorMethod(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM);

        assertEquals(FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM,
                estimator.getNonRobustFundamentalMatrixEstimatorMethod());
        assertEquals(MIN_REQUIRED_POINTS_8, estimator.getMinRequiredPoints());
    }

    /**
     * Checks the default threshold.
     */
    @Test
    void getThreshold_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertEquals(PROSACFundamentalMatrixRobustEstimator.DEFAULT_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that a valid threshold is set.
     */
    @Test
    void setThreshold_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setThreshold(NEW_THRESHOLD);

        assertEquals(NEW_THRESHOLD, estimator.getThreshold(), 0.0);
    }

    /**
     * Checks that a zero threshold is rejected.
     */
    @Test
    void setThreshold_whenZero_throwsIllegalArgumentException() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setThreshold(0.0));
    }

    /**
     * Checks that there are no points by default and the estimator is not ready.
     */
    @Test
    void getPoints_whenDefault_returnsNull() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertNull(estimator.getLeftPoints());
        assertNull(estimator.getRightPoints());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that points are set, without making the estimator ready.
     */
    @Test
    void setPoints_whenValid_updatesPoints() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        estimator.setPoints(leftPoints, rightPoints);

        assertSame(leftPoints, estimator.getLeftPoints());
        assertSame(rightPoints, estimator.getRightPoints());
        assertFalse(estimator.isReady());
    }

    /**
     * Checks that the estimator is ready with points and quality scores.
     */
    @Test
    void isReady_whenPointsAndQualityScoresAreSet_returnsTrue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        estimator.setPoints(leftPoints, rightPoints);
        final var qualityScores = new double[MIN_REQUIRED_POINTS_7];
        estimator.setQualityScores(qualityScores);

        assertTrue(estimator.isReady());
    }

    /**
     * Checks that empty points are rejected.
     */
    @Test
    void setPoints_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        final var leftPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var rightPoints = createPoints(MIN_REQUIRED_POINTS_7);
        final var emptyPoints = new ArrayList<Point2D>();

        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, rightPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(leftPoints, emptyPoints));
        assertThrows(IllegalArgumentException.class, () -> estimator.setPoints(emptyPoints, emptyPoints));
    }

    /**
     * Checks that there is no listener by default.
     */
    @Test
    void getListener_whenDefault_returnsNull() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertNull(estimator.getListener());
        assertFalse(estimator.isListenerAvailable());
    }

    /**
     * Checks that the listener is set.
     */
    @Test
    void setListener_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setListener(listener);

        assertSame(listener, estimator.getListener());
        assertTrue(estimator.isListenerAvailable());
    }

    /**
     * Checks the default progress delta.
     */
    @Test
    void getProgressDelta_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that a valid progress delta is set.
     */
    @Test
    void setProgressDelta_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setProgressDelta(NEW_PROGRESS_DELTA);

        assertEquals(NEW_PROGRESS_DELTA, estimator.getProgressDelta(), 0.0);
    }

    /**
     * Checks that an invalid progress delta is rejected.
     */
    @Test
    void setProgressDelta_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(-1.0f));
        assertThrows(IllegalArgumentException.class, () -> estimator.setProgressDelta(2.0f));
    }

    /**
     * Checks the default confidence.
     */
    @Test
    void getConfidence_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that a valid confidence is set.
     */
    @Test
    void setConfidence_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setConfidence(NEW_CONFIDENCE);

        assertEquals(NEW_CONFIDENCE, estimator.getConfidence(), 0.0);
    }

    /**
     * Checks that an invalid confidence is rejected.
     */
    @Test
    void setConfidence_whenOutOfRange_throwsIllegalArgumentException() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(-1.0));
        assertThrows(IllegalArgumentException.class, () -> estimator.setConfidence(2.0));
    }

    /**
     * Checks the default maximum number of iterations.
     */
    @Test
    void getMaxIterations_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that a valid maximum number of iterations is set.
     */
    @Test
    void setMaxIterations_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setMaxIterations(NEW_MAX_ITERATIONS);

        assertEquals(NEW_MAX_ITERATIONS, estimator.getMaxIterations());
    }

    /**
     * Checks that an invalid maximum number of iterations is rejected.
     */
    @Test
    void setMaxIterations_whenZero_throwsIllegalArgumentException() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertThrows(IllegalArgumentException.class, () -> estimator.setMaxIterations(0));
    }

    /**
     * Checks that there is no seed by default.
     */
    @Test
    void getSeed_whenDefault_returnsNull() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertNull(estimator.getSeed());
    }

    /**
     * Checks that the seed is set.
     */
    @Test
    void setSeed_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setSeed(SEED);

        assertEquals(SEED, estimator.getSeed());
    }

    /**
     * Checks that the seed can be removed.
     */
    @Test
    void setSeed_whenNull_clearsValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setSeed(SEED);
        estimator.setSeed(null);

        assertNull(estimator.getSeed());
    }

    /**
     * Checks that two estimations with the same seed give the same matrix.
     */
    @Test
    void estimate_whenSameSeed_returnsSameResult()
            throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {
        final var randomizer = new UniformRandomizer();
        final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);

        // two cameras
        final var rotation = new MatrixRotation3D(Math.toRadians(12.0), Math.toRadians(11.0),
                Math.toRadians(13.0));
        final var intrinsic1 = new PinholeCameraIntrinsicParameters(120.0, 118.0, 95.0, 96.0, 0.0);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(122.0, 119.0, 94.0, 97.0, 0.0);
        final var center1 = new InhomogeneousPoint3D(-75.0, -70.0, -80.0);
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + 140.0, center1.getInhomY() + 140.0,
                center1.getInhomZ() + 140.0);
        final var camera1 = new PinholeCamera(intrinsic1, new MatrixRotation3D(0.0, 0.0, 0.0), center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation, center2);

        final var nPoints = 300;
        final var points3D = new ArrayList<Point3D>();
        for (var i = 0; i < nPoints; i++) {
            points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
        }

        final var leftPoints = camera1.project(points3D);
        final var rightPoints = camera2.project(points3D);

        // add outliers
        final var outlier = new boolean[nPoints];
        final var leftPointsWithError = new ArrayList<Point2D>();
        final var rightPointsWithError = new ArrayList<Point2D>();
        for (var i = 0; i < nPoints; i++) {
            final var leftPoint = leftPoints.get(i);
            final var rightPoint = rightPoints.get(i);
            if (randomizer.nextInt(0, MAX_PERCENTAGE) < SEED_PERCENTAGE_OUTLIERS) {
                outlier[i] = true;
                leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorRandomizer.nextDouble(),
                        leftPoint.getInhomY() + errorRandomizer.nextDouble(), 1.0));
                rightPointsWithError.add(new HomogeneousPoint2D(
                        rightPoint.getInhomX() + errorRandomizer.nextDouble(),
                        rightPoint.getInhomY() + errorRandomizer.nextDouble(), 1.0));
            } else {
                leftPointsWithError.add(leftPoint);
                rightPointsWithError.add(rightPoint);
            }
        }

        final var qualityScores = new double[nPoints];
        for (var i = 0; i < nPoints; i++) {
            // distinct scores, with lower scores for corrupted points
            qualityScores[i] = (outlier[i] ? OUTLIER_QUALITY_SCORE : 1.0) + 1e-6 * i;
        }

        // estimate twice with the same seed
        final var estimator1 = new PROSACFundamentalMatrixRobustEstimator(qualityScores, leftPointsWithError,
                rightPointsWithError);
        estimator1.setThreshold(THRESHOLD);
        estimator1.setResultRefined(false);
        estimator1.setSeed(SEED);
        assertEquals(SEED, estimator1.getSeed());

        final var estimator2 = new PROSACFundamentalMatrixRobustEstimator(qualityScores, leftPointsWithError,
                rightPointsWithError);
        estimator2.setThreshold(THRESHOLD);
        estimator2.setResultRefined(false);
        estimator2.setSeed(SEED);

        final var fundMatrix1 = estimator1.estimate();
        final var fundMatrix2 = estimator2.estimate();

        // both results must be exactly equal
        assertArrayEquals(fundMatrix1.getInternalMatrix().getBuffer(), fundMatrix2.getInternalMatrix().getBuffer(),
                0.0);
    }

    /**
     * Checks the default result refinement flag.
     */
    @Test
    void isResultRefined_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
    }

    /**
     * Checks that the result refinement flag is set.
     */
    @Test
    void setResultRefined_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setResultRefined(!FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT);

        assertEquals(!FundamentalMatrixRobustEstimator.DEFAULT_REFINE_RESULT, estimator.isResultRefined());
    }

    /**
     * Checks the default covariance keeping flag.
     */
    @Test
    void isCovarianceKept_whenDefault_returnsDefaultValue() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertEquals(FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
    }

    /**
     * Checks that the covariance keeping flag is set.
     */
    @Test
    void setCovarianceKept_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setCovarianceKept(!FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE);

        assertEquals(!FundamentalMatrixRobustEstimator.DEFAULT_KEEP_COVARIANCE, estimator.isCovarianceKept());
    }

    /**
     * Checks that there are no quality scores by default.
     */
    @Test
    void getQualityScores_whenDefault_returnsNull() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertNull(estimator.getQualityScores());
    }

    /**
     * Checks that the quality scores are set.
     */
    @Test
    void setQualityScores_whenValid_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        final var qualityScores = new double[MIN_REQUIRED_POINTS_7];
        estimator.setQualityScores(qualityScores);

        assertSame(qualityScores, estimator.getQualityScores());
    }

    /**
     * Checks that empty quality scores are rejected.
     */
    @Test
    void setQualityScores_whenEmpty_throwsIllegalArgumentException() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        final var emptyScores = new double[0];

        assertThrows(IllegalArgumentException.class, () -> estimator.setQualityScores(emptyScores));
    }

    /**
     * Checks that inliers are not kept by default.
     */
    @Test
    void isComputeAndKeepInliersEnabled_whenDefault_returnsFalse() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertFalse(estimator.isComputeAndKeepInliersEnabled());
    }

    /**
     * Checks that keeping inliers can be enabled.
     */
    @Test
    void setComputeAndKeepInliersEnabled_whenTrue_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setComputeAndKeepInliersEnabled(true);

        assertTrue(estimator.isComputeAndKeepInliersEnabled());
    }

    /**
     * Checks that residuals are not kept by default.
     */
    @Test
    void isComputeAndKeepResidualsEnabled_whenDefault_returnsFalse() {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        assertFalse(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Checks that keeping residuals can be enabled.
     */
    @Test
    void setComputeAndKeepResidualsEnabled_whenTrue_updatesValue() throws LockedException {
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();

        estimator.setComputeAndKeepResidualsEnabled(true);

        assertTrue(estimator.isComputeAndKeepResidualsEnabled());
    }

    /**
     * Estimates the fundamental matrix with the seven points algorithm with refinement, checking the listener
     * notifications.
     */
    @Test
    void estimate_whenSevenPointsWithRefinement_returnsFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {
        stubListenerToCheckLocked();
        final double leftEpipoleError;
        final double rightEpipoleError;

        // randomly create two pinhole cameras
        final var randomizer = new UniformRandomizer();
        final var alphaEuler1 = 0.0;
        final var betaEuler1 = 0.0;
        final var gammaEuler1 = 0.0;
        final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

        final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

        final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

        final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

        // generate a random list of 3D points
        final var points3D = new ArrayList<Point3D>();
        for (var i = 0; i < nPoints; i++) {
            points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
        }

        // project 3D points with both cameras
        final var leftPoints = camera1.project(points3D);
        final var rightPoints = camera2.project(points3D);

        // add outliers
        final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
        final var qualityScores = new double[nPoints];
        final var leftPointsWithError = new ArrayList<Point2D>();
        var pos = 0;
        for (final var leftPoint : leftPoints) {
            if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                // outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorX,
                        leftPoint.getInhomY() + errorY, 1.0));

                qualityScores[pos] = 1.0 / (1.0 + error);
            } else {
                // inlier
                leftPointsWithError.add(leftPoint);
                qualityScores[pos] = 1.0;
            }
            pos++;
        }

        final var rightPointsWithError = new ArrayList<Point2D>();
        pos = 0;
        for (final var rightPoint : rightPoints) {
            if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                // outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                rightPointsWithError.add(new HomogeneousPoint2D(rightPoint.getInhomX() + errorX,
                        rightPoint.getInhomY() + errorY, 1.0));
                qualityScores[pos] += 1.0 / (1.0 + error);
            } else {
                // inlier
                rightPointsWithError.add(rightPoint);
                qualityScores[pos] += 1.0;
            }
            pos++;
        }

        // estimate fundamental matrix
        var estimator = new PROSACFundamentalMatrixRobustEstimator(qualityScores, leftPointsWithError,
                rightPointsWithError, listener);
        estimator.setThreshold(THRESHOLD);
        estimator.setComputeAndKeepInliersEnabled(true);
        estimator.setComputeAndKeepResidualsEnabled(true);
        estimator.setResultRefined(true);
        estimator.setCovarianceKept(true);

        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getCovariance());

        verifyNoInteractions(listener);

        final var fundMatrix = estimator.estimate();
        assertEquals(MIN_REQUIRED_POINTS_7, estimator.getMinRequiredPoints());
        assertNotNull(estimator.getInliersData());
        assertNotNull(estimator.getInliersData().getInliers());
        assertNotNull(estimator.getInliersData().getResiduals());
        assertTrue(estimator.getInliersData().getNumInliers() > 0);
        assertNotNull(estimator.getCovariance());

        // check correctness
        verify(listener).onEstimateStart(estimator);
        verify(listener).onEstimateEnd(estimator);
        verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
        verify(listener, atLeast(0)).onEstimateProgressChange(eq(estimator), anyFloat());
        clearInvocations(listener);

        // compute epipoles
        final var epipole1a = camera1.project(center2);
        final var epipole2a = camera2.project(center1);

        fundMatrix.computeEpipoles();

        final var epipole1b = fundMatrix.getLeftEpipole();
        final var epipole2b = fundMatrix.getRightEpipole();

        // check correctness of epipoles
        leftEpipoleError = epipole1a.distanceTo(epipole1b);
        rightEpipoleError = epipole2a.distanceTo(epipole2b);
        assertEquals(0.0, leftEpipoleError, 2 * ABSOLUTE_ERROR);
        assertEquals(0.0, rightEpipoleError, 2 * ABSOLUTE_ERROR);

        // check that all points lie within their corresponding epipolar
        // lines
        for (var i = 0; i < nPoints; i++) {
            final var leftPoint = leftPoints.get(i);
            final var rightPoint = rightPoints.get(i);
            final var point3D = points3D.get(i);

            // obtain epipolar line on left view using 2D point on right view
            final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
            // obtain epipolar line on right view using 2D point on left view
            final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

            // check that 2D point on left view belongs to left epipolar line
            assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
            // check that 2D point on right view belongs to right epipolar
            // line
            assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

            // obtain epipolar planes
            final var epipolarPlane1 = camera1.backProject(line1);
            final var epipolarPlane2 = camera2.backProject(line2);

            // check that both planes are the same
            assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

            // check that point3D and camera centers belong to epipolar plane
            assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
        }

        assertEquals(0.0, leftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, rightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        estimator = new PROSACFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates the fundamental matrix with the eight points algorithm with refinement, checking the listener
     * notifications.
     */
    @Test
    void estimate_whenEightPointsWithRefinement_returnsFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {
        stubListenerToCheckLocked();
        double leftEpipoleError;
        double rightEpipoleError;
        var avgLeftEpipoleError = 0.0;
        var avgRightEpipoleError = 0.0;
        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // add outliers
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var qualityScores = new double[nPoints];
            final var leftPointsWithError = new ArrayList<Point2D>();
            var pos = 0;
            for (final var leftPoint : leftPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorX,
                            leftPoint.getInhomY() + errorY, 1.0));

                    qualityScores[pos] = 1.0 / (1.0 + error);
                } else {
                    // inlier
                    leftPointsWithError.add(leftPoint);
                    qualityScores[pos] = 1.0;
                }
                pos++;
            }

            final var rightPointsWithError = new ArrayList<Point2D>();
            pos = 0;
            for (final var rightPoint : rightPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    rightPointsWithError.add(new HomogeneousPoint2D(rightPoint.getInhomX() + errorX,
                            rightPoint.getInhomY() + errorY, 1.0));
                    qualityScores[pos] += 1.0 / (1.0 + error);
                } else {
                    // inlier
                    rightPointsWithError.add(rightPoint);
                    qualityScores[pos] += 1.0;
                }
                pos++;
            }

            // estimate fundamental matrix
            final var estimator = new PROSACFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM, qualityScores, leftPointsWithError,
                    rightPointsWithError, listener);
            estimator.setThreshold(THRESHOLD);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_8, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNotNull(estimator.getCovariance());

            // check correctness
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
            verify(listener, atLeast(0)).onEstimateProgressChange(eq(estimator), anyFloat());
            clearInvocations(listener);

            // compute epipoles
            final var epipole1a = camera1.project(center2);
            final var epipole2a = camera2.project(center1);

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            leftEpipoleError = epipole1a.distanceTo(epipole1b);
            rightEpipoleError = epipole2a.distanceTo(epipole2b);
            if (Math.abs(leftEpipoleError) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, leftEpipoleError, LARGE_ABSOLUTE_ERROR);
            if (Math.abs(rightEpipoleError) > LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, rightEpipoleError, LARGE_ABSOLUTE_ERROR);

            avgLeftEpipoleError += leftEpipoleError;
            avgRightEpipoleError += rightEpipoleError;

            // check that all points lie within their corresponding epipolar
            // lines
            var validPoints = true;
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                if (!epipolarPlane1.isLocus(point3D, 2.0 * ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(epipolarPlane1.isLocus(point3D, 2.0 * ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center1, 2.0 * ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(epipolarPlane1.isLocus(center1, 2.0 * ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center2, 2.0 * ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(epipolarPlane1.isLocus(center2, 2.0 * ABSOLUTE_ERROR));

                if (!epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR)) {
                    validPoints = false;
                    break;
                }
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            if (!validPoints) {
                continue;
            }

            numValid++;
        }

        assertTrue(numValid > 0);

        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;

        assertEquals(0.0, avgLeftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates the fundamental matrix with the affine algorithm with refinement, checking the listener
     * notifications.
     */
    @Test
    void estimate_whenAffineWithRefinement_returnsFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException, WrongSizeException,
            InvalidPairOfCamerasException {
        stubListenerToCheckLocked();

        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // convert cameras into affine cameras
            final var cameraMatrix1 = camera1.getInternalMatrix();
            cameraMatrix1.setElementAt(2, 0, 0.0);
            cameraMatrix1.setElementAt(2, 1, 0.0);
            cameraMatrix1.setElementAt(2, 2, 0.0);
            cameraMatrix1.setElementAt(2, 3, 1.0);
            camera1.setInternalMatrix(cameraMatrix1);

            final var cameraMatrix2 = camera2.getInternalMatrix();
            cameraMatrix2.setElementAt(2, 0, 0.0);
            cameraMatrix2.setElementAt(2, 1, 0.0);
            cameraMatrix2.setElementAt(2, 2, 0.0);
            cameraMatrix2.setElementAt(2, 3, 1.0);
            camera2.setInternalMatrix(cameraMatrix2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // add outliers
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var qualityScores = new double[nPoints];
            final var leftPointsWithError = new ArrayList<Point2D>();
            var pos = 0;
            for (final var leftPoint : leftPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorX,
                            leftPoint.getInhomY() + errorY, 1.0));

                    qualityScores[pos] = 1.0 / (1.0 + error);
                } else {
                    // inlier
                    leftPointsWithError.add(leftPoint);
                    qualityScores[pos] = 1.0;
                }
                pos++;
            }

            final var rightPointsWithError = new ArrayList<Point2D>();
            pos = 0;
            for (final var rightPoint : rightPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    rightPointsWithError.add(new HomogeneousPoint2D(rightPoint.getInhomX() + errorX,
                            rightPoint.getInhomY() + errorY, 1.0));
                    qualityScores[pos] += 1.0 / (1.0 + error);
                } else {
                    // inlier
                    rightPointsWithError.add(rightPoint);
                    qualityScores[pos] += 1.0;
                }
                pos++;
            }

            // estimate fundamental matrix
            final var estimator = new PROSACFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM, qualityScores, leftPointsWithError,
                    rightPointsWithError, listener);
            estimator.setThreshold(THRESHOLD);
            estimator.setResultRefined(true);
            estimator.setCovarianceKept(true);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_AFFINE, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);

            // check correctness
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
            verify(listener, atLeast(0)).onEstimateProgressChange(eq(estimator), anyFloat());
            clearInvocations(listener);

            // compute epipoles
            final var fundMatrix2 = new FundamentalMatrix(camera1, camera2);
            fundMatrix2.computeEpipoles();

            final var epipole1a = fundMatrix2.getLeftEpipole();
            final var epipole2a = fundMatrix2.getRightEpipole();

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            if (!epipole1a.equals(epipole1b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole1a.equals(epipole1b, ABSOLUTE_ERROR));
            if (!epipole2a.equals(epipole2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole2a.equals(epipole2b, ABSOLUTE_ERROR));

            fundMatrix.normalize();
            fundMatrix2.normalize();

            // check that both matrices are equal up to scale (i.e. sign)
            if (!fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR));

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                if (!epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

                if (!epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);

        // Force NotReadyException
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates the fundamental matrix with the seven points algorithm without refinement, checking the
     * listener notifications.
     */
    @Test
    void estimate_whenSevenPointsWithoutRefinement_returnsFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {
        stubListenerToCheckLocked();
        final double leftEpipoleError;
        final double rightEpipoleError;

        // randomly create two pinhole cameras
        final var randomizer = new UniformRandomizer();
        final var alphaEuler1 = 0.0;
        final var betaEuler1 = 0.0;
        final var gammaEuler1 = 0.0;
        final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
        final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

        final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
        final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

        final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
        final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

        final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
        final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

        final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

        final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

        final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
        final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

        final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
        final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

        final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
        final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

        final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
        final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

        // generate a random list of 3D points
        final var points3D = new ArrayList<Point3D>();
        for (var i = 0; i < nPoints; i++) {
            points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
        }

        // project 3D points with both cameras
        final var leftPoints = camera1.project(points3D);
        final var rightPoints = camera2.project(points3D);

        // add outliers
        final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
        final var qualityScores = new double[nPoints];
        final var leftPointsWithError = new ArrayList<Point2D>();
        var pos = 0;
        for (final var leftPoint : leftPoints) {
            if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                // outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorX,
                        leftPoint.getInhomY() + errorY, 1.0));

                qualityScores[pos] = 1.0 / (1.0 + error);
            } else {
                // inlier
                leftPointsWithError.add(leftPoint);
                qualityScores[pos] = 1.0;
            }
            pos++;
        }

        final var rightPointsWithError = new ArrayList<Point2D>();
        pos = 0;
        for (final var rightPoint : rightPoints) {
            if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                // outlier
                final var errorX = errorRandomizer.nextDouble();
                final var errorY = errorRandomizer.nextDouble();
                final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                rightPointsWithError.add(new HomogeneousPoint2D(rightPoint.getInhomX() + errorX,
                        rightPoint.getInhomY() + errorY, 1.0));
                qualityScores[pos] += 1.0 / (1.0 + error);
            } else {
                // inlier
                rightPointsWithError.add(rightPoint);
                qualityScores[pos] += 1.0;
            }
            pos++;
        }

        // estimate fundamental matrix
        var estimator = new PROSACFundamentalMatrixRobustEstimator(qualityScores, leftPointsWithError,
                rightPointsWithError, listener);
        estimator.setThreshold(THRESHOLD);
        estimator.setComputeAndKeepInliersEnabled(true);
        estimator.setComputeAndKeepResidualsEnabled(true);
        estimator.setResultRefined(false);
        estimator.setCovarianceKept(false);

        assertTrue(estimator.isReady());
        assertFalse(estimator.isLocked());
        assertNull(estimator.getCovariance());

        verifyNoInteractions(listener);

        final var fundMatrix = estimator.estimate();
        assertEquals(MIN_REQUIRED_POINTS_7, estimator.getMinRequiredPoints());
        assertNotNull(estimator.getInliersData());
        assertNotNull(estimator.getInliersData().getInliers());
        assertNotNull(estimator.getInliersData().getResiduals());
        assertTrue(estimator.getInliersData().getNumInliers() > 0);
        assertNull(estimator.getCovariance());

        // check correctness
        verify(listener).onEstimateStart(estimator);
        verify(listener).onEstimateEnd(estimator);
        verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
        verify(listener, atLeast(0)).onEstimateProgressChange(eq(estimator), anyFloat());
        clearInvocations(listener);

        // compute epipoles
        final var epipole1a = camera1.project(center2);
        final var epipole2a = camera2.project(center1);

        fundMatrix.computeEpipoles();

        final var epipole1b = fundMatrix.getLeftEpipole();
        final var epipole2b = fundMatrix.getRightEpipole();

        // check correctness of epipoles
        leftEpipoleError = epipole1a.distanceTo(epipole1b);
        rightEpipoleError = epipole2a.distanceTo(epipole2b);
        assertEquals(0.0, leftEpipoleError, 2 * ABSOLUTE_ERROR);
        assertEquals(0.0, rightEpipoleError, 2 * ABSOLUTE_ERROR);

        // check that all points lie within their corresponding epipolar
        // lines
        for (var i = 0; i < nPoints; i++) {
            final var leftPoint = leftPoints.get(i);
            final var rightPoint = rightPoints.get(i);
            final var point3D = points3D.get(i);

            // obtain epipolar line on left view using 2D point on right view
            final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
            // obtain epipolar line on right view using 2D point on left view
            final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

            // check that 2D point on left view belongs to left epipolar line
            assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
            // check that 2D point on right view belongs to right epipolar
            // line
            assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

            // obtain epipolar planes
            final var epipolarPlane1 = camera1.backProject(line1);
            final var epipolarPlane2 = camera2.backProject(line2);

            // check that both planes are the same
            assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

            // check that point3D and camera centers belong to epipolar plane
            assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

            assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
            assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
        }

        assertEquals(0.0, leftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, rightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        estimator = new PROSACFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates the fundamental matrix with the eight points algorithm without refinement, checking the
     * listener notifications.
     */
    @Test
    void estimate_whenEightPointsWithoutRefinement_returnsFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException {
        stubListenerToCheckLocked();
        double leftEpipoleError;
        double rightEpipoleError;
        var avgLeftEpipoleError = 0.0;
        var avgRightEpipoleError = 0.0;
        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // add outliers
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var qualityScores = new double[nPoints];
            final var leftPointsWithError = new ArrayList<Point2D>();
            var pos = 0;
            for (final var leftPoint : leftPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorX,
                            leftPoint.getInhomY() + errorY, 1.0));

                    qualityScores[pos] = 1.0 / (1.0 + error);
                } else {
                    // inlier
                    leftPointsWithError.add(leftPoint);
                    qualityScores[pos] = 1.0;
                }
                pos++;
            }

            final var rightPointsWithError = new ArrayList<Point2D>();
            pos = 0;
            for (final var rightPoint : rightPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    rightPointsWithError.add(new HomogeneousPoint2D(rightPoint.getInhomX() + errorX,
                            rightPoint.getInhomY() + errorY, 1.0));
                    qualityScores[pos] += 1.0 / (1.0 + error);
                } else {
                    // inlier
                    rightPointsWithError.add(rightPoint);
                    qualityScores[pos] += 1.0;
                }
                pos++;
            }

            // estimate fundamental matrix
            final var estimator = new PROSACFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM, qualityScores, leftPointsWithError,
                    rightPointsWithError, listener);
            estimator.setThreshold(THRESHOLD);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);
            estimator.setResultRefined(false);
            estimator.setCovarianceKept(false);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_8, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNull(estimator.getCovariance());

            // check correctness
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
            verify(listener, atLeast(0)).onEstimateProgressChange(eq(estimator), anyFloat());
            clearInvocations(listener);

            // compute epipoles
            final var epipole1a = camera1.project(center2);
            final var epipole2a = camera2.project(center1);

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            leftEpipoleError = epipole1a.distanceTo(epipole1b);
            rightEpipoleError = epipole2a.distanceTo(epipole2b);
            if (leftEpipoleError > 2 * LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, leftEpipoleError, 2 * LARGE_ABSOLUTE_ERROR);
            if (rightEpipoleError > 2 * LARGE_ABSOLUTE_ERROR) {
                continue;
            }
            assertEquals(0.0, rightEpipoleError, 2 * LARGE_ABSOLUTE_ERROR);

            avgLeftEpipoleError += leftEpipoleError;
            avgRightEpipoleError += rightEpipoleError;

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                if (!epipolarPlane1.isLocus(point3D, 2.0 * ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(point3D, 2.0 * ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center1, 2.0 * ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center1, 2.0 * ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center2, 2.0 * ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center2, 2.0 * ABSOLUTE_ERROR));

                if (!epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }
            numValid++;
        }

        assertTrue(numValid > 0);

        avgLeftEpipoleError /= numValid;
        avgRightEpipoleError /= numValid;

        assertEquals(0.0, avgLeftEpipoleError, ABSOLUTE_ERROR);
        assertEquals(0.0, avgRightEpipoleError, ABSOLUTE_ERROR);

        // Force NotReadyException
        final var estimator = new PROSACFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Estimates the fundamental matrix with the affine algorithm without refinement, checking the listener
     * notifications.
     */
    @Test
    void estimate_whenAffineWithoutRefinement_returnsFundamentalMatrix()
            throws LockedException, NotReadyException, RobustEstimatorException,
            InvalidFundamentalMatrixException, NotAvailableException, WrongSizeException,
            InvalidPairOfCamerasException {
        stubListenerToCheckLocked();

        var numValid = 0;
        for (var j = 0; j < TIMES; j++) {
            // randomly create two pinhole cameras
            final var randomizer = new UniformRandomizer();
            final var alphaEuler1 = 0.0;
            final var betaEuler1 = 0.0;
            final var gammaEuler1 = 0.0;
            final var alphaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var betaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));
            final var gammaEuler2 = Math.toRadians(randomizer.nextDouble(MIN_ANGLE_DEGREES, MAX_ANGLE_DEGREES));

            final var horizontalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength1 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var horizontalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);
            final var verticalFocalLength2 = randomizer.nextDouble(MIN_FOCAL_LENGTH, MAX_FOCAL_LENGTH);

            final var skewness1 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);
            final var skewness2 = randomizer.nextDouble(MIN_SKEWNESS, MAX_SKEWNESS);

            final var horizontalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint1 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var horizontalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);
            final var verticalPrincipalPoint2 = randomizer.nextDouble(MIN_PRINCIPAL_POINT, MAX_PRINCIPAL_POINT);

            final var cameraSeparation = randomizer.nextDouble(MIN_CAMERA_SEPARATION, MAX_CAMERA_SEPARATION);

            final var nPoints = randomizer.nextInt(MIN_POINTS, MAX_POINTS);

            final var center1 = new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                    randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE));
            final var center2 = new InhomogeneousPoint3D(center1.getInhomX() + cameraSeparation,
                    center1.getInhomY() + cameraSeparation, center1.getInhomZ() + cameraSeparation);

            final var rotation1 = new MatrixRotation3D(alphaEuler1, betaEuler1, gammaEuler1);
            final var rotation2 = new MatrixRotation3D(alphaEuler2, betaEuler2, gammaEuler2);

            final var intrinsic1 = new PinholeCameraIntrinsicParameters(horizontalFocalLength1, verticalFocalLength1,
                    horizontalPrincipalPoint1, verticalPrincipalPoint1, skewness1);
            final var intrinsic2 = new PinholeCameraIntrinsicParameters(horizontalFocalLength2, verticalFocalLength2,
                    horizontalPrincipalPoint2, verticalPrincipalPoint2, skewness2);

            final var camera1 = new PinholeCamera(intrinsic1, rotation1, center1);
            final var camera2 = new PinholeCamera(intrinsic2, rotation2, center2);

            // convert cameras into affine cameras
            final var cameraMatrix1 = camera1.getInternalMatrix();
            cameraMatrix1.setElementAt(2, 0, 0.0);
            cameraMatrix1.setElementAt(2, 1, 0.0);
            cameraMatrix1.setElementAt(2, 2, 0.0);
            cameraMatrix1.setElementAt(2, 3, 1.0);
            camera1.setInternalMatrix(cameraMatrix1);

            final var cameraMatrix2 = camera2.getInternalMatrix();
            cameraMatrix2.setElementAt(2, 0, 0.0);
            cameraMatrix2.setElementAt(2, 1, 0.0);
            cameraMatrix2.setElementAt(2, 2, 0.0);
            cameraMatrix2.setElementAt(2, 3, 1.0);
            camera2.setInternalMatrix(cameraMatrix2);

            // generate a random list of 3D points
            final var points3D = new ArrayList<Point3D>();
            for (var i = 0; i < nPoints; i++) {
                points3D.add(new InhomogeneousPoint3D(randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE),
                        randomizer.nextDouble(MIN_RANDOM_VALUE, MAX_RANDOM_VALUE)));
            }

            // project 3D points with both cameras
            final var leftPoints = camera1.project(points3D);
            final var rightPoints = camera2.project(points3D);

            // add outliers
            final var errorRandomizer = new GaussianRandomizer(0.0, STD_ERROR);
            final var qualityScores = new double[nPoints];
            final var leftPointsWithError = new ArrayList<Point2D>();
            var pos = 0;
            for (final var leftPoint : leftPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    leftPointsWithError.add(new HomogeneousPoint2D(leftPoint.getInhomX() + errorX,
                            leftPoint.getInhomY() + errorY, 1.0));

                    qualityScores[pos] = 1.0 / (1.0 + error);
                } else {
                    // inlier
                    leftPointsWithError.add(leftPoint);
                    qualityScores[pos] = 1.0;
                }
                pos++;
            }

            final var rightPointsWithError = new ArrayList<Point2D>();
            pos = 0;
            for (final var rightPoint : rightPoints) {
                if (randomizer.nextInt(0, MAX_PERCENTAGE) < PERCENTAGE_OUTLIERS) {
                    // outlier
                    final var errorX = errorRandomizer.nextDouble();
                    final var errorY = errorRandomizer.nextDouble();
                    final var error = Math.sqrt(errorX * errorX + errorY * errorY);
                    rightPointsWithError.add(new HomogeneousPoint2D(rightPoint.getInhomX() + errorX,
                            rightPoint.getInhomY() + errorY, 1.0));
                    qualityScores[pos] += 1.0 / (1.0 + error);
                } else {
                    // inlier
                    rightPointsWithError.add(rightPoint);
                    qualityScores[pos] += 1.0;
                }
                pos++;
            }

            // estimate fundamental matrix
            final var estimator = new PROSACFundamentalMatrixRobustEstimator(
                    FundamentalMatrixEstimatorMethod.AFFINE_ALGORITHM, qualityScores, leftPointsWithError,
                    rightPointsWithError, listener);
            estimator.setThreshold(THRESHOLD);
            estimator.setComputeAndKeepInliersEnabled(true);
            estimator.setComputeAndKeepResidualsEnabled(true);
            estimator.setResultRefined(false);
            estimator.setCovarianceKept(false);

            assertTrue(estimator.isReady());
            assertFalse(estimator.isLocked());
            assertNull(estimator.getCovariance());

            verifyNoInteractions(listener);

            final var fundMatrix = estimator.estimate();
            assertEquals(MIN_REQUIRED_POINTS_AFFINE, estimator.getMinRequiredPoints());
            assertNotNull(estimator.getInliersData());
            assertNotNull(estimator.getInliersData().getInliers());
            assertNotNull(estimator.getInliersData().getResiduals());
            assertTrue(estimator.getInliersData().getNumInliers() > 0);
            assertNull(estimator.getCovariance());

            // check correctness
            verify(listener).onEstimateStart(estimator);
            verify(listener).onEstimateEnd(estimator);
            verify(listener, atLeastOnce()).onEstimateNextIteration(eq(estimator), anyInt());
            verify(listener, atLeast(0)).onEstimateProgressChange(eq(estimator), anyFloat());
            clearInvocations(listener);

            // compute epipoles
            final var fundMatrix2 = new FundamentalMatrix(camera1, camera2);
            fundMatrix2.computeEpipoles();

            final var epipole1a = fundMatrix2.getLeftEpipole();
            final var epipole2a = fundMatrix2.getRightEpipole();

            fundMatrix.computeEpipoles();

            final var epipole1b = fundMatrix.getLeftEpipole();
            final var epipole2b = fundMatrix.getRightEpipole();

            // check correctness of epipoles
            if (!epipole1a.equals(epipole1b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole1a.equals(epipole1b, ABSOLUTE_ERROR));
            if (!epipole2a.equals(epipole2b, ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(epipole2a.equals(epipole2b, ABSOLUTE_ERROR));


            fundMatrix.normalize();
            fundMatrix2.normalize();

            // check that both matrices are equal up to scale (i.e. sign)
            if (!fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    && !fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR)) {
                continue;
            }
            assertTrue(fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix(), ABSOLUTE_ERROR)
                    || fundMatrix.getInternalMatrix().equals(fundMatrix2.getInternalMatrix()
                    .multiplyByScalarAndReturnNew(-1.0), ABSOLUTE_ERROR));

            // check that all points lie within their corresponding epipolar
            // lines
            for (var i = 0; i < nPoints; i++) {
                final var leftPoint = leftPoints.get(i);
                final var rightPoint = rightPoints.get(i);
                final var point3D = points3D.get(i);

                // obtain epipolar line on left view using 2D point on right view
                final var line1 = fundMatrix.getLeftEpipolarLine(rightPoint);
                // obtain epipolar line on right view using 2D point on left view
                final var line2 = fundMatrix.getRightEpipolarLine(leftPoint);

                // check that 2D point on left view belongs to left epipolar line
                assertTrue(line1.isLocus(leftPoint, ABSOLUTE_ERROR));
                // check that 2D point on right view belongs to right epipolar
                // line
                assertTrue(line2.isLocus(rightPoint, ABSOLUTE_ERROR));

                // obtain epipolar planes
                final var epipolarPlane1 = camera1.backProject(line1);
                final var epipolarPlane2 = camera2.backProject(line2);

                // check that both planes are the same
                assertTrue(epipolarPlane1.equals(epipolarPlane2, ABSOLUTE_ERROR));

                // check that point3D and camera centers belong to epipolar plane
                if (!epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane1.isLocus(center2, ABSOLUTE_ERROR));

                if (!epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(point3D, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center1, ABSOLUTE_ERROR));
                if (!epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR)) {
                    continue;
                }
                assertTrue(epipolarPlane2.isLocus(center2, ABSOLUTE_ERROR));
            }

            numValid++;
            break;
        }

        assertTrue(numValid > 0);

        // Force NotReadyException
        final var estimator = new LMedSFundamentalMatrixRobustEstimator();
        assertThrows(NotReadyException.class, estimator::estimate);
    }

    /**
     * Creates a list of default points.
     *
     * @param size number of points.
     * @return the list of points.
     */
    private static ArrayList<Point2D> createPoints(final int size) {
        final var points = new ArrayList<Point2D>();
        for (var i = 0; i < size; i++) {
            points.add(Point2D.create());
        }
        return points;
    }

    /**
     * Checks that a running estimator cannot be modified.
     *
     * @param estimator estimator being run.
     */
    private static void assertLocked(final PROSACFundamentalMatrixRobustEstimator estimator) {
        assertThrows(LockedException.class, () -> estimator.setConfidence(NEW_CONFIDENCE));
        assertThrows(LockedException.class, () -> estimator.setListener(null));
        assertThrows(LockedException.class, () -> estimator.setMaxIterations(NEW_MAX_ITERATIONS));
        assertThrows(LockedException.class, () -> estimator.setSeed(1L));
        assertThrows(LockedException.class, () -> estimator.setPoints(null, null));
        assertThrows(LockedException.class, () -> estimator.setProgressDelta(NEW_PROGRESS_DELTA));
        assertThrows(LockedException.class, () -> estimator.setThreshold(NEW_THRESHOLD));
        assertThrows(LockedException.class, () -> estimator.setQualityScores(null));
        assertThrows(LockedException.class, () -> estimator.setNonRobustFundamentalMatrixEstimatorMethod(
                FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM));
        assertThrows(LockedException.class, estimator::estimate);
        assertTrue(estimator.isLocked());
    }

    /**
     * Makes every notification of the listener check that the estimator is locked.
     */
    private void stubListenerToCheckLocked() {
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateStart(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateEnd(any());
        doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateNextIteration(any(), anyInt());
        // progress might not be notified at all, depending on the number of iterations
        lenient().doAnswer(invocation -> {
            assertLocked(invocation.getArgument(0));
            return null;
        }).when(listener).onEstimateProgressChange(any(), anyFloat());
    }
}
