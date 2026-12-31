/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.sfm;

import com.irurueta.ar.BenchmarkHelper;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixRobustEstimator;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import com.irurueta.statistics.UniformRandomizer;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

/**
 * Benchmark of the robust estimation of the fundamental matrix with every robust method, on matches of a synthetic
 * sequence where some of them are outliers.
 *
 * <p>It only runs when the {@code benchmark} system property is {@code true}:
 * <pre>
 * mvn test -Dtest=FundamentalMatrixBenchmarkTest -Dbenchmark=true -P '!extras'
 * </pre>
 * The results are logged and written to {@code target/benchmark/fundamental-matrix.md}.
 */
class FundamentalMatrixBenchmarkTest {

    /**
     * Number of matches, one per point of the scene.
     */
    private static final int MATCHES = 500;

    /**
     * Number of views of the scene, which is also the number of views that see each point.
     */
    private static final int VIEWS = 2;

    /**
     * One of every this number of matches is an outlier, which is 20% of them.
     */
    private static final int OUTLIER_PERIOD = 5;

    /**
     * Number of matches that are outliers.
     */
    private static final int OUTLIERS = 100;

    /**
     * Standard deviation of the noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Distance, in pixels, that the right point of an outlier is displaced.
     */
    private static final double DISPLACEMENT = 50.0;

    /**
     * Quality score of the matches that are not displaced.
     */
    private static final double INLIER_QUALITY = 1.0;

    /**
     * Quality score of the matches that are displaced.
     */
    private static final double OUTLIER_QUALITY = 0.5;

    /**
     * Seed of the directions of the displacements.
     */
    private static final long DISPLACEMENT_SEED = 2L;

    /**
     * Seed of the robust estimators.
     */
    private static final long ESTIMATOR_SEED = 3L;

    /**
     * Milliseconds in a second.
     */
    private static final double MILLIS_PER_SECOND = 1e3;

    /**
     * Measures the time of the robust estimation with every robust method and records the results.
     *
     * @throws IOException if the results cannot be written.
     */
    @Test
    @EnabledIfSystemProperty(named = "benchmark", matches = "true")
    void estimate_whenRobustMethodChanges_recordsTime() throws IOException {
        final var scene = SequenceScene.builder().views(VIEWS).points(MATCHES).viewsPerPoint(VIEWS).noise(NOISE)
                .build();
        final var leftPoints = scene.createViewSamples(0).stream().map(Sample2D::getPoint).toList();
        final var rightPoints = scene.createViewSamples(1).stream().map(Sample2D::getPoint).toList();
        assertEquals(MATCHES, leftPoints.size());
        assertEquals(MATCHES, rightPoints.size());

        final var qualityScores = new double[MATCHES];
        final var matchedRightPoints = displaceOutliers(rightPoints, qualityScores);

        // all the methods share code, which must be compiled before the first one is measured
        for (var i = 0; i < BenchmarkHelper.WARM_UP_RUNS; i++) {
            for (final var method : RobustEstimatorMethod.values()) {
                estimate(createEstimator(method, leftPoints, matchedRightPoints, qualityScores));
            }
        }

        final var table = new StringBuilder()
                .append("# Robust estimation of the fundamental matrix\n\n")
                .append(String.format(Locale.ROOT,
                        "%d matches, %d of them outliers displaced %.0f px, %.1f px of noise, %d warm-up and "
                                + "%d measured runs, %s.\n\n",
                        MATCHES, OUTLIERS, DISPLACEMENT, NOISE, BenchmarkHelper.WARM_UP_RUNS,
                        BenchmarkHelper.MEASURED_RUNS, BenchmarkHelper.environment()))
                .append("| Method | Median time (ms) |\n")
                .append("|---|---|\n");
        for (final var method : RobustEstimatorMethod.values()) {
            final var seconds = BenchmarkHelper.medianSeconds(
                    () -> createEstimator(method, leftPoints, matchedRightPoints, qualityScores),
                    FundamentalMatrixBenchmarkTest::estimate);
            table.append("| ").append(method).append(" | ")
                    .append(String.format(Locale.ROOT, "%.2f", MILLIS_PER_SECOND * seconds)).append(" |\n");
        }

        BenchmarkHelper.write("fundamental-matrix.md", table.toString());
    }

    /**
     * Displaces the right point of one of every {@link #OUTLIER_PERIOD} matches in a random direction, and sets the
     * quality score of every match.
     *
     * @param rightPoints   points of the matches in the right view, which are not modified.
     * @param qualityScores where the quality score of every match is set.
     * @return the points of the right view, with the outliers displaced.
     */
    private static List<Point2D> displaceOutliers(final List<Point2D> rightPoints, final double[] qualityScores) {
        final var randomizer = new UniformRandomizer(new Random(DISPLACEMENT_SEED));
        final var result = new ArrayList<Point2D>(rightPoints.size());
        var outliers = 0;
        for (var i = 0; i < rightPoints.size(); i++) {
            final var point = rightPoints.get(i);
            if (i % OUTLIER_PERIOD == 0) {
                final var angle = randomizer.nextDouble(0.0, 2.0 * Math.PI);
                result.add(new InhomogeneousPoint2D(point.getInhomX() + DISPLACEMENT * Math.cos(angle),
                        point.getInhomY() + DISPLACEMENT * Math.sin(angle)));
                qualityScores[i] = OUTLIER_QUALITY;
                outliers++;
            } else {
                result.add(point);
                qualityScores[i] = INLIER_QUALITY;
            }
        }
        assertEquals(OUTLIERS, outliers);
        return result;
    }

    /**
     * Creates a seeded estimator with the default settings of a robust method.
     *
     * @param method        robust method.
     * @param leftPoints    points of the matches in the left view.
     * @param rightPoints   points of the matches in the right view.
     * @param qualityScores quality scores of the matches, which only PROSAC and PROMedS use.
     * @return the estimator.
     */
    private static FundamentalMatrixRobustEstimator createEstimator(
            final RobustEstimatorMethod method, final List<Point2D> leftPoints, final List<Point2D> rightPoints,
            final double[] qualityScores) {
        final var estimator = FundamentalMatrixRobustEstimator.create(method);
        try {
            estimator.setPoints(leftPoints, rightPoints);
            // ignored by the methods that do not use quality scores
            estimator.setQualityScores(qualityScores);
            estimator.setSeed(ESTIMATOR_SEED);
        } catch (final LockedException e) {
            throw new IllegalStateException(e);
        }
        return estimator;
    }

    /**
     * Estimates the fundamental matrix and checks that there is a result.
     *
     * @param estimator a ready estimator.
     */
    private static void estimate(final FundamentalMatrixRobustEstimator estimator) {
        try {
            assertNotNull(estimator.estimate());
        } catch (final LockedException | NotReadyException | RobustEstimatorException e) {
            throw new IllegalStateException(e);
        }
    }
}
