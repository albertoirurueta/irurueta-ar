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
import com.irurueta.geometry.estimators.LockedException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.io.IOException;
import java.util.Arrays;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

/**
 * Measures the time of an {@link InMemoryBundleAdjuster} with its default configuration for sequences with different
 * numbers of views. It only runs on request:
 * <pre>mvn test -Djacoco.skip -Dtest=BundleAdjustmentBenchmarkTest -Dbenchmark=true -P '!extras'</pre>
 * Results are logged and written as a Markdown table to {@code target/benchmark/bundle-adjustment.md}. Times do not
 * include the creation of the input of each run. Nothing about them is asserted, they are meant to be read (and pasted
 * into the documentation).
 */
@EnabledIfSystemProperty(named = "benchmark", matches = "true")
class BundleAdjustmentBenchmarkTest {

    /**
     * Name of the file where results are written.
     */
    private static final String OUTPUT = "bundle-adjustment.md";

    /**
     * Numbers of views of the measured sequences.
     */
    private static final int[] VIEW_COUNTS = {10, 50, 200};

    /**
     * Number of points of the sequences.
     */
    private static final int POINTS = 1000;

    /**
     * Number of views that see each point.
     */
    private static final int VIEWS_PER_POINT = 6;

    /**
     * Noise of the samples, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Measures the time of the adjustment of sequences with different numbers of views, and writes the results.
     *
     * @throws IOException if the results cannot be written.
     */
    @Test
    void adjust_whenViewCountChanges_recordsTime() throws IOException {
        final var markdown = new StringBuilder("# Time of a bundle adjustment\n\n")
                .append(POINTS).append(" points seen by ").append(VIEWS_PER_POINT).append(" views each, ")
                .append(NOISE).append(" px of noise, InMemoryBundleAdjuster with the default configuration. ")
                .append(BenchmarkHelper.WARM_UP_RUNS).append(" warm-up and ").append(BenchmarkHelper.MEASURED_RUNS)
                .append(" measured runs, median time. ").append(BenchmarkHelper.environment()).append(".\n\n")
                .append("| Views | Time (s) | Passes | Converged |\n")
                .append("|---|---|---|---|\n");

        final var scenes = Arrays.stream(VIEW_COUNTS)
                .mapToObj(views -> BundleAdjustmentScene.builder().views(views).points(POINTS)
                        .viewsPerPoint(VIEWS_PER_POINT).noise(NOISE).build())
                .toList();
        // all the sizes share code, which must be compiled before the first one is measured
        for (var i = 0; i < BenchmarkHelper.WARM_UP_RUNS; i++) {
            for (final var scene : scenes) {
                adjust(scene.createInput().toInput());
            }
        }

        for (var i = 0; i < VIEW_COUNTS.length; i++) {
            final var views = VIEW_COUNTS[i];
            final var scene = scenes.get(i);
            // all runs adjust the same data, so the result of the last one stands for all of them
            final var reference = new AtomicReference<BundleAdjusterResult>();

            final var seconds = BenchmarkHelper.medianSeconds(
                    () -> scene.createInput().toInput(), input -> reference.set(adjust(input)));

            final var result = reference.get();
            assertTrue(result.getFinalError() < result.getInitialError());
            markdown.append(String.format(Locale.ROOT, "| %d | %.3f | %d | %s |\n",
                    views, seconds, result.getNumberOfPasses(), result.isConverged() ? "yes" : "no"));
        }

        BenchmarkHelper.write(OUTPUT, markdown.toString());
    }

    /**
     * Adjusts an input with a new adjuster having the default configuration. Checked exceptions make the test fail.
     *
     * @param input cameras, points and samples to adjust.
     * @return result of the adjustment.
     */
    private static BundleAdjusterResult adjust(final BundleAdjusterInput input) {
        try {
            return new InMemoryBundleAdjuster().adjust(input);
        } catch (final LockedException | ReconstructionException e) {
            return fail(e);
        }
    }
}
