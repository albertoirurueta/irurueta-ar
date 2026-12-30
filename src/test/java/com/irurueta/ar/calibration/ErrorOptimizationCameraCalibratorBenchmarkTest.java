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

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.MethodOrderer;
import org.junit.jupiter.api.Order;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestMethodOrder;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.ToDoubleFunction;
import java.util.logging.Logger;
import java.util.stream.IntStream;

/**
 * Measures the time, the convergence and the effect of the Levenberg-Marquardt settings of
 * {@link ErrorOptimizationCameraCalibrator}, and the convergence on harder scenes. It only runs on request, because it takes a long time:
 * <pre>mvn test -Dtest=ErrorOptimizationCameraCalibratorBenchmarkTest -Dbenchmark=true</pre>
 * Results are logged and written as Markdown tables to {@code target/benchmark/error-optimization-calibrator.md}.
 * Nothing is asserted, numbers are meant to be read (and pasted into the documentation).
 */
@EnabledIfSystemProperty(named = "benchmark", matches = "true")
@TestMethodOrder(MethodOrderer.OrderAnnotation.class)
class ErrorOptimizationCameraCalibratorBenchmarkTest {

    /**
     * Logger of the benchmark results.
     */
    private static final Logger LOGGER =
            Logger.getLogger(ErrorOptimizationCameraCalibratorBenchmarkTest.class.getName());

    /**
     * File where results are written.
     */
    private static final Path OUTPUT = Path.of("target", "benchmark", "error-optimization-calibrator.md");

    /**
     * Noise of the markers, in pixels.
     */
    private static final double NOISE = 0.5;

    /**
     * Numbers of views whose time and convergence are measured.
     */
    private static final int[] TIME_VIEWS = {20, 100, 500};

    /**
     * Microseconds in a millisecond.
     */
    private static final double MICROS_PER_MILLI = 1000.0;

    /**
     * Number of calibrations of each non-convergence measurement.
     */
    private static final int NON_CONVERGENCE_RUNS = 100;
    /**
     * Number of seeds of each row of the defaults grid.
     */
    private static final int GRID_SEEDS = 30;
    /**
     * Number of views of the defaults grid.
     */
    private static final int GRID_VIEWS = 20;
    /**
     * Maximum iterations tried by the defaults grid.
     */
    private static final int[] GRID_MAX_ITERS = {1000, 200, 100};
    /**
     * Tolerances tried by the defaults grid.
     */
    private static final double[] GRID_TOLERANCES = {1e-12, 1e-9, 1e-6, 1e-4};

    /**
     * Relative error margin allowed over the reference by the selection rule.
     */
    private static final double RULE_RELATIVE_MARGIN = 0.01;

    /**
     * Added to the seed of a simulation to get the estimator seeds of the repeated reference row of the grid.
     */
    private static final long REPEATED_SEED_OFFSET = 1000L;

    /**
     * Simulation seed of the warm-up calibration.
     */
    private static final int WARM_UP_SEED = 100;

    /**
     * Number of views of the warm-up calibration.
     */
    private static final int WARM_UP_VIEWS = 12;

    /**
     * Estimator seed of the warm-up calibration.
     */
    private static final int WARM_UP_ESTIMATOR_SEED = 100;

    /**
     * Attempts to make a non converged calibration converge.
     */
    private static final int MAX_RETRIES = 3;

    /**
     * Decimals of the initial focal length error.
     */
    private static final int FOCAL_ERROR_DECIMALS = 3;

    /**
     * Execution order of the defaults grid, which runs last.
     */
    private static final int DEFAULTS_GRID_ORDER = 3;

    /**
     * Execution order of the measurement of the distant scene.
     */
    private static final int DISTANT_ORDER = 4;

    /**
     * Execution order of the measurement of the QR scene.
     */
    private static final int QR_ORDER = 5;

    /**
     * Width and height of the QR code of the QR scene.
     */
    private static final double QR_CODE_SIZE = 0.4;

    /**
     * Number of views of the QR scene.
     */
    private static final int QR_VIEWS = 20;

    /**
     * Markdown document being built.
     */
    private static final StringBuilder MARKDOWN =
            new StringBuilder("# ErrorOptimizationCameraCalibrator benchmark\n\n");

    /**
     * Writes the collected tables to the output file.
     *
     * @throws IOException if the file cannot be written.
     */
    @AfterAll
    static void writeResults() throws IOException {
        Files.createDirectories(OUTPUT.getParent());
        Files.writeString(OUTPUT, MARKDOWN.toString(), StandardCharsets.UTF_8);
        LOGGER.info("Benchmark results written to " + OUTPUT.toAbsolutePath());
    }

    /**
     * Measures time and convergence for an increasing number of views.
     *
     * @throws Exception if a simulation cannot be built.
     */
    @Test
    @Order(1)
    void calibrate_whenViewCountVaries_recordsTimeAndConvergence() throws Exception {
        // warm-up, so that JIT compilation does not distort the first measurement
        run(WARM_UP_SEED, WARM_UP_VIEWS, NOISE, WARM_UP_ESTIMATOR_SEED, 0, 0.0);

        final var rows = new ArrayList<String[]>();
        for (final var views : TIME_VIEWS) {
            rows.add(timeRow(views, run(1, views, NOISE, 1, 0, 0.0)));
        }

        table("Time and convergence vs. number of views (circles pattern, " + NOISE
                        + " px noise, default settings, seed 1)",
                new String[]{"views", "N (markers)", "M (parameters)", "total ms", "fit ms", "passes", "ms/pass",
                        "µs/pass/view", "converged", "initial err (px)", "fitted err (px)", "f err (%)",
                        "pp err (px)", "k1 err (%)"}, rows);
    }

    /**
     * Measures how often the fit does not converge, and why.
     *
     * @throws Exception if a simulation cannot be built.
     */
    @Test
    @Order(2)
    void calibrate_whenSeedsVary_recordsNonConvergenceRate() throws Exception {
        final var summary = new ArrayList<String[]>();
        final var details = new ArrayList<String[]>();
        for (final var views : new int[]{12, 20}) {
            var notConverged = 0;
            var failed = 0;
            var iterationLimit = 0;
            var singular = 0;
            var other = 0;
            var retryConverges = 0;
            var totalPasses = 0L;
            // passes and outcome of every calibration (retries included), to compare two runs of the benchmark
            final var outcomes = new ArrayList<Integer>();
            // first attempt of every calibration that did not fail, converged or not, for the medians
            final var runs = new ArrayList<Run>();
            for (var seed = 0; seed < NON_CONVERGENCE_RUNS; seed++) {
                final var sim = new CalibrationSimulation(seed, views, NOISE);
                final var r = run(sim, seed, 0, 0.0);
                outcomes.add(outcome(r));
                totalPasses += r.passes;
                if (r.failed) {
                    failed++;
                    continue;
                }
                runs.add(r);
                if (r.converged) {
                    continue;
                }
                notConverged++;
                final String reason;
                if (r.fitFailure == null) {
                    // the solver converged, but its parameters were worse than the initial ones
                    reason = "fit worse than initial estimate";
                    other++;
                } else if (r.fitFailure.toLowerCase(Locale.ROOT).contains("too many iterations")) {
                    reason = "iteration limit";
                    iterationLimit++;
                } else if (r.fitFailure.toLowerCase(Locale.ROOT).contains("singular")) {
                    reason = "singular matrix";
                    singular++;
                } else {
                    reason = r.fitFailure;
                    other++;
                }

                // same data (same simulation), calibrated again: a seeded calibration gives the same result, so each
                // attempt uses another estimator seed
                var converges = false;
                for (var attempt = 0; attempt < MAX_RETRIES && !converges; attempt++) {
                    final var retry = run(sim, seed + NON_CONVERGENCE_RUNS * (attempt + 1L), 0, 0.0);
                    outcomes.add(outcome(retry));
                    totalPasses += retry.passes;
                    converges = !retry.failed && retry.converged;
                }
                if (converges) {
                    retryConverges++;
                }
                details.add(new String[]{String.valueOf(views), String.valueOf(seed), reason,
                        f(r.initialFocalError, FOCAL_ERROR_DECIMALS), f(r.initialError, 4), f(r.passes, 0),
                        String.valueOf(converges)});
            }
            summary.add(new String[]{String.valueOf(views), String.valueOf(NON_CONVERGENCE_RUNS),
                    String.valueOf(notConverged), String.valueOf(failed), String.valueOf(iterationLimit),
                    String.valueOf(singular), String.valueOf(other), String.valueOf(retryConverges),
                    String.valueOf(totalPasses), f(median(runs, x -> x.passes), 1),
                    f(median(runs, x -> x.focalError), 4), f(median(runs, x -> x.principalPointError), 4),
                    f(median(runs, x -> x.k1Error), 4),
                    String.format(Locale.ROOT, "%08x", outcomes.hashCode())});
        }
        table("Non-convergence rate (" + NOISE + " px noise, default settings, simulation and estimator seeds 0-"
                        + (NON_CONVERGENCE_RUNS - 1) + ")",
                new String[]{"views", "runs", "not converged", "calibration failed", "iteration limit",
                        "singular matrix", "other", "retry converges (3 attempts)", "total passes (retries included)",
                        "median passes", "median f err (%)", "median pp err (px)", "median k1 err (%)",
                        "digest of passes"}, summary);
        table("Runs that did not converge",
                new String[]{"views", "seed", "reason", "initial f err (px)", "initial mean err (px)", "passes",
                        "retry converges"}, details);
    }

    /**
     * Compares tolerances and maximum iterations of the fit.
     *
     * @throws Exception if a simulation cannot be built.
     */
    @Test
    @Order(DEFAULTS_GRID_ORDER)
    void calibrate_whenFitSettingsVary_recordsDefaultsGrid() throws Exception {
        final var rows = new ArrayList<String[]>();
        final var stats = new ArrayList<double[]>();

        // every row uses the same estimator seeds (the seed of its simulation), so the rows differ only by their
        // settings. The defaults are measured a second time with other estimator seeds on the same data: the
        // difference between both rows is the spread caused by the initial estimate, which the other rows must be
        // read against
        final var repeated = new ArrayList<Run>();
        var repeatedNotConverged = 0;
        for (var seed = 0; seed < GRID_SEEDS; seed++) {
            final var r = run(seed, GRID_VIEWS, NOISE, seed + REPEATED_SEED_OFFSET, GRID_MAX_ITERS[0],
                    GRID_TOLERANCES[0]);
            if (r.failed || !r.converged) {
                repeatedNotConverged++;
            }
            if (!r.failed) {
                repeated.add(r);
            }
        }
        final var spreadRow = new String[]{"reference (other estimator seeds)", "",
                String.valueOf(repeatedNotConverged), f(median(repeated, x -> x.totalMs), 0),
                f(median(repeated, x -> x.passes), 0),
                f(median(repeated, x -> x.focalError), 4), f(median(repeated, x -> x.principalPointError), 4),
                f(median(repeated, x -> x.k1Error), 4), "spread of the initial estimate only"};

        for (final var tol : GRID_TOLERANCES) {
            for (final var iters : GRID_MAX_ITERS) {
                final var runs = new ArrayList<Run>();
                var notConverged = 0;
                for (var seed = 0; seed < GRID_SEEDS; seed++) {
                    final var r = run(seed, GRID_VIEWS, NOISE, seed, iters, tol);
                    if (r.failed || !r.converged) {
                        notConverged++;
                    }
                    if (!r.failed) {
                        runs.add(r);
                    }
                }
                final var s = new double[]{tol, iters, notConverged, median(runs, x -> x.totalMs),
                        median(runs, x -> x.passes), median(runs, x -> x.focalError),
                        median(runs, x -> x.principalPointError), median(runs, x -> x.k1Error)};
                stats.add(s);
                rows.add(new String[]{String.format(Locale.ROOT, "%.0e", tol), String.valueOf(iters),
                        String.valueOf(notConverged), f(s[3], 0), f(s[4], 0), f(s[5], 4), f(s[6], 4), f(s[7], 4),
                        ""});
            }
        }

        // rule: largest tolerance and smallest number of iterations whose median errors are not more than 1%
        // (relative) above the ones of the reference (first row: the tightest tolerance and the most iterations) and
        // whose non-convergence is not higher
        final var base = stats.get(0);
        double[] winner = null;
        var winnerIndex = -1;
        for (var i = 0; i < stats.size(); i++) {
            final var s = stats.get(i);
            final var ok = s[2] <= base[2] && within(s[5], base[5]) && within(s[6], base[6]) && within(s[7], base[7]);
            rows.get(i)[8] = String.valueOf(ok);
            if (ok && (winner == null || s[0] > winner[0] || (s[0] == winner[0] && s[1] < winner[1]))) {
                winner = s;
                winnerIndex = i;
            }
        }
        rows.add(spreadRow);
        table("Defaults grid (" + GRID_VIEWS + " views, " + NOISE + " px noise, " + GRID_SEEDS
                        + " seeds per row, medians)",
                new String[]{"tolerance", "max iters", "not converged", "median total ms", "median passes",
                        "median f err (%)", "median pp err (px)", "median k1 err (%)", "meets rule"}, rows);
        final var text = winner == null ? "No combination meets the rule."
                : String.format(Locale.ROOT, "Winner of the rule: tolerance %.0e, max iterations %d (row %d).",
                winner[0], (int) winner[1], winnerIndex + 1);
        LOGGER.info(text);
        MARKDOWN.append(text).append("\n\n");
    }

    /**
     * Measures the convergence on the circles pattern seen from very far without noise (issue #94), with and without
     * each one of the two fits of the initial estimate: the least squares fit of the homographies and the refinement
     * of the image of absolute conic.
     *
     * @throws Exception if a simulation cannot be built.
     */
    @Test
    @Order(DISTANT_ORDER)
    void calibrate_whenViewsAreDistant_recordsConvergencePerConfiguration() throws Exception {
        final var rows = new ArrayList<String[]>();
        rows.add(distantRow("all", true, true));
        rows.add(distantRow("homography fit disabled", false, true));
        rows.add(distantRow("conic refinement disabled", true, false));
        rows.add(distantRow("both disabled", false, false));

        table("Distant scene (circles pattern, no noise, 20-29 views, simulation and estimator seeds 0-"
                + (NON_CONVERGENCE_RUNS - 1) + ")", convergenceHeader(), rows);
    }

    /**
     * Measures the convergence with a QR pattern, which has only 4 markers per view.
     *
     * @throws Exception if a simulation cannot be built.
     */
    @Test
    @Order(QR_ORDER)
    void calibrate_whenPatternIsQr_recordsConvergence() throws Exception {
        final var runs = IntStream.range(0, NON_CONVERGENCE_RUNS).parallel().mapToObj(seed -> {
            try {
                final var pattern = new QRPattern2D();
                pattern.setCodeWidth(QR_CODE_SIZE);
                pattern.setCodeHeight(QR_CODE_SIZE);
                final var sim = new CalibrationSimulation(seed, QR_VIEWS, NOISE, pattern);
                final var calibrator = sim.createCalibrator();
                calibrator.setSeed((long) seed);
                return convergence(calibrator, sim.focalLength);
            } catch (final Exception e) {
                throw new IllegalStateException(e);
            }
        }).toList();

        table("QR scene (4 markers per view, a QR code " + QR_CODE_SIZE + " m wide, " + QR_VIEWS + " views, "
                        + NOISE + " px noise, simulation and estimator seeds 0-" + (NON_CONVERGENCE_RUNS - 1) + ")",
                convergenceHeader(), List.<String[]>of(convergenceRow("all", runs)));
    }

    /**
     * Measures one configuration of the distant scene.
     *
     * @param configuration    name of the configuration.
     * @param homographyFitted whether the homographies are replaced by their least squares fit.
     * @param conicRefined     whether the image of absolute conic is refined.
     * @return cells of the row.
     */
    private static String[] distantRow(final String configuration, final boolean homographyFitted,
                                       final boolean conicRefined) {
        final var runs = IntStream.range(0, NON_CONVERGENCE_RUNS).parallel().mapToObj(seed -> {
            try {
                final var sim = CalibrationSimulation.distant(seed);
                final var calibrator = sim.createDistantCalibrator(seed);
                calibrator.setHomographyFitted(homographyFitted);
                calibrator.getIACEstimator().setResultRefined(conicRefined);
                return convergence(calibrator, sim.focalLength);
            } catch (final Exception e) {
                throw new IllegalStateException(e);
            }
        }).toList();
        return convergenceRow(configuration, runs);
    }

    /**
     * Calibrates and collects the figures of the convergence tables.
     *
     * @param calibrator  calibrator to run.
     * @param focalLength focal length of the simulated camera.
     * @return outcome of the calibration.
     * @throws Exception if the calibration cannot be run.
     */
    private static Run convergence(final ErrorOptimizationCameraCalibrator calibrator, final double focalLength)
            throws Exception {
        final var result = new Run();
        try {
            calibrator.calibrate();
        } catch (final CalibrationException e) {
            result.failed = true;
            return result;
        }
        result.converged = calibrator.isFitConverged();
        result.withoutCovariance = result.converged && calibrator.getCovariance() == null;
        result.focalError = 100.0
                * Math.abs(calibrator.getEstimatedIntrinsicParameters().getHorizontalFocalLength() - focalLength)
                / focalLength;
        return result;
    }

    /**
     * Gets the header of the convergence tables.
     *
     * @return column names.
     */
    private static String[] convergenceHeader() {
        return new String[]{"configuration", "converged", "calibration failed (before the fit)",
                "converged without covariance", "median f err (%)"};
    }

    /**
     * Builds a row of a convergence table.
     *
     * @param configuration name of the configuration.
     * @param runs          outcomes of the calibrations.
     * @return cells of the row.
     */
    private static String[] convergenceRow(final String configuration, final List<Run> runs) {
        final var completed = runs.stream().filter(run -> !run.failed).toList();
        return new String[]{configuration, String.valueOf(completed.stream().filter(run -> run.converged).count()),
                String.valueOf(runs.size() - completed.size()),
                String.valueOf(completed.stream().filter(run -> run.withoutCovariance).count()),
                f(median(completed, run -> run.focalError), 3)};
    }

    /**
     * Builds the row of the time table for one calibration.
     *
     * @param views number of views.
     * @param r outcome of the calibration.
     * @return cells of the row.
     */
    private static String[] timeRow(final int views, final Run r) {
        return new String[]{String.valueOf(views), String.valueOf(r.markers), String.valueOf(r.parameters),
                f(r.totalMs, 0), f(r.fitMs, 0), String.valueOf(r.passes), f(r.msPerPass(), 2),
                f(r.msPerPass() * MICROS_PER_MILLI / views, 1),
                r.failed ? "failed: " + r.failure : String.valueOf(r.converged), f(r.initialError, 4),
                f(r.fittedError, 4), f(r.focalError, 4), f(r.principalPointError, 4), f(r.k1Error, 4)};
    }

    /**
     * Checks whether an error is not above the reference by more than the allowed margin.
     *
     * @param value error to check.
     * @param reference reference error.
     * @return true if the error meets the rule.
     */
    private static boolean within(final double value, final double reference) {
        // one-sided: an error lower than the reference always meets the rule
        return value <= reference * (1.0 + RULE_RELATIVE_MARGIN);
    }

    /**
     * Computes the median of a value over several runs.
     *
     * @param runs outcomes of the calibrations.
     * @param getter value to take from each run.
     * @return the median, or NaN when there are no runs.
     */
    private static double median(final List<Run> runs, final ToDoubleFunction<Run> getter) {
        if (runs.isEmpty()) {
            return Double.NaN;
        }
        final var values = new ArrayList<Double>();
        for (final var r : runs) {
            values.add(getter.applyAsDouble(r));
        }
        Collections.sort(values);
        final var n = values.size();
        return n % 2 == 1 ? values.get(n / 2) : 0.5 * (values.get(n / 2 - 1) + values.get(n / 2));
    }

    /**
     * Calibrates a simulation created with the given seed, using the given estimator seed for the robust estimators of
     * the calibrator.
     *
     * @param seed seed of the simulation.
     * @param views number of views.
     * @param noise noise of the markers, in pixels.
     * @param estimatorSeed seed of the robust estimators.
     * @param maxIters maximum fit iterations, or zero to keep the default.
     * @param tolerance fit tolerance, or zero to keep the default.
     * @return outcome of the calibration.
     * @throws Exception if the simulation cannot be built.
     */
    private static Run run(final long seed, final int views, final double noise, final long estimatorSeed,
                           final int maxIters, final double tolerance) throws Exception {
        return run(new CalibrationSimulation(seed, views, noise), estimatorSeed, maxIters, tolerance);
    }

    /**
     * Calibrates a simulation. The seed of the robust estimators makes the calibration reproducible.
     *
     * @param sim simulation to calibrate.
     * @param estimatorSeed seed of the robust estimators.
     * @param maxIters maximum fit iterations, or zero to keep the default.
     * @param tolerance fit tolerance, or zero to keep the default.
     * @return outcome of the calibration.
     * @throws Exception if the calibrator cannot be configured.
     */
    private static Run run(final CalibrationSimulation sim, final long estimatorSeed, final int maxIters,
                           final double tolerance) throws Exception {
        final var result = new Run();
        final var calibrator = sim.createCalibrator();
        calibrator.setSeed(estimatorSeed);
        if (maxIters > 0) {
            calibrator.setLevenbergMarquardtMaxIters(maxIters);
        }
        if (tolerance > 0.0) {
            calibrator.setLevenbergMarquardtTolerance(tolerance);
        }

        final var start = System.nanoTime();
        try {
            calibrator.calibrate();
        } catch (final CalibrationException e) {
            result.failed = true;
            result.failure = String.valueOf(e.getCause() != null ? e.getCause() : e);
            return result;
        } finally {
            result.totalMs = (System.nanoTime() - start) / 1e6;
        }

        result.converged = calibrator.isFitConverged();
        result.fitMs = calibrator.getFitTimeNanos() / 1e6;
        result.passes = calibrator.getFitPasses();
        result.parameters = calibrator.getNumFitParameters();
        result.markers = sim.numMarkers();
        result.initialError = calibrator.getInitialReprojectionError();
        result.fittedError = calibrator.getFittedReprojectionError();
        result.fitFailure = calibrator.getFitFailureMessage();

        final var intrinsic = calibrator.getEstimatedIntrinsicParameters();
        final var distortion = calibrator.getDistortion();
        result.focalError = 100.0 * Math.abs(intrinsic.getHorizontalFocalLength() - CalibrationSimulation.FOCAL_LENGTH)
                / CalibrationSimulation.FOCAL_LENGTH;
        result.principalPointError = Math.hypot(
                intrinsic.getHorizontalPrincipalPoint() - CalibrationSimulation.PRINCIPAL_POINT_X,
                intrinsic.getVerticalPrincipalPoint() - CalibrationSimulation.PRINCIPAL_POINT_Y);
        result.k1Error = 100.0 * Math.abs(distortion.getK1() - CalibrationSimulation.K1)
                / Math.abs(CalibrationSimulation.K1);
        if (sim.initialIntrinsic != null) {
            result.initialFocalError = Math.abs(sim.initialIntrinsic.getHorizontalFocalLength()
                    - CalibrationSimulation.FOCAL_LENGTH);
        }
        return result;
    }

    /**
     * Summarizes a run in one number (passes, or -1 when failed, doubled and flagged when converged), so that two
     * executions of the benchmark can be compared.
     *
     * @param r outcome of the calibration.
     * @return the summary number.
     */
    private static int outcome(final Run r) {
        return r.failed ? -1 : 2 * r.passes + (r.converged ? 1 : 0);
    }

    /**
     * Formats a number with a fixed number of decimals.
     *
     * @param value number to format.
     * @param decimals number of decimals.
     * @return formatted number.
     */
    private static String f(final double value, final int decimals) {
        return String.format(Locale.ROOT, "%." + decimals + "f", value);
    }

    /**
     * Logs a Markdown table and appends it to the output document.
     *
     * @param title title of the section.
     * @param header column names.
     * @param rows cells of each row.
     */
    private static void table(final String title, final String[] header, final List<String[]> rows) {
        final var sb = new StringBuilder();
        sb.append("## ").append(title).append("\n\n");
        sb.append("| ").append(String.join(" | ", header)).append(" |\n");
        sb.append("|").append("---|".repeat(header.length)).append("\n");
        for (final var row : rows) {
            sb.append("| ").append(String.join(" | ", row)).append(" |\n");
        }
        sb.append("\n");
        LOGGER.info("\n" + sb);
        MARKDOWN.append(sb);
    }

    /**
     * Outcome of one calibration.
     */
    private static final class Run {
        /**
         * Whether the calibration failed.
         */
        boolean failed;

        /**
         * Cause of the failure.
         */
        String failure;

        /**
         * Whether the fit converged.
         */
        boolean converged;

        /**
         * Whether the fit converged but no covariance was obtained.
         */
        boolean withoutCovariance;

        /**
         * Total calibration time, in milliseconds.
         */
        double totalMs;

        /**
         * Time spent in the fit, in milliseconds.
         */
        double fitMs;

        /**
         * Number of fit passes.
         */
        int passes;

        /**
         * Number of fitted parameters.
         */
        int parameters;

        /**
         * Number of markers of all the views.
         */
        int markers;

        /**
         * Reprojection error before the fit, in pixels.
         */
        double initialError;

        /**
         * Reprojection error after the fit, in pixels.
         */
        double fittedError;

        /**
         * Focal length error of the initial estimate, in pixels.
         */
        double initialFocalError;

        /**
         * Focal length error, as a percentage.
         */
        double focalError;

        /**
         * Principal point error, in pixels.
         */
        double principalPointError;

        /**
         * First distortion coefficient error, as a percentage.
         */
        double k1Error;

        /**
         * Failure message of the fit.
         */
        String fitFailure;

        /**
         * Gets the mean time of a fit pass.
         *
         * @return milliseconds per pass, or NaN when there were no passes.
         */
        double msPerPass() {
            return passes > 0 ? fitMs / passes : Double.NaN;
        }
    }
}
