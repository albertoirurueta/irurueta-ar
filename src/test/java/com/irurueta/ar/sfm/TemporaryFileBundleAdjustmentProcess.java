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

import java.lang.management.ManagementFactory;
import java.nio.file.Path;
import java.time.Duration;
import java.util.ArrayList;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;
import java.util.logging.Level;
import java.util.logging.Logger;

/**
 * A process that writes a large scene into a {@link TemporaryFileReconstructionStorage}, with points and samples on
 * disk, and adjusts all of it with a {@link TemporaryFileBundleAdjuster}, logging how it went.
 * <p>
 * The scene is written in blocks that are generated and then discarded, so that it is never held in memory.
 */
final class TemporaryFileBundleAdjustmentProcess {

    /**
     * Number of views of the scene.
     */
    static final int VIEWS = 20;

    /**
     * Number of points of the scene.
     */
    static final int POINTS = 100_000;

    /**
     * Number of views that see each point.
     */
    static final int VIEWS_PER_POINT = 5;

    /**
     * Standard deviation of the noise of each coordinate of the samples, in pixels.
     */
    static final double NOISE = 0.5;

    /**
     * Name of the logged maximum size of the heap, in bytes.
     */
    static final String MAX_MEMORY = "maxMemory";

    /**
     * Name of the logged highest number of bytes of the heap in use, including objects not yet collected.
     */
    static final String PEAK_HEAP = "peakHeap";

    /**
     * Name of the logged time taken to write the scene, in milliseconds.
     */
    static final String WRITE_MILLIS = "writeMillis";

    /**
     * Name of the logged time taken by the adjustment, in milliseconds.
     */
    static final String ADJUST_MILLIS = "adjustMillis";

    /**
     * Name of the logged number of passes of the solver over the samples.
     */
    static final String PASSES = "passes";

    /**
     * Name of the logged error before the adjustment, in pixels.
     */
    static final String INITIAL_ERROR = "initialError";

    /**
     * Name of the logged error after the adjustment, in pixels.
     */
    static final String FINAL_ERROR = "finalError";

    /**
     * Name of the logged indication of whether the adjustment converged.
     */
    static final String CONVERGED = "converged";

    /**
     * Name of the logged number of cameras changed by the adjustment.
     */
    static final String CHANGED_VIEWS = "changedViews";

    /**
     * Name of the logged number of points changed by the adjustment.
     */
    static final String CHANGED_POINTS = "changedPoints";

    /**
     * Number of points generated and written at once.
     */
    private static final int BLOCK = 1000;

    /**
     * Time between two readings of the heap, in milliseconds.
     */
    private static final long SAMPLING_MILLIS = 10;

    /**
     * Time budget of an adjustment without limit.
     */
    private static final int NO_LIMIT = Integer.MAX_VALUE;

    /**
     * Logger of the measures.
     */
    private static final Logger LOGGER = Logger.getLogger(TemporaryFileBundleAdjustmentProcess.class.getName());

    /**
     * Constructor.
     */
    private TemporaryFileBundleAdjustmentProcess() {
    }

    /**
     * Writes the scene, adjusts it and logs the measures, each as {@code name=value}.
     *
     * @param args directory of the temporary files.
     * @throws InterruptedException if the thread is interrupted while waiting for the sampling of the heap to end.
     */
    public static void main(final String[] args) throws InterruptedException {
        try (var storage = new TemporaryFileReconstructionStorage(TemporaryFileReconstructionStorageConfiguration
                .make()
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true)
                .setDirectory(Path.of(args[0])))) {
            log(MAX_MEMORY, Runtime.getRuntime().maxMemory());

            final var writeStart = System.nanoTime();
            write(storage);
            log(WRITE_MILLIS, millisSince(writeStart));

            adjust(storage);
        }
    }

    /**
     * Adjusts all the stored cameras and points, and logs the measures of the adjustment.
     *
     * @param storage storage holding the scene.
     * @throws InterruptedException if the thread is interrupted while waiting for the sampling of the heap to end.
     */
    private static void adjust(final ReconstructionStorage storage) throws InterruptedException {
        final var configuration = new SparseReconstructorConfiguration();
        final var reconstruction = new SparseReconstruction(storage, new PointEstimation(configuration),
                configuration);
        final var adjuster = new MeasuredAdjuster();
        final var adjustment = new ReconstructionAdjustment(adjuster, reconstruction, () -> false);

        final var running = new AtomicBoolean(true);
        final var peakHeap = new AtomicLong();
        final var sampler = new Thread(() -> sampleHeap(running, peakHeap));
        sampler.setDaemon(true);
        sampler.start();

        final var start = System.nanoTime();
        final var changes = adjustment.adjustAll(NO_LIMIT, false);
        final var elapsed = millisSince(start);

        running.set(false);
        sampler.join();

        log(ADJUST_MILLIS, elapsed);
        log(PASSES, adjuster.numberOfPasses);
        log(INITIAL_ERROR, adjuster.initialError);
        log(FINAL_ERROR, adjuster.finalError);
        log(CONVERGED, adjuster.converged);
        log(CHANGED_VIEWS, changes.viewIds().size());
        log(CHANGED_POINTS, changes.pointIds().size());
        log(PEAK_HEAP, peakHeap.get());
    }

    /**
     * Writes the cameras, points and samples of the scene, a block of points at a time. Each block is a scene with its
     * own seed, so all of them have the same exact cameras but different points, noise and perturbations. The initial
     * cameras are the ones of the first block.
     *
     * @param storage storage where the scene is written.
     */
    private static void write(final ReconstructionStorage storage) {
        var sampleId = 0;
        for (var start = 0; start < POINTS; start += BLOCK) {
            final var input = BundleAdjustmentScene.builder()
                    .views(VIEWS)
                    .points(Math.min(BLOCK, POINTS - start))
                    .viewsPerPoint(VIEWS_PER_POINT)
                    .noise(NOISE)
                    .seed(start / BLOCK + 1L)
                    .build()
                    .createInput();
            if (start == 0) {
                input.cameras().forEach(storage::putCamera);
            }

            // samples refer to the points of the block, whose ids have to be unique in the whole scene
            var id = start;
            for (final var point : input.points()) {
                point.setId(Integer.toString(id++));
            }
            final var samples = new ArrayList<Sample2D>(input.samples().size());
            for (final var sample : input.samples()) {
                sample.setId(Integer.toString(sampleId++));
                sample.setPointId(sample.getReconstructedPoint().getId());
                sample.setInlier(true);
                samples.add(sample);
            }
            storage.putPoints(input.points());
            storage.putSamples(samples);
        }
    }

    /**
     * Keeps the highest number of bytes of the heap in use while the adjustment runs.
     *
     * @param running  true while the adjustment runs.
     * @param peakHeap highest number of bytes in use.
     */
    private static void sampleHeap(final AtomicBoolean running, final AtomicLong peakHeap) {
        final var memory = ManagementFactory.getMemoryMXBean();
        while (running.get()) {
            peakHeap.accumulateAndGet(memory.getHeapMemoryUsage().getUsed(), Math::max);
            try {
                Thread.sleep(Duration.ofMillis(SAMPLING_MILLIS));
            } catch (final InterruptedException e) {
                Thread.currentThread().interrupt();
                return;
            }
        }
    }

    /**
     * Gets the time elapsed since an instant.
     *
     * @param start instant given by {@link System#nanoTime()}.
     * @return elapsed time in milliseconds.
     */
    private static long millisSince(final long start) {
        return Duration.ofNanos(System.nanoTime() - start).toMillis();
    }

    /**
     * Logs a measure.
     *
     * @param name  name of the measure.
     * @param value its value.
     */
    private static void log(final String name, final Object value) {
        LOGGER.log(Level.INFO, () -> name + "=" + value);
    }

    /**
     * Adjuster by blocks that keeps the measures of its last result, which the adjustment of a reconstruction does not
     * give.
     */
    private static final class MeasuredAdjuster extends TemporaryFileBundleAdjuster {

        /**
         * Number of passes of the solver over the samples.
         */
        private int numberOfPasses;

        /**
         * Error before the adjustment.
         */
        private double initialError = Double.NaN;

        /**
         * Error after the adjustment.
         */
        private double finalError = Double.NaN;

        /**
         * Whether the adjustment converged.
         */
        private boolean converged;

        /**
         * Adjusts the input while measuring the time spent in each pass.
         *
         * @param input input of the adjustment.
         * @return result of the adjustment.
         * @throws ReconstructionException if the adjustment fails.
         */
        @Override
        protected BundleAdjusterResult doAdjust(final BundleAdjusterInput input) throws ReconstructionException {
            final var result = super.doAdjust(input);
            numberOfPasses = result.getNumberOfPasses();
            initialError = result.getInitialError();
            finalError = result.getFinalError();
            converged = result.isConverged();
            return result;
        }
    }
}
