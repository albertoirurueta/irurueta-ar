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

package com.irurueta.ar;

import java.io.IOException;
import java.lang.management.ManagementFactory;
import java.lang.management.MemoryPoolMXBean;
import java.lang.management.MemoryType;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.function.Consumer;
import java.util.function.Supplier;
import java.util.logging.Logger;

/**
 * Utilities shared by the benchmarks: reading their parameters, measuring time and heap use, describing the machine
 * where they run and writing their results.
 */
public final class BenchmarkHelper {

    /**
     * Number of runs made before measuring, so that the virtual machine compiles the code.
     */
    public static final int WARM_UP_RUNS = 5;

    /**
     * Number of measured runs, whose median time is reported.
     */
    public static final int MEASURED_RUNS = 9;

    /**
     * Logger of the benchmark results.
     */
    private static final Logger LOGGER = Logger.getLogger(BenchmarkHelper.class.getName());

    /**
     * Directory where results are written.
     */
    private static final Path OUTPUT_DIRECTORY = Path.of("target", "benchmark");

    /**
     * Nanoseconds in a second.
     */
    private static final double NANOS_PER_SECOND = 1e9;

    /**
     * Bytes in a megabyte.
     */
    private static final long BYTES_PER_MEGABYTE = 1_000_000L;

    /**
     * Prevents instantiation.
     */
    private BenchmarkHelper() {
    }

    /**
     * Reads an integer parameter of a benchmark from a system property.
     *
     * @param name         name of the system property.
     * @param defaultValue value used when the property is not set.
     * @param minimum      smallest accepted value of the property.
     * @param unit         what the value counts, used in the error message.
     * @return value of the property, or the default value if it is not set.
     * @throws IllegalArgumentException if the property is not an integer or it is smaller than the minimum.
     */
    public static int intProperty(final String name, final int defaultValue, final int minimum, final String unit) {
        final var text = System.getProperty(name);
        if (text == null) {
            return defaultValue;
        }

        final int value;
        try {
            value = Integer.parseInt(text);
        } catch (final NumberFormatException e) {
            throw new IllegalArgumentException(name + ": an integer is required, but was '" + text + "'", e);
        }

        if (value < minimum) {
            throw new IllegalArgumentException(
                    name + ": at least " + minimum + " " + unit + " are required, but was " + value);
        }
        return value;
    }

    /**
     * Gets the median of some values. When there is an even number of them, it is the mean of the two central ones.
     *
     * @param values values, which are not modified.
     * @return the median.
     * @throws IllegalArgumentException if there are no values.
     */
    public static double median(final double[] values) {
        if (values.length == 0) {
            throw new IllegalArgumentException("values must not be empty");
        }

        final var sorted = values.clone();
        Arrays.sort(sorted);
        final var middle = sorted.length / 2;
        return sorted.length % 2 == 0 ? (sorted[middle - 1] + sorted[middle]) / 2.0 : sorted[middle];
    }

    /**
     * Measures the time of an operation, after warming it up.
     *
     * @param operation operation to be measured.
     * @return median time of the measured runs, in seconds.
     */
    public static double medianSeconds(final Runnable operation) {
        return medianSeconds(() -> null, ignored -> operation.run());
    }

    /**
     * Measures the time of an operation that needs new data for each run, after warming it up. The preparation of the
     * data is not timed.
     *
     * @param preparation supplies the data of one run.
     * @param operation   operation to be measured.
     * @param <T>         type of the data.
     * @return median time of the measured runs, in seconds.
     */
    public static <T> double medianSeconds(final Supplier<T> preparation, final Consumer<T> operation) {
        for (var i = 0; i < WARM_UP_RUNS; i++) {
            operation.accept(preparation.get());
        }

        final var seconds = new double[MEASURED_RUNS];
        for (var i = 0; i < MEASURED_RUNS; i++) {
            final var data = preparation.get();
            final var start = System.nanoTime();
            operation.accept(data);
            seconds[i] = (System.nanoTime() - start) / NANOS_PER_SECOND;
        }
        return median(seconds);
    }

    /**
     * Collects garbage and resets the peak use of the heap, so that {@link #peakHeapBytes()} only accounts for what
     * happens afterwards.
     */
    public static void resetPeakHeap() {
        System.gc();
        ManagementFactory.getMemoryPoolMXBeans().stream()
                .filter(pool -> pool.getType() == MemoryType.HEAP)
                .forEach(MemoryPoolMXBean::resetPeakUsage);
    }

    /**
     * Gets the peak use of the heap since the last call to {@link #resetPeakHeap()}.
     *
     * @return sum of the peak bytes used by every heap memory pool.
     */
    public static long peakHeapBytes() {
        return ManagementFactory.getMemoryPoolMXBeans().stream()
                .filter(pool -> pool.getType() == MemoryType.HEAP)
                .mapToLong(pool -> pool.getPeakUsage().getUsed())
                .sum();
    }

    /**
     * Gets the current use of the heap, which includes garbage that has not been collected yet.
     *
     * @return sum of the bytes used by every heap memory pool.
     */
    public static long usedHeapBytes() {
        return ManagementFactory.getMemoryPoolMXBeans().stream()
                .filter(pool -> pool.getType() == MemoryType.HEAP)
                .mapToLong(pool -> pool.getUsage().getUsed())
                .sum();
    }

    /**
     * Collects garbage and gets the use of the heap that remains, which is the memory of the objects that are still
     * referenced.
     *
     * @return sum of the bytes used by every heap memory pool after a collection.
     */
    public static long retainedHeapBytes() {
        System.gc();
        return usedHeapBytes();
    }

    /**
     * Describes the machine and the virtual machine where a benchmark runs. The model of the processor is not
     * available from Java, so it is not included.
     *
     * @return architecture, virtual machine, Java version, number of processors and maximum heap size.
     */
    public static String environment() {
        final var runtime = Runtime.getRuntime();
        return System.getProperty("os.arch") + ", " + System.getProperty("java.vm.name") + ", Java "
                + System.getProperty("java.version") + ", " + runtime.availableProcessors()
                + " available processors, " + runtime.maxMemory() / BYTES_PER_MEGABYTE + " MB of maximum heap";
    }

    /**
     * Writes the results of a benchmark to {@code target/benchmark/} and logs them.
     *
     * @param fileName name of the file.
     * @param markdown results in Markdown.
     * @throws IOException if the file cannot be written.
     */
    public static void write(final String fileName, final String markdown) throws IOException {
        write(OUTPUT_DIRECTORY, fileName, markdown);
    }

    /**
     * Writes the results of a benchmark to a directory, creating it if needed, and logs them.
     *
     * @param directory directory of the file.
     * @param fileName  name of the file.
     * @param markdown  results in Markdown.
     * @throws IOException if the file cannot be written.
     */
    static void write(final Path directory, final String fileName, final String markdown) throws IOException {
        Files.createDirectories(directory);
        Files.writeString(directory.resolve(fileName), markdown, StandardCharsets.UTF_8);
        LOGGER.info(() -> "\n" + markdown);
    }
}
