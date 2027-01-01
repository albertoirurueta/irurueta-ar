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

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.extension.ExtendWith;
import org.junit.jupiter.api.io.TempDir;
import org.mockito.ArgumentCaptor;
import org.mockito.Captor;
import org.mockito.Mock;
import org.mockito.junit.jupiter.MockitoExtension;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashSet;
import java.util.function.Consumer;
import java.util.function.Supplier;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

/**
 * Tests of {@link BenchmarkHelper}.
 */
@ExtendWith(MockitoExtension.class)
class BenchmarkHelperTest {

    /**
     * System property read by the tests.
     */
    private static final String PROPERTY = "benchmarkHelperTest.views";

    /**
     * Unit of the property read by the tests.
     */
    private static final String UNIT = "views";

    /**
     * Default value of the property.
     */
    private static final int DEFAULT_VALUE = 10;

    /**
     * Minimum value of the property.
     */
    private static final int MINIMUM = 2;

    /**
     * Valid value of the property, different from the default and the minimum.
     */
    private static final int VALUE = 20;

    /**
     * Total number of runs of a measured operation.
     */
    private static final int TOTAL_RUNS = 14;

    /**
     * Median of the values when there is an odd number of them.
     */
    private static final double ODD_MEDIAN = 3.0;

    /**
     * Size in bytes of the array kept to check the heap that remains after a collection.
     */
    private static final int RETAINED_BYTES = 64 * 1024 * 1024;

    /**
     * Median of the values when there is an even number of them.
     */
    private static final double EVEN_MEDIAN = 2.5;

    /**
     * Operation to be measured.
     */
    @Mock
    private Runnable operation;

    /**
     * Supplier of the data of each run.
     */
    @Mock
    private Supplier<Object> preparation;

    /**
     * Operation to be measured that receives the data of each run.
     */
    @Mock
    private Consumer<Object> consumer;

    /**
     * Captor of the data received by the measured operation.
     */
    @Captor
    private ArgumentCaptor<Object> dataCaptor;

    /**
     * Clears the system property set by a test.
     */
    @AfterEach
    void tearDown() {
        System.clearProperty(PROPERTY);
    }

    /**
     * When the property is not set, the default value is returned.
     */
    @Test
    void intProperty_whenNotSet_returnsDefaultValue() {
        assertEquals(DEFAULT_VALUE, BenchmarkHelper.intProperty(PROPERTY, DEFAULT_VALUE, MINIMUM, UNIT));
    }

    /**
     * When the property has a valid value, it is returned.
     */
    @Test
    void intProperty_whenValid_returnsValue() {
        System.setProperty(PROPERTY, Integer.toString(VALUE));

        assertEquals(VALUE, BenchmarkHelper.intProperty(PROPERTY, DEFAULT_VALUE, MINIMUM, UNIT));
    }

    /**
     * When the property is equal to the minimum, it is returned.
     */
    @Test
    void intProperty_whenEqualToMinimum_returnsValue() {
        System.setProperty(PROPERTY, Integer.toString(MINIMUM));

        assertEquals(MINIMUM, BenchmarkHelper.intProperty(PROPERTY, DEFAULT_VALUE, MINIMUM, UNIT));
    }

    /**
     * When the property is below the minimum, an exception naming the property and the minimum is thrown.
     */
    @Test
    void intProperty_whenBelowMinimum_throwsIllegalArgumentException() {
        System.setProperty(PROPERTY, "1");

        final var e = assertThrows(IllegalArgumentException.class,
                () -> BenchmarkHelper.intProperty(PROPERTY, DEFAULT_VALUE, MINIMUM, UNIT));

        assertEquals(PROPERTY + ": at least 2 views are required, but was 1", e.getMessage());
    }

    /**
     * When the property is not a number, an exception naming the property and the value is thrown.
     */
    @Test
    void intProperty_whenNotNumeric_throwsIllegalArgumentException() {
        System.setProperty(PROPERTY, "many");

        final var e = assertThrows(IllegalArgumentException.class,
                () -> BenchmarkHelper.intProperty(PROPERTY, DEFAULT_VALUE, MINIMUM, UNIT));

        assertTrue(e.getMessage().contains(PROPERTY));
        assertTrue(e.getMessage().contains("many"));
    }

    /**
     * When there is an odd number of unsorted values, the central one is returned and the values are not modified.
     */
    @Test
    void median_whenOddNumberOfUnsortedValues_returnsCentralValueWithoutModifyingThem() {
        final var values = new double[]{5.0, 1.0, 4.0, 2.0, 3.0};

        assertEquals(ODD_MEDIAN, BenchmarkHelper.median(values));
        assertArrayEquals(new double[]{5.0, 1.0, 4.0, 2.0, 3.0}, values);
    }

    /**
     * When there is an even number of values, the mean of the two central ones is returned.
     */
    @Test
    void median_whenEvenNumberOfValues_returnsMeanOfCentralValues() {
        final var values = new double[]{4.0, 1.0, 3.0, 2.0};

        assertEquals(EVEN_MEDIAN, BenchmarkHelper.median(values));
    }

    /**
     * When there are no values, an exception is thrown.
     */
    @Test
    void median_whenEmpty_throwsIllegalArgumentException() {
        final var values = new double[0];

        assertThrows(IllegalArgumentException.class, () -> BenchmarkHelper.median(values));
    }

    /**
     * When an operation is measured, it is run for the warm-up and for the measurements.
     */
    @Test
    void medianSeconds_whenOperation_runsItForWarmUpAndMeasurements() {
        final var seconds = BenchmarkHelper.medianSeconds(operation);

        assertTrue(seconds >= 0.0);
        verify(operation, times(TOTAL_RUNS)).run();
    }

    /**
     * When an operation needs data, new data is prepared for each run.
     */
    @Test
    void medianSeconds_whenPreparationGiven_preparesNewDataForEachRun() {
        when(preparation.get()).thenAnswer(invocation -> new Object());

        final var seconds = BenchmarkHelper.medianSeconds(preparation, consumer);

        assertTrue(seconds >= 0.0);
        verify(preparation, times(TOTAL_RUNS)).get();
        verify(consumer, times(TOTAL_RUNS)).accept(dataCaptor.capture());
        assertEquals(TOTAL_RUNS, new HashSet<>(dataCaptor.getAllValues()).size());
    }

    /**
     * When the peak use of the heap has been reset, the peak is positive.
     */
    @Test
    void peakHeapBytes_whenPeakReset_returnsPositiveValue() {
        BenchmarkHelper.resetPeakHeap();

        assertTrue(BenchmarkHelper.peakHeapBytes() > 0L);
    }

    /**
     * The heap in use is positive.
     */
    @Test
    void usedHeapBytes_whenCalled_returnsPositiveValue() {
        assertTrue(BenchmarkHelper.usedHeapBytes() > 0L);
    }

    /**
     * An array that is still referenced is part of the heap that remains after a collection.
     */
    @Test
    void retainedHeapBytes_whenArrayIsReferenced_includesIt() {
        final var before = BenchmarkHelper.retainedHeapBytes();

        final var array = new byte[RETAINED_BYTES];
        final var after = BenchmarkHelper.retainedHeapBytes();

        assertEquals(RETAINED_BYTES, array.length);
        assertTrue(after - before >= RETAINED_BYTES / 2);
    }

    /**
     * When the environment is described, the Java version is included.
     */
    @Test
    void environment_whenCalled_containsJavaVersion() {
        assertTrue(BenchmarkHelper.environment().contains(System.getProperty("java.version")));
    }

    /**
     * When the directory does not exist, it is created and the results are written in UTF-8.
     *
     * @param directory temporary directory.
     * @throws IOException if the file cannot be written or read.
     */
    @Test
    void write_whenDirectoryDoesNotExist_createsItAndWritesUtf8File(@TempDir final Path directory)
            throws IOException {
        final var output = directory.resolve("benchmark");
        final var markdown = "| \u00b5s |\n";

        BenchmarkHelper.write(output, "results.md", markdown);

        assertEquals(markdown, Files.readString(output.resolve("results.md"), StandardCharsets.UTF_8));
    }
}
