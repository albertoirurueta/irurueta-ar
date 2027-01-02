/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.ValueSource;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests for {@link ViewStatistics}.
 */
class ViewStatisticsTest {

    /**
     * Id of the view.
     */
    private static final int VIEW_ID = 2;

    /**
     * Number of samples of the view.
     */
    private static final int SAMPLES = 120;

    /**
     * Number of matches of the view.
     */
    private static final int MATCHES = 100;

    /**
     * Number of inliers of the view.
     */
    private static final int INLIERS = 90;

    /**
     * Ratio of inliers of the view.
     */
    private static final double INLIER_RATIO = 0.9;

    /**
     * Median reprojection error of the view.
     */
    private static final double MEDIAN_ERROR = 0.5;

    /**
     * Ratio of inliers below its range.
     */
    private static final double TOO_SMALL_RATIO = -0.1;

    /**
     * Ratio of inliers above its range.
     */
    private static final double TOO_LARGE_RATIO = 1.1;

    /**
     * Number of inlier points of the view.
     */
    private static final int POINTS = 80;

    /**
     * Checks that all values are kept.
     */
    @Test
    void constructor_whenValid_keepsValues() {
        final var statistics = new ViewStatistics(
                VIEW_ID, true, SAMPLES, MATCHES, INLIERS, INLIER_RATIO, MEDIAN_ERROR, POINTS);

        assertEquals(VIEW_ID, statistics.viewId());
        assertTrue(statistics.accepted());
        assertEquals(SAMPLES, statistics.samples());
        assertEquals(MATCHES, statistics.matches());
        assertEquals(INLIERS, statistics.inliers());
        assertEquals(INLIER_RATIO, statistics.inlierRatio());
        assertEquals(MEDIAN_ERROR, statistics.medianReprojectionError());
        assertEquals(POINTS, statistics.activeInlierPoints());
    }

    /**
     * Checks that a view without an estimated camera can be described.
     */
    @Test
    void constructor_whenCameraNotEstimated_acceptsNaNMedianError() {
        final var statistics = new ViewStatistics(0, false, 0, 0, 0, 0.0, Double.NaN, 0);

        assertFalse(statistics.accepted());
        assertTrue(Double.isNaN(statistics.medianReprojectionError()));
    }

    /**
     * Checks that negative ids and numbers of elements are refused.
     *
     * @param viewId  id of the view.
     * @param samples number of samples.
     * @param matches number of matches.
     * @param inliers number of inliers.
     * @param points  number of points.
     */
    @ParameterizedTest
    @CsvSource({"-1,0,0,0,0", "0,-1,0,0,0", "0,0,-1,0,0", "0,0,0,-1,0", "0,0,0,0,-1"})
    void constructor_whenNegativeValue_throwsIllegalArgumentException(
            final int viewId, final int samples, final int matches, final int inliers, final int points) {
        assertThrows(IllegalArgumentException.class,
                () -> new ViewStatistics(viewId, true, samples, matches, inliers, 0.0, 0.0, points));
    }

    /**
     * Checks that a ratio outside its range is refused.
     *
     * @param inlierRatio ratio of inliers.
     */
    @ParameterizedTest
    @ValueSource(doubles = {TOO_SMALL_RATIO, TOO_LARGE_RATIO, Double.NaN})
    void constructor_whenRatioOutOfRange_throwsIllegalArgumentException(final double inlierRatio) {
        assertThrows(IllegalArgumentException.class,
                () -> new ViewStatistics(VIEW_ID, true, SAMPLES, MATCHES, INLIERS, inlierRatio, MEDIAN_ERROR,
                        POINTS));
    }

    /**
     * Checks that a negative median error is refused.
     */
    @Test
    void constructor_whenMedianErrorIsNegative_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException.class,
                () -> new ViewStatistics(VIEW_ID, true, SAMPLES, MATCHES, INLIERS, INLIER_RATIO, -MEDIAN_ERROR,
                        POINTS));
    }
}
