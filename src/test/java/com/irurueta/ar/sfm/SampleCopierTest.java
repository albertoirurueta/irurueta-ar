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

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests {@link SampleCopier}.
 */
class SampleCopierTest {

    /** Identifier of the sample being copied. */
    private static final String SAMPLE_ID = "sample";
    /** Identifier of the point being copied. */
    private static final String POINT_ID = "point";

    /**
     * Checks that a null sample gives null.
     */
    @Test
    void copy_whenNullSample_returnsNull() {
        final var copier = new SampleCopier();

        assertNull(copier.copy((Sample2D) null));
    }

    /**
     * Checks that a null point gives null.
     */
    @Test
    void copy_whenNullPoint_returnsNull() {
        final var copier = new SampleCopier();

        assertNull(copier.copy((ReconstructedPoint3D) null));
    }

    /**
     * Checks that a sample and its point are deeply copied.
     */
    @Test
    void copy_whenSample_returnsCopyWithCopiedPoint() {
        final var point = point();
        final var sample = sample(point);
        final var copier = new SampleCopier();

        final var result = copier.copy(sample);

        assertNotSame(sample, result);
        assertEquals(SAMPLE_ID, result.getId());
        assertNotSame(point, result.getReconstructedPoint());
        assertEquals(POINT_ID, result.getReconstructedPoint().getId());
        assertSame(point, sample.getReconstructedPoint());
    }

    /**
     * Checks that a sample without point is copied without point.
     */
    @Test
    void copy_whenSampleWithoutPoint_returnsCopyWithoutPoint() {
        final var copier = new SampleCopier();

        final var result = copier.copy(sample(null));

        assertNull(result.getReconstructedPoint());
    }

    /**
     * Checks that the same sample is copied only once.
     */
    @Test
    void copy_whenSameSampleTwice_returnsSameCopy() {
        final var sample = sample(point());
        final var copier = new SampleCopier();

        assertSame(copier.copy(sample), copier.copy(sample));
    }

    /**
     * Checks that the same point is copied only once.
     */
    @Test
    void copy_whenSamePointTwice_returnsSameCopy() {
        final var point = point();
        final var copier = new SampleCopier();

        assertSame(copier.copy(point), copier.copy(point));
    }

    /**
     * Checks that samples sharing a point share the copy of the point.
     */
    @Test
    void copy_whenSamplesShareAPoint_sharesTheCopiedPoint() {
        final var point = point();
        final var copier = new SampleCopier();

        final var result1 = copier.copy(sample(point));
        final var result2 = copier.copy(sample(point));

        assertNotSame(result1, result2);
        assertSame(result1.getReconstructedPoint(), result2.getReconstructedPoint());
        assertSame(result1.getReconstructedPoint(), copier.copy(point));
    }

    /**
     * Checks that samples having different points that are alike get different copies.
     */
    @Test
    void copy_whenSamplesHaveDifferentPoints_keepsDifferentPoints() {
        final var copier = new SampleCopier();

        final var result1 = copier.copy(sample(point()));
        final var result2 = copier.copy(sample(point()));

        assertNotSame(result1.getReconstructedPoint(), result2.getReconstructedPoint());
    }

    /**
     * Checks that different copiers do not share copies.
     */
    @Test
    void copy_whenDifferentCopiers_returnsDifferentCopies() {
        final var sample = sample(point());

        assertNotSame(new SampleCopier().copy(sample), new SampleCopier().copy(sample));
    }

    /**
     * Creates a reconstructed point.
     *
     * @return a new point.
     */
    private static ReconstructedPoint3D point() {
        final var point = new ReconstructedPoint3D();
        point.setId(POINT_ID);
        return point;
    }

    /**
     * Creates a sample of a point.
     *
     * @param point reconstructed point of the sample, or null.
     * @return a new sample.
     */
    private static Sample2D sample(final ReconstructedPoint3D point) {
        final var sample = new Sample2D();
        sample.setId(SAMPLE_ID);
        sample.setReconstructedPoint(point);
        return sample;
    }
}
