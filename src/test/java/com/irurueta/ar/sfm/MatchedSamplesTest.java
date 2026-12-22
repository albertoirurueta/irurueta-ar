/*
 * Copyright (C) 2016 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.ar.SerializationHelper;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.BitSet;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Tests {@link MatchedSamples}.
 */
class MatchedSamplesTest {

    /** Quality score set on the instances under test. */
    private static final double NEW_QUALITY_SCORE = 20.0;

    /**
     * Checks the values of a newly created instance.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var samples = new MatchedSamples();

        // check default values
        assertNull(samples.getSamples());
        assertNull(samples.getCameras());
        assertNull(samples.getViewIds());
        assertNull(samples.getReconstructedPoint());
        assertEquals(MatchedSamples.DEFAULT_QUALITY_SCORE, samples.getQualityScore(), 0.0);
        assertNull(samples.getInliers());
    }

    /**
     * Checks the default samples.
     */
    @Test
    void getSamples_whenDefault_returnsNull() {
        final var samples = new MatchedSamples();

        assertNull(samples.getSamples());
    }

    /**
     * Checks that the samples can be modified.
     */
    @Test
    void setSamples_whenValid_updatesValue() {
        final var samples = new MatchedSamples();

        final var s = new Sample2D[1];
        samples.setSamples(s);

        assertSame(s, samples.getSamples());
    }

    /**
     * Checks the default cameras.
     */
    @Test
    void getCameras_whenDefault_returnsNull() {
        final var samples = new MatchedSamples();

        assertNull(samples.getCameras());
    }

    /**
     * Checks that the cameras can be modified.
     */
    @Test
    void setCameras_whenValid_updatesValue() {
        final var samples = new MatchedSamples();

        final var cams = new EstimatedCamera[1];
        samples.setCameras(cams);

        assertSame(cams, samples.getCameras());
    }

    /**
     * Checks the default view identifiers.
     */
    @Test
    void getViewIds_whenDefault_returnsNull() {
        final var samples = new MatchedSamples();

        assertNull(samples.getViewIds());
    }

    /**
     * Checks that the view identifiers can be modified.
     */
    @Test
    void setViewIds_whenValid_updatesValue() {
        final var samples = new MatchedSamples();

        final var ids = new int[1];
        samples.setViewIds(ids);

        assertSame(ids, samples.getViewIds());
    }

    /**
     * Checks the default reconstructed point.
     */
    @Test
    void getReconstructedPoint_whenDefault_returnsNull() {
        final var samples = new MatchedSamples();

        assertNull(samples.getReconstructedPoint());
    }

    /**
     * Checks that the reconstructed point can be modified when there are no samples.
     */
    @Test
    void setReconstructedPoint_whenNoSamples_updatesValue() {
        final var samples = new MatchedSamples();

        final var rp = new ReconstructedPoint3D();
        samples.setReconstructedPoint(rp);

        assertSame(rp, samples.getReconstructedPoint());
    }

    /**
     * Checks that a new reconstructed point is also set on the existing samples.
     */
    @Test
    void setReconstructedPoint_whenSamplesSet_propagatesToSamples() {
        final var samples = new MatchedSamples();

        samples.setReconstructedPoint(new ReconstructedPoint3D());

        final var s = new Sample2D[1];
        s[0] = new Sample2D();
        samples.setSamples(s);

        final var rp = new ReconstructedPoint3D();
        samples.setReconstructedPoint(rp);

        assertSame(rp, samples.getReconstructedPoint());
        assertSame(rp, s[0].getReconstructedPoint());
    }

    /**
     * Checks the default quality score.
     */
    @Test
    void getQualityScore_whenDefault_returnsDefaultValue() {
        final var samples = new MatchedSamples();

        assertEquals(MatchedSamples.DEFAULT_QUALITY_SCORE, samples.getQualityScore(), 0.0);
    }

    /**
     * Checks that the quality score can be modified.
     */
    @Test
    void setQualityScore_whenValid_updatesValue() {
        final var samples = new MatchedSamples();

        samples.setQualityScore(NEW_QUALITY_SCORE);

        assertEquals(NEW_QUALITY_SCORE, samples.getQualityScore(), 0.0);
    }

    /**
     * Checks the default inliers.
     */
    @Test
    void getInliers_whenDefault_returnsNull() {
        final var samples = new MatchedSamples();

        assertNull(samples.getInliers());
    }

    /**
     * Checks that the inliers can be modified.
     */
    @Test
    void setInliers_whenValid_updatesValue() {
        final var samples = new MatchedSamples();

        final var inliers = new BitSet();
        samples.setInliers(inliers);

        assertSame(inliers, samples.getInliers());
    }

    /**
     * Checks that all values survive serialization and deserialization.
     */
    @Test
    void serialize_whenAllValuesSet_preservesValues() throws IOException, ClassNotFoundException {
        final var samples1 = new MatchedSamples();

        // set new values
        final var s = new Sample2D[1];
        s[0] = new Sample2D();
        samples1.setSamples(s);
        final var cams = new EstimatedCamera[1];
        samples1.setCameras(cams);
        final var ids = new int[1];
        samples1.setViewIds(ids);
        final var rp = new ReconstructedPoint3D();
        samples1.setReconstructedPoint(rp);
        samples1.setQualityScore(NEW_QUALITY_SCORE);
        final var inliers = new BitSet();
        samples1.setInliers(inliers);

        // check
        assertSame(s, samples1.getSamples());
        assertSame(cams, samples1.getCameras());
        assertSame(samples1.getViewIds(), ids);
        assertSame(samples1.getReconstructedPoint(), rp);
        assertEquals(NEW_QUALITY_SCORE, samples1.getQualityScore(), 0.0);
        assertSame(samples1.getInliers(), inliers);

        // serialize and deserialize
        final var bytes = SerializationHelper.serialize(samples1);
        final var samples2 = SerializationHelper.<MatchedSamples>deserialize(bytes);

        // check
        assertNotSame(samples1.getSamples(), samples2.getSamples());
        assertEquals(samples1.getSamples().length, samples2.getSamples().length);
        assertArrayEquals(samples1.getCameras(), samples2.getCameras());
        assertArrayEquals(samples1.getViewIds(), samples2.getViewIds());
        assertNotSame(samples1.getReconstructedPoint(), samples2.getReconstructedPoint());
        assertEquals(samples1.getQualityScore(), samples2.getQualityScore(), 0.0);
        assertEquals(samples1.getInliers(), samples2.getInliers());
    }
}
