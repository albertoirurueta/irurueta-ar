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
import com.irurueta.geometry.InhomogeneousPoint2D;
import org.junit.jupiter.api.Test;
import org.mockito.MockMakers;

import java.io.IOException;
import java.util.BitSet;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;
import static org.mockito.Mockito.withSettings;

/**
 * Tests {@link MatchedSamples}.
 */
class MatchedSamplesTest {

    /** Quality score set on the instances under test. */
    private static final double NEW_QUALITY_SCORE = 20.0;

    /** Identifier of the first view of the filled instance. */
    private static final int VIEW_ID1 = 3;
    /** Identifier of the second view of the filled instance. */
    private static final int VIEW_ID2 = 4;
    /** First coordinate of the sampled points. */
    private static final double POINT_X = 1.0;
    /** Second coordinate of the sampled points. */
    private static final double POINT_Y = 2.0;
    /** Identifier of the first sample. */
    private static final String SAMPLE_ID1 = "first";
    /** Identifier of the second sample. */
    private static final String SAMPLE_ID2 = "second";
    /** Identifier of the reconstructed point of the match. */
    private static final String POINT_ID = "point";
    /** Identifier set to modify a copy. */
    private static final String OTHER_ID = "other";

    /**
     * Checks the values of a newly created instance.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var samples = new MatchedSamples();

        // check default values
        assertNull(samples.getSamples());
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
        final var ids = new int[1];
        samples1.setViewIds(ids);
        final var rp = new ReconstructedPoint3D();
        samples1.setReconstructedPoint(rp);
        samples1.setQualityScore(NEW_QUALITY_SCORE);
        final var inliers = new BitSet();
        samples1.setInliers(inliers);

        // check
        assertSame(s, samples1.getSamples());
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
        assertArrayEquals(samples1.getViewIds(), samples2.getViewIds());
        assertNotSame(samples1.getReconstructedPoint(), samples2.getReconstructedPoint());
        assertEquals(samples1.getQualityScore(), samples2.getQualityScore(), 0.0);
        assertEquals(samples1.getInliers(), samples2.getInliers());
    }

    /**
     * Checks that the copy constructor copies every value.
     */
    @Test
    void constructor_whenCopy_copiesAllValues() {
        final var samples = filledSamples();

        final var result = new MatchedSamples(samples);

        assertNotSame(samples, result);
        assertSameState(samples, result);
    }

    /**
     * Checks that the copy constructor does not share nested objects with the original instance.
     */
    @Test
    void constructor_whenCopy_doesNotShareNestedObjects() {
        final var samples = filledSamples();

        final var result = new MatchedSamples(samples);

        assertDifferentNestedObjects(samples, result);
    }

    /**
     * Checks that modifying the nested objects of a copy does not change the original instance.
     */
    @Test
    void constructor_whenCopyModified_keepsOriginal() {
        final var samples = filledSamples();

        final var result = new MatchedSamples(samples);
        result.getViewIds()[0] = VIEW_ID2;
        result.getInliers().clear();
        result.getReconstructedPoint().setId(OTHER_ID);
        result.getSamples()[0].setId(OTHER_ID);

        assertEquals(VIEW_ID1, samples.getViewIds()[0]);
        assertTrue(samples.getInliers().get(0));
        assertEquals(POINT_ID, samples.getReconstructedPoint().getId());
        assertEquals(SAMPLE_ID1, samples.getSamples()[0].getId());
    }

    /**
     * Checks that samples sharing the point of the match share a single copy of it in the copy.
     */
    @Test
    void constructor_whenSamplesShareThePointOfTheMatch_sharesTheCopiedPoint() {
        final var samples = filledSamples();

        final var result = new MatchedSamples(samples);

        final var point = result.getReconstructedPoint();
        assertNotSame(samples.getReconstructedPoint(), point);
        assertSame(point, result.getSamples()[0].getReconstructedPoint());
        assertSame(point, result.getSamples()[1].getReconstructedPoint());
    }

    /**
     * Checks that samples having different points keep different points in the copy.
     */
    @Test
    void constructor_whenSamplesHaveDifferentPoints_keepsDifferentPoints() {
        final var samples = filledSamples();
        final var otherPoint = new ReconstructedPoint3D();
        otherPoint.setId(OTHER_ID);
        samples.getSamples()[1].setReconstructedPoint(otherPoint);

        final var result = new MatchedSamples(samples);

        final var point1 = result.getSamples()[0].getReconstructedPoint();
        final var point2 = result.getSamples()[1].getReconstructedPoint();
        assertSame(result.getReconstructedPoint(), point1);
        assertNotSame(point1, point2);
        assertNotSame(otherPoint, point2);
        assertEquals(OTHER_ID, point2.getId());
    }

    /**
     * Checks that null samples are kept in the copy.
     */
    @Test
    void constructor_whenNullSample_keepsNullElement() {
        final var samples = filledSamples();
        samples.getSamples()[0] = null;

        final var result = new MatchedSamples(samples);

        assertNull(result.getSamples()[0]);
        assertEquals(SAMPLE_ID2, result.getSamples()[1].getId());
    }

    /**
     * Checks that the copy constructor keeps null values.
     */
    @Test
    void constructor_whenCopyOfDefaultInstance_keepsNullValues() {
        final var result = new MatchedSamples(new MatchedSamples());

        assertDefaultState(result);
    }

    /**
     * Checks that the copy constructor rejects a null instance.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new MatchedSamples(null));
    }

    /**
     * Checks that the copy constructor rejects an instance of a subclass.
     */
    @Test
    void constructor_whenCopyOfAnotherClass_throwsIllegalArgumentException() {
        final var other = mock(MatchedSamples.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> new MatchedSamples(other));
    }

    /**
     * Checks that a copy is a deep copy of the same class having the same values.
     */
    @Test
    void copy_whenAllValuesSet_returnsDeepCopy() {
        final var samples = filledSamples();

        final var result = samples.copy();

        assertEquals(MatchedSamples.class, result.getClass());
        assertNotSame(samples, result);
        assertSameState(samples, result);
        assertDifferentNestedObjects(samples, result);
    }

    /**
     * Checks that the whole state is replaced and nested objects are not written into.
     */
    @Test
    void copyFrom_whenAllValuesSet_replacesState() {
        final var samples = filledSamples();
        final var result = filledSamples();
        final var previousPoint = result.getReconstructedPoint();
        final var previousSample = result.getSamples()[0];
        previousPoint.setId(OTHER_ID);
        previousSample.setId(OTHER_ID);
        result.setQualityScore(MatchedSamples.DEFAULT_QUALITY_SCORE);

        result.copyFrom(samples);

        assertSameState(samples, result);
        assertDifferentNestedObjects(samples, result);
        assertNotSame(previousPoint, result.getReconstructedPoint());
        assertNotSame(previousSample, result.getSamples()[0]);
        assertEquals(OTHER_ID, previousPoint.getId());
        assertEquals(OTHER_ID, previousSample.getId());
    }

    /**
     * Checks that copying a default instance clears every value.
     */
    @Test
    void copyFrom_whenDefaultInstance_clearsValues() {
        final var result = filledSamples();

        result.copyFrom(new MatchedSamples());

        assertDefaultState(result);
    }

    /**
     * Checks that a null instance cannot be copied.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var samples = new MatchedSamples();

        assertThrows(NullPointerException.class, () -> samples.copyFrom(null));
    }

    /**
     * Checks that copying an instance into itself keeps its state.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() {
        final var samples = filledSamples();
        final var array = samples.getSamples();
        final var point = samples.getReconstructedPoint();

        samples.copyFrom(samples);

        assertSame(array, samples.getSamples());
        assertSame(point, samples.getReconstructedPoint());
    }

    /**
     * Checks that an instance of a subclass cannot be copied and the state is kept.
     */
    @Test
    void copyFrom_whenAnotherClass_throwsIllegalArgumentExceptionAndKeepsState() {
        final var samples = filledSamples();
        final var array = samples.getSamples();
        final var other = mock(MatchedSamples.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> samples.copyFrom(other));

        assertSame(array, samples.getSamples());
        assertEquals(NEW_QUALITY_SCORE, samples.getQualityScore(), 0.0);
    }

    /**
     * Checks that the state is kept when a nested object of the other instance cannot be copied.
     */
    @Test
    void copyFrom_whenNestedCopyFails_keepsState() {
        final var samples = filledSamples();
        final var array = samples.getSamples();
        final var point = samples.getReconstructedPoint();
        final var other = filledSamples();
        final var colorData = mock(PointColorData.class);
        when(colorData.copy()).thenThrow(IllegalArgumentException.class);
        other.getReconstructedPoint().setColorData(colorData);

        assertThrows(IllegalArgumentException.class, () -> samples.copyFrom(other));

        assertSame(array, samples.getSamples());
        assertSame(point, samples.getReconstructedPoint());
    }

    /**
     * Checks that copying to another instance gives it a deep copy of the state.
     */
    @Test
    void copyTo_whenAllValuesSet_copiesState() {
        final var samples = filledSamples();
        final var result = new MatchedSamples();

        samples.copyTo(result);

        assertSameState(samples, result);
        assertDifferentNestedObjects(samples, result);
    }

    /**
     * Checks that a null destination is rejected.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var samples = new MatchedSamples();

        assertThrows(NullPointerException.class, () -> samples.copyTo(null));
    }

    /**
     * Creates an instance having two samples that share the point of the match.
     *
     * @return instance having every value set.
     */
    private static MatchedSamples filledSamples() {
        final var samples = new MatchedSamples();
        samples.setSamples(new Sample2D[]{sample(SAMPLE_ID1), sample(SAMPLE_ID2)});
        samples.setViewIds(new int[]{VIEW_ID1, VIEW_ID2});
        final var point = new ReconstructedPoint3D();
        point.setId(POINT_ID);
        samples.setReconstructedPoint(point);
        samples.setQualityScore(NEW_QUALITY_SCORE);
        final var inliers = new BitSet();
        inliers.set(0);
        samples.setInliers(inliers);
        return samples;
    }

    /**
     * Creates a sample.
     *
     * @param id identifier of the sample.
     * @return a new sample.
     */
    private static Sample2D sample(final String id) {
        final var sample = new Sample2D();
        sample.setId(id);
        sample.setPoint(new InhomogeneousPoint2D(POINT_X, POINT_Y));
        return sample;
    }

    /**
     * Checks that two filled instances have the same values.
     *
     * @param expected instance having the expected values.
     * @param actual   instance to check.
     */
    private static void assertSameState(final MatchedSamples expected, final MatchedSamples actual) {
        assertEquals(expected.getSamples().length, actual.getSamples().length);
        for (var i = 0; i < expected.getSamples().length; i++) {
            final var expectedSample = expected.getSamples()[i];
            final var actualSample = actual.getSamples()[i];
            assertEquals(expectedSample.getId(), actualSample.getId());
            assertTrue(expectedSample.getPoint().equals(actualSample.getPoint()));
            assertEquals(expectedSample.getReconstructedPoint().getId(), actualSample.getReconstructedPoint().getId());
        }
        assertArrayEquals(expected.getViewIds(), actual.getViewIds());
        assertEquals(expected.getReconstructedPoint().getId(), actual.getReconstructedPoint().getId());
        assertEquals(expected.getQualityScore(), actual.getQualityScore(), 0.0);
        assertEquals(expected.getInliers(), actual.getInliers());
    }

    /**
     * Checks that two filled instances do not share any nested object.
     *
     * @param first  first instance.
     * @param second second instance.
     */
    private static void assertDifferentNestedObjects(final MatchedSamples first, final MatchedSamples second) {
        assertNotSame(first.getSamples(), second.getSamples());
        for (var i = 0; i < first.getSamples().length; i++) {
            assertNotSame(first.getSamples()[i], second.getSamples()[i]);
            assertNotSame(first.getSamples()[i].getPoint(), second.getSamples()[i].getPoint());
            assertNotSame(first.getSamples()[i].getReconstructedPoint(),
                    second.getSamples()[i].getReconstructedPoint());
        }
        assertNotSame(first.getViewIds(), second.getViewIds());
        assertNotSame(first.getReconstructedPoint(), second.getReconstructedPoint());
        assertNotSame(first.getInliers(), second.getInliers());
    }

    /**
     * Checks that an instance has default values.
     *
     * @param samples instance to check.
     */
    private static void assertDefaultState(final MatchedSamples samples) {
        assertNull(samples.getSamples());
        assertNull(samples.getViewIds());
        assertNull(samples.getReconstructedPoint());
        assertEquals(MatchedSamples.DEFAULT_QUALITY_SCORE, samples.getQualityScore(), 0.0);
        assertNull(samples.getInliers());
    }
}
