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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.Point3D;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.stream.Collectors;
import java.util.stream.IntStream;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.argThat;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.doReturn;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.spy;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;

/**
 * Tests for {@link SparseReconstruction}, using a storage that copies all data.
 */
class SparseReconstructionTest {

    /**
     * Number of views of the scene.
     */
    private static final int VIEWS = 7;

    /**
     * Number of points of the scene.
     */
    private static final int POINTS = 10;

    /**
     * Id of the first view.
     */
    private static final int VIEW_0 = 0;

    /**
     * Id of the second view.
     */
    private static final int VIEW_1 = 1;

    /**
     * Id of the third view.
     */
    private static final int VIEW_2 = 2;

    /**
     * Id of the fourth view.
     */
    private static final int VIEW_3 = 3;

    /**
     * Id of the fifth view.
     */
    private static final int VIEW_4 = 4;

    /**
     * Id of the sixth view.
     */
    private static final int VIEW_5 = 5;

    /**
     * Id of the seventh view.
     */
    private static final int VIEW_6 = 6;

    /**
     * Id of a sample of the first point of the scene.
     */
    private static final String SAMPLE_0 = "0";

    /**
     * Id of a sample of the second point of the scene.
     */
    private static final String SAMPLE_1 = "1";

    /**
     * Id of a sample that does not exist.
     */
    private static final String UNKNOWN = "unknown";

    /**
     * Id of the first created point.
     */
    private static final String FIRST_ID = "0";

    /**
     * Id of the second created point.
     */
    private static final String SECOND_ID = "1";

    /**
     * Id of the third created point.
     */
    private static final String THIRD_ID = "2";

    /**
     * Maximum error of a triangulated point.
     */
    private static final double MAXIMUM_ERROR = 1e-6;

    /**
     * Displacement of an outlier sample, in pixels.
     */
    private static final double DISPLACEMENT = 50.0;

    /**
     * Quality score of a point.
     */
    private static final double QUALITY_SCORE = 0.5;

    /**
     * Number of points of a reconstruction that needs more than one block.
     */
    private static final int MANY_POINTS = 1001;

    /**
     * Maximum number of points in memory of a limited storage.
     */
    private static final int LIMITED_BLOCK = 100;

    /**
     * Number of blocks needed to read {@value #MANY_POINTS} points with a limited storage.
     */
    private static final int LIMITED_BLOCKS = 11;

    /**
     * Number of matches of the first pair that are made unusable.
     */
    private static final int UNUSABLE_MATCHES = 6;

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE =
            SequenceScene.builder().views(VIEWS).points(POINTS).viewsPerPoint(VIEWS).build();

    /**
     * Storage that copies all data.
     */
    private ReconstructionStorage storage;

    /**
     * Point estimation, which can be stubbed to fail.
     */
    private PointEstimation pointEstimation;

    /**
     * Reconstruction under test.
     */
    private SparseReconstruction reconstruction;

    /**
     * Creates the reconstruction under test.
     */
    @BeforeEach
    void setUp() {
        storage = CopyingStorage.create();
        pointEstimation = spy(new PointEstimation(new SparseReconstructorConfiguration()));
        reconstruction = new SparseReconstruction(storage, pointEstimation);
    }

    /**
     * Samples with different ids are valid, whatever the number of lists.
     */
    @Test
    void hasValidIds_whenIdsAreUnique_returnsTrue() {
        assertTrue(SparseReconstruction.hasValidIds(List.of(sample(VIEW_0, SAMPLE_0)),
                List.of(sample(VIEW_0, SAMPLE_1))));
    }

    /**
     * A repeated id, a sample without id and a missing sample are not valid.
     */
    @Test
    void hasValidIds_whenIdsAreRepeatedOrMissing_returnsFalse() {
        final var repeated = List.of(sample(VIEW_0, SAMPLE_0));

        assertFalse(SparseReconstruction.hasValidIds(repeated, repeated));
        assertFalse(SparseReconstruction.hasValidIds(List.of(new Sample2D())));
        assertFalse(SparseReconstruction.hasValidIds(Arrays.asList((Sample2D) null)));
    }

    /**
     * The camera and copies of the samples are stored, which belong to no point.
     */
    @Test
    void acceptView_whenCalled_storesCameraAndCopies() {
        final var sample = SCENE.createViewSamples(VIEW_0).getFirst();
        sample.setViewId(VIEW_5);
        sample.setPointId(FIRST_ID);
        sample.setInlier(false);

        reconstruction.acceptView(camera(VIEW_1), List.of(sample));

        assertNotNull(storage.getCamera(VIEW_1));
        final var stored = storage.getSample(VIEW_1, sample.getId());
        assertNull(stored.getPointId());
        assertTrue(stored.isInlier());
        assertEquals(VIEW_5, sample.getViewId());
        assertEquals(FIRST_ID, sample.getPointId());
        assertFalse(sample.isInlier());
    }

    /**
     * A match resolves to the new sample and the earlier ones, without a point.
     */
    @Test
    void resolve_whenNewPoint_returnsSamples() {
        accept(VIEW_0);

        final var result = reconstruction.resolve(match(ref(VIEW_0, SAMPLE_0), ref(VIEW_1, SAMPLE_0)), VIEW_1,
                viewSamples(VIEW_1));

        assertNotNull(result.newSample().getPoint());
        assertEquals(VIEW_1, result.newSample().getViewId());
        assertEquals(1, result.earlierSamples().size());
        assertNotNull(result.earlierSamples().getFirst().getPoint());
        assertTrue(result.pointIds().isEmpty());
    }

    /**
     * Matches that must be ignored are not resolved nor applied, and nothing changes.
     *
     * @param change makes a valid match invalid.
     */
    @ParameterizedTest
    @MethodSource("invalidMatches")
    void resolve_whenInvalidMatch_returnsNull(final Consumer<MatchedSamples> change) {
        accept(VIEW_0, VIEW_1);
        final var match = match(ref(VIEW_0, SAMPLE_0), ref(VIEW_1, SAMPLE_0), ref(VIEW_2, SAMPLE_0));
        change.accept(match);
        accept(VIEW_2);
        clearInvocations(storage);

        assertNull(reconstruction.resolve(match, VIEW_2, viewSamples(VIEW_2)));
        assertNull(reconstruction.applyMatch(match, VIEW_2, viewSamples(VIEW_2)));
        verify(storage, never()).putPoints(anyList());
        verify(storage, never()).putSamples(anyList());
    }

    /**
     * A missing match is ignored.
     */
    @Test
    void resolve_whenNullMatch_returnsNull() {
        assertNull(reconstruction.resolve(null, VIEW_0, viewSamples(VIEW_0)));
    }

    /**
     * A match is ignored when the sample of the current view has no coordinates.
     */
    @Test
    void resolve_whenNewSampleWithoutCoordinates_returnsNull() {
        accept(VIEW_0);
        final var samples = viewSamples(VIEW_1);
        samples.get(SAMPLE_0).setPoint(null);

        assertNull(reconstruction.resolve(match(ref(VIEW_0, SAMPLE_0), ref(VIEW_1, SAMPLE_0)), VIEW_1, samples));
    }

    /**
     * A match is ignored when an earlier sample has no coordinates.
     */
    @Test
    void resolve_whenEarlierSampleWithoutCoordinates_returnsNull() {
        final var samples = SCENE.createViewSamples(VIEW_0);
        samples.getFirst().setPoint(null);
        reconstruction.acceptView(camera(VIEW_0), samples);

        assertNull(reconstruction.resolve(match(ref(VIEW_0, SAMPLE_0), ref(VIEW_1, SAMPLE_0)), VIEW_1,
                viewSamples(VIEW_1)));
    }

    /**
     * A match of two views creates a triangulated point, which its samples belong to.
     */
    @Test
    void applyMatch_whenNewPoint_createsPoint() {
        accept(VIEW_0, VIEW_1);

        final var point = apply(VIEW_1, ref(VIEW_0, SAMPLE_0), ref(VIEW_1, SAMPLE_0));

        assertEquals(FIRST_ID, point.getId());
        assertTrue(point.isInlier());
        assertPoint(0, point.getPoint());
        assertEquals(List.of(FIRST_ID), storage.getPointIds());
        assertViews(FIRST_ID, VIEW_0, VIEW_1);
    }

    /**
     * A match that names a point adds the sample to it, and keeps its color data and quality score.
     */
    @Test
    void applyMatch_whenNamedPoint_extendsPoint() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        final var colorData = mock(PointColorData.class);
        final var stored = storage.getPoints(List.of(FIRST_ID)).getFirst();
        stored.setColorData(colorData);
        stored.setQualityScore(QUALITY_SCORE);
        storage.putPoints(List.of(stored));
        accept(VIEW_2);
        final var match = match(ref(VIEW_2, SAMPLE_0));
        match.setReconstructedPoint(named(FIRST_ID));

        final var point = reconstruction.applyMatch(match, VIEW_2, viewSamples(VIEW_2));

        assertEquals(FIRST_ID, point.getId());
        assertEquals(QUALITY_SCORE, point.getQualityScore(), 0.0);
        assertSame(colorData, point.getColorData());
        assertViews(FIRST_ID, VIEW_0, VIEW_1, VIEW_2);
    }

    /**
     * A match that names an earlier sample of a point adds the new sample to it.
     */
    @Test
    void applyMatch_whenEarlierSampleOfPoint_extendsPoint() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        accept(VIEW_2);

        final var point = apply(VIEW_2, ref(VIEW_1, SAMPLE_0), ref(VIEW_2, SAMPLE_0));

        assertEquals(FIRST_ID, point.getId());
        assertViews(FIRST_ID, VIEW_0, VIEW_1, VIEW_2);
    }

    /**
     * A match that joins two points keeps the lowest id with the samples of both.
     */
    @Test
    void applyMatch_whenTwoPoints_joinsThem() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        createPoint(VIEW_2, VIEW_3, SAMPLE_0);
        accept(VIEW_4);

        final var point = apply(VIEW_4, ref(VIEW_3, SAMPLE_0), ref(VIEW_1, SAMPLE_0), ref(VIEW_4, SAMPLE_0));

        assertEquals(FIRST_ID, point.getId());
        assertPoint(0, point.getPoint());
        assertEquals(List.of(FIRST_ID), storage.getPointIds());
        assertViews(FIRST_ID, VIEW_0, VIEW_1, VIEW_2, VIEW_3, VIEW_4);
        assertEquals(FIRST_ID, reconstruction.resolvePointId(SECOND_ID));
    }

    /**
     * A match can join three points.
     */
    @Test
    void applyMatch_whenThreePoints_joinsThem() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        createPoint(VIEW_2, VIEW_3, SAMPLE_0);
        createPoint(VIEW_4, VIEW_5, SAMPLE_0);
        accept(VIEW_6);

        apply(VIEW_6, ref(VIEW_5, SAMPLE_0), ref(VIEW_3, SAMPLE_0), ref(VIEW_1, SAMPLE_0), ref(VIEW_6, SAMPLE_0));

        assertEquals(List.of(FIRST_ID), storage.getPointIds());
        assertViews(FIRST_ID, VIEW_0, VIEW_1, VIEW_2, VIEW_3, VIEW_4, VIEW_5, VIEW_6);
        assertEquals(FIRST_ID, reconstruction.resolvePointId(SECOND_ID));
        assertEquals(FIRST_ID, reconstruction.resolvePointId(THIRD_ID));
    }

    /**
     * Two matches of a view that share its sample join their points.
     */
    @Test
    void applyMatch_whenTwoMatchesOfSameView_joinsThem() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        createPoint(VIEW_2, VIEW_3, SAMPLE_0);
        accept(VIEW_4);
        apply(VIEW_4, ref(VIEW_1, SAMPLE_0), ref(VIEW_4, SAMPLE_0));

        final var point = apply(VIEW_4, ref(VIEW_3, SAMPLE_0), ref(VIEW_4, SAMPLE_0));

        assertEquals(FIRST_ID, point.getId());
        assertViews(FIRST_ID, VIEW_0, VIEW_1, VIEW_2, VIEW_3, VIEW_4);
    }

    /**
     * Points having different samples of the same view are not joined.
     */
    @Test
    void applyMatch_whenConflictingPoints_keepsBoth() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        createPoint(VIEW_1, VIEW_2, SAMPLE_1);
        accept(VIEW_3);

        assertNull(apply(VIEW_3, ref(VIEW_0, SAMPLE_0), ref(VIEW_2, SAMPLE_1), ref(VIEW_3, SAMPLE_0)));

        assertEquals(List.of(FIRST_ID, SECOND_ID), storage.getPointIds());
        assertViews(FIRST_ID, VIEW_0, VIEW_1);
        assertViews(SECOND_ID, VIEW_1, VIEW_2);
        assertNull(storage.getSample(VIEW_3, SAMPLE_0).getPointId());
    }

    /**
     * The id of a joined point is still accepted as a name of the remaining one.
     */
    @Test
    void applyMatch_whenAlias_extendsRemainingPoint() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        createPoint(VIEW_2, VIEW_3, SAMPLE_0);
        accept(VIEW_4);
        apply(VIEW_4, ref(VIEW_1, SAMPLE_0), ref(VIEW_3, SAMPLE_0), ref(VIEW_4, SAMPLE_0));
        accept(VIEW_5);
        final var match = match(ref(VIEW_5, SAMPLE_0));
        match.setReconstructedPoint(named(SECOND_ID));

        final var point = reconstruction.applyMatch(match, VIEW_5, viewSamples(VIEW_5));

        assertEquals(FIRST_ID, point.getId());
        assertViews(FIRST_ID, VIEW_0, VIEW_1, VIEW_2, VIEW_3, VIEW_4, VIEW_5);
    }

    /**
     * A new point that cannot be triangulated is not created, and its samples stay free for later matches.
     */
    @Test
    void applyMatch_whenNewPointFails_createsNothing() {
        accept(VIEW_0, VIEW_1);
        doReturn(null).when(pointEstimation).triangulate(any(), any());

        assertNull(apply(VIEW_1, ref(VIEW_0, SAMPLE_0), ref(VIEW_1, SAMPLE_0)));

        assertTrue(storage.getPointIds().isEmpty());
        assertNull(storage.getSample(VIEW_0, SAMPLE_0).getPointId());
        assertNull(storage.getSample(VIEW_1, SAMPLE_0).getPointId());
    }

    /**
     * An existing point that cannot be triangulated keeps its coordinates and gains the sample.
     */
    @Test
    void applyMatch_whenExistingPointFails_keepsCoordinates() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        final var previous = storage.getPoints(List.of(FIRST_ID)).getFirst().getPoint();
        accept(VIEW_2);
        doReturn(null).when(pointEstimation).triangulate(any(), any());

        final var point = apply(VIEW_2, ref(VIEW_1, SAMPLE_0), ref(VIEW_2, SAMPLE_0));

        assertEquals(previous.getInhomX(), point.getPoint().getInhomX(), 0.0);
        assertEquals(previous.getInhomY(), point.getPoint().getInhomY(), 0.0);
        assertEquals(previous.getInhomZ(), point.getPoint().getInhomZ(), 0.0);
        assertViews(FIRST_ID, VIEW_0, VIEW_1, VIEW_2);
    }

    /**
     * Ids start again and aliases are forgotten after clearing.
     */
    @Test
    void clear_whenPointsJoined_startsAgain() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        createPoint(VIEW_2, VIEW_3, SAMPLE_0);
        accept(VIEW_4);
        apply(VIEW_4, ref(VIEW_1, SAMPLE_0), ref(VIEW_3, SAMPLE_0), ref(VIEW_4, SAMPLE_0));

        reconstruction.clear();

        assertEquals(SECOND_ID, reconstruction.resolvePointId(SECOND_ID));
        assertTrue(storage.getPointIds().isEmpty());
        assertTrue(storage.getViewIds().isEmpty());
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        assertEquals(List.of(FIRST_ID), storage.getPointIds());
    }

    /**
     * A storage failure is thrown and remembered.
     */
    @Test
    void acceptView_whenStorageFails_throwsReconstructionStorageException() {
        doThrow(new IllegalStateException()).when(storage).putCamera(any());
        final var camera = camera(VIEW_0);
        final var samples = SCENE.createViewSamples(VIEW_0);

        assertThrows(ReconstructionStorageException.class, () -> reconstruction.acceptView(camera, samples));
        assertNotNull(reconstruction.getStorage().getFailure());
    }

    /**
     * With one estimated point per match, points estimated as not valid are kept as outliers.
     */
    @Test
    void addInitialPoints_whenPointPerMatch_keepsInvalidAsOutliers() {
        final var matches = SCENE.createMatches(VIEW_1);
        final var estimated = estimatedPoints();
        estimated.getFirst().setInlier(false);

        final var result = addInitialPoints(estimated, matches);

        assertEquals(POINTS, result.size());
        assertEquals(POINTS, storage.getPointIds().size());
        assertFalse(result.getFirst().isInlier());
        assertTrue(result.get(1).isInlier());
        assertSame(estimated.get(1), result.get(1));
        assertPoint(1, result.get(1).getPoint());
        assertEquals(List.of(VIEW_0, VIEW_1), storage.getViewIds());
        assertViews(SECOND_ID, VIEW_0, VIEW_1);
    }

    /**
     * With fewer estimated points than matches, only the matches with a reconstructed point get one.
     */
    @Test
    void addInitialPoints_whenOnlyValidPoints_usesMatchedOnes() {
        final var matches = SCENE.createMatches(VIEW_1);
        final var estimated = estimatedPoints();
        estimated.removeFirst();
        IntStream.range(1, POINTS).forEach(i -> matches.get(i).setReconstructedPoint(estimated.get(i - 1)));

        final var result = addInitialPoints(estimated, matches);

        assertEquals(POINTS - 1, result.size());
        assertNull(storage.getSample(VIEW_0, SAMPLE_0).getPointId());
        assertEquals(FIRST_ID, storage.getSample(VIEW_0, SAMPLE_1).getPointId());
    }

    /**
     * Matches that do not name free samples with coordinates of both views get no point.
     */
    @Test
    void addInitialPoints_whenUnusableMatches_skipsThem() {
        final var matches = SCENE.createMatches(VIEW_1);
        final var unusable = matches.listIterator(1);
        // repeats the samples of the first match
        unusable.next().setSamples(matches.getFirst().getSamples());
        // names no sample of the current view
        unusable.next().setViewIds(new int[]{VIEW_0, VIEW_2});
        unusable.next().setViewIds(null);
        unusable.next().getSamples()[0].setId(UNKNOWN);
        unusable.next().getSamples()[0] = null;
        final var previousSamples = SCENE.createViewSamples(VIEW_0);
        previousSamples.get(unusable.nextIndex()).setPoint(null);

        final var result = reconstruction.addInitialPoints(estimation(estimatedPoints()), previousSamples,
                SCENE.createViewSamples(VIEW_1), matches);

        assertEquals(POINTS - UNUSABLE_MATCHES, result.size());
    }

    /**
     * The samples of the first pair are marked with their reprojection errors, so a displaced sample is an outlier, and
     * its point is one too, since it is left with a single inlier sample. Other samples and points stay inliers.
     */
    @Test
    void addInitialPoints_whenDisplacedSample_marksItAsOutlier() {
        final var previousSamples = SCENE.createViewSamples(VIEW_0);
        final var original = previousSamples.getFirst().getPoint();
        previousSamples.getFirst().setPoint(
                new InhomogeneousPoint2D(original.getInhomX() + DISPLACEMENT, original.getInhomY()));

        final var result = reconstruction.addInitialPoints(estimation(estimatedPoints()), previousSamples,
                SCENE.createViewSamples(VIEW_1), SCENE.createMatches(VIEW_1));

        assertAll(
                () -> assertFalse(result.getFirst().isInlier()),
                () -> assertFalse(storage.getSample(VIEW_0, SAMPLE_0).isInlier()),
                () -> assertTrue(storage.getSample(VIEW_1, SAMPLE_0).isInlier()),
                () -> assertTrue(result.get(1).isInlier()),
                () -> assertTrue(storage.getSample(VIEW_0, SAMPLE_1).isInlier()));
    }

    /**
     * A point estimated as not valid stays an outlier, even if its samples are within the threshold.
     */
    @Test
    void addInitialPoints_whenPointNotValid_staysOutlier() {
        final var estimatedPoints = estimatedPoints();
        estimatedPoints.getFirst().setInlier(false);

        final var result = reconstruction.addInitialPoints(estimation(estimatedPoints),
                SCENE.createViewSamples(VIEW_0), SCENE.createViewSamples(VIEW_1), SCENE.createMatches(VIEW_1));

        assertAll(
                () -> assertFalse(result.getFirst().isInlier()),
                () -> assertFalse(storage.getPoints(List.of(FIRST_ID)).getFirst().isInlier()),
                () -> assertTrue(storage.getSample(VIEW_0, SAMPLE_0).isInlier()),
                () -> assertTrue(storage.getSample(VIEW_1, SAMPLE_0).isInlier()));
    }

    /**
     * A displaced sample is marked as an outlier, and recovered when it is back in place.
     */
    @Test
    void reclassify_whenMarksChange_returnsChangedPoints() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        createPoint(VIEW_0, VIEW_1, SAMPLE_1);
        final var sample = storage.getSample(VIEW_1, SAMPLE_0);
        final var original = sample.getPoint();
        sample.setPoint(new InhomogeneousPoint2D(original.getInhomX() + DISPLACEMENT, original.getInhomY()));
        storage.putSamples(List.of(sample));

        assertEquals(List.of(FIRST_ID), reconstruction.reclassify(List.of(VIEW_0, VIEW_1)));
        assertFalse(storage.getSample(VIEW_1, SAMPLE_0).isInlier());
        assertFalse(storage.getPoints(List.of(FIRST_ID)).getFirst().isInlier());

        sample.setPoint(original);
        sample.setInlier(false);
        storage.putSamples(List.of(sample));

        assertEquals(List.of(FIRST_ID), reconstruction.reclassify(List.of(VIEW_1)));
        assertTrue(storage.getSample(VIEW_1, SAMPLE_0).isInlier());
        assertTrue(storage.getPoints(List.of(FIRST_ID)).getFirst().isInlier());
    }

    /**
     * Nothing is stored when no mark changes.
     */
    @Test
    void reclassify_whenNothingChanges_returnsEmpty() {
        createPoint(VIEW_0, VIEW_1, SAMPLE_0);
        clearInvocations(storage);

        assertTrue(reconstruction.reclassify(List.of(VIEW_0, VIEW_1)).isEmpty());
        verify(storage, never()).putSamples(anyList());
        verify(storage, never()).putPoints(anyList());
    }

    /**
     * Points are read by blocks.
     */
    @Test
    void reclassify_whenManyPoints_readsBlocks() {
        final var samples = IntStream.range(0, MANY_POINTS).mapToObj(i -> {
            final var sample = sample(VIEW_0, String.valueOf(i));
            sample.setPoint(new InhomogeneousPoint2D());
            sample.setPointId(String.valueOf(i));
            return sample;
        }).toList();
        storage.putSamples(samples);
        clearInvocations(storage);

        assertTrue(reconstruction.reclassify(List.of(VIEW_0)).isEmpty());

        verify(storage, times(2)).getPoints(anyList());
        verify(storage, times(2)).getPointSamples(anyList());
    }

    /**
     * Points are read in blocks of the size allowed by the storage.
     */
    @Test
    void reclassify_whenStorageIsLimited_readsBlocksWithinLimit() {
        final var samples = IntStream.range(0, MANY_POINTS).mapToObj(i -> {
            final var sample = sample(VIEW_0, String.valueOf(i));
            sample.setPoint(new InhomogeneousPoint2D());
            sample.setPointId(String.valueOf(i));
            return sample;
        }).toList();
        storage.putSamples(samples);
        doReturn(LIMITED_BLOCK).when(storage).getMaxPointsInMemory();
        clearInvocations(storage);

        assertTrue(reconstruction.reclassify(List.of(VIEW_0)).isEmpty());

        verify(storage, times(LIMITED_BLOCKS)).getPoints(anyList());
        verify(storage, never()).getPoints(argThat(ids -> ids.size() > LIMITED_BLOCK));
        verify(storage, never()).getPointSamples(argThat(ids -> ids.size() > LIMITED_BLOCK));
    }

    /**
     * Accepts views with their true cameras and samples.
     *
     * @param views views to be accepted.
     */
    private void accept(final int... views) {
        for (final var view : views) {
            reconstruction.acceptView(camera(view), SCENE.createViewSamples(view));
        }
    }

    /**
     * Applies a match.
     *
     * @param viewId id of the current view.
     * @param refs   samples of the match.
     * @return the resulting point.
     */
    private ReconstructedPoint3D apply(final int viewId, final Ref... refs) {
        return reconstruction.applyMatch(match(refs), viewId, viewSamples(viewId));
    }

    /**
     * Creates a point from the samples with the same id of two views, accepting the views that are not yet accepted.
     *
     * @param first    first view.
     * @param second   second view.
     * @param sampleId id of the samples.
     */
    private void createPoint(final int first, final int second, final String sampleId) {
        for (final var view : List.of(first, second)) {
            if (storage.getCamera(view) == null) {
                accept(view);
            }
        }
        assertNotNull(apply(second, ref(first, sampleId), ref(second, sampleId)));
    }

    /**
     * Creates the first pair with the given estimated points.
     *
     * @param points  estimated points.
     * @param matches matches of the pair.
     * @return the created points.
     */
    private List<ReconstructedPoint3D> addInitialPoints(
            final List<ReconstructedPoint3D> points, final List<MatchedSamples> matches) {
        return reconstruction.addInitialPoints(estimation(points), SCENE.createViewSamples(VIEW_0),
                SCENE.createViewSamples(VIEW_1), matches);
    }

    /**
     * Verifies the views of the samples of a point, both in the samples and in the storage index.
     *
     * @param pointId id of the point.
     * @param views   expected views.
     */
    private void assertViews(final String pointId, final Integer... views) {
        final var samples = storage.getPointSamples(List.of(pointId)).getFirst();
        assertEquals(List.of(views), samples.stream().map(Sample2D::getViewId).toList());
        assertTrue(samples.stream().allMatch(sample -> pointId.equals(sample.getPointId()) && sample.isInlier()));
    }

    /**
     * Verifies the coordinates of a reconstructed point.
     *
     * @param index index of the point in the scene.
     * @param point reconstructed point.
     */
    private static void assertPoint(final int index, final Point3D point) {
        assertEquals(0.0, SCENE.getTruePoints().get(index).distanceTo(point), MAXIMUM_ERROR);
    }

    /**
     * Creates the true camera of a view.
     *
     * @param view view.
     * @return the camera.
     */
    private static EstimatedCamera camera(final int view) {
        final var result = new EstimatedCamera();
        result.setViewId(view);
        result.setCamera(SCENE.getTrueCameras().get(view));
        return result;
    }

    /**
     * Creates the estimation of the first pair.
     *
     * @param points estimated points.
     * @return the estimation with the true cameras.
     */
    private static InitialCamerasEstimation.Result estimation(final List<ReconstructedPoint3D> points) {
        return new InitialCamerasEstimation.Result(camera(VIEW_0), camera(VIEW_1), points);
    }

    /**
     * Creates the true points as estimated valid points.
     *
     * @return a modifiable list of points.
     */
    private static List<ReconstructedPoint3D> estimatedPoints() {
        return SCENE.getTruePoints().stream().map(point -> {
            final var result = new ReconstructedPoint3D();
            result.setPoint(new InhomogeneousPoint3D(point));
            result.setInlier(true);
            return result;
        }).collect(Collectors.toCollection(ArrayList::new));
    }

    /**
     * Creates the samples of a view by id.
     *
     * @param view view.
     * @return samples by id.
     */
    private static Map<String, Sample2D> viewSamples(final int view) {
        return SCENE.createViewSamples(view).stream()
                .collect(Collectors.toMap(Sample2D::getId, Function.identity()));
    }

    /**
     * Creates a sample with only view id and id.
     *
     * @param viewId id of the view.
     * @param id     id of the sample.
     * @return the sample.
     */
    private static Sample2D sample(final int viewId, final String id) {
        final var result = new Sample2D();
        result.setViewId(viewId);
        result.setId(id);
        return result;
    }

    /**
     * Creates a reference to a sample.
     *
     * @param viewId id of the view.
     * @param id     id of the sample.
     * @return the reference.
     */
    private static Ref ref(final int viewId, final String id) {
        return new Ref(viewId, id);
    }

    /**
     * Creates a match naming samples by view id and id.
     *
     * @param refs references to the samples.
     * @return the match.
     */
    private static MatchedSamples match(final Ref... refs) {
        final var result = new MatchedSamples();
        result.setSamples(Arrays.stream(refs).map(ref -> sample(ref.viewId(), ref.id())).toArray(Sample2D[]::new));
        result.setViewIds(Arrays.stream(refs).mapToInt(Ref::viewId).toArray());
        return result;
    }

    /**
     * Creates a point that only names a stored one.
     *
     * @param id id of the point, or null.
     * @return the point.
     */
    private static ReconstructedPoint3D named(final String id) {
        final var result = new ReconstructedPoint3D();
        result.setId(id);
        return result;
    }

    /**
     * Provides changes that make invalid a match of the samples of the first 3 views, the third one being the current
     * view.
     *
     * @return the changes.
     */
    private static Stream<Consumer<MatchedSamples>> invalidMatches() {
        return Stream.of(
                match -> match.setSamples(null),
                match -> match.setViewIds(null),
                match -> match.setViewIds(new int[]{VIEW_0, VIEW_2}),
                // no sample of the current view
                match -> match.setViewIds(new int[]{VIEW_0, VIEW_1, VIEW_3}),
                // several samples of the current view
                match -> match.setViewIds(new int[]{VIEW_0, VIEW_2, VIEW_2}),
                // missing sample
                match -> match.getSamples()[0] = null,
                // sample without id
                match -> match.getSamples()[0].setId(null),
                // unknown earlier sample
                match -> match.getSamples()[0].setId(UNKNOWN),
                // unknown sample of the current view
                match -> match.getSamples()[2].setId(UNKNOWN),
                // unknown point
                match -> match.setReconstructedPoint(named(UNKNOWN)),
                // point without id
                match -> match.setReconstructedPoint(named(null)),
                // nothing named besides the sample of the current view
                match -> {
                    match.setSamples(new Sample2D[]{match.getSamples()[2]});
                    match.setViewIds(new int[]{VIEW_2});
                },
                // two different samples of the same view
                match -> {
                    match.getSamples()[1].setViewId(VIEW_0);
                    match.getSamples()[1].setId(SAMPLE_1);
                    match.setViewIds(new int[]{VIEW_0, VIEW_0, VIEW_2});
                });
    }

    /**
     * Reference to a sample.
     *
     * @param viewId id of the view.
     * @param id     id of the sample.
     */
    private record Ref(int viewId, String id) {
    }
}
