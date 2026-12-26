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

import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.NotAvailableException;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests of the helper {@link SequenceScene}.
 */
class SequenceSceneTest {

    /**
     * Number of views of the long sequences.
     */
    private static final int VIEWS = 20;

    /**
     * Number of views per point.
     */
    private static final int VIEWS_PER_POINT = 5;

    /**
     * Number of points.
     */
    private static final int POINTS = 300;

    /**
     * Number of seeds to check.
     */
    private static final int SEEDS = 20;

    /**
     * Minimum number of points shared by consecutive views.
     */
    private static final int MINIMUM_SHARED_POINTS = 8;

    /**
     * Baseline between the first two cameras.
     */
    private static final double BASELINE = 0.1;

    /**
     * Fraction of displaced samples.
     */
    private static final double DISPLACED_FRACTION = 0.05;

    /**
     * Displacement of the samples, in pixels.
     */
    private static final double DISPLACEMENT = 50.0;

    /**
     * Allowed numeric error.
     */
    private static final double ABSOLUTE_ERROR = 1e-6;

    /**
     * Every point is in front of the cameras that see it and consecutive views share enough points.
     *
     * @throws CameraException never expected.
     */
    @Test
    void build_whenSeveralSeeds_givesPointsInFrontAndSharedBetweenViews() throws CameraException {
        for (var seed = 0; seed < SEEDS; seed++) {
            final var scene = SequenceScene.builder().seed(seed).views(VIEWS).points(POINTS)
                    .viewsPerPoint(VIEWS_PER_POINT).build();
            final var cameras = scene.getTrueCameras();
            final var points = scene.getTruePoints();
            for (var view = 0; view < VIEWS; view++) {
                for (final var point : scene.getPointIndices(view)) {
                    assertTrue(cameras.get(view).isPointInFrontOfCamera(points.get(point)));
                }
                if (view > 0) {
                    final var shared = new HashSet<>(scene.getPointIndices(view));
                    shared.retainAll(scene.getPointIndices(view - 1));
                    assertTrue(shared.size() >= MINIMUM_SHARED_POINTS);
                }
            }
        }
    }

    /**
     * The first two cameras are separated by the baseline.
     *
     * @throws CameraException       never expected.
     * @throws NotAvailableException never expected.
     */
    @Test
    void build_whenBaselineSet_separatesFirstCameras() throws CameraException, NotAvailableException {
        final var cameras = SequenceScene.builder().baseline(BASELINE).build().getTrueCameras();
        cameras.get(0).decompose();
        cameras.get(1).decompose();

        assertEquals(BASELINE, cameras.get(0).getCameraCenter().distanceTo(cameras.get(1).getCameraCenter()),
                ABSOLUTE_ERROR);
    }

    /**
     * The true cameras have no centre error.
     */
    @Test
    void centreError_whenTrueCameras_returnsZero() {
        final var scene = SequenceScene.builder().build();
        final var cameras = scene.getTrueCameras();
        final var estimated = new ArrayList<EstimatedCamera>();
        for (var view = 0; view < cameras.size(); view++) {
            final var camera = new EstimatedCamera();
            camera.setViewId(view);
            camera.setCamera(cameras.get(view));
            estimated.add(camera);
        }

        assertEquals(0.0, scene.centreError(estimated), ABSOLUTE_ERROR);
        assertEquals(0.0, scene.centreError(estimated.subList(0, VIEWS_PER_POINT)), ABSOLUTE_ERROR);
    }

    /**
     * Fewer than 3 cameras cannot be aligned.
     */
    @Test
    void centreError_whenTooFewCameras_throwsIllegalArgumentException() {
        final var scene = SequenceScene.builder().build();
        final var cameras = List.<EstimatedCamera>of();

        assertThrows(IllegalArgumentException.class, () -> scene.centreError(cameras));
    }

    /**
     * The requested fraction of samples is moved by the displacement, without changing the other ones.
     */
    @Test
    void createViewSamples_whenDisplaced_movesOnlyDisplacedSamples() {
        final var clean = SequenceScene.builder().build();
        final var scene = SequenceScene.builder().displacedFraction(DISPLACED_FRACTION).build();

        var total = 0;
        var displaced = 0;
        for (var view = 0; view < scene.getNumberOfViews(); view++) {
            final var expected = clean.createViewSamples(view);
            final var samples = scene.createViewSamples(view);
            for (var i = 0; i < samples.size(); i++) {
                final var isDisplaced = scene.isDisplaced(samples.get(i));
                assertEquals(isDisplaced ? DISPLACEMENT : 0.0,
                        samples.get(i).getPoint().distanceTo(expected.get(i).getPoint()), ABSOLUTE_ERROR);
                total++;
                if (isDisplaced) {
                    displaced++;
                }
            }
        }

        assertEquals(Math.round(DISPLACED_FRACTION * total), displaced);
    }

    /**
     * Without noise the samples are the projections of the true points, and new instances are given on each call.
     */
    @Test
    void createViewSamples_whenNoNoise_givesNewProjections() {
        final var scene = SequenceScene.builder().build();
        final var camera = scene.getTrueCameras().getLast();
        final var view = scene.getNumberOfViews() - 1;

        final var samples = scene.createViewSamples(view);
        final var again = scene.createViewSamples(view);

        for (var i = 0; i < samples.size(); i++) {
            final var sample = samples.get(i);
            final var projection = new InhomogeneousPoint2D();
            camera.project(scene.getTruePoints().get(Integer.parseInt(sample.getId())), projection);
            assertEquals(0.0, sample.getPoint().distanceTo(projection), ABSOLUTE_ERROR);
            assertNotSame(sample, again.get(i));
        }
    }

    /**
     * Matches name the earlier samples by id and contain the sample of the view.
     */
    @Test
    void createMatches_whenViewHasEarlierPoints_namesEarlierSamplesById() {
        final var scene = SequenceScene.builder().build();
        final var view = scene.getNumberOfViews() - 1;

        final var matches = scene.createMatches(view);

        assertFalse(matches.isEmpty());
        assertTrue(scene.createMatches(0).isEmpty());
        for (final var match : matches) {
            final var samples = match.getSamples();
            assertEquals(view, match.getViewIds()[samples.length - 1]);
            assertNull(samples[0].getPoint());
            assertEquals(samples[0].getId(), samples[samples.length - 1].getId());
        }
    }
}
