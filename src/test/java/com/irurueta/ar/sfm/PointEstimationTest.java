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
import com.irurueta.geometry.InhomogeneousPoint3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point3D;
import com.irurueta.numerical.robust.RobustEstimatorMethod;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link PointEstimation}.
 */
class PointEstimationTest {

    /**
     * Number of views that see the point.
     */
    private static final int VIEWS = 6;

    /**
     * Index of the point used by the tests.
     */
    private static final int POINT = 0;

    /**
     * Position of the displaced sample.
     */
    private static final int DISPLACED = 2;

    /**
     * Seed of the robust triangulators.
     */
    private static final long SEED = 1L;

    /**
     * Threshold of the triangulation, in pixels.
     */
    private static final double THRESHOLD = 1.0;

    /**
     * Displacement of an outlier sample, in pixels.
     */
    private static final double DISPLACEMENT = 50.0;

    /**
     * Maximum error of a triangulated point.
     */
    private static final double MAXIMUM_ERROR = 1e-6;

    /**
     * Factor that reflects a point through the centre of a camera, placing it behind it.
     */
    private static final double BEHIND_FACTOR = 2.0;

    /**
     * Scene used by the tests.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().views(VIEWS).build();

    /**
     * Every robust method triangulates the point.
     *
     * @param method robust method.
     */
    @ParameterizedTest
    @EnumSource(RobustEstimatorMethod.class)
    void triangulate_whenRobustMethod_returnsPoint(final RobustEstimatorMethod method) {
        final var result = estimation(method).triangulate(samples(), SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * Without robust method, the non-robust triangulator is used, with homogeneous or inhomogeneous coordinates.
     *
     * @param homogeneous whether homogeneous coordinates are used.
     */
    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    void triangulate_whenNullMethod_returnsPoint(final boolean homogeneous) {
        final var configuration = configuration(null).setHomogeneousPointTriangulatorUsed(homogeneous);

        final var result = new PointEstimation(configuration).triangulate(samples(), SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * A robust method ignores a displaced sample, which the non-robust triangulator cannot do.
     */
    @Test
    void triangulate_whenDisplacedSample_robustMethodIgnoresIt() {
        final var samples = samples();
        displace(samples.get(DISPLACED));

        final var result = estimation(RobustEstimatorMethod.RANSAC).triangulate(samples, SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * Without robust method, a sample already marked as outlier is left out of the triangulation.
     */
    @Test
    void triangulate_whenNullMethodAndSampleMarkedAsOutlier_ignoresIt() {
        final var samples = samples();
        displace(samples.get(DISPLACED));
        samples.get(DISPLACED).setInlier(false);

        final var result = estimation(null).triangulate(samples, SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * Without robust method, all samples are used when fewer than 2 of them are marked as inliers.
     */
    @Test
    void triangulate_whenNullMethodAndOneInlierSample_usesAllSamples() {
        final var samples = samples();
        samples.stream().skip(1).forEach(sample -> sample.setInlier(false));

        final var result = estimation(null).triangulate(samples, SCENE.getTrueCameras());

        assertPoint(result);
    }

    /**
     * A point is not triangulated from a single sample.
     */
    @Test
    void triangulate_whenOneSample_returnsNull() {
        assertNull(estimation(RobustEstimatorMethod.RANSAC).triangulate(samples().subList(0, 1),
                SCENE.getTrueCameras().subList(0, 1)));
    }

    /**
     * A point is not triangulated when the number of cameras and samples differ.
     */
    @Test
    void triangulate_whenCamerasMissing_returnsNull() {
        assertNull(estimation(RobustEstimatorMethod.RANSAC).triangulate(samples(),
                SCENE.getTrueCameras().subList(0, 1)));
    }

    /**
     * A point is not triangulated from samples that are not finite.
     */
    @Test
    void triangulate_whenSamplesNotFinite_returnsNull() {
        final var samples = samples();
        samples.forEach(sample -> sample.setPoint(new InhomogeneousPoint2D(Double.NaN, Double.NaN)));

        assertNull(estimation(null).triangulate(samples, SCENE.getTrueCameras()));
    }

    /**
     * All samples of an exact point are inliers, and so is the point.
     */
    @Test
    void classify_whenExactSamples_returnsTrue() {
        final var samples = samples();
        samples.forEach(sample -> sample.setInlier(false));

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(truePoint(), samples,
                SCENE.getTrueCameras());

        assertTrue(result);
        assertTrue(samples.stream().allMatch(Sample2D::isInlier));
    }

    /**
     * A displaced sample is marked as outlier, and the point remains an inlier.
     */
    @Test
    void classify_whenDisplacedSample_marksItAsOutlier() {
        final var samples = samples();
        displace(samples.get(DISPLACED));

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(truePoint(), samples,
                SCENE.getTrueCameras());

        assertTrue(result);
        for (var i = 0; i < samples.size(); i++) {
            assertEquals(i != DISPLACED, samples.get(i).isInlier());
        }
    }

    /**
     * A point with fewer than 2 inlier samples is an outlier.
     */
    @Test
    void classify_whenOneInlierSample_returnsFalse() {
        final var samples = samples();
        samples.subList(1, samples.size()).forEach(PointEstimationTest::displace);

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(truePoint(), samples,
                SCENE.getTrueCameras());

        assertFalse(result);
        assertTrue(samples.getFirst().isInlier());
    }

    /**
     * A point behind a camera that has a sample of it is an outlier, even if the other samples are inliers.
     *
     * @throws CameraException       if the camera cannot be decomposed.
     * @throws NotAvailableException if the camera parameters are not available.
     */
    @Test
    void classify_whenPointBehindCamera_returnsFalse() throws CameraException, NotAvailableException {
        final var cameras = new ArrayList<>(SCENE.getTrueCameras());
        final var point = truePoint();
        final var original = cameras.get(DISPLACED);
        original.decompose();
        // move the camera beyond the point, keeping its orientation, so that it looks away from the point
        final var centre = original.getCameraCenter();
        final var moved = new InhomogeneousPoint3D(
                point.getInhomX() + BEHIND_FACTOR * (point.getInhomX() - centre.getInhomX()),
                point.getInhomY() + BEHIND_FACTOR * (point.getInhomY() - centre.getInhomY()),
                point.getInhomZ() + BEHIND_FACTOR * (point.getInhomZ() - centre.getInhomZ()));
        final var camera = new PinholeCamera(SCENE.getIntrinsics(), original.getCameraRotation(), moved);
        cameras.set(DISPLACED, camera);
        final var samples = samples();

        final var result = estimation(RobustEstimatorMethod.RANSAC).classify(point, samples, cameras);

        assertFalse(result);
        assertFalse(camera.isPointInFrontOfCamera(point));
        assertTrue(samples.getFirst().isInlier());
    }

    /**
     * Creates a configuration.
     *
     * @param method robust method for points.
     * @return the configuration.
     */
    private static SparseReconstructorConfiguration configuration(final RobustEstimatorMethod method) {
        return new SparseReconstructorConfiguration()
                .setRobustPointTriangulatorMethod(method)
                .setPointTriangulatorThreshold(THRESHOLD)
                .setSeed(SEED);
    }

    /**
     * Creates the instance being tested.
     *
     * @param method robust method for points.
     * @return the instance.
     */
    private static PointEstimation estimation(final RobustEstimatorMethod method) {
        return new PointEstimation(configuration(method));
    }

    /**
     * Gets the exact point used by the tests.
     *
     * @return the point.
     */
    private static Point3D truePoint() {
        return SCENE.getTruePoints().get(POINT);
    }

    /**
     * Creates the exact samples of the point, one per view.
     *
     * @return the samples.
     */
    private static List<Sample2D> samples() {
        final var result = new ArrayList<Sample2D>();
        for (var view = 0; view < VIEWS; view++) {
            result.add(SCENE.createViewSamples(view).get(SCENE.getPointIndices(view).indexOf(POINT)));
        }
        return result;
    }

    /**
     * Displaces a sample.
     *
     * @param sample a sample.
     */
    private static void displace(final Sample2D sample) {
        sample.setPoint(new InhomogeneousPoint2D(sample.getPoint().getInhomX() + DISPLACEMENT,
                sample.getPoint().getInhomY() + DISPLACEMENT));
    }

    /**
     * Checks that a point is the exact one.
     *
     * @param point a point.
     */
    private static void assertPoint(final Point3D point) {
        assertNotNull(point);
        assertEquals(0.0, point.distanceTo(truePoint()), MAXIMUM_ERROR);
    }
}
