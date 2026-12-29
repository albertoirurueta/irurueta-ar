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

import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.WrongSizeException;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link BundleAdjusterResult}.
 */
class BundleAdjusterResultTest {

    /**
     * Initial error of the tested result.
     */
    private static final double INITIAL_ERROR = 5.5;

    /**
     * Final error of the tested result.
     */
    private static final double FINAL_ERROR = 0.4;

    /**
     * Number of passes of the tested result.
     */
    private static final int PASSES = 7;

    /**
     * View id of an undetermined camera.
     */
    private static final int VIEW_ID = 3;

    /**
     * Position of an undetermined point.
     */
    private static final int POINT_POSITION = 2;

    /**
     * Size of the joint covariance of one point.
     */
    private static final int COVARIANCE_SIZE = 3;

    /**
     * Camera contained in the tested result.
     */
    private final EstimatedCamera camera = new EstimatedCamera();

    /**
     * Point contained in the tested result.
     */
    private final ReconstructedPoint3D point = new ReconstructedPoint3D();

    /**
     * Outlier contained in the tested result.
     */
    private final Sample2D outlier = new Sample2D();

    /**
     * Every argument of the public constructor is returned by its getter.
     */
    @Test
    void constructor_whenScalarValuesAreGiven_returnsEveryValue() {
        final var result = new BundleAdjusterResult(List.of(camera), List.of(point), List.of(outlier),
                Set.of(VIEW_ID), Set.of(POINT_POSITION), true, INITIAL_ERROR, FINAL_ERROR, PASSES, false);

        assertEquals(List.of(camera), result.getCameras());
        assertEquals(List.of(point), result.getPoints());
        assertEquals(List.of(outlier), result.getOutliers());
        assertEquals(Set.of(VIEW_ID), result.getUndeterminedViewIds());
        assertEquals(Set.of(POINT_POSITION), result.getUndeterminedPoints());
        assertTrue(result.isConverged());
        assertEquals(INITIAL_ERROR, result.getInitialError(), 0.0);
        assertEquals(FINAL_ERROR, result.getFinalError(), 0.0);
        assertEquals(PASSES, result.getNumberOfPasses());
        assertFalse(result.isCovarianceAvailable());
        assertNull(result.getJointCovariance());
    }

    /**
     * Every argument of the public constructor with a joint covariance is returned by its getter.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void constructor_whenJointCovarianceIsGiven_returnsEveryValue() throws WrongSizeException {
        final var jointCovariance = new Matrix(COVARIANCE_SIZE, COVARIANCE_SIZE);

        final var result = new BundleAdjusterResult(List.of(camera), List.of(point), List.of(outlier),
                Set.of(VIEW_ID), Set.of(POINT_POSITION), true, INITIAL_ERROR, FINAL_ERROR, PASSES, false,
                jointCovariance);

        assertSame(jointCovariance, result.getJointCovariance());
        assertEquals(List.of(camera), result.getCameras());
        assertEquals(List.of(point), result.getPoints());
        assertEquals(List.of(outlier), result.getOutliers());
        assertEquals(Set.of(VIEW_ID), result.getUndeterminedViewIds());
        assertEquals(Set.of(POINT_POSITION), result.getUndeterminedPoints());
        assertTrue(result.isConverged());
        assertEquals(INITIAL_ERROR, result.getInitialError(), 0.0);
        assertEquals(FINAL_ERROR, result.getFinalError(), 0.0);
        assertEquals(PASSES, result.getNumberOfPasses());
        assertFalse(result.isCovarianceAvailable());
    }

    /**
     * The boolean values of the public constructor are not swapped.
     */
    @Test
    void constructor_whenNotConvergedWithCovariances_returnsEachFlag() {
        final var result = new BundleAdjusterResult(List.of(), List.of(), List.of(), Set.of(), Set.of(), false,
                INITIAL_ERROR, FINAL_ERROR, PASSES, true);

        assertFalse(result.isConverged());
        assertTrue(result.isCovarianceAvailable());
    }

    /**
     * A {@code null} collection is rejected by the public constructor.
     */
    @Test
    void constructor_whenCamerasAreNull_throwsNullPointerException() {
        final var points = List.<ReconstructedPoint3D>of();
        final var outliers = List.<Sample2D>of();
        final var viewIds = Set.<Integer>of();
        final var positions = Set.<Integer>of();

        assertThrows(NullPointerException.class, () -> new BundleAdjusterResult(null, points, outliers, viewIds,
                positions, true, INITIAL_ERROR, FINAL_ERROR, PASSES, true));
    }

    /**
     * The given cameras are returned.
     */
    @Test
    void getCameras_whenConstructed_returnsCameras() {
        assertEquals(List.of(camera), newResult().getCameras());
    }

    /**
     * The list of cameras cannot be modified.
     */
    @Test
    void getCameras_whenModified_throwsUnsupportedOperationException() {
        final var cameras = newResult().getCameras();

        assertThrows(UnsupportedOperationException.class, cameras::clear);
    }

    /**
     * Changes on the list given to the constructor do not change the result.
     */
    @Test
    void constructor_whenInputListIsModifiedAfterwards_keepsItsOwnCopy() {
        final var cameras = new ArrayList<>(List.of(camera));
        final var result = new BundleAdjusterResult(cameras, List.of(), List.of(), Set.of(), Set.of(), newSummary(),
                null);

        cameras.clear();

        assertEquals(List.of(camera), result.getCameras());
    }

    /**
     * The given points are returned.
     */
    @Test
    void getPoints_whenConstructed_returnsPoints() {
        assertEquals(List.of(point), newResult().getPoints());
    }

    /**
     * The list of points cannot be modified.
     */
    @Test
    void getPoints_whenModified_throwsUnsupportedOperationException() {
        final var points = newResult().getPoints();

        assertThrows(UnsupportedOperationException.class, points::clear);
    }

    /**
     * A converged adjustment is reported as such.
     */
    @Test
    void isConverged_whenConverged_returnsTrue() {
        assertTrue(newResult().isConverged());
    }

    /**
     * An adjustment that did not converge is reported as such.
     */
    @Test
    void isConverged_whenNotConverged_returnsFalse() {
        final var summary = new BundleAdjusterResult.Summary(false, INITIAL_ERROR, FINAL_ERROR, PASSES, false);
        final var result = new BundleAdjusterResult(List.of(), List.of(), List.of(), Set.of(), Set.of(), summary, null);

        assertFalse(result.isConverged());
    }

    /**
     * The given initial error is returned.
     */
    @Test
    void getInitialError_whenConstructed_returnsInitialError() {
        assertEquals(INITIAL_ERROR, newResult().getInitialError(), 0.0);
    }

    /**
     * The given final error is returned.
     */
    @Test
    void getFinalError_whenConstructed_returnsFinalError() {
        assertEquals(FINAL_ERROR, newResult().getFinalError(), 0.0);
    }

    /**
     * The given number of passes is returned.
     */
    @Test
    void getNumberOfPasses_whenConstructed_returnsNumberOfPasses() {
        assertEquals(PASSES, newResult().getNumberOfPasses());
    }

    /**
     * Availability of covariances is returned.
     */
    @Test
    void isCovarianceAvailable_whenAvailable_returnsTrue() {
        assertTrue(newResult().isCovarianceAvailable());
    }

    /**
     * The given outliers are returned.
     */
    @Test
    void getOutliers_whenConstructed_returnsOutliers() {
        assertEquals(List.of(outlier), newResult().getOutliers());
    }

    /**
     * The list of outliers cannot be modified.
     */
    @Test
    void getOutliers_whenModified_throwsUnsupportedOperationException() {
        final var outliers = newResult().getOutliers();

        assertThrows(UnsupportedOperationException.class, outliers::clear);
    }

    /**
     * The given undetermined view ids are returned.
     */
    @Test
    void getUndeterminedViewIds_whenConstructed_returnsViewIds() {
        assertEquals(Set.of(VIEW_ID), newResult().getUndeterminedViewIds());
    }

    /**
     * The set of undetermined view ids cannot be modified.
     */
    @Test
    void getUndeterminedViewIds_whenModified_throwsUnsupportedOperationException() {
        final var viewIds = newResult().getUndeterminedViewIds();

        assertThrows(UnsupportedOperationException.class, viewIds::clear);
    }

    /**
     * The given undetermined point positions are returned.
     */
    @Test
    void getUndeterminedPoints_whenConstructed_returnsPositions() {
        assertEquals(Set.of(POINT_POSITION), newResult().getUndeterminedPoints());
    }

    /**
     * The set of undetermined point positions cannot be modified.
     */
    @Test
    void getUndeterminedPoints_whenModified_throwsUnsupportedOperationException() {
        final var positions = newResult().getUndeterminedPoints();

        assertThrows(UnsupportedOperationException.class, positions::clear);
    }

    /**
     * Creates the summary of a converged adjustment with covariances.
     *
     * @return a new summary.
     */
    private static BundleAdjusterResult.Summary newSummary() {
        return new BundleAdjusterResult.Summary(true, INITIAL_ERROR, FINAL_ERROR, PASSES, true);
    }

    /**
     * Creates a result containing one element of each kind.
     *
     * @return a new result.
     */
    private BundleAdjusterResult newResult() {
        return new BundleAdjusterResult(List.of(camera), List.of(point), List.of(outlier), Set.of(VIEW_ID),
                Set.of(POINT_POSITION), newSummary(), null);
    }
}
