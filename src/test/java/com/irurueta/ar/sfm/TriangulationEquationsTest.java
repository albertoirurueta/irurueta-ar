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
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link TriangulationEquations}, and for the use that the triangulators make of it: every view must
 * contribute its two equations.
 */
class TriangulationEquationsTest {

    /**
     * Number of views of the scene.
     */
    private static final int VIEWS = 3;

    /**
     * Number of equations of a view.
     */
    private static final int EQUATIONS_PER_VIEW = 2;

    /**
     * Number of columns of a homogeneous system of equations.
     */
    private static final int HOMOGENEOUS_COLUMNS = 4;

    /**
     * Number of columns of an inhomogeneous system of equations.
     */
    private static final int INHOMOGENEOUS_COLUMNS = 3;

    /**
     * Displacement, in pixels, applied to the vertical coordinate of a sample.
     */
    private static final double DISPLACEMENT = 5.0;

    /**
     * Displacement, in pixels, applied to a sample that must be ignored.
     */
    private static final double LARGE_DISPLACEMENT = 100.0;

    /**
     * Minimum distance that a displaced sample must move the triangulated point.
     */
    private static final double MINIMUM_CHANGE = 1e-4;

    /**
     * Maximum distance between a point triangulated from exact samples and the true one.
     */
    private static final double EXACT_ERROR = 1e-6;

    /**
     * Tolerance of the norm of a normalized equation.
     */
    private static final double NORM_ERROR = 1e-12;

    /**
     * Scene that gives the cameras and the point.
     */
    private static final SequenceScene SCENE = SequenceScene.builder().views(VIEWS).build();

    /**
     * The equations of each view of a homogeneous system are stored in their own two rows.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void addHomogeneousEquations_whenSeveralViews_fillsTwoRowsPerView() throws WrongSizeException {
        final var cameras = cameras();
        final var points = exactSamples(cameras);
        final var a = new Matrix(EQUATIONS_PER_VIEW * VIEWS, HOMOGENEOUS_COLUMNS);

        var row = 0;
        for (var i = 0; i < VIEWS; i++) {
            row = TriangulationEquations.addHomogeneousEquations(a, row, points.get(i), cameras.get(i));
            assertEquals(EQUATIONS_PER_VIEW * (i + 1), row);
        }

        assertUnitRows(a);
    }

    /**
     * The equations of each view of an inhomogeneous system are stored in their own two rows.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void addInhomogeneousEquations_whenSeveralViews_fillsTwoRowsPerView() throws WrongSizeException {
        final var cameras = cameras();
        final var points = exactSamples(cameras);
        final var a = new Matrix(EQUATIONS_PER_VIEW * VIEWS, INHOMOGENEOUS_COLUMNS);
        final var b = new double[EQUATIONS_PER_VIEW * VIEWS];

        var row = 0;
        for (var i = 0; i < VIEWS; i++) {
            row = TriangulationEquations.addInhomogeneousEquations(a, b, row, points.get(i), cameras.get(i));
            assertEquals(EQUATIONS_PER_VIEW * (i + 1), row);
        }

        assertUnitRows(a);
        assertTrue(Arrays.stream(b).allMatch(value -> value != 0.0));
    }

    /**
     * Displacing the vertical coordinate of the sample of any view moves the triangulated point, so no view loses
     * its second equation.
     *
     * @param type type of triangulator.
     * @throws LockedException               if the triangulator is locked.
     * @throws NotReadyException             if the triangulator is not ready.
     * @throws Point3DTriangulationException if the point cannot be triangulated.
     */
    @ParameterizedTest
    @EnumSource(Point3DTriangulatorType.class)
    void triangulate_whenVerticalCoordinateOfAnyViewIsDisplaced_movesPoint(final Point3DTriangulatorType type)
            throws LockedException, NotReadyException, Point3DTriangulationException {
        final var exact = triangulate(type, exactSamples(cameras()), true);
        assertEquals(0.0, exact.distanceTo(truePoint()), EXACT_ERROR);

        for (var view = 0; view < VIEWS; view++) {
            final var samples = exactSamples(cameras());
            displace(samples, view, DISPLACEMENT);

            final var point = triangulate(type, samples, true);

            assertTrue(point.distanceTo(exact) > MINIMUM_CHANGE, "view " + view);
        }
    }

    /**
     * When an LMSE solution is not allowed, only the first two views are used.
     *
     * @param type type of triangulator.
     * @throws LockedException               if the triangulator is locked.
     * @throws NotReadyException             if the triangulator is not ready.
     * @throws Point3DTriangulationException if the point cannot be triangulated.
     */
    @ParameterizedTest
    @EnumSource(value = Point3DTriangulatorType.class,
            names = {"LMSE_HOMOGENEOUS_TRIANGULATOR", "LMSE_INHOMOGENEOUS_TRIANGULATOR"})
    void triangulate_whenLMSESolutionNotAllowed_usesFirstTwoViews(final Point3DTriangulatorType type)
            throws LockedException, NotReadyException, Point3DTriangulationException {
        final var samples = exactSamples(cameras());
        displace(samples, VIEWS - 1, LARGE_DISPLACEMENT);

        final var point = triangulate(type, samples, false);

        assertEquals(0.0, point.distanceTo(truePoint()), EXACT_ERROR);
    }

    /**
     * Triangulates a point.
     *
     * @param type        type of triangulator.
     * @param samples     sample of each view.
     * @param lmseAllowed whether an LMSE solution is allowed, for the triangulators that have that setting.
     * @return the triangulated point.
     * @throws LockedException               if the triangulator is locked.
     * @throws NotReadyException             if the triangulator is not ready.
     * @throws Point3DTriangulationException if the point cannot be triangulated.
     */
    private static Point3D triangulate(
            final Point3DTriangulatorType type, final List<Point2D> samples, final boolean lmseAllowed)
            throws LockedException, NotReadyException, Point3DTriangulationException {
        final var weights = new double[samples.size()];
        Arrays.fill(weights, 1.0);
        final var triangulator = SinglePoint3DTriangulator.create(samples, cameras(), weights, type);
        if (triangulator instanceof LMSESinglePoint3DTriangulator lmse) {
            lmse.setLMSESolutionAllowed(lmseAllowed);
        }
        return triangulator.triangulate();
    }

    /**
     * Gets copies of the cameras of the scene, since triangulators normalize them.
     *
     * @return normalized cameras.
     */
    private static List<PinholeCamera> cameras() {
        final var result = new ArrayList<PinholeCamera>();
        for (final var camera : SCENE.getTrueCameras()) {
            final var copy = camera.copy();
            copy.normalize();
            result.add(copy);
        }
        return result;
    }

    /**
     * Gets the point that is triangulated.
     *
     * @return the first point of the scene.
     */
    private static Point3D truePoint() {
        return SCENE.getTruePoints().getFirst();
    }

    /**
     * Projects the point on every view.
     *
     * @param cameras cameras of the views.
     * @return exact sample of each view, as modifiable normalized points.
     */
    private static List<Point2D> exactSamples(final List<PinholeCamera> cameras) {
        final var result = new ArrayList<Point2D>();
        for (final var camera : cameras) {
            final var projection = camera.project(truePoint());
            result.add(new InhomogeneousPoint2D(projection.getInhomX(), projection.getInhomY()));
        }
        return result;
    }

    /**
     * Displaces the vertical coordinate of the sample of a view.
     *
     * @param samples      sample of each view.
     * @param view         position of the view.
     * @param displacement displacement in pixels.
     */
    private static void displace(final List<Point2D> samples, final int view, final double displacement) {
        final var sample = samples.get(view);
        samples.set(view, new InhomogeneousPoint2D(sample.getInhomX(), sample.getInhomY() + displacement));
    }

    /**
     * Checks that every row of a matrix is a normalized equation.
     *
     * @param a matrix of a system of equations.
     */
    private static void assertUnitRows(final Matrix a) {
        for (var row = 0; row < a.getRows(); row++) {
            var squaredNorm = 0.0;
            for (var column = 0; column < a.getColumns(); column++) {
                squaredNorm += Math.pow(a.getElementAt(row, column), 2.0);
            }
            assertEquals(1.0, Math.sqrt(squaredNorm), NORM_ERROR);
        }
    }
}
