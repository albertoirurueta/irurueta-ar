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

import java.util.Arrays;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link TriangulationEquations}.
 */
class TriangulationEquationsTest {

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
     * Tolerance of the norm of a normalized equation.
     */
    private static final double NORM_ERROR = 1e-12;

    /**
     * The equations of each view of a homogeneous system are stored in their own two rows.
     *
     * @throws WrongSizeException never.
     */
    @Test
    void addHomogeneousEquations_whenSeveralViews_fillsTwoRowsPerView() throws WrongSizeException {
        final var cameras = TriangulationScene.cameras();
        final var points = TriangulationScene.exactSamples();
        final var a = new Matrix(EQUATIONS_PER_VIEW * TriangulationScene.VIEWS, HOMOGENEOUS_COLUMNS);

        var row = 0;
        for (var i = 0; i < TriangulationScene.VIEWS; i++) {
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
        final var cameras = TriangulationScene.cameras();
        final var points = TriangulationScene.exactSamples();
        final var a = new Matrix(EQUATIONS_PER_VIEW * TriangulationScene.VIEWS, INHOMOGENEOUS_COLUMNS);
        final var b = new double[EQUATIONS_PER_VIEW * TriangulationScene.VIEWS];

        var row = 0;
        for (var i = 0; i < TriangulationScene.VIEWS; i++) {
            row = TriangulationEquations.addInhomogeneousEquations(a, b, row, points.get(i), cameras.get(i));
            assertEquals(EQUATIONS_PER_VIEW * (i + 1), row);
        }

        assertUnitRows(a);
        assertTrue(Arrays.stream(b).allMatch(value -> value != 0.0));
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
