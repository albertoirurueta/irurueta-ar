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

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Plane;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

/**
 * Builds and solves the linear systems of equations used to triangulate a 3D point from matched 2D points and
 * their cameras, both when solving a homogeneous system (i.e. A * M = 0) and when solving an inhomogeneous one
 * (i.e. A * M = b).
 * This class gathers the code that is common to the LMSE and weighted triangulators.
 */
final class TriangulationEquations {

    /**
     * Number of columns of the matrix of a homogeneous system of equations.
     */
    private static final int HOMOGENEOUS_COLUMNS = 4;

    /**
     * Number of columns of the matrix of an inhomogeneous system of equations.
     */
    private static final int INHOMOGENEOUS_COLUMNS = 3;

    /**
     * Column of V (of the SVD decomposition) containing the homogeneous coordinates of the triangulated point.
     */
    private static final int NULL_SPACE_COLUMN = HOMOGENEOUS_COLUMNS - 1;

    /**
     * Index of the homogeneous w coordinate of the triangulated point.
     */
    private static final int HOMOGENEOUS_W_INDEX = HOMOGENEOUS_COLUMNS - 1;

    /**
     * Column of the coefficient D of the planes defining an equation of a homogeneous system.
     */
    private static final int PLANE_D_COLUMN = INHOMOGENEOUS_COLUMNS;

    /**
     * Constructor.
     */
    private TriangulationEquations() {
    }

    /**
     * Adds the 2 equations of a view to a homogeneous system of equations.
     * Both point and camera must have been normalized beforehand.
     * Notice that, as it has always been, the row of the 2nd equation is the one returned, so it is also the row
     * where the 1st equation of the next view is stored.
     *
     * @param a      matrix of the system of equations.
     * @param row    row where the 1st equation is stored.
     * @param point  2D point on the view.
     * @param camera camera of the view.
     * @return row where the 2nd equation has been stored.
     */
    static int addHomogeneousEquations(final Matrix a, final int row, final Point2D point,
                                       final PinholeCamera camera) {
        final var planes = new Planes(camera);

        // 1st equation
        setEquation(a, row, point.getHomX(), point.getHomW(), planes.principalPlane, planes.verticalAxisPlane,
                HOMOGENEOUS_COLUMNS);

        // normalize row (equation) to increase accuracy
        normalizeRow(a, row, HOMOGENEOUS_COLUMNS);

        // 2nd equation
        final var secondRow = row + 1;

        setEquation(a, secondRow, point.getHomY(), point.getHomW(), planes.principalPlane,
                planes.horizontalAxisPlane, HOMOGENEOUS_COLUMNS);

        // normalize row (equation) to increase accuracy
        normalizeRow(a, secondRow, HOMOGENEOUS_COLUMNS);

        return secondRow;
    }

    /**
     * Adds the 2 equations of a view to an inhomogeneous system of equations.
     * Both point and camera must have been normalized beforehand.
     * Notice that, as it has always been, the row of the 2nd equation is the one returned, so it is also the row
     * where the 1st equation of the next view is stored.
     *
     * @param a      matrix of the system of equations.
     * @param b      array of independent terms of the system of equations.
     * @param row    row where the 1st equation is stored.
     * @param point  2D point on the view.
     * @param camera camera of the view.
     * @return row where the 2nd equation has been stored.
     */
    static int addInhomogeneousEquations(final Matrix a, final double[] b, final int row, final Point2D point,
                                         final PinholeCamera camera) {
        final var planes = new Planes(camera);
        final var homW = point.getHomW();

        // 1st equation
        setEquation(a, row, point.getHomX(), homW, planes.principalPlane, planes.verticalAxisPlane,
                INHOMOGENEOUS_COLUMNS);

        b[row] = homW * planes.verticalAxisPlane.getD() - point.getHomX() * planes.principalPlane.getD();

        // normalize equation to increase accuracy
        b[row] /= normalizeRow(a, row, INHOMOGENEOUS_COLUMNS);

        // 2nd equation
        final var secondRow = row + 1;

        setEquation(a, secondRow, point.getHomY(), homW, planes.principalPlane, planes.horizontalAxisPlane,
                INHOMOGENEOUS_COLUMNS);

        b[secondRow] = homW * planes.horizontalAxisPlane.getD() - point.getHomY() * planes.principalPlane.getD();

        // normalize equation to increase accuracy
        b[secondRow] /= normalizeRow(a, secondRow, INHOMOGENEOUS_COLUMNS);

        return secondRow;
    }

    /**
     * Solves a homogeneous system of equations A * M = 0 and stores the solution into provided point.
     *
     * @param a      matrix of the system of equations.
     * @param result point where solution is stored.
     * @throws AlgebraException              if decomposition fails.
     * @throws Point3DTriangulationException if there is not a unique solution up to scale (i.e. degenerate case).
     */
    static void solveHomogeneous(final Matrix a, final Point3D result)
            throws AlgebraException, Point3DTriangulationException {
        // make SVD to find solution of A * M = 0
        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();

        if (decomposer.getNullity() > 1) {
            // degenerate case. Unique solution (up to scale) cannot be found
            throw new Point3DTriangulationException();
        }

        final var v = decomposer.getV();

        // last column of v will contain homogeneous coordinates of
        // triangulated point
        result.setHomogeneousCoordinates(v.getElementAt(0, NULL_SPACE_COLUMN),
                v.getElementAt(1, NULL_SPACE_COLUMN), v.getElementAt(2, NULL_SPACE_COLUMN),
                v.getElementAt(HOMOGENEOUS_W_INDEX, NULL_SPACE_COLUMN));
    }

    /**
     * Solves an inhomogeneous system of equations A * M = b and stores the solution into provided point.
     *
     * @param a      matrix of the system of equations.
     * @param b      array of independent terms of the system of equations.
     * @param result point where solution is stored.
     * @throws AlgebraException if decomposition or solution fails.
     */
    static void solveInhomogeneous(final Matrix a, final double[] b, final Point3D result) throws AlgebraException {
        // make SVD to find solution of A * M = b
        final var decomposer = new SingularValueDecomposer(a);

        decomposer.decompose();

        // solve linear system of equations to obtain inhomogeneous
        // coordinates of triangulated point
        final var solution = decomposer.solve(b);

        result.setInhomogeneousCoordinates(solution[0], solution[1], solution[2]);
    }

    /**
     * Sets the coefficients of an equation, which are computed as hom * principal - homW * other for each plane
     * coefficient.
     *
     * @param a         matrix of the system of equations.
     * @param row       row where the equation is stored.
     * @param hom       homogeneous coordinate of the 2D point (either x or y) that defines the equation.
     * @param homW      homogeneous w coordinate of the 2D point.
     * @param principal principal plane of the camera.
     * @param other     plane (either vertical or horizontal) that defines the equation.
     * @param columns   number of coefficients of the equation.
     */
    private static void setEquation(final Matrix a, final int row, final double hom, final double homW,
                                    final Plane principal, final Plane other, final int columns) {
        a.setElementAt(row, 0, hom * principal.getA() - homW * other.getA());
        a.setElementAt(row, 1, hom * principal.getB() - homW * other.getB());
        a.setElementAt(row, 2, hom * principal.getC() - homW * other.getC());
        if (columns == HOMOGENEOUS_COLUMNS) {
            a.setElementAt(row, PLANE_D_COLUMN, hom * principal.getD() - homW * other.getD());
        }
    }

    /**
     * Normalizes a row (equation) to increase accuracy.
     *
     * @param a       matrix of the system of equations.
     * @param row     row to be normalized.
     * @param columns number of columns of the matrix.
     * @return norm of the row before being normalized.
     */
    private static double normalizeRow(final Matrix a, final int row, final int columns) {
        var sqrNorm = Math.pow(a.getElementAt(row, 0), 2.0);
        for (var column = 1; column < columns; column++) {
            sqrNorm += Math.pow(a.getElementAt(row, column), 2.0);
        }
        final var rowNorm = Math.sqrt(sqrNorm);

        for (var column = 0; column < columns; column++) {
            a.setElementAt(row, column, a.getElementAt(row, column) / rowNorm);
        }
        return rowNorm;
    }

    /**
     * Planes defined by the rows of a camera.
     */
    private static final class Planes {
        /**
         * Plane defined by the 1st camera row (p1T).
         */
        private final Plane verticalAxisPlane = new Plane();

        /**
         * Plane defined by the 2nd camera row (p2T).
         */
        private final Plane horizontalAxisPlane = new Plane();

        /**
         * Plane defined by the 3rd camera row (p3T).
         */
        private final Plane principalPlane = new Plane();

        /**
         * Constructor.
         * Planes are not normalized, as it would introduce errors.
         *
         * @param camera camera whose rows are picked.
         */
        private Planes(final PinholeCamera camera) {
            camera.verticalAxisPlane(verticalAxisPlane);
            camera.horizontalAxisPlane(horizontalAxisPlane);
            camera.principalPlane(principalPlane);
        }
    }
}
