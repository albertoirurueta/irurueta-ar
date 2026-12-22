/*
 * Copyright (C) 2015 Alberto Irurueta Carro (alberto@irurueta.com)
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
package com.irurueta.ar.calibration.estimators;

import com.irurueta.algebra.AlgebraException;
import com.irurueta.algebra.Matrix;
import com.irurueta.algebra.SingularValueDecomposer;
import com.irurueta.ar.calibration.ImageOfAbsoluteConic;
import com.irurueta.geometry.ProjectiveTransformation2D;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.List;

/**
 * Builds and solves the linear system of equations used to estimate an Image of Absolute Conic (IAC) from a list of
 * homographies, for each combination of constraints.
 * It is shared by the LMSE and weighted IAC estimators, which only differ in how each equation is scaled: LMSE
 * estimators divide each equation by its norm, whereas weighted estimators additionally multiply it by the weight
 * of its homography.
 */
final class ImageOfAbsoluteConicSolver {

    /**
     * Column of the unknown D of the conic when no constraints are assumed (A, B, C, D, E and F are unknown).
     */
    private static final int NO_CONSTRAINTS_D_COLUMN = 3;

    /**
     * Column of the unknown E of the conic when no constraints are assumed.
     */
    private static final int NO_CONSTRAINTS_E_COLUMN = NO_CONSTRAINTS_D_COLUMN + 1;

    /**
     * Column of the unknown F of the conic when no constraints are assumed.
     */
    private static final int NO_CONSTRAINTS_F_COLUMN = NO_CONSTRAINTS_E_COLUMN + 1;

    /**
     * Column of the unknown E of the conic when skewness is zero (A, C, D, E and F are unknown).
     */
    private static final int ZERO_SKEWNESS_E_COLUMN = 3;

    /**
     * Column of the unknown F of the conic when skewness is zero.
     */
    private static final int ZERO_SKEWNESS_F_COLUMN = ZERO_SKEWNESS_E_COLUMN + 1;

    /**
     * Column of the unknown F of the conic when the principal point is at the origin (A, B, C and F are
     * unknown).
     */
    private static final int PRINCIPAL_POINT_F_COLUMN = 3;

    /**
     * Column of the unknown F of the conic when skewness is zero and the aspect ratio is known (the combination
     * of A and C, D, E and F are unknown).
     */
    private static final int KNOWN_ASPECT_RATIO_F_COLUMN = 3;

    /**
     * List of homographies.
     */
    private final List<Transformation2D> homographies;

    /**
     * Indicates which homographies are used. If null, all homographies are used.
     */
    private final boolean[] selected;

    /**
     * Weights of the homographies. If null, equations are not weighted.
     */
    private final double[] weights;

    /**
     * Indicates whether a least mean square error solution is used. If false, only the minimum number of equations
     * is used.
     */
    private final boolean lmse;

    /**
     * Aspect ratio of the focal distances.
     */
    private final double focalDistanceAspectRatio;

    /**
     * Number of homographies used to size the system of equations when no constraints are assumed.
     */
    private final int unconstrainedHomographies;

    /**
     * Constructor.
     *
     * @param homographies             list of homographies.
     * @param selected                 flags indicating which homographies are used, or null to use all of them.
     * @param weights                  weights of the homographies, or null for non-weighted equations.
     * @param lmse                     true to use all the equations, false to use only the minimum number of
     *                                 required ones.
     * @param focalDistanceAspectRatio aspect ratio of the focal distances (only used when it is known).
     */
    ImageOfAbsoluteConicSolver(final List<Transformation2D> homographies, final boolean[] selected,
                               final double[] weights, final boolean lmse, final double focalDistanceAspectRatio) {
        this(homographies, selected, weights, lmse, focalDistanceAspectRatio, homographies.size());
    }

    /**
     * Constructor.
     *
     * @param homographies              list of homographies.
     * @param selected                  flags indicating which homographies are used, or null to use all of them.
     * @param weights                   weights of the homographies, or null for non-weighted equations.
     * @param lmse                      true to use all the equations, false to use only the minimum number of
     *                                  required ones.
     * @param focalDistanceAspectRatio  aspect ratio of the focal distances (only used when it is known).
     * @param unconstrainedHomographies number of homographies used to size the system of equations when no
     *                                  constraints are assumed.
     */
    ImageOfAbsoluteConicSolver(final List<Transformation2D> homographies, final boolean[] selected,
                               final double[] weights, final boolean lmse, final double focalDistanceAspectRatio,
                               final int unconstrainedHomographies) {
        this.homographies = homographies;
        this.selected = selected;
        this.weights = weights;
        this.lmse = lmse;
        this.focalDistanceAspectRatio = focalDistanceAspectRatio;
        this.unconstrainedHomographies = unconstrainedHomographies;
    }

    /**
     * Estimates the IAC using an estimator's settings and notifying its listener.
     *
     * @param estimator  estimator whose settings are used.
     * @param estimation estimation to be executed for the constraints of the estimator.
     * @return estimated IAC.
     * @throws LockedException                        if estimator is locked.
     * @throws NotReadyException                      if input has not yet been provided.
     * @throws ImageOfAbsoluteConicEstimatorException if an error occurs during estimation.
     */
    static ImageOfAbsoluteConic estimate(final ImageOfAbsoluteConicEstimator estimator, final Estimation estimation)
            throws LockedException, NotReadyException, ImageOfAbsoluteConicEstimatorException {
        if (estimator.isLocked()) {
            throw new LockedException();
        }
        if (!estimator.isReady()) {
            throw new NotReadyException();
        }

        try {
            estimator.locked = true;
            if (estimator.listener != null) {
                estimator.listener.onEstimateStart(estimator);
            }

            final var iac = estimation.estimate(Constraints.of(estimator.zeroSkewness,
                    estimator.principalPointAtOrigin, estimator.focalDistanceAspectRatioKnown));

            if (estimator.listener != null) {
                estimator.listener.onEstimateEnd(estimator);
            }

            return iac;
        } finally {
            estimator.locked = false;
        }
    }

    /**
     * Estimates the IAC for provided constraints.
     *
     * @param constraints constraints to be assumed.
     * @return estimated IAC.
     * @throws ImageOfAbsoluteConicEstimatorException if an error occurs during estimation, usually because repeated
     *                                                homographies are provided, or homographies corresponding to
     *                                                degenerate camera movements.
     */
    ImageOfAbsoluteConic solve(final Constraints constraints) throws ImageOfAbsoluteConicEstimatorException {
        try {
            final var sqrAspectRatio = Math.pow(focalDistanceAspectRatio, 2.0);
            if (constraints == Constraints.ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO) {
                return solveZeroSkewnessPrincipalPointAtOriginAndKnownAspectRatio(sqrAspectRatio);
            }

            final var minRows = ImageOfAbsoluteConicEstimator.MIN_REQUIRED_EQUATIONS - constraints.removedEquations;
            final var nHomographies = constraints == Constraints.NONE ? unconstrainedHomographies
                    : homographies.size();
            final var a = new Matrix(lmse ? 2 * nHomographies : minRows, constraints.columns);

            final RowFiller first;
            final RowFiller second;
            if (constraints == Constraints.ZERO_SKEWNESS_KNOWN_ASPECT_RATIO) {
                first = (m, row, h) -> {
                    m.setElementAt(row, 0, h.h11 * h.h12 + h.h21 * h.h22 / sqrAspectRatio);
                    m.setElementAt(row, 1, h.h11 * h.h32 + h.h31 * h.h12);
                    m.setElementAt(row, 2, h.h21 * h.h32 + h.h31 * h.h22);
                    m.setElementAt(row, KNOWN_ASPECT_RATIO_F_COLUMN, h.h31 * h.h32);
                };
                second = (m, row, h) -> {
                    m.setElementAt(row, 0, squareDifference(h.h11, h.h12)
                            + squareDifference(h.h21, h.h22) / sqrAspectRatio);
                    m.setElementAt(row, 1, 2.0 * (h.h11 * h.h31 - h.h12 * h.h32));
                    m.setElementAt(row, 2, 2.0 * (h.h21 * h.h31 - h.h22 * h.h32));
                    m.setElementAt(row, KNOWN_ASPECT_RATIO_F_COLUMN, squareDifference(h.h31, h.h32));
                };
            } else {
                first = switch (constraints) {
                    case NONE -> ImageOfAbsoluteConicSolver::fillFirstNoConstraints;
                    case ZERO_SKEWNESS -> ImageOfAbsoluteConicSolver::fillFirstZeroSkewness;
                    case PRINCIPAL_POINT_AT_ORIGIN -> ImageOfAbsoluteConicSolver::fillFirstPrincipalPointAtOrigin;
                    default -> ImageOfAbsoluteConicSolver::fillFirstZeroSkewnessPrincipalPointAtOrigin;
                };
                second = switch (constraints) {
                    case NONE -> ImageOfAbsoluteConicSolver::fillSecondNoConstraints;
                    case ZERO_SKEWNESS -> ImageOfAbsoluteConicSolver::fillSecondZeroSkewness;
                    case PRINCIPAL_POINT_AT_ORIGIN -> ImageOfAbsoluteConicSolver::fillSecondPrincipalPointAtOrigin;
                    default -> ImageOfAbsoluteConicSolver::fillSecondZeroSkewnessPrincipalPointAtOrigin;
                };
            }

            fillEquations(a, constraints.stopAfterFirstEquation, first, second);
            final var v = solveNullSpace(a);
            final var last = constraints.columns - 1;
            return switch (constraints) {
                case NONE -> new ImageOfAbsoluteConic(v.getElementAt(0, last), v.getElementAt(1, last),
                        v.getElementAt(2, last), v.getElementAt(NO_CONSTRAINTS_D_COLUMN, last),
                        v.getElementAt(NO_CONSTRAINTS_E_COLUMN, last), v.getElementAt(NO_CONSTRAINTS_F_COLUMN, last));
                case ZERO_SKEWNESS -> new ImageOfAbsoluteConic(v.getElementAt(0, last), 0.0,
                        v.getElementAt(1, last), v.getElementAt(2, last), v.getElementAt(ZERO_SKEWNESS_E_COLUMN, last),
                        v.getElementAt(ZERO_SKEWNESS_F_COLUMN, last));
                case PRINCIPAL_POINT_AT_ORIGIN -> new ImageOfAbsoluteConic(v.getElementAt(0, last),
                        v.getElementAt(1, last), v.getElementAt(2, last), 0.0, 0.0,
                        v.getElementAt(PRINCIPAL_POINT_F_COLUMN, last));
                case ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN -> new ImageOfAbsoluteConic(v.getElementAt(0, last), 0.0,
                        v.getElementAt(1, last), 0.0, 0.0, v.getElementAt(2, last));
                default -> {
                    final var b11 = v.getElementAt(0, last);
                    yield new ImageOfAbsoluteConic(b11, 0.0, b11 / sqrAspectRatio, v.getElementAt(1, last),
                            v.getElementAt(2, last), v.getElementAt(KNOWN_ASPECT_RATIO_F_COLUMN, last));
                }
            };
        } catch (final AlgebraException e) {
            throw new ImageOfAbsoluteConicEstimatorException(e);
        }
    }

    /**
     * Estimates the IAC assuming zero skewness, principal point at origin and known focal distance aspect ratio.
     *
     * @param sqrAspectRatio squared aspect ratio of the focal distances.
     * @return estimated IAC.
     * @throws AlgebraException                       if a numerical error occurs.
     * @throws ImageOfAbsoluteConicEstimatorException if homographies are degenerate.
     */
    private ImageOfAbsoluteConic solveZeroSkewnessPrincipalPointAtOriginAndKnownAspectRatio(
            final double sqrAspectRatio) throws AlgebraException, ImageOfAbsoluteConicEstimatorException {
        final double b11;
        final double b33;
        if (lmse) {
            final var a = new Matrix(2 * homographies.size(), 2);
            fillEquations(a, false,
                    (m, row, h) -> {
                        m.setElementAt(row, 0, h.h11 * h.h12 + h.h21 * h.h22 / sqrAspectRatio);
                        m.setElementAt(row, 1, h.h31 * h.h32);
                    },
                    (m, row, h) -> {
                        m.setElementAt(row, 0, squareDifference(h.h11, h.h12)
                                + squareDifference(h.h21, h.h22) / sqrAspectRatio);
                        m.setElementAt(row, 1, squareDifference(h.h31, h.h32));
                    });
            final var v = solveNullSpace(a);
            b11 = v.getElementAt(0, 1);
            b33 = v.getElementAt(1, 1);
        } else {
            // For a single homography we have two equations, but indeed we only need 1 to solve b11 because b33 is
            // defined up to scale (i.e. b33 = 1.0). Hence:
            // b11 * (h11 * h12 + h21 * h22 / sqrAspectRatio) + b33 * h31 * h32 = 0
            // b11 = -b33 * h31 * h32 / (h11 * h12 + h21 * h22 / sqrAspectRatio)
            final var h = new Matrix(ProjectiveTransformation2D.HOM_COORDS, ProjectiveTransformation2D.HOM_COORDS);
            homographies.getFirst().asMatrix(h);
            final var t = new ProjectiveTransformation2D(h);
            t.normalize();
            final var e = elementsOf(h);

            b33 = 1.0;
            b11 = -e.h31 * e.h32 / (e.h11 * e.h12 + e.h21 * e.h22 / sqrAspectRatio);
        }

        // A conic is defined as [A  B   D]
        //                       [B  C   E]
        //                       [D  E   F]
        // Since principal point is at origin of coordinates b12 = B = 0, b13 = D = 0.0, b23 = E = 0.0
        return new ImageOfAbsoluteConic(b11, 0.0, b11 / sqrAspectRatio, 0.0, 0.0, b33);
    }

    /**
     * Fills the system of equations using the (selected) homographies.
     *
     * @param a                      system of equations to be filled.
     * @param stopAfterFirstEquation true if the limit of equations is checked after the first equation of each
     *                               homography, false if it is checked after the second one.
     * @param first                  fills the first equation of a homography.
     * @param second                 fills the second equation of a homography.
     * @throws AlgebraException if a numerical error occurs.
     */
    private void fillEquations(final Matrix a, final boolean stopAfterFirstEquation, final RowFiller first,
                               final RowFiller second) throws AlgebraException {
        final var columns = a.getColumns();
        final var limit = a.getRows();
        final var limited = !lmse;

        var index = 0;
        var counter = 0;
        ProjectiveTransformation2D t = null;
        final var h = new Matrix(ProjectiveTransformation2D.HOM_COORDS, ProjectiveTransformation2D.HOM_COORDS);
        for (final var homography : homographies) {
            if (selected == null || selected[index]) {
                // convert homography into projective so it can be normalized
                homography.asMatrix(h);
                if (t == null) {
                    t = new ProjectiveTransformation2D(h);
                } else {
                    t.setT(h);
                }

                // normalize
                t.normalize();

                // there is no need to retrieve internal matrix h, as we already hold a reference
                final var elements = elementsOf(h);

                first.fill(a, counter, elements);
                normalizeRow(a, counter, columns, index);
                counter++;

                if (limited && stopAfterFirstEquation && counter >= limit) {
                    // exact solution (up to scale) is required, so we stop when enough equations are available
                    break;
                }

                second.fill(a, counter, elements);
                normalizeRow(a, counter, columns, index);
                counter++;

                if (limited && !stopAfterFirstEquation && counter >= limit) {
                    break;
                }
            }

            index++;
        }
    }

    /**
     * Normalizes a row. If weights are available, the row is also multiplied by the weight of its homography.
     *
     * @param a       system of equations.
     * @param row     row to be normalized.
     * @param columns number of columns.
     * @param index   index of the homography the row belongs to.
     */
    private void normalizeRow(final Matrix a, final int row, final int columns, final int index) {
        var sum = 0.0;
        for (var i = 0; i < columns; i++) {
            sum += Math.pow(a.getElementAt(row, i), 2.0);
        }
        final var rowNorm = Math.sqrt(sum);

        if (weights == null) {
            for (var i = 0; i < columns; i++) {
                a.setElementAt(row, i, a.getElementAt(row, i) / rowNorm);
            }
        } else {
            final var factor = weights[index] / rowNorm;
            for (var i = 0; i < columns; i++) {
                a.setElementAt(row, i, a.getElementAt(row, i) * factor);
            }
        }
    }

    /**
     * Decomposes the system of equations and returns the matrix containing its null space as last column.
     *
     * @param a system of equations.
     * @return matrix V of the singular value decomposition.
     * @throws AlgebraException                       if a numerical error occurs.
     * @throws ImageOfAbsoluteConicEstimatorException if homographies are degenerate, so that the solution is not
     *                                                unique up to scale.
     */
    private static Matrix solveNullSpace(final Matrix a) throws AlgebraException,
            ImageOfAbsoluteConicEstimatorException {
        final var decomposer = new SingularValueDecomposer(a);
        decomposer.decompose();

        if (decomposer.getNullity() > 1) {
            // homographies constitute a degenerate camera movement.
            // A linear combination of possible IAC's exist (i.e. solution is not unique up to scale)
            throw new ImageOfAbsoluteConicEstimatorException();
        }

        // the last column of V contains the IAC matrix (B), which is symmetric and positive definite, ordered as
        // follows: B11, B12, B22, B13, B23, B33
        return decomposer.getV();
    }

    /**
     * Reads the elements of a normalized homography.
     *
     * @param h matrix of the normalized homography.
     * @return elements of the homography.
     */
    private static HomographyElements elementsOf(final Matrix h) {
        return new HomographyElements(h.getElementAt(0, 0), h.getElementAt(0, 1),
                h.getElementAt(1, 0), h.getElementAt(1, 1),
                h.getElementAt(2, 0), h.getElementAt(2, 1));
    }

    /**
     * Computes the difference of squares of two values.
     *
     * @param x first value.
     * @param y second value.
     * @return difference of squares.
     */
    private static double squareDifference(final double x, final double y) {
        return Math.pow(x, 2.0) - Math.pow(y, 2.0);
    }

    private static void fillFirstNoConstraints(final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, h.h11 * h.h12);
        a.setElementAt(row, 1, h.h11 * h.h22 + h.h21 * h.h12);
        a.setElementAt(row, 2, h.h21 * h.h22);
        a.setElementAt(row, NO_CONSTRAINTS_D_COLUMN, h.h11 * h.h32 + h.h31 * h.h12);
        a.setElementAt(row, NO_CONSTRAINTS_E_COLUMN, h.h21 * h.h32 + h.h31 * h.h22);
        a.setElementAt(row, NO_CONSTRAINTS_F_COLUMN, h.h31 * h.h32);
    }

    private static void fillSecondNoConstraints(final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, squareDifference(h.h11, h.h12));
        a.setElementAt(row, 1, 2.0 * (h.h11 * h.h21 - h.h12 * h.h22));
        a.setElementAt(row, 2, squareDifference(h.h21, h.h22));
        a.setElementAt(row, NO_CONSTRAINTS_D_COLUMN, 2.0 * (h.h11 * h.h31 - h.h12 * h.h32));
        a.setElementAt(row, NO_CONSTRAINTS_E_COLUMN, 2.0 * (h.h21 * h.h31 - h.h22 * h.h32));
        a.setElementAt(row, NO_CONSTRAINTS_F_COLUMN, squareDifference(h.h31, h.h32));
    }

    private static void fillFirstZeroSkewness(final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, h.h11 * h.h12);
        a.setElementAt(row, 1, h.h21 * h.h22);
        a.setElementAt(row, 2, h.h11 * h.h32 + h.h31 * h.h12);
        a.setElementAt(row, ZERO_SKEWNESS_E_COLUMN, h.h21 * h.h32 + h.h31 * h.h22);
        a.setElementAt(row, ZERO_SKEWNESS_F_COLUMN, h.h31 * h.h32);
    }

    private static void fillSecondZeroSkewness(final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, squareDifference(h.h11, h.h12));
        a.setElementAt(row, 1, squareDifference(h.h21, h.h22));
        a.setElementAt(row, 2, 2.0 * (h.h11 * h.h31 - h.h12 * h.h32));
        a.setElementAt(row, ZERO_SKEWNESS_E_COLUMN, 2.0 * (h.h21 * h.h31 - h.h22 * h.h32));
        a.setElementAt(row, ZERO_SKEWNESS_F_COLUMN, squareDifference(h.h31, h.h32));
    }

    private static void fillFirstPrincipalPointAtOrigin(final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, h.h11 * h.h12);
        a.setElementAt(row, 1, h.h11 * h.h22 + h.h21 * h.h12);
        a.setElementAt(row, 2, h.h21 * h.h22);
        a.setElementAt(row, PRINCIPAL_POINT_F_COLUMN, h.h31 * h.h32);
    }

    private static void fillSecondPrincipalPointAtOrigin(final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, squareDifference(h.h11, h.h12));
        a.setElementAt(row, 1, 2.0 * (h.h11 * h.h21 - h.h12 * h.h22));
        a.setElementAt(row, 2, squareDifference(h.h21, h.h22));
        a.setElementAt(row, PRINCIPAL_POINT_F_COLUMN, squareDifference(h.h31, h.h32));
    }

    private static void fillFirstZeroSkewnessPrincipalPointAtOrigin(
            final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, h.h11 * h.h12);
        a.setElementAt(row, 1, h.h21 * h.h22);
        a.setElementAt(row, 2, h.h31 * h.h32);
    }

    private static void fillSecondZeroSkewnessPrincipalPointAtOrigin(
            final Matrix a, final int row, final HomographyElements h) {
        a.setElementAt(row, 0, squareDifference(h.h11, h.h12));
        a.setElementAt(row, 1, squareDifference(h.h21, h.h22));
        a.setElementAt(row, 2, squareDifference(h.h31, h.h32));
    }

    /**
     * Combinations of constraints that can be assumed when estimating the IAC.
     */
    enum Constraints {
        /**
         * No constraints.
         */
        NONE(6, 0, true),

        /**
         * Skewness is zero.
         */
        ZERO_SKEWNESS(5, 1, false),

        /**
         * Principal point is at the origin of coordinates.
         */
        PRINCIPAL_POINT_AT_ORIGIN(4, 2, true),

        /**
         * Skewness is zero and principal point is at the origin of coordinates.
         */
        ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN(3, 3, false),

        /**
         * Skewness is zero and focal distance aspect ratio is known.
         */
        ZERO_SKEWNESS_KNOWN_ASPECT_RATIO(4, 2, true),

        /**
         * Skewness is zero, principal point is at the origin of coordinates and focal distance aspect ratio is
         * known.
         */
        ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO(2, 0, false);

        /**
         * Number of unknowns, which is the number of columns of the system of equations.
         */
        private final int columns;

        /**
         * Number of equations that are not needed to solve the system, with respect to the minimum number of
         * required equations of an IAC estimator.
         */
        private final int removedEquations;

        /**
         * Indicates whether the limit of equations is checked after the first equation of each homography, or after
         * the second one.
         */
        private final boolean stopAfterFirstEquation;

        Constraints(final int columns, final int removedEquations, final boolean stopAfterFirstEquation) {
            this.columns = columns;
            this.removedEquations = removedEquations;
            this.stopAfterFirstEquation = stopAfterFirstEquation;
        }

        /**
         * Gets the combination of constraints for provided settings.
         *
         * @param zeroSkewness                  true if skewness is zero.
         * @param principalPointAtOrigin        true if principal point is at origin of coordinates.
         * @param focalDistanceAspectRatioKnown true if focal distance aspect ratio is known.
         * @return combination of constraints.
         */
        static Constraints of(final boolean zeroSkewness, final boolean principalPointAtOrigin,
                              final boolean focalDistanceAspectRatioKnown) {
            if (zeroSkewness && principalPointAtOrigin) {
                return focalDistanceAspectRatioKnown
                        ? ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO
                        : ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN;
            } else if (zeroSkewness) {
                return focalDistanceAspectRatioKnown ? ZERO_SKEWNESS_KNOWN_ASPECT_RATIO : ZERO_SKEWNESS;
            } else if (principalPointAtOrigin) {
                return PRINCIPAL_POINT_AT_ORIGIN;
            } else {
                return NONE;
            }
        }
    }

    /**
     * Estimates the IAC for the constraints defined by the settings of an estimator, notifying its listener and
     * locking it meanwhile.
     */
    @FunctionalInterface
    interface Estimation {
        /**
         * Estimates the IAC for provided constraints.
         *
         * @param constraints constraints to be assumed.
         * @return estimated IAC.
         * @throws ImageOfAbsoluteConicEstimatorException if estimation fails.
         */
        ImageOfAbsoluteConic estimate(Constraints constraints) throws ImageOfAbsoluteConicEstimatorException;
    }

    /**
     * Elements of a normalized homography that are required to build the equations. The last column is not required.
     *
     * @param h11 element at first row and first column.
     * @param h12 element at first row and second column.
     * @param h21 element at second row and first column.
     * @param h22 element at second row and second column.
     * @param h31 element at third row and first column.
     * @param h32 element at third row and second column.
     */
    private record HomographyElements(double h11, double h12, double h21, double h22, double h31, double h32) {
    }

    /**
     * Fills one equation (i.e. one row of the system).
     */
    @FunctionalInterface
    private interface RowFiller {
        /**
         * Fills a row.
         *
         * @param a   system of equations.
         * @param row row to be filled.
         * @param h   elements of the normalized homography.
         */
        void fill(Matrix a, int row, HomographyElements h);
    }
}
