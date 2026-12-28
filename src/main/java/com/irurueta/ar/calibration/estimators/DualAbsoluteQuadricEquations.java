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
import com.irurueta.ar.calibration.DualAbsoluteQuadric;
import com.irurueta.ar.calibration.DualImageOfAbsoluteConic;
import com.irurueta.geometry.InvalidPinholeCameraIntrinsicParametersException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.ArrayList;
import java.util.List;

/**
 * Fills the equations that each camera contributes to the estimation of a Dual Absolute Quadric (DAQ), for each
 * combination of constraints.
 * It is shared by the LMSE and weighted DAQ estimators, which only differ in how those equations are combined.
 */
final class DualAbsoluteQuadricEquations {

    /**
     * Number of rows required for an exact solution when skewness is zero, the principal point is at the origin,
     * aspect ratio is known and singularity is enforced.
     */
    private static final int ROWS_ENFORCED_SINGULARITY_KNOWN_ASPECT_RATIO = 8;

    /**
     * Number of rows required for an exact solution when skewness is zero, the principal point is at the origin
     * and aspect ratio is known.
     */
    private static final int ROWS_KNOWN_ASPECT_RATIO = 12;

    /**
     * Number of rows required for an exact solution when skewness is zero and the principal point is at the origin.
     */
    private static final int ROWS_ZERO_SKEWNESS = 9;

    /**
     * Number of rows required for an exact solution when the principal point is at the origin and singularity is
     * enforced.
     */
    private static final int ROWS_ENFORCED_SINGULARITY_PRINCIPAL_POINT = 8;

    /**
     * Number of rows required for an exact solution when the principal point is at the origin.
     */
    private static final int ROWS_PRINCIPAL_POINT = 10;

    /**
     * Column of a camera matrix containing its translation.
     */
    private static final int TRANSLATION_COLUMN = PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS - 1;

    /**
     * Estimator whose fill methods are used.
     */
    private final DualAbsoluteQuadricEstimator estimator;

    /**
     * Combination of constraints.
     */
    private final Kind kind;

    /**
     * Constructor.
     *
     * @param estimator estimator whose fill methods are used.
     * @param kind      combination of constraints.
     */
    DualAbsoluteQuadricEquations(final DualAbsoluteQuadricEstimator estimator, final Kind kind) {
        this.estimator = estimator;
        this.kind = kind;
    }

    /**
     * Estimates the DAQ using an estimator's settings and notifying its listener. Nothing is estimated unless the
     * principal point is at the origin. When there is a covariance for every camera and the rank-3 constraint is not
     * enforced, the covariance of the intrinsic parameters is also computed.
     *
     * @param estimator  estimator whose settings are used.
     * @param result     instance where estimated DAQ will be stored.
     * @param estimation estimation to be executed for the constraints of the estimator.
     * @throws LockedException                       if estimator is locked.
     * @throws NotReadyException                     if input has not yet been provided.
     * @throws DualAbsoluteQuadricEstimatorException if an error occurs during estimation.
     */
    static void estimate(final DualAbsoluteQuadricEstimator estimator, final DualAbsoluteQuadric result,
                         final Estimation estimation)
            throws LockedException, NotReadyException, DualAbsoluteQuadricEstimatorException {
        if (estimator.isLocked()) {
            throw new LockedException();
        }
        if (!estimator.isReady()) {
            throw new NotReadyException();
        }

        try {
            estimator.locked = true;
            estimator.intrinsicParametersCovariance = null;
            if (estimator.listener != null) {
                estimator.listener.onEstimateStart(estimator);
            }

            if (estimator.principalPointAtOrigin) {
                final var kind = Kind.of(estimator);

                // cameras are copied before the estimation, which normalizes them. When the rank-3 constraint is
                // enforced, the root chosen to enforce it can change between nearby inputs, so that the estimation
                // cannot be differentiated reliably and no covariance is computed
                final var inputs = !estimator.singularityEnforced && IntrinsicCovariancePropagation.areUsable(
                        estimator.covariances, estimator.cameras.size()) ? elementsOf(estimator.cameras) : null;

                estimation.estimate(estimator.cameras, result, kind);

                if (inputs != null) {
                    estimator.intrinsicParametersCovariance = IntrinsicCovariancePropagation.propagate(inputs,
                            estimator.covariances, values -> intrinsicsOf(values, estimation, kind),
                            kind.layout(estimator.focalDistanceAspectRatio));
                }
            }

            if (estimator.listener != null) {
                estimator.listener.onEstimateEnd(estimator);
            }
        } finally {
            estimator.locked = false;
        }
    }

    /**
     * Normalizes a camera and fills the equations it contributes.
     *
     * @param camera   camera to be normalized.
     * @param a        matrix where equations are stored.
     * @param firstRow row of the matrix where the first equation of the camera is stored.
     */
    void fill(final PinholeCamera camera, final Matrix a, final int firstRow) {
        final var e = CameraElements.of(camera);

        var row = firstRow;
        if (kind != Kind.PRINCIPAL_POINT_AT_ORIGIN) {
            estimator.fill2ndRowAnd1stRowEquation(e.p11(), e.p21(), e.p12(), e.p22(), e.p13(), e.p23(), e.p14(),
                    e.p24(), a, row);
            row++;
        }

        estimator.fill3rdRowAnd1stRowEquation(e.p11(), e.p31(), e.p12(), e.p32(), e.p13(), e.p33(), e.p14(),
                e.p34(), a, row);
        row++;

        estimator.fill3rdRowAnd2ndRowEquation(e.p21(), e.p31(), e.p22(), e.p32(), e.p23(), e.p33(), e.p24(),
                e.p34(), a, row);
        row++;

        if (kind == Kind.ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO) {
            estimator.fill1stRowEqualTo2ndRowEquation(e.p11(), e.p21(), e.p12(), e.p22(), e.p13(), e.p23(),
                    e.p14(), e.p24(), a, row);
        }
    }

    /**
     * Copies the elements of the matrices of the cameras.
     *
     * @param cameras cameras to be copied.
     * @return elements of each camera matrix, in row order.
     */
    private static List<double[]> elementsOf(final List<PinholeCamera> cameras) {
        final var result = new ArrayList<double[]>(cameras.size());
        for (final var camera : cameras) {
            result.add(camera.getInternalMatrix().toArray(false));
        }
        return result;
    }

    /**
     * Estimates the intrinsic parameters from the elements of the camera matrices.
     *
     * @param elements   elements of each camera matrix, in row order.
     * @param estimation estimation of the DAQ.
     * @param kind       combination of constraints.
     * @return horizontal focal length, vertical focal length, horizontal principal point, vertical principal point
     * and skewness.
     * @throws AlgebraException                                  if a camera cannot be created.
     * @throws DualAbsoluteQuadricEstimatorException             if the DAQ cannot be estimated.
     * @throws InvalidPinholeCameraIntrinsicParametersException if the DAQ has no valid intrinsic parameters.
     */
    private static double[] intrinsicsOf(final List<double[]> elements, final Estimation estimation, final Kind kind)
            throws AlgebraException, DualAbsoluteQuadricEstimatorException,
            InvalidPinholeCameraIntrinsicParametersException {
        final var cameras = new ArrayList<PinholeCamera>(elements.size());
        for (final var values : elements) {
            final var matrix = new Matrix(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                    PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);
            matrix.fromArray(values, false);
            cameras.add(new PinholeCamera(matrix));
        }

        final var daq = new DualAbsoluteQuadric();
        estimation.estimate(cameras, daq, kind);

        final var intrinsic = positiveDefinite(daq.getDualImageOfAbsoluteConic()).getIntrinsicParameters();
        return new double[]{intrinsic.getHorizontalFocalLength(), intrinsic.getVerticalFocalLength(),
                intrinsic.getHorizontalPrincipalPoint(), intrinsic.getVerticalPrincipalPoint(),
                intrinsic.getSkewness()};
    }

    /**
     * Changes the sign of a negative definite conic, which represents the same conic, so that its intrinsic
     * parameters can be obtained.
     *
     * @param diac dual image of the absolute conic, which is modified.
     * @return the provided conic.
     */
    private static DualImageOfAbsoluteConic positiveDefinite(final DualImageOfAbsoluteConic diac) {
        if (diac.getF() < 0.0) {
            diac.setParameters(-diac.getA(), -diac.getB(), -diac.getC(), -diac.getD(), -diac.getE(), -diac.getF());
        }
        return diac;
    }

    /**
     * Combinations of constraints for which the DAQ can be estimated.
     */
    enum Kind {
        /**
         * Skewness is zero, principal point is at the origin and focal distance aspect ratio is known.
         */
        ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO(4),

        /**
         * Skewness is zero and principal point is at the origin.
         */
        ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN(3),

        /**
         * Principal point is at the origin.
         */
        PRINCIPAL_POINT_AT_ORIGIN(2);

        /**
         * Number of equations contributed by each camera.
         */
        private final int equationsPerCamera;

        /**
         * Constructor.
         *
         * @param equationsPerCamera number of equations contributed by each camera.
         */
        Kind(final int equationsPerCamera) {
            this.equationsPerCamera = equationsPerCamera;
        }

        /**
         * Gets the combination of constraints of an estimator whose principal point is at the origin.
         *
         * @param estimator estimator whose constraints are used.
         * @return combination of constraints.
         */
        static Kind of(final DualAbsoluteQuadricEstimator estimator) {
            if (!estimator.zeroSkewness) {
                return PRINCIPAL_POINT_AT_ORIGIN;
            }
            return estimator.focalDistanceAspectRatioKnown
                    ? ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO
                    : ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN;
        }

        /**
         * Gets which intrinsic parameters are estimated.
         *
         * @param aspectRatio ratio between the vertical and the horizontal focal lengths, only used when it is
         *                    known.
         * @return layout of the estimated parameters.
         */
        IntrinsicCovariancePropagation.Layout layout(final double aspectRatio) {
            return new IntrinsicCovariancePropagation.Layout(
                    this == ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO, aspectRatio, true,
                    this != PRINCIPAL_POINT_AT_ORIGIN);
        }

        /**
         * Gets the number of equations contributed by each camera.
         *
         * @return number of equations contributed by each camera.
         */
        int getEquationsPerCamera() {
            return equationsPerCamera;
        }

        /**
         * Gets the number of rows of the system of equations when an exact solution (up to scale) is required.
         *
         * @param singularityEnforced true if singularity is enforced.
         * @return number of rows.
         */
        int exactRows(final boolean singularityEnforced) {
            return switch (this) {
                case ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN_KNOWN_ASPECT_RATIO -> singularityEnforced 
                        ? ROWS_ENFORCED_SINGULARITY_KNOWN_ASPECT_RATIO : ROWS_KNOWN_ASPECT_RATIO;
                case ZERO_SKEWNESS_PRINCIPAL_POINT_AT_ORIGIN -> ROWS_ZERO_SKEWNESS;
                case PRINCIPAL_POINT_AT_ORIGIN -> singularityEnforced
                        ? ROWS_ENFORCED_SINGULARITY_PRINCIPAL_POINT : ROWS_PRINCIPAL_POINT;
            };
        }
    }

    /**
     * Elements of a normalized camera matrix, named as the element at row i and column j: pij.
     *
     * @param p11 element (1,1).
     * @param p21 element (2,1).
     * @param p31 element (3,1).
     * @param p12 element (1,2).
     * @param p22 element (2,2).
     * @param p32 element (3,2).
     * @param p13 element (1,3).
     * @param p23 element (2,3).
     * @param p33 element (3,3).
     * @param p14 element (1,4).
     * @param p24 element (2,4).
     * @param p34 element (3,4).
     */
    record CameraElements(double p11, double p21, double p31, double p12, double p22, double p32, double p13,
                          double p23, double p33, double p14, double p24, double p34) {
        /**
         * Normalizes a camera to increase accuracy and reads the elements of its matrix.
         *
         * @param camera camera to be normalized.
         * @return elements of the normalized camera matrix.
         */
        static CameraElements of(final PinholeCamera camera) {
            camera.normalize();

            final var m = camera.getInternalMatrix();
            return new CameraElements(m.getElementAt(0, 0), m.getElementAt(1, 0), m.getElementAt(2, 0),
                    m.getElementAt(0, 1), m.getElementAt(1, 1), m.getElementAt(2, 1),
                    m.getElementAt(0, 2), m.getElementAt(1, 2), m.getElementAt(2, 2),
                    m.getElementAt(0, TRANSLATION_COLUMN), m.getElementAt(1, TRANSLATION_COLUMN),
                    m.getElementAt(2, TRANSLATION_COLUMN));
        }
    }

    /**
     * Estimates the DAQ for a given combination of constraints.
     */
    @FunctionalInterface
    interface Estimation {
        /**
         * Estimates the DAQ.
         *
         * @param cameras cameras used in the estimation, which are normalized.
         * @param result  instance where estimated DAQ will be stored.
         * @param kind    combination of constraints.
         * @throws DualAbsoluteQuadricEstimatorException if estimation fails.
         */
        void estimate(List<PinholeCamera> cameras, DualAbsoluteQuadric result, Kind kind)
                throws DualAbsoluteQuadricEstimatorException;
    }
}
