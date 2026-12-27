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
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.PinholeCameraEstimator;
import com.irurueta.numerical.NotReadyException;
import com.irurueta.numerical.fitting.FittingException;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFitter;
import com.irurueta.numerical.fitting.LevenbergMarquardtMultiDimensionFunctionEvaluator;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Fits the pose and the 5 intrinsic parameters of a camera to the samples of points that are taken as exact, by
 * minimizing the sum of squared reprojection errors.
 * <p>
 * Each suggested value adds {@code weight * (value - suggested)^2} to that sum, as in the refiner of pinhole cameras
 * of {@code irurueta-geometry}. The weight grows in the steps of the robust estimators of cameras, from their minimum
 * to their maximum weight, and each fit starts from the solution of the previous one.
 * <p>
 * {@code DecomposedPointCorrespondencePinholeCameraRefiner} of {@code irurueta-geometry} also fits a camera to
 * correspondences with suggested values, but it is not used here:
 * <ul>
 * <li>Its {@code refine} method does not change the camera when no value is suggested, and additional cameras are also
 * fitted then.</li>
 * <li>It minimizes the cost with Powell's method, which uses no derivatives, while this class uses the analytical
 * derivatives of the projections.</li>
 * <li>It fits 12 parameters (skewness, focal lengths, principal point, rotation quaternion and centre) and its
 * covariance is expressed in them, not in the layout described in {@link BundleAdjusterResult}.</li>
 * <li>It requires the set of inliers and their residuals, such as those of a robust estimator.</li>
 * </ul>
 */
final class CameraRefinement {

    /**
     * Number of coordinates of a sample.
     */
    private static final int COORDINATES = 2;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Number of fitted parameters: the intrinsic parameters followed by the pose.
     */
    private static final int PARAMETERS = AdjustedView.NUM_INTRINSICS + AdjustedView.NUM_FREE_POSE_PARAMETERS;

    /**
     * Position of the horizontal focal length within the parameters.
     */
    private static final int HORIZONTAL_FOCAL_LENGTH = 0;

    /**
     * Position of the vertical focal length within the parameters.
     */
    private static final int VERTICAL_FOCAL_LENGTH = 1;

    /**
     * Position of the horizontal principal point within the parameters.
     */
    private static final int HORIZONTAL_PRINCIPAL_POINT = 2;

    /**
     * Position of the vertical principal point within the parameters.
     */
    private static final int VERTICAL_PRINCIPAL_POINT = 3;

    /**
     * Position of the skewness within the parameters.
     */
    private static final int SKEWNESS = 4;

    /**
     * Maximum number of iterations of each fit.
     */
    private static final int MAXIMUM_ITERATIONS = 200;

    /**
     * Tolerance of each fit.
     */
    private static final double TOLERANCE = 1e-10;

    /**
     * Constructor.
     */
    private CameraRefinement() {
    }

    /**
     * Fits a camera to samples.
     *
     * @param camera    initial camera, which is not modified.
     * @param points    points seen by the camera.
     * @param samples   samples of the points, in the same order.
     * @param suggested values suggested for the intrinsic parameters.
     * @return the fitted camera, or null if it cannot be fitted or the result is not finite.
     */
    static PinholeCamera fit(final PinholeCamera camera, final List<Point3D> points, final List<Point2D> samples,
                             final SuggestedIntrinsics suggested) {
        final var initial = new EstimatedCamera();
        initial.setCamera(camera);

        final AdjustedView view;
        try {
            view = new AdjustedView(initial);
        } catch (final IllegalArgumentException e) {
            // the camera cannot be decomposed
            return null;
        }
        view.setIntrinsicsParameters(0, AdjustedView.NUM_INTRINSICS);
        view.setFree(AdjustedView.NUM_INTRINSICS);

        var weight = suggested.isEmpty()
                ? PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT
                : PinholeCameraEstimator.DEFAULT_MIN_SUGGESTION_WEIGHT;
        while (fitWithWeight(view, points, samples, suggested, weight)) {
            if (weight >= PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT) {
                final var result = view.toCamera().getCamera();
                return Arrays.stream(result.getInternalMatrix().getBuffer()).allMatch(Double::isFinite)
                        ? result : null;
            }
            weight = Math.min(weight + PinholeCameraEstimator.DEFAULT_SUGGESTION_WEIGHT_STEP,
                    PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT);
        }
        return null;
    }

    /**
     * Computes the cost that the fit minimizes, using the maximum weight for the suggested values.
     *
     * @param camera    camera, which is not modified.
     * @param points    points seen by the camera.
     * @param samples   samples of the points, in the same order.
     * @param suggested values suggested for the intrinsic parameters.
     * @return sum of squared reprojection errors and weighted squared differences with the suggested values, or NaN if
     * there are suggested values and the camera cannot be decomposed.
     */
    static double cost(final PinholeCamera camera, final List<Point3D> points, final List<Point2D> samples,
                       final SuggestedIntrinsics suggested) {
        var sum = 0.0;
        for (var i = 0; i < points.size(); i++) {
            final var distance = camera.project(points.get(i)).distanceTo(samples.get(i));
            sum += distance * distance;
        }
        if (suggested.isEmpty()) {
            return sum;
        }

        try {
            final var copy = camera.copy();
            copy.decompose();
            for (final var residual : residuals(suggested, copy.getIntrinsicParameters())) {
                sum += PinholeCameraEstimator.DEFAULT_MAX_SUGGESTION_WEIGHT * residual.value() * residual.value();
            }
            return sum;
        } catch (final CameraException | NotAvailableException e) {
            return Double.NaN;
        }
    }

    /**
     * Fits the camera of a view with a given weight of the suggested values, starting at its current state, which is
     * replaced by the solution.
     *
     * @param view      view whose camera is fitted.
     * @param points    points seen by the camera.
     * @param samples   samples of the points.
     * @param suggested suggested values.
     * @param weight    weight of the squared difference with each suggested value.
     * @return true if the camera has been fitted, false otherwise.
     */
    private static boolean fitWithWeight(
            final AdjustedView view, final List<Point3D> points, final List<Point2D> samples,
            final SuggestedIntrinsics suggested, final double weight) {
        final var coordinates = COORDINATES * points.size();
        final var rows = coordinates + residuals(suggested, view.getIntrinsics()).size();
        if (rows < PARAMETERS) {
            return false;
        }

        final var initial = new double[PARAMETERS];
        view.initialParameters(initial);

        try {
            // each row is one coordinate of a sample, or one suggested value, identified by its position
            final var x = new Matrix(rows, 1);
            final var y = new double[rows];
            for (var row = 0; row < rows; row++) {
                x.setElementAt(row, 0, row);
                if (row < coordinates) {
                    final var sample = samples.get(row / COORDINATES);
                    y[row] = row % COORDINATES == 0 ? sample.getInhomX() : sample.getInhomY();
                }
            }

            final var evaluator = new Evaluator(view, points, suggested, Math.sqrt(weight), initial);
            final var fitter = new LevenbergMarquardtMultiDimensionFitter(evaluator, x, y, 1.0);
            fitter.setItmax(MAXIMUM_ITERATIONS);
            fitter.setTol(TOLERANCE);
            fitter.setCovarianceAdjusted(false);
            try {
                fitter.fit();
            } catch (final FittingException e) {
                // an exception without cause means that the maximum number of iterations has been exceeded, in which
                // case the parameters that have been reached are used
                if (e.getCause() != null) {
                    return false;
                }
            }

            final var parameters = fitter.getA();
            // non-finite samples or points give a non-finite sum of squares, and leave the parameters unchanged
            if (!Double.isFinite(fitter.getChisq()) || !Arrays.stream(parameters).allMatch(Double::isFinite)) {
                return false;
            }
            view.accept(parameters);
            return true;
        } catch (final WrongSizeException | FittingException | NotReadyException e) {
            return false;
        }
    }

    /**
     * Gets the differences of intrinsic parameters with the suggested values.
     *
     * @param suggested  suggested values.
     * @param intrinsics intrinsic parameters.
     * @return one residual for each suggested value.
     */
    private static List<Residual> residuals(
            final SuggestedIntrinsics suggested, final PinholeCameraIntrinsicParameters intrinsics) {
        final var result = new ArrayList<Residual>();
        suggested.forEachResidual(intrinsics, (gradient, value) -> result.add(new Residual(gradient, value)));
        return result;
    }

    /**
     * Difference of an intrinsic parameter with a suggested value.
     *
     * @param gradient derivatives of the difference respect to the intrinsic parameters.
     * @param value    difference.
     */
    private record Residual(double[] gradient, double value) {
    }

    /**
     * Evaluates the projected coordinates of the points, and the weighted differences with the suggested values, with
     * their derivatives respect to the parameters of the view.
     */
    private static final class Evaluator implements LevenbergMarquardtMultiDimensionFunctionEvaluator {

        /**
         * View whose camera is fitted.
         */
        private final AdjustedView view;

        /**
         * Points seen by the camera.
         */
        private final List<Point3D> points;

        /**
         * Suggested values.
         */
        private final SuggestedIntrinsics suggested;

        /**
         * Square root of the weight of the suggested values.
         */
        private final double rootWeight;

        /**
         * Initial parameters of the fit.
         */
        private final double[] initial;

        /**
         * Coordinates of a point.
         */
        private final double[] point = new double[DIMENSIONS];

        /**
         * Coordinates of a projection.
         */
        private final double[] projection = new double[COORDINATES];

        /**
         * Derivatives of a projection respect to the parameters, by rows.
         */
        private final double[] jacobian = new double[COORDINATES * PARAMETERS];

        /**
         * Derivatives of a projection respect to the point, which are not used.
         */
        private final double[] pointJacobian = new double[COORDINATES * DIMENSIONS];

        /**
         * Constructor.
         *
         * @param view       view whose camera is fitted.
         * @param points     points seen by the camera.
         * @param suggested  suggested values.
         * @param rootWeight square root of the weight of the suggested values.
         * @param initial    initial parameters of the fit.
         */
        private Evaluator(final AdjustedView view, final List<Point3D> points, final SuggestedIntrinsics suggested,
                          final double rootWeight, final double[] initial) {
            this.view = view;
            this.points = points;
            this.suggested = suggested;
            this.rootWeight = rootWeight;
            this.initial = initial;
        }

        @Override
        public int getNumberOfDimensions() {
            return 1;
        }

        @Override
        public double[] createInitialParametersArray() {
            return initial.clone();
        }

        @Override
        public double evaluate(
                final int i, final double[] x, final double[] params, final double[] derivatives) {
            final var row = (int) x[0];
            final var index = row / COORDINATES;
            if (index < points.size()) {
                final var point3D = points.get(index);
                point[0] = point3D.getInhomX();
                point[1] = point3D.getInhomY();
                point[2] = point3D.getInhomZ();
                view.project(params, point, projection, jacobian, pointJacobian);

                final var coordinate = row % COORDINATES;
                System.arraycopy(jacobian, coordinate * PARAMETERS, derivatives, 0, PARAMETERS);
                return projection[coordinate];
            }

            // intrinsic parameters come first, in the order of the gradients of the residuals
            final var intrinsics = view.getIntrinsics();
            intrinsics.setHorizontalFocalLength(params[HORIZONTAL_FOCAL_LENGTH]);
            intrinsics.setVerticalFocalLength(params[VERTICAL_FOCAL_LENGTH]);
            intrinsics.setHorizontalPrincipalPoint(params[HORIZONTAL_PRINCIPAL_POINT]);
            intrinsics.setVerticalPrincipalPoint(params[VERTICAL_PRINCIPAL_POINT]);
            intrinsics.setSkewness(params[SKEWNESS]);
            final var residual = residuals(suggested, intrinsics).get(row - COORDINATES * points.size());

            Arrays.fill(derivatives, 0.0);
            for (var k = 0; k < AdjustedView.NUM_INTRINSICS; k++) {
                derivatives[k] = rootWeight * residual.gradient()[k];
            }
            return rootWeight * residual.value();
        }
    }
}
