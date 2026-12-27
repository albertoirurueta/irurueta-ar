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
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;

import java.util.List;

/**
 * Computes the covariance of a camera from the samples of points that are taken as exact, in the layout described in
 * {@link BundleAdjusterResult}: 3 rotation increments, the 3 coordinates of the camera centre and, only when intrinsic
 * parameters are estimated, the horizontal focal length, vertical focal length, horizontal principal point, vertical
 * principal point and skewness.
 */
final class CameraCovarianceEstimation {

    /**
     * Number of coordinates of a sample.
     */
    private static final int COORDINATES = 2;

    /**
     * Number of coordinates of a 3D point.
     */
    private static final int DIMENSIONS = 3;

    /**
     * Constructor.
     */
    private CameraCovarianceEstimation() {
    }

    /**
     * Computes the covariance of a camera at its current value.
     * <p>
     * The noise of the samples is propagated with their covariances when all of them have a finite 2 x 2 one, and
     * otherwise with the variance of the residuals, which is their sum of squares divided by twice the number of
     * samples minus the number of estimated parameters. Suggested values restrict the intrinsic parameters, but they
     * do not count as samples.
     *
     * @param camera            camera whose covariance is computed, which is not modified.
     * @param model             how the camera was estimated.
     * @param points            points seen by the camera.
     * @param samples           samples of the points, in the same order.
     * @param sampleCovariances covariances of the samples, in the same order. Elements can be null.
     * @return a new 6 x 6 matrix when intrinsic parameters are fixed, or 11 x 11 otherwise, where the rows of held or
     * not estimated values are zero. Null if the camera is held with fixed intrinsic parameters, there are not enough
     * samples, the camera cannot be decomposed or it is not determined.
     */
    static Matrix estimate(final EstimatedCamera camera, final Model model, final List<Point3D> points,
                           final List<Point2D> samples, final List<Matrix> sampleCovariances) {
        if (model.pose() == Pose.HELD && model.intrinsics() == Intrinsics.FIXED) {
            return null;
        }

        final AdjustedView view;
        try {
            view = new AdjustedView(camera);
            configure(view, model);
        } catch (final IllegalArgumentException e) {
            // the camera cannot be decomposed, or it is at the centre of the sphere
            return null;
        }

        final var mapping = Mapping.of(view, model.intrinsics());
        final var degreesOfFreedom = COORDINATES * samples.size() - mapping.parameters();
        if (degreesOfFreedom <= 0) {
            return null;
        }

        final var noise = new NoisePropagation(mapping.parameters());
        if (!addSamples(noise, view, mapping, points, samples, sampleCovariances)) {
            return null;
        }
        addSuggestions(noise, view, mapping, model.suggested());

        final var covariance = noise.isSampleCovarianceAvailable()
                ? noise.covarianceFromSamples() : noise.covariance(noise.getSumOfSquares() / degreesOfFreedom);
        return covariance != null ? view.covariance(mapping.expand(covariance), 1.0) : null;
    }

    /**
     * Sets the parameters of the view, with intrinsic parameters first and pose parameters after them.
     *
     * @param view  view to be configured.
     * @param model how the camera was estimated.
     * @throws IllegalArgumentException if the camera is on a sphere and its centre is the centre of the sphere.
     */
    private static void configure(final AdjustedView view, final Model model) {
        final var intrinsics = switch (model.intrinsics()) {
            case FIXED -> 0;
            // tied focal lengths also need the 11 x 11 layout, where the skewness is zero
            case TIED_FOCAL_LENGTHS, WITHOUT_SKEWNESS -> AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS;
            case ALL -> AdjustedView.NUM_INTRINSICS;
        };
        view.setIntrinsicsParameters(0, intrinsics);
        switch (model.pose()) {
            case HELD -> view.setHeld();
            case FREE -> view.setFree(intrinsics);
            default -> view.setOnSphere(intrinsics, model.referenceCentre());
        }
    }

    /**
     * Accumulates the derivatives and residuals of all samples.
     *
     * @param noise             where samples are accumulated.
     * @param view              view of the camera.
     * @param mapping           relation between the parameters of the view and the estimated ones.
     * @param points            points seen by the camera.
     * @param samples           samples of the points.
     * @param sampleCovariances covariances of the samples.
     * @return false if the projection of any point is not finite, true otherwise.
     */
    private static boolean addSamples(
            final NoisePropagation noise, final AdjustedView view, final Mapping mapping, final List<Point3D> points,
            final List<Point2D> samples, final List<Matrix> sampleCovariances) {
        final var viewParameters = view.getCommonParameterPositions().length;
        final var parameters = new double[viewParameters];
        view.initialParameters(parameters);

        final var point = new double[DIMENSIONS];
        final var projection = new double[COORDINATES];
        final var viewJacobian = new double[COORDINATES * viewParameters];
        final var pointJacobian = new double[COORDINATES * DIMENSIONS];
        final var jacobian = new double[COORDINATES * mapping.parameters()];
        final var sample = new InhomogeneousPoint2D();
        for (var i = 0; i < points.size(); i++) {
            final var point3D = points.get(i);
            point[0] = point3D.getInhomX();
            point[1] = point3D.getInhomY();
            point[2] = point3D.getInhomZ();
            if (!view.project(parameters, point, projection, viewJacobian, pointJacobian)) {
                return false;
            }

            mapping.reduce(viewJacobian, 0, jacobian, 0);
            mapping.reduce(viewJacobian, viewParameters, jacobian, mapping.parameters());
            sample.setCoordinates(samples.get(i));
            noise.addSample(jacobian, projection[0] - sample.getInhomX(), projection[1] - sample.getInhomY(),
                    sampleCovariances.get(i));
        }
        return true;
    }

    /**
     * Adds the constraints of the suggested values on the estimated intrinsic parameters.
     *
     * @param noise     where constraints are added.
     * @param view      view of the camera.
     * @param mapping   relation between the parameters of the view and the estimated ones.
     * @param suggested suggested values.
     */
    private static void addSuggestions(
            final NoisePropagation noise, final AdjustedView view, final Mapping mapping,
            final SuggestedIntrinsics suggested) {
        final var viewParameters = view.getCommonParameterPositions().length;
        final var poseParameters = switch (view.getPoseKind()) {
            case HELD -> 0;
            case FREE -> AdjustedView.NUM_FREE_POSE_PARAMETERS;
            case ON_SPHERE -> AdjustedView.NUM_SPHERE_POSE_PARAMETERS;
        };
        final var intrinsicsParameters = viewParameters - poseParameters;
        suggested.forEachResidual(view.getIntrinsics(), (intrinsicsGradient, residual) -> {
            final var viewGradient = new double[viewParameters];
            System.arraycopy(intrinsicsGradient, 0, viewGradient, 0, intrinsicsParameters);
            final var gradient = new double[mapping.parameters()];
            mapping.reduce(viewGradient, 0, gradient, 0);
            noise.addConstraint(gradient, SuggestedIntrinsics.WEIGHT);
        });
    }

    /**
     * How a camera was estimated.
     *
     * @param pose            how the pose was estimated.
     * @param referenceCentre centre of the sphere where the camera centre moves, only used and required when the pose
     *                        is on a sphere.
     * @param intrinsics      which intrinsic parameters were estimated.
     * @param suggested       values suggested for the intrinsic parameters.
     */
    record Model(Pose pose, Point3D referenceCentre, Intrinsics intrinsics, SuggestedIntrinsics suggested) {

        /**
         * Constructor, which checks the centre of the sphere.
         *
         * @throws IllegalArgumentException if the pose is on a sphere and the reference centre is null.
         */
        Model {
            if (pose == Pose.ON_SPHERE && referenceCentre == null) {
                throw new IllegalArgumentException("a pose on a sphere needs the centre of the sphere");
            }
        }
    }

    /**
     * How the pose of a camera was estimated.
     */
    enum Pose {
        /**
         * The pose is exact.
         */
        HELD,

        /**
         * Rotation and centre were estimated.
         */
        FREE,

        /**
         * Rotation and centre were estimated, knowing the distance of the centre to a reference centre.
         */
        ON_SPHERE
    }

    /**
     * Which intrinsic parameters of a camera were estimated.
     */
    enum Intrinsics {
        /**
         * None of them.
         */
        FIXED,

        /**
         * One focal length, keeping the aspect ratio. The principal point and the skewness are exact.
         */
        TIED_FOCAL_LENGTHS,

        /**
         * Both focal lengths and the principal point.
         */
        WITHOUT_SKEWNESS,

        /**
         * All of them.
         */
        ALL
    }

    /**
     * Linear relation between the parameters of the view and the estimated ones: the derivative of each view parameter
     * respect to the estimated ones is zero except for one of them.
     *
     * @param parameters number of estimated parameters.
     * @param sources    position of the estimated parameter which each view parameter depends on.
     * @param factors    derivative of each view parameter respect to that estimated parameter. It is zero for view
     *                   parameters which are not estimated.
     */
    private record Mapping(int parameters, int[] sources, double[] factors) {

        /**
         * Creates the mapping of a configured view. Tied focal lengths keep the aspect ratio of the camera, and every
         * other view parameter is estimated on its own.
         *
         * @param view       configured view.
         * @param intrinsics which intrinsic parameters were estimated.
         * @return the mapping.
         */
        private static Mapping of(final AdjustedView view, final Intrinsics intrinsics) {
            final var viewParameters = view.getCommonParameterPositions().length;
            final var tied = intrinsics == Intrinsics.TIED_FOCAL_LENGTHS;
            // tied focal lengths replace the 4 intrinsic parameters of the view by a single one
            final var removed = tied ? AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS - 1 : 0;
            final var sources = new int[viewParameters];
            final var factors = new double[viewParameters];
            for (var i = 0; i < viewParameters; i++) {
                if (tied && i < AdjustedView.NUM_INTRINSICS_WITHOUT_SKEWNESS) {
                    // only both focal lengths depend on the parameter
                    factors[i] = 0.0;
                } else {
                    sources[i] = i - removed;
                    factors[i] = 1.0;
                }
            }
            if (tied) {
                final var values = view.getIntrinsics();
                factors[0] = 1.0;
                factors[1] = values.getVerticalFocalLength() / values.getHorizontalFocalLength();
            }
            return new Mapping(viewParameters - removed, sources, factors);
        }

        /**
         * Obtains the derivatives respect to the estimated parameters from those respect to the view parameters.
         *
         * @param viewDerivatives derivatives respect to the view parameters.
         * @param viewOffset      position of the first of them.
         * @param result          where the derivatives respect to the estimated parameters are stored.
         * @param offset          position of the first of them.
         */
        private void reduce(
                final double[] viewDerivatives, final int viewOffset, final double[] result, final int offset) {
            for (var i = 0; i < parameters; i++) {
                result[offset + i] = 0.0;
            }
            for (var i = 0; i < sources.length; i++) {
                result[offset + sources[i]] += factors[i] * viewDerivatives[viewOffset + i];
            }
        }

        /**
         * Obtains the covariance of the view parameters from the covariance of the estimated ones.
         *
         * @param covariance covariance of the estimated parameters.
         * @return covariance of the view parameters.
         */
        private Matrix expand(final Matrix covariance) {
            try {
                final var result = new Matrix(sources.length, sources.length);
                for (var row = 0; row < sources.length; row++) {
                    for (var column = 0; column < sources.length; column++) {
                        result.setElementAt(row, column,
                                factors[row] * factors[column]
                                        * covariance.getElementAt(sources[row], sources[column]));
                    }
                }
                return result;
            } catch (final WrongSizeException e) {
                // never happens, because there is at least one parameter
                throw new IllegalStateException(e);
            }
        }
    }
}
