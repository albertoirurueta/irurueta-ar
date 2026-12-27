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
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.EvaluationException;
import com.irurueta.numerical.JacobianEstimator;
import com.irurueta.numerical.MultiVariateFunctionEvaluatorListener;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

import java.util.Arrays;
import java.util.List;
import java.util.stream.IntStream;

/**
 * Triangulates a 3D point from its samples on several views, and decides which samples and points are inliers,
 * using the point triangulation settings of the configuration of the sparse re-constructors.
 * The samples and cameras given to the methods are aligned: the camera at a position is the one of the view of the
 * sample at the same position.
 */
final class PointEstimation {
    /**
     * Minimum number of inlier samples of an inlier point.
     */
    private static final int MIN_INLIER_SAMPLES = 2;

    /**
     * Minimum number of inlier samples needed to fit a point again to them.
     */
    private static final int MIN_REFIT_SAMPLES = 3;

    /**
     * Maximum number of times that a point is fitted again to its inlier samples.
     */
    private static final int MAX_REFITS = 3;

    /**
     * Number of inhomogeneous coordinates of a point.
     */
    private static final int POINT_COORDINATES = 3;

    /**
     * Number of coordinates of a sample.
     */
    private static final int SAMPLE_COORDINATES = 2;

    /**
     * Number of rows of a camera matrix.
     */
    private static final int CAMERA_ROWS = 3;

    /**
     * Number of columns of a camera matrix.
     */
    private static final int CAMERA_COLUMNS = 4;

    /**
     * Smallest ratio between the smallest and largest singular values of the stacked rows of several camera matrices,
     * each normalized, for the cameras to be considered to have different centres.
     */
    private static final double MIN_CENTRES_SINGULAR_VALUE_RATIO = 1e-12;

    /**
     * Minimum displacement of the coordinates of a sample, in pixels, used to differentiate the triangulator by
     * finite differences.
     */
    private static final double DERIVATIVE_STEP = 1e-4;

    /**
     * Half.
     */
    private static final double HALF = 0.5;

    /**
     * Configuration of the re-constructor.
     */
    private final BaseSparseReconstructorConfiguration<?> configuration;

    /**
     * Constructor.
     *
     * @param configuration configuration of the re-constructor.
     */
    PointEstimation(final BaseSparseReconstructorConfiguration<?> configuration) {
        this.configuration = configuration;
    }

    /**
     * Triangulates a point. The robust method of the configuration for points is used, or the non-robust triangulator
     * when it is null.
     *
     * <p>
     * The non-robust triangulator cannot tell wrong samples apart, so it only uses the samples currently marked as
     * inliers when there are 2 or more of them. A robust method uses all samples, so that a sample marked as outlier
     * can be recovered.
     *
     * <p>
     * A robust method returns the solution of a minimal subset of samples, so the point is then fitted again with the
     * non-robust triangulator to the samples within the point triangulator threshold, up to 3 times while the number of
     * these inlier samples does not decrease. The robust solution is kept when it has fewer than 3 inlier samples, or
     * when the point cannot be fitted to them.
     *
     * @param samples samples of the point.
     * @param cameras camera of each sample.
     * @return the triangulated point, or null if there are fewer than 2 samples, the triangulation fails or its
     * result is not finite.
     */
    Point3D triangulate(final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        if (samples.size() < SinglePoint3DTriangulator.MIN_REQUIRED_VIEWS) {
            return null;
        }

        try {
            final var method = configuration.getRobustPointTriangulatorMethod();
            if (method != null) {
                final var points = samples.stream().map(Sample2D::getPoint).toList();
                final var point = triangulateRobust(method, samples, points, cameras);
                return isFinite(point) ? refit(point, samples, cameras) : null;
            }

            final var inliers = IntStream.range(0, samples.size())
                    .filter(i -> samples.get(i).isInlier())
                    .boxed()
                    .toList();
            final var used = inliers.size() >= SinglePoint3DTriangulator.MIN_REQUIRED_VIEWS
                    ? inliers : IntStream.range(0, samples.size()).boxed().toList();
            final var point = triangulateNonRobust(
                    used.stream().map(i -> samples.get(i).getPoint()).toList(),
                    used.stream().map(cameras::get).toList());
            return isFinite(point) ? point : null;

        } catch (final LockedException | NotReadyException | RobustEstimatorException | Point3DTriangulationException
                       | RuntimeException e) {
            // point cannot be triangulated
            return null;
        }
    }

    /**
     * Marks each sample of a point as inlier when the distance between it and the projection of the point is at most
     * the point triangulator threshold, and indicates whether the point is an inlier.
     *
     * @param point   point.
     * @param samples samples of the point, whose inlier mark is updated.
     * @param cameras camera of each sample.
     * @return true if the point has at least 2 inlier samples and is in front of the cameras of all its samples,
     * outlier samples included.
     */
    boolean classify(final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        var inliers = 0;
        for (var i = 0; i < samples.size(); i++) {
            final var sample = samples.get(i);
            final var inlier = isInlier(point, sample, cameras.get(i));
            sample.setInlier(inlier);
            if (inlier) {
                inliers++;
            }
        }

        return inliers >= MIN_INLIER_SAMPLES && cameras.stream().allMatch(camera -> isInFront(camera, point));
    }

    /**
     * Adds the reprojection residuals of the inlier samples of a point to the ones pooled to estimate the variance of
     * the samples of several points. Nothing is added when the point has fewer than 2 inlier samples, it is not
     * determined or its residuals are not finite.
     *
     * <p>
     * The degrees of freedom that a point adds depend on how it was obtained. An adjusted point, which minimizes the
     * reprojection errors, adds 2n - 3 with n inlier samples. A triangulated point adds the expected sum of squared
     * residuals per unit of variance, which is the squared Frobenius norm of I - J D, where J are the derivatives of
     * the projections respect to the point and D the derivatives of the triangulator respect to the samples. Both
     * are equal when the triangulator minimizes the reprojection errors.
     *
     * @param point   point.
     * @param samples samples of the point. Only those marked as inliers are used.
     * @param cameras camera of each sample, which is taken as exact.
     * @param origin  how the point was obtained.
     * @param pooled  residuals where the ones of the point are added.
     */
    void addResiduals(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras,
            final Origin origin, final PooledVariance pooled) {
        final var inliers = markedInliers(samples);
        final var inlierSamples = inliers.stream().map(samples::get).toList();
        final var inlierCameras = inliers.stream().map(cameras::get).toList();
        final var noise = propagate(point, inlierSamples, inlierCameras);
        if (noise.getDegreesOfFreedom() <= 0 || !Double.isFinite(noise.getSumOfSquares()) || !noise.isDetermined()) {
            return;
        }

        final var degreesOfFreedom = switch (origin) {
            case TRIANGULATED -> triangulatedDegreesOfFreedom(point, inlierSamples, inlierCameras);
            case ADJUSTED -> (double) noise.getDegreesOfFreedom();
        };
        if (degreesOfFreedom > 0.0 && Double.isFinite(degreesOfFreedom)) {
            pooled.add(noise.getSumOfSquares(), degreesOfFreedom);
        }
    }

    /**
     * Computes the covariance of the inhomogeneous coordinates of a point, propagating the noise of its inlier
     * samples through the estimator that gave the point. Cameras are taken as exact, so the uncertainty of the
     * cameras is not included.
     *
     * <p>
     * For a triangulated point, the covariance is D S D^T, where S is the covariance of the inlier samples and D are
     * the derivatives respect to them of the linear estimator that gave the point: the non-robust triangulator of the
     * configuration applied to the inlier samples or, for a robust point with 2 of them, which is not fitted again,
     * the homogeneous solution of both. These solve in the least squares sense the equations of both coordinates of
     * all samples, but they do not minimize the reprojection errors, so the expression for adjusted points does not
     * apply to them. A robust point with more inlier samples that could not be fitted to them is described
     * approximately.
     *
     * <p>
     * For an adjusted point, which minimizes the reprojection errors of all inlier samples, the covariance is
     * N^-1 (sum J' S J) N^-1, where J are the derivatives of the projections respect to the point and
     * N = sum J' J.
     *
     * <p>
     * The covariances of the samples are used when all inlier samples have a finite 2 x 2 covariance. Otherwise, both
     * coordinates of all inlier samples are considered independent, with the pooled variance.
     *
     * @param point   point.
     * @param samples samples of the point. Only those marked as inliers are used.
     * @param cameras camera of each sample.
     * @param origin  how the point was obtained.
     * @param pooled  pooled residuals, only used when some inlier sample has no covariance.
     * @return a 3 x 3 symmetric covariance, or null if the point has fewer than 2 inlier samples, it is not
     * determined (for instance, when all cameras have the same centre), or there are neither covariances of all inlier
     * samples nor a finite pooled variance.
     */
    Matrix covariance(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras,
            final Origin origin, final PooledVariance pooled) {
        final var inliers = markedInliers(samples);
        final var inlierSamples = inliers.stream().map(samples::get).toList();
        final var inlierCameras = inliers.stream().map(cameras::get).toList();
        final var noise = propagate(point, inlierSamples, inlierCameras);
        if (noise.getDegreesOfFreedom() <= 0) {
            return null;
        }

        return switch (origin) {
            case TRIANGULATED -> noise.isDetermined()
                    ? triangulatedCovariance(point, inlierSamples, inlierCameras,
                    noise.isSampleCovarianceAvailable(), pooled.getVariance())
                    : null;
            case ADJUSTED -> noise.isSampleCovarianceAvailable()
                    ? noise.covarianceFromSamples() : noise.covariance(pooled.getVariance());
        };
    }

    /**
     * Triangulates a point with a robust method.
     *
     * @param method  robust method.
     * @param samples samples of the point, whose quality scores are used by PROSAC and PROMedS.
     * @param points  coordinates of the samples.
     * @param cameras camera of each sample.
     * @return the triangulated point.
     * @throws LockedException          if triangulator is locked.
     * @throws NotReadyException        if triangulator is not ready.
     * @throws RobustEstimatorException if robust estimation fails.
     */
    private Point3D triangulateRobust(
            final RobustEstimatorMethod method, final List<Sample2D> samples, final List<Point2D> points,
            final List<PinholeCamera> cameras) throws LockedException, NotReadyException, RobustEstimatorException {
        final var triangulator = RobustSinglePoint3DTriangulator.create(method);
        triangulator.setPointsAndCameras(points, cameras);
        triangulator.setConfidence(configuration.getPointTriangulatorConfidence());
        triangulator.setMaxIterations(configuration.getPointTriangulatorMaxIterations());
        triangulator.setSeed(configuration.getSeed());

        final var threshold = configuration.getPointTriangulatorThreshold();
        switch (method) {
            case LMEDS -> ((LMedSRobustSinglePoint3DTriangulator) triangulator).setStopThreshold(threshold);
            case MSAC -> ((MSACRobustSinglePoint3DTriangulator) triangulator).setThreshold(threshold);
            case PROMEDS -> ((PROMedSRobustSinglePoint3DTriangulator) triangulator).setStopThreshold(threshold);
            case PROSAC -> ((PROSACRobustSinglePoint3DTriangulator) triangulator).setThreshold(threshold);
            case RANSAC -> ((RANSACRobustSinglePoint3DTriangulator) triangulator).setThreshold(threshold);
            default -> {
                // no additional settings are required
            }
        }

        if (method == RobustEstimatorMethod.PROSAC || method == RobustEstimatorMethod.PROMEDS) {
            triangulator.setQualityScores(samples.stream().mapToDouble(Sample2D::getQualityScore).toArray());
        }

        return triangulator.triangulate();
    }

    /**
     * Fits a point again to its inlier samples with the non-robust triangulator.
     *
     * @param point   point found by a robust method.
     * @param samples samples of the point.
     * @param cameras camera of each sample.
     * @return the point fitted to its inlier samples, or the given one if it cannot be improved.
     */
    private Point3D refit(final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        var best = point;
        try {
            var inliers = inlierIndices(best, samples, cameras);
            for (var i = 0; i < MAX_REFITS && inliers.size() >= MIN_REFIT_SAMPLES; i++) {
                final var candidate = triangulateNonRobust(
                        inliers.stream().map(j -> samples.get(j).getPoint()).toList(),
                        inliers.stream().map(cameras::get).toList());
                if (!isFinite(candidate)) {
                    break;
                }

                final var candidateInliers = inlierIndices(candidate, samples, cameras);
                if (candidateInliers.size() < inliers.size()) {
                    break;
                }

                best = candidate;
                inliers = candidateInliers;
            }
        } catch (final LockedException | NotReadyException | Point3DTriangulationException | RuntimeException e) {
            // the best point found so far is kept
            return best;
        }

        return best;
    }

    /**
     * Gets the positions of the samples that are inliers of a point.
     *
     * @param point   point.
     * @param samples samples of the point.
     * @param cameras camera of each sample.
     * @return positions of the samples whose distance to the projection of the point is at most the point triangulator
     * threshold.
     */
    private List<Integer> inlierIndices(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        return IntStream.range(0, samples.size())
                .filter(i -> isInlier(point, samples.get(i), cameras.get(i)))
                .boxed()
                .toList();
    }

    /**
     * Indicates whether a sample is an inlier of a point.
     *
     * @param point  point.
     * @param sample sample of the point.
     * @param camera camera of the sample.
     * @return true if the distance between the sample and the projection of the point is at most the point
     * triangulator threshold.
     */
    private boolean isInlier(final Point3D point, final Sample2D sample, final PinholeCamera camera) {
        return camera.project(point).distanceTo(sample.getPoint())
                <= configuration.getPointTriangulatorThreshold();
    }

    /**
     * Triangulates a point with the non-robust triangulator.
     *
     * @param points  coordinates of the samples.
     * @param cameras camera of each sample.
     * @return the triangulated point.
     * @throws LockedException               if triangulator is locked.
     * @throws NotReadyException             if triangulator is not ready.
     * @throws Point3DTriangulationException if triangulation fails.
     */
    private Point3D triangulateNonRobust(final List<Point2D> points, final List<PinholeCamera> cameras)
            throws LockedException, NotReadyException, Point3DTriangulationException {
        return triangulateLinear(configuration.isHomogeneousPointTriangulatorUsed(), points, cameras);
    }

    /**
     * Indicates whether a triangulated point was given by the homogeneous linear triangulator or by the inhomogeneous
     * one. It is the one of the configuration, except for a robust point with 2 inlier samples, which is not fitted
     * again: it is then the homogeneous solution of those samples, so the triangulator that gives the closest point is
     * chosen.
     *
     * @param point   triangulated point.
     * @param samples inlier samples of the point.
     * @param cameras camera of each sample.
     * @return true for the homogeneous triangulator, false for the inhomogeneous one.
     * @throws LockedException               if triangulator is locked.
     * @throws NotReadyException             if triangulator is not ready.
     * @throws Point3DTriangulationException if triangulation fails.
     */
    private boolean isHomogeneousSolution(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras)
            throws LockedException, NotReadyException, Point3DTriangulationException {
        final var configured = configuration.isHomogeneousPointTriangulatorUsed();
        if (configured || configuration.getRobustPointTriangulatorMethod() == null
                || samples.size() >= MIN_REFIT_SAMPLES) {
            return configured;
        }

        final var points = samples.stream().map(Sample2D::getPoint).toList();
        return triangulateLinear(true, points, cameras).distanceTo(point)
                < triangulateLinear(false, points, cameras).distanceTo(point);
    }

    /**
     * Computes the degrees of freedom of the residuals of a triangulated point, which are the squared Frobenius norm
     * of I - J D.
     *
     * @param point   point.
     * @param samples inlier samples of the point.
     * @param cameras camera of each sample.
     * @return the degrees of freedom, or NaN if the triangulator cannot be differentiated.
     */
    private double triangulatedDegreesOfFreedom(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        final var derivative = triangulationDerivative(point, samples, cameras);
        if (derivative == null) {
            return Double.NaN;
        }

        try {
            final var coordinates = coordinates(point);
            final var jacobian = new Matrix(SAMPLE_COORDINATES * samples.size(), POINT_COORDINATES);
            for (var i = 0; i < cameras.size(); i++) {
                final var values = project(coordinates, cameras.get(i)).jacobian();
                for (var j = 0; j < values.length; j++) {
                    jacobian.setElementAt(SAMPLE_COORDINATES * i + j / POINT_COORDINATES, j % POINT_COORDINATES,
                            values[j]);
                }
            }

            final var residualDerivative = Matrix.identity(jacobian.getRows(), jacobian.getRows())
                    .subtractAndReturnNew(jacobian.multiplyAndReturnNew(derivative));
            return Arrays.stream(residualDerivative.getBuffer()).map(value -> value * value).sum();
        } catch (final AlgebraException e) {
            // never happens, because sizes are consistent
            throw new IllegalStateException(e);
        }
    }

    /**
     * Computes the covariance D S D^T of a triangulated point.
     *
     * @param point            triangulated point.
     * @param samples          inlier samples of the point.
     * @param cameras          camera of each sample.
     * @param sampleCovariance true to use the covariances of the samples, false to use the variance.
     * @param variance         variance of each coordinate of the samples.
     * @return an exactly symmetric 3 x 3 covariance, or null if it cannot be computed or is not finite.
     */
    private Matrix triangulatedCovariance(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras,
            final boolean sampleCovariance, final double variance) {
        if (!sampleCovariance && !(Double.isFinite(variance) && variance >= 0.0)) {
            return null;
        }

        final var derivative = triangulationDerivative(point, samples, cameras);
        if (derivative == null) {
            return null;
        }

        try {
            var sum = new Matrix(POINT_COORDINATES, POINT_COORDINATES);
            if (sampleCovariance) {
                for (var i = 0; i < samples.size(); i++) {
                    final var block = derivative.getSubmatrix(0, SAMPLE_COORDINATES * i, POINT_COORDINATES - 1,
                            SAMPLE_COORDINATES * i + 1);
                    sum.add(block.multiplyAndReturnNew(samples.get(i).getCovariance())
                            .multiplyAndReturnNew(block.transposeAndReturnNew()));
                }
            } else {
                sum = derivative.multiplyAndReturnNew(derivative.transposeAndReturnNew());
                sum.multiplyByScalar(variance);
            }

            final var result = sum.addAndReturnNew(sum.transposeAndReturnNew());
            result.multiplyByScalar(HALF);
            return Arrays.stream(result.getBuffer()).allMatch(Double::isFinite) ? result : null;
        } catch (final AlgebraException e) {
            // never happens, because sizes are consistent
            throw new IllegalStateException(e);
        }
    }

    /**
     * Differentiates the linear estimator that gave a point respect to the coordinates of its samples, by the forward
     * differences of {@link JacobianEstimator}.
     *
     * @param point   triangulated point.
     * @param samples samples of the point.
     * @param cameras camera of each sample.
     * @return a 3 x 2n matrix, whose columns follow the order of the samples, or null if the point cannot be
     * triangulated from the displaced samples or the result is not finite.
     */
    private Matrix triangulationDerivative(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        try {
            final var homogeneous = isHomogeneousSolution(point, samples, cameras);
            final var coordinates = new double[SAMPLE_COORDINATES * samples.size()];
            for (var i = 0; i < samples.size(); i++) {
                final var sample = samples.get(i).getPoint();
                coordinates[SAMPLE_COORDINATES * i] = sample.getInhomX();
                coordinates[SAMPLE_COORDINATES * i + 1] = sample.getInhomY();
            }
            final var estimator = new JacobianEstimator(
                    triangulationFunction(homogeneous, cameras), JacobianEstimator.EPS, DERIVATIVE_STEP);
            final var result = estimator.jacobian(coordinates);

            return Arrays.stream(result.getBuffer()).allMatch(Double::isFinite) ? result : null;
        } catch (final LockedException | NotReadyException | Point3DTriangulationException | EvaluationException
                       | RuntimeException e) {
            // the point cannot be triangulated
            return null;
        }
    }

    /**
     * Creates the function that triangulates a point from the coordinates of its samples.
     *
     * @param homogeneous true to use homogeneous coordinates, false to use inhomogeneous ones.
     * @param cameras     camera of each sample.
     * @return a function of the horizontal and vertical coordinates of every sample, in the order of the cameras, that
     * gives the 3 inhomogeneous coordinates of the point.
     */
    private static MultiVariateFunctionEvaluatorListener triangulationFunction(
            final boolean homogeneous, final List<PinholeCamera> cameras) {
        return new MultiVariateFunctionEvaluatorListener() {
            @Override
            public void evaluate(final double[] point, final double[] result) throws EvaluationException {
                final var points = IntStream.range(0, cameras.size())
                        .<Point2D>mapToObj(i -> new InhomogeneousPoint2D(
                                point[SAMPLE_COORDINATES * i], point[SAMPLE_COORDINATES * i + 1]))
                        .toList();
                try {
                    final var triangulated = coordinates(triangulateLinear(homogeneous, points, cameras));
                    System.arraycopy(triangulated, 0, result, 0, POINT_COORDINATES);
                } catch (final LockedException | NotReadyException | Point3DTriangulationException e) {
                    throw new EvaluationException(e);
                }
            }

            @Override
            public int getNumberOfVariables() {
                return POINT_COORDINATES;
            }
        };
    }

    /**
     * Triangulates a point with a linear triangulator.
     *
     * @param homogeneous true to use homogeneous coordinates, false to use inhomogeneous ones.
     * @param points      coordinates of the samples.
     * @param cameras     camera of each sample.
     * @return the triangulated point.
     * @throws LockedException               if triangulator is locked.
     * @throws NotReadyException             if triangulator is not ready.
     * @throws Point3DTriangulationException if triangulation fails.
     */
    private static Point3D triangulateLinear(
            final boolean homogeneous, final List<Point2D> points, final List<PinholeCamera> cameras)
            throws LockedException, NotReadyException, Point3DTriangulationException {
        final var triangulator = (LMSESinglePoint3DTriangulator) SinglePoint3DTriangulator.create(homogeneous
                ? Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR
                : Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);
        // without it, only the first 2 views are used
        triangulator.setLMSESolutionAllowed(true);
        triangulator.setPointsAndCameras(points, cameras);
        return triangulator.triangulate();
    }

    /**
     * Gets the positions of the samples marked as inliers.
     *
     * @param samples samples of a point.
     * @return positions of the inlier samples.
     */
    private static List<Integer> markedInliers(final List<Sample2D> samples) {
        return IntStream.range(0, samples.size())
                .filter(i -> samples.get(i).isInlier())
                .boxed()
                .toList();
    }

    /**
     * Accumulates the inlier samples of a point, with the derivatives of their projections respect to the
     * inhomogeneous coordinates of the point. No sample is accumulated when there are fewer than 2, or when all their
     * cameras have the same centre, because the point is not determined then, even if it has been placed at that
     * centre, where the derivatives would be meaningless.
     *
     * @param point   point.
     * @param samples inlier samples of the point.
     * @param cameras camera of each sample.
     * @return the noise propagation of the coordinates of the point.
     */
    private static NoisePropagation propagate(
            final Point3D point, final List<Sample2D> samples, final List<PinholeCamera> cameras) {
        final var result = new NoisePropagation(POINT_COORDINATES);
        if (samples.size() >= MIN_INLIER_SAMPLES && !shareCentre(cameras)) {
            final var coordinates = coordinates(point);
            for (var i = 0; i < samples.size(); i++) {
                final var sample = samples.get(i);
                final var projection = project(coordinates, cameras.get(i));
                result.addSample(projection.jacobian(), sample.getPoint().getInhomX() - projection.x(),
                        sample.getPoint().getInhomY() - projection.y(), sample.getCovariance());
            }
        }
        return result;
    }

    /**
     * Indicates whether all cameras have the same centre, which is the case when the rows of all their matrices have a
     * common null vector.
     *
     * @param cameras at least 2 cameras.
     * @return true if they have the same centre or it cannot be determined, false otherwise.
     */
    private static boolean shareCentre(final List<PinholeCamera> cameras) {
        try {
            final var rows = new Matrix(CAMERA_ROWS * cameras.size(), CAMERA_COLUMNS);
            for (var i = 0; i < cameras.size(); i++) {
                final var matrix = cameras.get(i).getInternalMatrix();
                for (var row = 0; row < CAMERA_ROWS; row++) {
                    var sqrNorm = 0.0;
                    for (var column = 0; column < CAMERA_COLUMNS; column++) {
                        sqrNorm += matrix.getElementAt(row, column) * matrix.getElementAt(row, column);
                    }
                    final var norm = Math.sqrt(sqrNorm);
                    for (var column = 0; column < CAMERA_COLUMNS; column++) {
                        rows.setElementAt(CAMERA_ROWS * i + row, column, matrix.getElementAt(row, column) / norm);
                    }
                }
            }

            final var decomposer = new SingularValueDecomposer(rows);
            decomposer.decompose();
            final var values = decomposer.getSingularValues();
            // singular values are sorted in descending order
            return !(values[CAMERA_COLUMNS - 1] > MIN_CENTRES_SINGULAR_VALUE_RATIO * values[0]);
        } catch (final AlgebraException e) {
            // the decomposition did not converge
            return true;
        }
    }

    /**
     * Projects a point with a camera, and differentiates the projection respect to the point. With P the camera
     * matrix, the projection of the point X is u = a / c, v = b / c, where (a, b, c) = P (X, 1), so that
     * du/dXj = (P0j - u P2j) / c and dv/dXj = (P1j - v P2j) / c.
     *
     * @param coordinates inhomogeneous coordinates of the point.
     * @param camera      camera.
     * @return the projection and its derivatives.
     */
    private static Projection project(final double[] coordinates, final PinholeCamera camera) {
        final var matrix = camera.getInternalMatrix();
        final var projection = new double[SAMPLE_COORDINATES + 1];
        for (var row = 0; row < projection.length; row++) {
            projection[row] = matrix.getElementAt(row, POINT_COORDINATES);
            for (var column = 0; column < POINT_COORDINATES; column++) {
                projection[row] += matrix.getElementAt(row, column) * coordinates[column];
            }
        }

        final var w = projection[SAMPLE_COORDINATES];
        final var u = projection[0] / w;
        final var v = projection[1] / w;
        final var jacobian = new double[SAMPLE_COORDINATES * POINT_COORDINATES];
        for (var column = 0; column < POINT_COORDINATES; column++) {
            final var depthDerivative = matrix.getElementAt(SAMPLE_COORDINATES, column);
            jacobian[column] = (matrix.getElementAt(0, column) - u * depthDerivative) / w;
            jacobian[POINT_COORDINATES + column] = (matrix.getElementAt(1, column) - v * depthDerivative) / w;
        }

        return new Projection(u, v, jacobian);
    }

    /**
     * Gets the inhomogeneous coordinates of a point.
     *
     * @param point point.
     * @return the 3 coordinates.
     */
    private static double[] coordinates(final Point3D point) {
        return new double[]{point.getInhomX(), point.getInhomY(), point.getInhomZ()};
    }

    /**
     * Indicates whether all the inhomogeneous coordinates of a point are finite.
     *
     * @param point point.
     * @return true if all coordinates are finite, false otherwise.
     */
    private static boolean isFinite(final Point3D point) {
        return Double.isFinite(point.getInhomX()) && Double.isFinite(point.getInhomY())
                && Double.isFinite(point.getInhomZ());
    }

    /**
     * Indicates whether a point is in front of a camera.
     *
     * @param camera camera.
     * @param point  point.
     * @return true if the point is in front of the camera, false if it is not or it cannot be determined.
     */
    private static boolean isInFront(final PinholeCamera camera, final Point3D point) {
        try {
            return camera.isPointInFrontOfCamera(point);
        } catch (final CameraException e) {
            return false;
        }
    }

    /**
     * How the coordinates of a point were obtained, which determines how the noise of its samples reaches them.
     */
    enum Origin {
        /**
         * Given by the triangulator from the samples.
         */
        TRIANGULATED,

        /**
         * Moved to the position that minimizes the reprojection errors, for instance by a bundle adjustment.
         */
        ADJUSTED
    }

    /**
     * Reprojection residuals pooled over several points, used to estimate a single variance of the coordinates of
     * their samples. It only keeps two sums, so that points do not need to be kept in memory.
     */
    static final class PooledVariance {
        /**
         * Sum of squared residuals.
         */
        private double sumOfSquares;

        /**
         * Degrees of freedom of the residuals.
         */
        private double degreesOfFreedom;

        /**
         * Gets the variance of the coordinates of the samples.
         *
         * @return the sum of squared residuals divided by the degrees of freedom, or NaN without degrees of freedom.
         */
        double getVariance() {
            return degreesOfFreedom > 0 ? sumOfSquares / degreesOfFreedom : Double.NaN;
        }

        /**
         * Adds the residuals of a point.
         *
         * @param pointSumOfSquares     sum of squared residuals of the point.
         * @param pointDegreesOfFreedom degrees of freedom of the residuals of the point.
         */
        private void add(final double pointSumOfSquares, final double pointDegreesOfFreedom) {
            sumOfSquares += pointSumOfSquares;
            degreesOfFreedom += pointDegreesOfFreedom;
        }
    }

    /**
     * Projection of a point on a view.
     *
     * @param x        horizontal coordinate of the projection.
     * @param y        vertical coordinate of the projection.
     * @param jacobian derivatives of both coordinates respect to the point, as a 2 x 3 matrix stored by rows.
     */
    private record Projection(double x, double y, double[] jacobian) {
    }
}
