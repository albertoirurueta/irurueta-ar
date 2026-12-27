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
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.numerical.robust.RobustEstimatorException;
import com.irurueta.numerical.robust.RobustEstimatorMethod;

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
        final var triangulator = SinglePoint3DTriangulator.create(configuration.isHomogeneousPointTriangulatorUsed()
                ? Point3DTriangulatorType.LMSE_HOMOGENEOUS_TRIANGULATOR
                : Point3DTriangulatorType.LMSE_INHOMOGENEOUS_TRIANGULATOR);
        triangulator.setPointsAndCameras(points, cameras);
        return triangulator.triangulate();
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
}
