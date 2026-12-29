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
import com.irurueta.geometry.CoincidentPointsException;
import com.irurueta.geometry.DistanceUncertainty3D;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.Point3D;

import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.stream.IntStream;

/**
 * Computes the distance between two reconstructed points, or the length of the path through an ordered list of them,
 * together with its variance and standard deviation.
 * <p>
 * The variance is obtained by first-order propagation of the uncertainty of the points, as computed by
 * {@link DistanceUncertainty3D}. How the correlation between the errors of the points is treated is chosen with a
 * {@link ReconstructionDistanceCorrelationMode}:
 * <ul>
 * <li>{@link ReconstructionDistanceCorrelationMode#INDEPENDENT} uses the covariance of each point and ignores the
 * correlation between them, even if a joint covariance is provided. A point that is repeated in a path (the same
 * instance, or another one with the same non-null id) is a single error, not several independent ones, and the
 * covariance of its first appearance is used.</li>
 * <li>{@link ReconstructionDistanceCorrelationMode#CORRELATED} uses the joint covariance of all the points. The
 * covariance of each point is not used.</li>
 * <li>{@link ReconstructionDistanceCorrelationMode#AUTOMATIC}, the default, is correlated when a joint covariance is
 * provided and independent otherwise.</li>
 * </ul>
 * The coordinates of a joint covariance are in {@code x1, y1, z1, x2, y2, z2, ...} order, following that of the
 * points. Points, their covariances and the joint covariance must share the same units, which are also those of the
 * results. A joint covariance can be obtained from a {@link BundleAdjusterResult} (see
 * {@link BundleAdjusterConfiguration#setJointCovariancePointIds(List)}) or from a re-constructor with
 * {@link BaseSparseReconstructor#getPointsJointCovariance(List)}.
 * <p>
 * A relative error {@code e} of the scale of the reconstruction, such as the one given by
 * {@link KnownBaselineSparseReconstructor#getRelativeScaleError()}, multiplies all distances by the same factor, so
 * {@code (e L)^2} is added once to the variance of a length {@code L}, whatever the number of points.
 * <p>
 * The distance has no gradient when two consecutive points coincide, hence a {@link CoincidentPointsException} is
 * thrown in that case. Points that are not consecutive can coincide, so a path can be closed.
 * <p>
 * Points and matrices provided to this class are not modified.
 */
public class ReconstructionDistanceEstimator {

    /**
     * Minimum number of points of a path.
     */
    private static final int MIN_POINTS = 2;

    /**
     * Number of inhomogeneous coordinates of a 3D point.
     */
    private static final int COORDINATES = Point3D.POINT3D_INHOMOGENEOUS_COORDINATES_LENGTH;

    /**
     * Mode to treat the correlation between points.
     */
    private ReconstructionDistanceCorrelationMode correlationMode = ReconstructionDistanceCorrelationMode.AUTOMATIC;

    /**
     * Relative error of the scale of the reconstruction.
     */
    private double relativeScaleError;

    /**
     * Constructor. The correlation mode is {@link ReconstructionDistanceCorrelationMode#AUTOMATIC} and the relative
     * scale error is 0.
     */
    public ReconstructionDistanceEstimator() {
    }

    /**
     * Gets the mode to treat the correlation between points.
     *
     * @return mode to treat the correlation between points.
     */
    public ReconstructionDistanceCorrelationMode getCorrelationMode() {
        return correlationMode;
    }

    /**
     * Sets the mode to treat the correlation between points.
     *
     * @param mode mode to treat the correlation between points.
     * @return this instance.
     * @throws IllegalArgumentException if the mode is null.
     */
    public ReconstructionDistanceEstimator setCorrelationMode(final ReconstructionDistanceCorrelationMode mode) {
        if (mode == null) {
            throw new IllegalArgumentException("mode cannot be null");
        }
        correlationMode = mode;
        return this;
    }

    /**
     * Gets the relative error of the scale of the reconstruction.
     *
     * @return relative error of the scale of the reconstruction.
     */
    public double getRelativeScaleError() {
        return relativeScaleError;
    }

    /**
     * Sets the relative error of the scale of the reconstruction, which can be obtained with
     * {@link KnownBaselineSparseReconstructor#getRelativeScaleError()}.
     *
     * @param relativeScaleError relative error of the scale, or 0 to ignore it.
     * @return this instance.
     * @throws IllegalArgumentException if the error is negative, NaN or infinite.
     */
    public ReconstructionDistanceEstimator setRelativeScaleError(final double relativeScaleError) {
        CovarianceAccuracy.checkRelativeScaleError(relativeScaleError);
        this.relativeScaleError = relativeScaleError;
        return this;
    }

    /**
     * Computes the distance between two points and its variance, without a joint covariance.
     * <p>
     * This is the same as calling {@link #estimateDistance(ReconstructedPoint3D, ReconstructedPoint3D, Matrix)} with a
     * null joint covariance.
     *
     * @param point1 first point.
     * @param point2 second point.
     * @return distance between the points and its variance.
     * @throws IllegalArgumentException  if a point is null or has no coordinates, if its coordinates are not finite,
     *                                   if a covariance is not a 3 x 3 finite and symmetric matrix, or if the result
     *                                   is not finite or has a negative variance.
     * @throws NotAvailableException     if the mode is correlated, or if a point has no covariance.
     * @throws CoincidentPointsException if both points coincide.
     */
    public ReconstructionDistance estimateDistance(
            final ReconstructedPoint3D point1, final ReconstructedPoint3D point2)
            throws NotAvailableException, CoincidentPointsException {
        return estimateDistance(point1, point2, null);
    }

    /**
     * Computes the distance between two points and its variance.
     * <p>
     * This is the length of the path through both points.
     *
     * @param point1          first point.
     * @param point2          second point.
     * @param jointCovariance 6 x 6 joint covariance of both points, or null if there is none.
     * @return distance between the points and its variance.
     * @throws IllegalArgumentException  if a point is null or has no coordinates, if its coordinates are not finite,
     *                                   if the joint covariance is not 6 x 6, if a covariance that is used is not
     *                                   finite, symmetric and of the right size, or if the result is not finite or
     *                                   has a negative variance.
     * @throws NotAvailableException     if the mode is correlated and there is no joint covariance, or if the
     *                                   independent mode is used and a point has no covariance.
     * @throws CoincidentPointsException if both points coincide.
     */
    public ReconstructionDistance estimateDistance(
            final ReconstructedPoint3D point1, final ReconstructedPoint3D point2, final Matrix jointCovariance)
            throws NotAvailableException, CoincidentPointsException {
        return estimatePathLength(Arrays.asList(point1, point2), jointCovariance);
    }

    /**
     * Computes the length of the path through an ordered list of points and its variance, without a joint covariance.
     * <p>
     * This is the same as calling {@link #estimatePathLength(List, Matrix)} with a null joint covariance.
     *
     * @param points points of the path, in order. At least 2 are required.
     * @return length of the path and its variance.
     * @throws IllegalArgumentException  if the list is null or has fewer than 2 points, if a point is null or has no
     *                                   coordinates, if its coordinates are not finite, if a covariance is not a
     *                                   3 x 3 finite and symmetric matrix, or if the result is not finite or has a
     *                                   negative variance.
     * @throws NotAvailableException     if the mode is correlated, or if a point has no covariance.
     * @throws CoincidentPointsException if two consecutive points coincide.
     */
    public ReconstructionDistance estimatePathLength(final List<ReconstructedPoint3D> points)
            throws NotAvailableException, CoincidentPointsException {
        return estimatePathLength(points, null);
    }

    /**
     * Computes the length of the path through an ordered list of points and its variance.
     *
     * @param points          points of the path, in order. At least 2 are required.
     * @param jointCovariance 3N x 3N joint covariance of the {@code N} points, in the same order, or null if there is
     *                        none. Its size is checked in every mode.
     * @return length of the path and its variance.
     * @throws IllegalArgumentException  if the list is null or has fewer than 2 points, if a point is null or has no
     *                                   coordinates, if its coordinates are not finite, if the joint covariance is
     *                                   not 3N x 3N, if a covariance that is used is not finite, symmetric and of the
     *                                   right size, or if the result is not finite or has a negative variance.
     * @throws NotAvailableException     if the mode is correlated and there is no joint covariance, or if the
     *                                   independent mode is used and a point has no covariance.
     * @throws CoincidentPointsException if two consecutive points coincide.
     */
    public ReconstructionDistance estimatePathLength(
            final List<ReconstructedPoint3D> points, final Matrix jointCovariance)
            throws NotAvailableException, CoincidentPointsException {
        checkArguments(points, jointCovariance);

        final var mode = switch (correlationMode) {
            case AUTOMATIC -> jointCovariance != null
                    ? ReconstructionDistanceCorrelationMode.CORRELATED
                    : ReconstructionDistanceCorrelationMode.INDEPENDENT;
            case INDEPENDENT, CORRELATED -> correlationMode;
        };

        final var coordinates = points.stream().map(ReconstructedPoint3D::getPoint).toList();
        final DistanceUncertainty3D uncertainty;
        if (mode == ReconstructionDistanceCorrelationMode.CORRELATED) {
            if (jointCovariance == null) {
                throw new NotAvailableException("there is no joint covariance of the points");
            }
            uncertainty = DistanceUncertainty3D.alongPath(coordinates, jointCovariance);
        } else {
            uncertainty = independentUncertainty(points, coordinates);
        }

        final var distance = uncertainty.getDistance();
        final var scaleDeviation = relativeScaleError * distance;
        return new ReconstructionDistance(
                distance, uncertainty.getVariance() + scaleDeviation * scaleDeviation, mode);
    }

    /**
     * Checks the arguments of a request.
     *
     * @param points          points of the path.
     * @param jointCovariance joint covariance of the points, or null.
     * @throws IllegalArgumentException if the list is null or has fewer than 2 points, if a point is null or has no
     *                                  coordinates, or if the joint covariance has a wrong size.
     */
    private static void checkArguments(final List<ReconstructedPoint3D> points, final Matrix jointCovariance) {
        if (points == null || points.size() < MIN_POINTS) {
            throw new IllegalArgumentException("at least 2 points are required");
        }
        if (points.stream().anyMatch(point -> point == null || point.getPoint() == null)) {
            throw new IllegalArgumentException("points and their coordinates cannot be null");
        }
        final var size = points.size() * COORDINATES;
        if (jointCovariance != null && (jointCovariance.getRows() != size || jointCovariance.getColumns() != size)) {
            throw new IllegalArgumentException("jointCovariance must be " + size + " x " + size);
        }
    }

    /**
     * Computes the uncertainty of the length of a path taking the errors of different points as independent.
     *
     * @param points      points of the path.
     * @param coordinates coordinates of the points, in the same order.
     * @return length of the path and its variance.
     * @throws IllegalArgumentException  if coordinates or covariances are not valid.
     * @throws NotAvailableException     if a point has no covariance.
     * @throws CoincidentPointsException if two consecutive points coincide.
     */
    private static DistanceUncertainty3D independentUncertainty(
            final List<ReconstructedPoint3D> points, final List<Point3D> coordinates)
            throws NotAvailableException, CoincidentPointsException {
        if (points.stream().map(ReconstructedPoint3D::getCovariance).anyMatch(Objects::isNull)) {
            throw new NotAvailableException("there are points without covariance");
        }

        // this also validates every covariance
        final var result = DistanceUncertainty3D.alongPath(
                coordinates, points.stream().map(ReconstructedPoint3D::getCovariance).toList());

        final var firstAppearances = IntStream.range(0, points.size())
                .map(index -> firstAppearance(points, index))
                .toArray();
        if (IntStream.range(0, firstAppearances.length).allMatch(index -> firstAppearances[index] == index)) {
            return result;
        }
        return DistanceUncertainty3D.alongPath(coordinates, repeatedPointsCovariance(points, firstAppearances));
    }

    /**
     * Gets the position where a point of a path appears for the first time.
     *
     * @param points points of the path.
     * @param index  position of the point.
     * @return position of the first point that is the same instance or has the same non-null id.
     */
    private static int firstAppearance(final List<ReconstructedPoint3D> points, final int index) {
        final var point = points.get(index);
        final var id = point.getId();
        return IntStream.range(0, index)
                .filter(i -> points.get(i) == point || (id != null && id.equals(points.get(i).getId())))
                .findFirst()
                .orElse(index);
    }

    /**
     * Builds the joint covariance of the points of a path having repeated points, where different points are
     * independent and all the appearances of a point share its error.
     *
     * @param points           points of the path, all of them having a 3 x 3 covariance.
     * @param firstAppearances position where each point appears for the first time.
     * @return joint covariance of the points.
     */
    private static Matrix repeatedPointsCovariance(
            final List<ReconstructedPoint3D> points, final int[] firstAppearances) {
        final var size = firstAppearances.length * COORDINATES;
        final Matrix result;
        try {
            result = new Matrix(size, size);
        } catch (final WrongSizeException e) {
            // never happens because there are at least 2 points
            throw new IllegalStateException(e);
        }

        for (var row = 0; row < firstAppearances.length; row++) {
            for (var column = 0; column < firstAppearances.length; column++) {
                if (firstAppearances[row] == firstAppearances[column]) {
                    final var startRow = row * COORDINATES;
                    final var startColumn = column * COORDINATES;
                    result.setSubmatrix(startRow, startColumn,
                            startRow + COORDINATES - 1, startColumn + COORDINATES - 1,
                            points.get(firstAppearances[row]).getCovariance());
                }
            }
        }
        return result;
    }
}
