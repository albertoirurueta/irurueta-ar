/*
 * Copyright (C) 2017 Alberto Irurueta Carro (alberto@irurueta.com)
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
import com.irurueta.ar.epipolar.Corrector;
import com.irurueta.ar.epipolar.CorrectorType;
import com.irurueta.ar.epipolar.EpipolarException;
import com.irurueta.ar.epipolar.EssentialMatrix;
import com.irurueta.ar.epipolar.FundamentalMatrix;
import com.irurueta.geometry.CameraException;
import com.irurueta.geometry.NotAvailableException;
import com.irurueta.geometry.PinholeCamera;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Point3D;
import com.irurueta.geometry.Rotation3D;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.NotReadyException;

import java.util.ArrayList;
import java.util.BitSet;
import java.util.List;

/**
 * Estimates an initial pair of cameras in the metric stratum (up to an
 * arbitrary scale) using a given fundamental matrix and provided intrinsic
 * parameters on left and right views (which can be obtained by offline
 * calibration) to compute the essential matrix and choose the best combination
 * of rotation and translation on estimated cameras so that triangulated 3D
 * points obtained from provided matched 2D points are located in front of
 * the estimated cameras.
 * <p>
 * The essential matrix computed from a fundamental matrix estimated from noisy
 * points does not have two equal singular values, and its decomposition alone
 * gives a pose that no longer fits the points. For that reason, the relative
 * rotation and translation are first refined so that the matched points fit
 * their epipolar geometry, and both the cameras and the corrected points are
 * obtained from the refined pose. If the pose cannot be refined, the
 * decomposed one is used. The provided fundamental matrix is not modified.
 */
@SuppressWarnings("DuplicatedCode")
public class EssentialMatrixInitialCamerasEstimator extends PointsInitialCamerasEstimator {

    /**
     * Column of a camera matrix containing its translation.
     */
    private static final int CAMERA_TRANSLATION_COLUMN = PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS - 1;
    /**
     * Intrinsic parameters to be used for estimated left camera.
     */
    private PinholeCameraIntrinsicParameters leftIntrinsic;

    /**
     * Intrinsic parameters to be used for estimated right camera.
     */
    private PinholeCameraIntrinsicParameters rightIntrinsic;

    /**
     * Constructor.
     */
    public EssentialMatrixInitialCamerasEstimator() {
        super();
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     */
    public EssentialMatrixInitialCamerasEstimator(final FundamentalMatrix fundamentalMatrix) {
        super(fundamentalMatrix);
    }

    /**
     * Constructor.
     *
     * @param leftIntrinsic  intrinsic parameters to be used for estimated left
     *                       camera.
     * @param rightIntrinsic intrinsic parameters to be used for estimated right
     *                       camera.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic) {
        super();
        this.leftIntrinsic = leftIntrinsic;
        this.rightIntrinsic = rightIntrinsic;
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     * @param leftIntrinsic     intrinsic parameters to be used for estimated left
     *                          camera.
     * @param rightIntrinsic    intrinsic parameters to be used for estimated right
     *                          camera.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic) {
        super(fundamentalMatrix);
        this.leftIntrinsic = leftIntrinsic;
        this.rightIntrinsic = rightIntrinsic;
    }

    /**
     * Constructor.
     *
     * @param leftPoints  matched 2D points on left view.
     * @param rightPoints matched 2D points on right view.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        super();
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     * @param leftPoints        matched 2D points on left view.
     * @param rightPoints       matched 2D points on right view.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final FundamentalMatrix fundamentalMatrix, final List<Point2D> leftPoints,
            final List<Point2D> rightPoints) {
        super(fundamentalMatrix);
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Constructor.
     *
     * @param leftIntrinsic  intrinsic parameters to be used for estimated left
     *                       camera.
     * @param rightIntrinsic intrinsic parameters to be used for estimated right
     *                       camera.
     * @param leftPoints     matched 2D points on left view.
     * @param rightPoints    matched 2D points on right view.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        this(leftIntrinsic, rightIntrinsic);
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     * @param leftIntrinsic     intrinsic parameters to be used for estimated left
     *                          camera.
     * @param rightIntrinsic    intrinsic parameters to be used for estimated right
     *                          camera.
     * @param leftPoints        matched 2D points on left view.
     * @param rightPoints       matched 2D points on right view.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints, final List<Point2D> rightPoints) {
        this(fundamentalMatrix, leftIntrinsic, rightIntrinsic);
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Constructor.
     *
     * @param listener listener to handle events raised by this instance.
     */
    public EssentialMatrixInitialCamerasEstimator(final InitialCamerasEstimatorListener listener) {
        super(listener);
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     * @param listener          listener to handle events raised by this instance.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final FundamentalMatrix fundamentalMatrix, final InitialCamerasEstimatorListener listener) {
        super(fundamentalMatrix, listener);
    }

    /**
     * Constructor.
     *
     * @param leftIntrinsic  intrinsic parameters to be used for estimated left
     *                       camera.
     * @param rightIntrinsic intrinsic parameters to be used for estimated right
     *                       camera.
     * @param listener       listener to handle events raised by this instance.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final InitialCamerasEstimatorListener listener) {
        super(listener);
        this.leftIntrinsic = leftIntrinsic;
        this.rightIntrinsic = rightIntrinsic;
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     * @param leftIntrinsic     intrinsic parameters to be used for estimated left
     *                          camera.
     * @param rightIntrinsic    intrinsic parameters to be used for estimated right
     *                          camera.
     * @param listener          listener to handle events raised by this instance.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final InitialCamerasEstimatorListener listener) {
        super(fundamentalMatrix, listener);
        this.leftIntrinsic = leftIntrinsic;
        this.rightIntrinsic = rightIntrinsic;
    }

    /**
     * Constructor.
     *
     * @param leftPoints  matched 2D points on left view.
     * @param rightPoints matched 2D points on right view.
     * @param listener    listener to handle events raised by this instance.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final List<Point2D> leftPoints,
            final List<Point2D> rightPoints,
            final InitialCamerasEstimatorListener listener) {
        super(listener);
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     * @param leftPoints        matched 2D points on left view.
     * @param rightPoints       matched 2D points on right view.
     * @param listener          listener to handle events raised by this instance.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final FundamentalMatrix fundamentalMatrix,
            final List<Point2D> leftPoints,
            final List<Point2D> rightPoints,
            final InitialCamerasEstimatorListener listener) {
        super(fundamentalMatrix, listener);
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Constructor.
     *
     * @param leftIntrinsic  intrinsic parameters to be used for estimated left
     *                       camera.
     * @param rightIntrinsic intrinsic parameters to be used for estimated right
     *                       camera.
     * @param leftPoints     matched 2D points on left view.
     * @param rightPoints    matched 2D points on right view.
     * @param listener       listener to handle events raised by this instance.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints,
            final List<Point2D> rightPoints,
            final InitialCamerasEstimatorListener listener) {
        this(leftIntrinsic, rightIntrinsic, listener);
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Constructor.
     *
     * @param fundamentalMatrix fundamental matrix relating two views.
     * @param leftIntrinsic     intrinsic parameters to be used for estimated left
     *                          camera.
     * @param rightIntrinsic    intrinsic parameters to be used for estimated right
     *                          camera.
     * @param leftPoints        matched 2D points on left view.
     * @param rightPoints       matched 2D points on right view.
     * @param listener          listener to handle events raised by this instance.
     * @throws IllegalArgumentException if provided lists don't have the same
     *                                  size.
     */
    public EssentialMatrixInitialCamerasEstimator(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints,
            final List<Point2D> rightPoints,
            final InitialCamerasEstimatorListener listener) {
        this(fundamentalMatrix, leftIntrinsic, rightIntrinsic, listener);
        internalSetLeftAndRightPoints(leftPoints, rightPoints);
    }

    /**
     * Returns method used by this estimator.
     *
     * @return method used by this estimator.
     */
    @Override
    public InitialCamerasEstimatorMethod getMethod() {
        return InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX;
    }

    /**
     * Indicates if estimator is ready.
     *
     * @return true if estimator is ready, false otherwise.
     */
    @Override
    public boolean isReady() {
        return leftIntrinsic != null && rightIntrinsic != null && arePointsAndFundamentalMatrixAvailable();
    }

    /**
     * Gets intrinsic parameters to be used for estimated left camera.
     *
     * @return intrinsic parameters to be used for estimated left camera.
     */
    public PinholeCameraIntrinsicParameters getLeftIntrinsic() {
        return leftIntrinsic;
    }

    /**
     * Sets intrinsic parameters to be used for estimated left camera.
     *
     * @param leftIntrinsic intrinsic parameters to be used for estimated left
     *                      camera.
     * @throws LockedException if estimator is locked.
     */
    public void setLeftIntrinsic(
            final PinholeCameraIntrinsicParameters leftIntrinsic) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.leftIntrinsic = leftIntrinsic;
    }

    /**
     * Gets intrinsic parameters to be used for estimated right camera.
     *
     * @return intrinsic parameters to be used for estimated right camera.
     */
    public PinholeCameraIntrinsicParameters getRightIntrinsic() {
        return rightIntrinsic;
    }

    /**
     * Sets intrinsic parameters to be used for estimated right camera.
     *
     * @param rightIntrinsic intrinsic parameters to be used for estimated right
     *                       camera.
     * @throws LockedException if estimator is locked.
     */
    public void setRightIntrinsic(
            final PinholeCameraIntrinsicParameters rightIntrinsic) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.rightIntrinsic = rightIntrinsic;
    }

    /**
     * Sets intrinsic parameters to be used for estimated left and right
     * cameras.
     *
     * @param newLeftIntrinsic  intrinsic parameters to be used for estimated left
     *                       camera.
     * @param newRightIntrinsic intrinsic parameters to be used for estimated right
     *                       camera.
     * @throws LockedException if estimator is locked.
     */
    public void setLeftAndRightIntrinsics(
            final PinholeCameraIntrinsicParameters newLeftIntrinsic,
            final PinholeCameraIntrinsicParameters newRightIntrinsic) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        this.leftIntrinsic = newLeftIntrinsic;
        this.rightIntrinsic = newRightIntrinsic;
    }

    /**
     * Sets the same intrinsic parameters to be used for both estimated left
     * and right cameras.
     *
     * @param intrinsic intrinsic parameters to be used for both cameras.
     * @throws LockedException if estimator is locked.
     */
    public void setIntrinsicsForBoth(final PinholeCameraIntrinsicParameters intrinsic) throws LockedException {
        if (isLocked()) {
            throw new LockedException();
        }
        leftIntrinsic = rightIntrinsic = intrinsic;
    }

    /**
     * Generates a pair of metric cameras (up to an arbitrary space) by
     * computing the essential matrix from provided fundamental matrix and
     * intrinsic parameters of left and right cameras, and choosing the best
     * pair of camera pose and translation that yields the largest number of
     * triangulated points laying in front of both of the estimated cameras.
     * Before choosing among them, the relative pose is refined so that the
     * provided points fit its epipolar geometry. The provided fundamental matrix
     * is not modified.
     * This method uses default corrector type and does not keep triangulated
     * points or valid triangulated points.
     *
     * @param fundamentalMatrix fundamental matrix relating both left and right
     *                          views.
     * @param leftIntrinsic     intrinsic parameters to be set on left view.
     *                          This can be used when cameras have been previously calibrated.
     * @param rightIntrinsic    intrinsic parameters to be set on right view.
     *                          This can be used when cameras have been previously calibrated.
     * @param leftPoints        points on left view matched with points on right view,
     *                          so they can be triangulated using estimated cameras. Both lists of points
     *                          must have the same size.
     * @param rightPoints       points on right view matched with points on left view,
     *                          so they can be triangulated using estimated cameras. Both lists of points
     *                          must have the same size.
     * @param leftCamera        instance where estimated left camera will be stored.
     * @param rightCamera       instance where estimated right camera will be stored.
     * @return number of valid triangulated points which lie in front of the two
     * estimated cameras.
     * @throws InitialCamerasEstimationFailedException if estimation of cameras
     *                                                 fails for some reason, typically due to numerical
     *                                                 instabilities.
     * @throws IllegalArgumentException                if provided lists of left and right
     *                                                 points don't have the same size.
     */
    public static int generateInitialMetricCamerasFromEssentialMatrix(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints, final List<Point2D> rightPoints,
            final PinholeCamera leftCamera, final PinholeCamera rightCamera)
            throws InitialCamerasEstimationFailedException {
        return generateInitialMetricCamerasFromEssentialMatrix(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, leftPoints,
                rightPoints, Corrector.DEFAULT_TYPE, leftCamera, rightCamera);
    }

    /**
     * Generates a pair of metric cameras (up to an arbitrary space) by
     * computing the essential matrix from provided fundamental matrix and
     * intrinsic parameters of left and right cameras, and choosing the best
     * pair of camera pose and translation that yields the largest number of
     * triangulated points laying in front of both of the estimated cameras.
     * Before choosing among them, the relative pose is refined so that the
     * provided points fit its epipolar geometry. The provided fundamental matrix
     * is not modified.
     * This method does not keep triangulated points or valid triangulated
     * points.
     *
     * @param fundamentalMatrix fundamental matrix relating both left and right
     *                          views.
     * @param leftIntrinsic     intrinsic parameters to be set on left view.
     *                          This can be used when cameras have been previously calibrated.
     * @param rightIntrinsic    intrinsic parameters to be set on right view.
     *                          This can be used when cameras have been previously calibrated.
     * @param leftPoints        points on left view matched with points on right view,
     *                          so they can be triangulated using estimated cameras. Both lists of points
     *                          must have the same size.
     * @param rightPoints       points on right view matched with points on left view,
     *                          so they can be triangulated using estimated cameras. Both lists of points
     *                          must have the same size.
     * @param correctorType     corrector type to be used to correct 2D points, so
     *                          they follow the epipolar geometry of the refined relative pose, which
     *                          reduces the error on triangulated points. If null, no corrector
     *                          will be used.
     * @param leftCamera        instance where estimated left camera will be stored.
     * @param rightCamera       instance where estimated right camera will be stored.
     * @return number of valid triangulated points which lie in front of the two
     * estimated cameras.
     * @throws InitialCamerasEstimationFailedException if estimation of
     *                                                 cameras fails for some reason, typically due to
     *                                                 numerical instabilities.
     * @throws IllegalArgumentException                if provided lists of left and right
     *                                                 points don't have the same size.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static int generateInitialMetricCamerasFromEssentialMatrix(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints, final List<Point2D> rightPoints,
            final CorrectorType correctorType, final PinholeCamera leftCamera,
            final PinholeCamera rightCamera) throws InitialCamerasEstimationFailedException {
        return generateInitialMetricCamerasFromEssentialMatrix(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, leftPoints,
                rightPoints, correctorType, leftCamera, rightCamera, null,
                null);
    }

    /**
     * Generates a pair of metric cameras (up to an arbitrary space) by
     * computing the essential matrix from provided fundamental matrix and
     * intrinsic parameters of left and right cameras, and choosing the best
     * pair of camera pose and translation that yields the largest number of
     * triangulated points laying in front of both of the estimated cameras.
     * Before choosing among them, the relative pose is refined so that the
     * provided points fit its epipolar geometry. The provided fundamental matrix
     * is not modified.
     * This method uses default corrector type.
     *
     * @param fundamentalMatrix       fundamental matrix relating both left and right
     *                                views.
     * @param leftIntrinsic           intrinsic parameters to be set on left view.
     *                                This can be used when cameras have been previously calibrated.
     * @param rightIntrinsic          intrinsic parameters to be set on right view.
     *                                This can be used when cameras have been previously calibrated.
     * @param leftPoints              points on left view matched with points on right view,
     *                                so they can be triangulated using estimated cameras. Both lists of
     *                                points must have the same size.
     * @param rightPoints             points on right view matched with points on left view,
     *                                so they can be triangulated using estimated cameras. Both lists of
     *                                points must have the same size.
     * @param leftCamera              instance where estimated left camera will be stored.
     * @param rightCamera             instance where estimated right camera will be stored.
     * @param triangulatedPoints      instance where triangulated 3D points will be
     *                                stored or null if triangulated points don't need to be kept.
     * @param validTriangulatedPoints instance which indicates which
     *                                triangulated 3D points are considered valid because they lie in
     *                                front of both cameras or null if such data doesn't need to be kept.
     * @return number of valid triangulated points which lie in front of the two
     * estimated cameras.
     * @throws InitialCamerasEstimationFailedException if estimation of cameras
     *                                                 fails for some reason, typically due to numerical
     *                                                 instabilities.
     * @throws IllegalArgumentException                if provided lists of left and right
     *                                                 points don't have the same size.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static int generateInitialMetricCamerasFromEssentialMatrix(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints, final List<Point2D> rightPoints,
            final PinholeCamera leftCamera, final PinholeCamera rightCamera,
            final List<Point3D> triangulatedPoints, final BitSet validTriangulatedPoints)
            throws InitialCamerasEstimationFailedException {

        return generateInitialMetricCamerasFromEssentialMatrix(
                fundamentalMatrix, leftIntrinsic, rightIntrinsic, leftPoints,
                rightPoints, Corrector.DEFAULT_TYPE, leftCamera, rightCamera,
                triangulatedPoints, validTriangulatedPoints);
    }

    /**
     * Generates a pair of metric cameras (up to an arbitrary space) by
     * computing the essential matrix from provided fundamental matrix and
     * intrinsic parameters of left and right cameras, and choosing the best
     * pair of camera pose and translation that yields the largest number of
     * triangulated points laying in front of both of the estimated cameras.
     * Before choosing among them, the relative pose is refined so that the
     * provided points fit its epipolar geometry. The provided fundamental matrix
     * is not modified.
     *
     * @param fundamentalMatrix       fundamental matrix relating both left and right
     *                                views.
     * @param leftIntrinsic           intrinsic parameters to be set on left view.
     *                                This can be used when cameras have been previously calibrated.
     * @param rightIntrinsic          intrinsic parameters to be set on right view.
     *                                This can be used when cameras have been previously calibrated.
     * @param leftPoints              points on left view matched with points on right view,
     *                                so they can be triangulated using estimated cameras. Both lists
     *                                of points must have the same size.
     * @param rightPoints             points on right view matched with points on left view,
     *                                so they can be triangulated using estimated cameras. Both lists
     *                                of points must have the same size.
     * @param correctorType           corrector type to be used to correct 2D points, so
     *                                they follow the epipolar geometry of the refined relative pose,
     *                                which reduces the error on triangulated points. If null,
     *                                no corrector will be used.
     * @param leftCamera              instance where estimated left camera will be stored.
     * @param rightCamera             instance where estimated right camera will be stored.
     * @param triangulatedPoints      instance where triangulated 3D points will be
     *                                stored or null if triangulated points don't need to be kept.
     * @param validTriangulatedPoints instance which indicates which
     *                                triangulated 3D points are considered valid because they lie in
     *                                front of both cameras or null if such data doesn't need to be kept.
     * @return number of valid triangulated points which lie in front of the two
     * estimated cameras.
     * @throws InitialCamerasEstimationFailedException if estimation of
     *                                                 cameras fails for some reason, typically due to
     *                                                 numerical instabilities.
     * @throws IllegalArgumentException                if provided lists of left and right
     *                                                 points don't have the same size.
     */
    @SuppressWarnings("checkstyle:ParameterNumber")
    public static int generateInitialMetricCamerasFromEssentialMatrix(
            final FundamentalMatrix fundamentalMatrix,
            final PinholeCameraIntrinsicParameters leftIntrinsic,
            final PinholeCameraIntrinsicParameters rightIntrinsic,
            final List<Point2D> leftPoints, final List<Point2D> rightPoints,
            final CorrectorType correctorType, final PinholeCamera leftCamera,
            final PinholeCamera rightCamera, final List<Point3D> triangulatedPoints,
            final BitSet validTriangulatedPoints)
            throws InitialCamerasEstimationFailedException {

        if (leftPoints.size() != rightPoints.size()) {
            throw new IllegalArgumentException(
                    "left and right points must have the same size");
        }

        final List<Point2D> correctedLeftPoints;
        final List<Point2D> correctedRightPoints;
        final Rotation3D rotation1;
        final Rotation3D rotation2;
        final Point2D translation1;
        final Point2D translation2;
        try {
            var essential = new EssentialMatrix(fundamentalMatrix, leftIntrinsic, rightIntrinsic);

            essential.computePossibleRotationAndTranslations();

            // the 4 candidates share the same epipolar geometry, so refining any of them refines all of them
            var correctorFundamentalMatrix = fundamentalMatrix;
            try {
                final var refined = RelativePoseRefinement.refine(fundamentalMatrix, leftIntrinsic, rightIntrinsic,
                        essential.getFirstPossibleRotation(), essential.getFirstPossibleTranslation(), leftPoints,
                        rightPoints);
                final var refinedEssential = new EssentialMatrix(refined.rotation(), refined.translation());
                refinedEssential.computePossibleRotationAndTranslations();

                essential = refinedEssential;
                correctorFundamentalMatrix = refined.fundamentalMatrix();
            } catch (final EpipolarException | NotAvailableException | RuntimeException ignored) {
                // the pose cannot be refined, so the one of the given fundamental matrix is used
            }

            rotation1 = essential.getFirstPossibleRotation();
            translation1 = essential.getFirstPossibleTranslation();

            rotation2 = essential.getSecondPossibleRotation();
            translation2 = essential.getSecondPossibleTranslation();

            if (correctorType != null) {
                // use corrector
                final var corrector = Corrector.create(leftPoints, rightPoints, correctorFundamentalMatrix,
                        correctorType);
                corrector.correct();

                correctedLeftPoints = corrector.getLeftCorrectedPoints();
                correctedRightPoints = corrector.getRightCorrectedPoints();
            } else {
                // don't use corrector
                correctedLeftPoints = leftPoints;
                correctedRightPoints = rightPoints;
            }
        } catch (final Exception e) {
            throw new InitialCamerasEstimationFailedException(e);
        }

        if (triangulatedPoints != null) {
            triangulatedPoints.clear();
        }
        if (validTriangulatedPoints != null) {
            validTriangulatedPoints.clear();
        }
        int numValidTriangulatedPoints;

        final var intrinsics = new IntrinsicsPair(leftIntrinsic, rightIntrinsic);
        final var correctedPoints = new PointsPair(correctedLeftPoints, correctedRightPoints);
        final var bestSolution = new Solution(leftCamera, rightCamera, triangulatedPoints, validTriangulatedPoints);

        final var numPoints = correctedLeftPoints.size();
        var skip = false;

        // obtain 1st pair of possible cameras and their corresponding
        // triangulated points
        try {
            numValidTriangulatedPoints = computeCamerasAndTriangulation(rotation1, translation1,
                    intrinsics, correctedPoints, bestSolution);
        } catch (final Exception e) {
            numValidTriangulatedPoints = 0;
        }

        if (numValidTriangulatedPoints >= numPoints) {
            // all points are valid, hence, we can set current pair of
            // cameras as the best result
            skip = true;
        }

        final var attemptLeftCamera = new PinholeCamera();
        final var attemptRightCamera = new PinholeCamera();
        List<Point3D> attemptTriangulatedPoints = null;
        if (triangulatedPoints != null) {
            attemptTriangulatedPoints = new ArrayList<>();
        }
        BitSet attemptValidTriangulatedPoints = null;
        if (validTriangulatedPoints != null) {
            attemptValidTriangulatedPoints = new BitSet(numPoints);
        }
        final var attemptSolution = new Solution(attemptLeftCamera, attemptRightCamera, attemptTriangulatedPoints,
                attemptValidTriangulatedPoints);
        int attemptNumValidTriangulatedPoints;

        if (!skip) {
            // obtain 2nd pair of possible cameras and their corresponding
            // triangulated points
            try {
                attemptNumValidTriangulatedPoints = computeCamerasAndTriangulation(rotation1, translation2,
                        intrinsics, correctedPoints, attemptSolution);
            } catch (final Exception e) {
                attemptNumValidTriangulatedPoints = 0;
            }

            if (attemptNumValidTriangulatedPoints >= numPoints) {
                // all points are valid, hence, we can set current pair of
                // cameras as the best result
                skip = true;
            }

            if (attemptNumValidTriangulatedPoints > numValidTriangulatedPoints) {
                // a better solution containing more valid points has been found

                // keep better solution
                updateBestSolutionData(bestSolution, attemptSolution);
                numValidTriangulatedPoints = attemptNumValidTriangulatedPoints;
            }
        }

        if (!skip) {
            // obtain 3rd pair of possible cameras and their corresponding
            // triangulated points
            try {
                attemptNumValidTriangulatedPoints = computeCamerasAndTriangulation(rotation2, translation1,
                        intrinsics, correctedPoints, attemptSolution);
            } catch (final Exception e) {
                attemptNumValidTriangulatedPoints = 0;
            }

            if (attemptNumValidTriangulatedPoints >= numPoints) {
                // all points are valid, hence, we can set current pair of
                // cameras as the best result
                skip = true;
            }

            if (attemptNumValidTriangulatedPoints > numValidTriangulatedPoints) {
                // a better solution containing more valid points has been found

                // keep better solution
                updateBestSolutionData(bestSolution, attemptSolution);
                numValidTriangulatedPoints = attemptNumValidTriangulatedPoints;
            }
        }

        if (!skip) {
            // obtain 4th pair of possible cameras and their corresponding
            // triangulated points
            try {
                attemptNumValidTriangulatedPoints = computeCamerasAndTriangulation(rotation2, translation2,
                        intrinsics, correctedPoints, attemptSolution);
            } catch (final Exception e) {
                attemptNumValidTriangulatedPoints = 0;
            }

            if (attemptNumValidTriangulatedPoints > numValidTriangulatedPoints) {
                // a better solution containing more valid points has been found

                // keep better solution
                updateBestSolutionData(bestSolution, attemptSolution);
                numValidTriangulatedPoints = attemptNumValidTriangulatedPoints;
            }
        }

        if (numValidTriangulatedPoints == 0) {
            throw new InitialCamerasEstimationFailedException("no valid points found");
        }

        return numValidTriangulatedPoints;
    }

    /**
     * Generates the initial pair of cameras using the essential matrix.
     *
     * @throws InitialCamerasEstimationFailedException if estimation of cameras fails for some reason, typically
     *                                                 due to numerical instabilities.
     */
    @Override
    void generateInitialCameras() throws InitialCamerasEstimationFailedException {
        generateInitialMetricCamerasFromEssentialMatrix(fundamentalMatrix, leftIntrinsic, rightIntrinsic,
                getLeftPoints(), getRightPoints(), getCorrectorType(), estimatedLeftCamera, estimatedRightCamera,
                getTriangulatedPoints(), getValidTriangulatedPoints());
    }

    /**
     * Updates data for best solution found so far.
     *
     * @param best    instance where the best found cameras and points will be stored. Triangulated points
     *                and valid triangulated points are null if such data doesn't need to be kept.
     * @param attempt estimated cameras and points to be copied into the best solution. Triangulated points
     *                and valid triangulated points are null if nothing needs to be copied.
     * @throws InitialCamerasEstimationFailedException if something fails.
     */
    private static void updateBestSolutionData(final Solution best, final Solution attempt)
            throws InitialCamerasEstimationFailedException {
        final var leftCamera = best.leftCamera();
        final var rightCamera = best.rightCamera();
        final var triangulatedPoints = best.triangulatedPoints();
        final var validTriangulatedPoints = best.validTriangulatedPoints();
        final var attemptLeftCamera = attempt.leftCamera();
        final var attemptRightCamera = attempt.rightCamera();
        final var attemptTriangulatedPoints = attempt.triangulatedPoints();
        final var attemptValidTriangulatedPoints = attempt.validTriangulatedPoints();

        try {
            leftCamera.setInternalMatrix(attemptLeftCamera.getInternalMatrix());
            rightCamera.setInternalMatrix(attemptRightCamera.getInternalMatrix());
            if (triangulatedPoints != null && attemptTriangulatedPoints != null) {
                triangulatedPoints.clear();
                triangulatedPoints.addAll(attemptTriangulatedPoints);
            }
            if (validTriangulatedPoints != null && attemptValidTriangulatedPoints != null) {
                validTriangulatedPoints.clear();
                validTriangulatedPoints.or(attemptValidTriangulatedPoints);
            }
        } catch (final WrongSizeException e) {
            throw new InitialCamerasEstimationFailedException(e);
        }
    }

    /**
     * Computes a pair of cameras for provided rotation and translation
     * using provided intrinsic parameters.
     * This method also triangulates proved matched 2D points and determines
     * how many of them lie in front of both estimated cameras.
     *
     * @param rotation    rotation between estimated left and right cameras.
     * @param translation translation between estimated left and right cameras.
     * @param intrinsics  intrinsic parameters to set on estimated left and right cameras.
     * @param matchedPoints points on left view matched with points on right view, so they can be triangulated
     *                    using estimated cameras. Both lists of points must have the same size.
     * @param target      instance where estimated cameras will be stored, along with triangulated 3D points
     *                    (null if triangulated points don't need to be kept) and the indicator of which
     *                    triangulated 3D points are considered valid because they lie in front of both
     *                    cameras (null if such data doesn't need to be kept).
     * @return number of valid triangulated points which lie in front of the two
     * estimated cameras.
     * @throws WrongSizeException            never occurs.
     * @throws CameraException               if any of the estimated cameras become
     *                                       numerically unstable.
     * @throws LockedException               never occurs.
     * @throws NotReadyException             never occurs.
     * @throws Point3DTriangulationException if points cannot be triangulated
     *                                       because of numerical instabilities.
     */
    private static int computeCamerasAndTriangulation(
            final Rotation3D rotation, final Point2D translation, final IntrinsicsPair intrinsics,
            final PointsPair matchedPoints, final Solution target) throws WrongSizeException, CameraException,
            LockedException, NotReadyException, Point3DTriangulationException {
        final var leftIntrinsic = intrinsics.left();
        final var rightIntrinsic = intrinsics.right();
        final var leftPoints = matchedPoints.left();
        final var rightPoints = matchedPoints.right();
        final var estimatedLeftCamera = target.leftCamera();
        final var estimatedRightCamera = target.rightCamera();
        final var triangulatedPoints = target.triangulatedPoints();
        final var validTriangulatedPoints = target.validTriangulatedPoints();

        if (triangulatedPoints != null) {
            triangulatedPoints.clear();
        }
        if (validTriangulatedPoints != null) {
            validTriangulatedPoints.clear();
        }
        var numValidTriangulatedPoints = 0;

        final var leftIntrinsicMatrix = leftIntrinsic.getInternalMatrix();
        final var rightIntrinsicMatrix = rightIntrinsic.getInternalMatrix();

        final var rotationMatrix = rotation.asInhomogeneousMatrix();

        // 1st camera

        // set camera as a canonical matrix
        final var tmp = Matrix.identity(PinholeCamera.PINHOLE_CAMERA_MATRIX_ROWS,
                PinholeCamera.PINHOLE_CAMERA_MATRIX_COLS);

        // add intrinsic parameters
        leftIntrinsicMatrix.multiply(tmp);

        // set internal matrix, normalize and fix camera sign
        estimatedLeftCamera.setInternalMatrix(leftIntrinsicMatrix);
        estimatedLeftCamera.normalize();
        estimatedLeftCamera.fixCameraSign();

        // 2nd camera

        // set left 3x3 minor containing rotation
        tmp.setSubmatrix(0, 0, 2, 2, rotationMatrix);

        // set last column containing translation
        translation.normalize();
        tmp.setElementAt(0, CAMERA_TRANSLATION_COLUMN, translation.getHomX());
        tmp.setElementAt(1, CAMERA_TRANSLATION_COLUMN, translation.getHomY());
        tmp.setElementAt(2, CAMERA_TRANSLATION_COLUMN, translation.getHomW());

        // add intrinsic parameters
        rightIntrinsicMatrix.multiply(tmp);

        // set internal matrix, normalize and fix camera sign
        estimatedRightCamera.setInternalMatrix(rightIntrinsicMatrix);
        estimatedRightCamera.normalize();
        estimatedRightCamera.fixCameraSign();

        // set cameras on triangulator
        final var triangulator = SinglePoint3DTriangulator.create();

        final var numPoints = leftPoints.size();
        Point2D leftPoint;
        Point2D rightPoint;
        final var points = new ArrayList<Point2D>();
        final var cameras = new ArrayList<PinholeCamera>();
        Point3D triangulatedPoint;
        boolean frontLeft;
        boolean frontRight;
        for (var i = 0; i < numPoints; i++) {
            leftPoint = leftPoints.get(i);
            rightPoint = rightPoints.get(i);

            points.clear();
            points.add(leftPoint);
            points.add(rightPoint);

            cameras.clear();
            cameras.add(estimatedLeftCamera);
            cameras.add(estimatedRightCamera);

            triangulator.setPointsAndCameras(points, cameras);
            triangulatedPoint = triangulator.triangulate();
            if (triangulatedPoints != null) {
                triangulatedPoints.add(triangulatedPoint);
            }

            // check that triangulated point is in front of both cameras
            frontLeft = estimatedLeftCamera.isPointInFrontOfCamera(triangulatedPoint);
            frontRight = estimatedRightCamera.isPointInFrontOfCamera(triangulatedPoint);

            if (frontLeft && frontRight) {
                // point is valid because it is in front of both cameras
                if (validTriangulatedPoints != null) {
                    validTriangulatedPoints.set(i);
                }
                numValidTriangulatedPoints++;
            } else {
                // point is not valid
                if (validTriangulatedPoints != null) {
                    validTriangulatedPoints.clear(i);
                }
            }
        }

        return numValidTriangulatedPoints;
    }

    /**
     * Intrinsic parameters of the left and right cameras.
     *
     * @param left  intrinsic parameters of the left camera.
     * @param right intrinsic parameters of the right camera.
     */
    private record IntrinsicsPair(PinholeCameraIntrinsicParameters left, PinholeCameraIntrinsicParameters right) {
    }

    /**
     * Points on the left view matched with points on the right view.
     *
     * @param left  points on left view.
     * @param right points on right view.
     */
    private record PointsPair(List<Point2D> left, List<Point2D> right) {
    }

    /**
     * Estimated cameras along with the triangulated points they produce.
     *
     * @param leftCamera              left camera.
     * @param rightCamera             right camera.
     * @param triangulatedPoints      triangulated 3D points or null if they don't need to be kept.
     * @param validTriangulatedPoints indicates which triangulated points are valid or null if such data
     *                                doesn't need to be kept.
     */
    private record Solution(PinholeCamera leftCamera, PinholeCamera rightCamera, List<Point3D> triangulatedPoints,
                            BitSet validTriangulatedPoints) {
    }
}
