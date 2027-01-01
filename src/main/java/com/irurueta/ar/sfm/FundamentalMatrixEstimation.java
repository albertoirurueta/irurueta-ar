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

import com.irurueta.ar.calibration.estimators.ImageOfAbsoluteConicEstimatorException;
import com.irurueta.ar.calibration.estimators.LMSEImageOfAbsoluteConicEstimator;
import com.irurueta.ar.epipolar.estimators.EightPointsFundamentalMatrixEstimator;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorException;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixEstimatorMethod;
import com.irurueta.ar.epipolar.estimators.FundamentalMatrixRobustEstimator;
import com.irurueta.ar.epipolar.estimators.LMedSFundamentalMatrixRobustEstimator;
import com.irurueta.ar.epipolar.estimators.MSACFundamentalMatrixRobustEstimator;
import com.irurueta.ar.epipolar.estimators.PROMedSFundamentalMatrixRobustEstimator;
import com.irurueta.ar.epipolar.estimators.PROSACFundamentalMatrixRobustEstimator;
import com.irurueta.ar.epipolar.estimators.RANSACFundamentalMatrixRobustEstimator;
import com.irurueta.ar.epipolar.estimators.SevenPointsFundamentalMatrixEstimator;
import com.irurueta.geometry.InvalidPinholeCameraIntrinsicParametersException;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import com.irurueta.geometry.Point2D;
import com.irurueta.geometry.Transformation2D;
import com.irurueta.geometry.estimators.LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.LockedException;
import com.irurueta.geometry.estimators.MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.NotReadyException;
import com.irurueta.geometry.estimators.PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.PointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.ProjectiveTransformation2DRobustEstimator;
import com.irurueta.geometry.estimators.RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator;
import com.irurueta.numerical.robust.InliersData;
import com.irurueta.numerical.robust.RobustEstimatorException;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/**
 * Estimates the fundamental matrix relating two views from their matched samples, either for a general scene or
 * for a planar one.
 * This class gathers the code that is common to all sparse re-constructors, which only differ on how the pair of
 * samples of each match is selected, and on where the result is stored.
 */
final class FundamentalMatrixEstimation {
    /**
     * Number of samples that a match must have when the pair of views is the only one it refers to.
     */
    private static final int NUMBER_OF_VIEWS = 2;

    /**
     * Constructor.
     */
    private FundamentalMatrixEstimation() {
    }

    /**
     * Indicates whether the principal point must be taken into account when estimating the fundamental matrix of an
     * initial pair of views.
     *
     * @param method method used to estimate the initial cameras.
     * @return true if the principal point is used, false otherwise.
     */
    static boolean isPrincipalPointUsed(final InitialCamerasEstimatorMethod method) {
        return method == InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC
                || method == InitialCamerasEstimatorMethod.DUAL_ABSOLUTE_QUADRIC_AND_ESSENTIAL_MATRIX;
    }

    /**
     * Indicates whether there are enough samples to estimate a fundamental matrix.
     *
     * @param configuration configuration indicating the type of scenes and estimation methods.
     * @param samples       samples to check.
     * @return true if there are enough samples, false otherwise.
     */
    static boolean hasEnoughSamples(final CommonReconstructorConfiguration<?> configuration,
                                    final List<Sample2D> samples) {
        return hasEnoughSamplesOrMatches(configuration, samples != null ? samples.size() : 0);
    }

    /**
     * Indicates whether there are enough matches to estimate a fundamental matrix.
     *
     * @param configuration configuration indicating the type of scenes and estimation methods.
     * @param matches       matches to check.
     * @return true if there are enough matches, false otherwise.
     */
    static boolean hasEnoughMatches(final CommonReconstructorConfiguration<?> configuration,
                                    final List<MatchedSamples> matches) {
        return hasEnoughSamplesOrMatches(configuration, matches != null ? matches.size() : 0);
    }

    /**
     * Indicates whether there are enough matches or samples to estimate a fundamental matrix.
     *
     * @param configuration configuration indicating the type of scenes and estimation methods.
     * @param count         number of matches or samples.
     * @return true if there are enough matches or samples, false otherwise.
     */
    static boolean hasEnoughSamplesOrMatches(final CommonReconstructorConfiguration<?> configuration,
                                             final int count) {
        if (configuration.isGeneralSceneAllowed()) {
            if (configuration.getNonRobustFundamentalMatrixEstimatorMethod()
                    == FundamentalMatrixEstimatorMethod.EIGHT_POINTS_ALGORITHM) {
                return count >= EightPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS;
            } else if (configuration.getNonRobustFundamentalMatrixEstimatorMethod()
                    == FundamentalMatrixEstimatorMethod.SEVEN_POINTS_ALGORITHM) {
                return count >= SevenPointsFundamentalMatrixEstimator.MIN_REQUIRED_POINTS;
            }
        } else if (configuration.isPlanarSceneAllowed()) {
            return count >= ProjectiveTransformation2DRobustEstimator.MINIMUM_SIZE;
        }
        return false;
    }

    /**
     * Gets the reason to reject a view for which there are not enough samples or matches.
     * <p>
     * When the configuration allows neither general nor planar scenes, no number of samples or matches is enough, so
     * that the problem is not their number.
     *
     * @param configuration configuration indicating the type of scenes.
     * @param shortage      reason to be used when a type of scene is allowed.
     * @return the given reason, or {@link ReconstructionFailureReason#FUNDAMENTAL_MATRIX_ESTIMATION_FAILED} if no type
     * of scene is allowed.
     */
    static ReconstructionFailureReason getShortageReason(final CommonReconstructorConfiguration<?> configuration,
                                                         final ReconstructionFailureReason shortage) {
        return configuration.isGeneralSceneAllowed() || configuration.isPlanarSceneAllowed()
                ? shortage : ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED;
    }

    /**
     * Gathers the samples and points of the matches between two views, where each match can refer to any number of
     * views.
     *
     * @param matches         matches to be gathered.
     * @param viewId1         id of first view.
     * @param viewId2         id of second view.
     * @param principalPointX horizontal principal point to be subtracted from points.
     * @param principalPointY vertical principal point to be subtracted from points.
     * @return gathered data, or null if the matches are null or any of them cannot be used.
     */
    static Input collect(final List<MatchedSamples> matches, final int viewId1, final int viewId2,
                         final double principalPointX, final double principalPointY) {
        return collect(matches, principalPointX, principalPointY, match -> {
            final var samples = match.getSamples();
            if (samples.length < BaseSparseReconstructor.MIN_NUMBER_OF_VIEWS) {
                return null;
            }

            final var viewIds = match.getViewIds();
            final var pos1 = getPositionForViewId(viewIds, viewId1);
            if (pos1 < 0) {
                return null;
            }

            final var pos2 = getPositionForViewId(viewIds, viewId2);
            if (pos2 < 0) {
                return null;
            }

            return new Sample2D[]{samples[pos1], samples[pos2]};
        });
    }

    /**
     * Gathers the samples and points of the matches, using provided selector to pick the pair of samples of each
     * match.
     *
     * @param matches         matches to be gathered.
     * @param principalPointX horizontal principal point to be subtracted from points.
     * @param principalPointY vertical principal point to be subtracted from points.
     * @param selector        selects the pair of samples of each match.
     * @return gathered data, or null if the matches are null or any of them cannot be used.
     */
    private static Input collect(final List<MatchedSamples> matches, final double principalPointX,
                                 final double principalPointY, final PairSelector selector) {
        if (matches == null) {
            return null;
        }

        final var input = new Input(matches.size());
        var i = 0;
        for (final var match : matches) {
            final var pair = selector.select(match);
            if (pair == null) {
                return null;
            }

            final var leftSample = pair[0];
            final var rightSample = pair[1];
            final var p1 = leftSample.getPoint();
            final var p2 = rightSample.getPoint();

            input.leftSamples.add(leftSample);
            input.rightSamples.add(rightSample);

            final var leftPoint = Point2D.create();
            leftPoint.setInhomogeneousCoordinates(p1.getInhomX() - principalPointX,
                    p1.getInhomY() - principalPointY);
            input.leftPoints.add(leftPoint);

            final var rightPoint = Point2D.create();
            rightPoint.setInhomogeneousCoordinates(p2.getInhomX() - principalPointX,
                    p2.getInhomY() - principalPointY);
            input.rightPoints.add(rightPoint);

            input.qualityScores[i] = match.getQualityScore();
            i++;
        }

        return input;
    }

    /**
     * Gathers the samples and points of the matches where each one refers to exactly two views.
     *
     * @param matches         matches to be gathered.
     * @param principalPointX horizontal principal point to be subtracted from points.
     * @param principalPointY vertical principal point to be subtracted from points.
     * @return gathered data, or null if the matches are null or any of them cannot be used.
     */
    static Input collectPairs(final List<MatchedSamples> matches, final double principalPointX,
                              final double principalPointY) {
        return collect(matches, principalPointX, principalPointY, match -> {
            final var samples = match.getSamples();
            if (samples.length != NUMBER_OF_VIEWS) {
                return null;
            }
            return new Sample2D[]{samples[0], samples[1]};
        });
    }

    /**
     * Estimates fundamental matrix when 3D points lay in a general non-degenerate 3D configuration.
     *
     * @param configuration configuration containing the estimation settings.
     * @param input         gathered samples and points.
     * @param viewId1       id of first view being related by estimated fundamental matrix.
     * @param viewId2       id of second view being related by estimated fundamental matrix.
     * @return outcome holding the estimated fundamental matrix, or failing with the exception raised by the estimation.
     */
    static StepOutcome<EstimatedFundamentalMatrix> estimateGeneral(
            final CommonReconstructorConfiguration<?> configuration, final Input input, final int viewId1,
            final int viewId2) {
        try {
            final var qualityScores = input.qualityScores;
            final var estimator = FundamentalMatrixRobustEstimator.create(input.leftPoints, input.rightPoints,
                    qualityScores, configuration.getRobustFundamentalMatrixEstimatorMethod());
            estimator.setNonRobustFundamentalMatrixEstimatorMethod(
                    configuration.getNonRobustFundamentalMatrixEstimatorMethod());
            estimator.setResultRefined(configuration.isFundamentalMatrixRefined());
            estimator.setCovarianceKept(configuration.isFundamentalMatrixCovarianceKept());
            estimator.setConfidence(configuration.getFundamentalMatrixConfidence());
            estimator.setMaxIterations(configuration.getFundamentalMatrixMaxIterations());
            estimator.setSeed(configuration.getSeed());

            switch (configuration.getRobustFundamentalMatrixEstimatorMethod()) {
                case LMEDS -> ((LMedSFundamentalMatrixRobustEstimator) estimator)
                        .setStopThreshold(configuration.getFundamentalMatrixThreshold());
                case MSAC -> ((MSACFundamentalMatrixRobustEstimator) estimator)
                        .setThreshold(configuration.getFundamentalMatrixThreshold());
                case PROMEDS -> ((PROMedSFundamentalMatrixRobustEstimator) estimator)
                        .setStopThreshold(configuration.getFundamentalMatrixThreshold());
                case PROSAC -> {
                    final var prosacEstimator = (PROSACFundamentalMatrixRobustEstimator) estimator;
                    prosacEstimator.setThreshold(configuration.getFundamentalMatrixThreshold());
                    prosacEstimator.setComputeAndKeepInliersEnabled(
                            configuration.getFundamentalMatrixComputeAndKeepInliers());
                    prosacEstimator.setComputeAndKeepResidualsEnabled(
                            configuration.getFundamentalMatrixComputeAndKeepResiduals());
                }
                case RANSAC -> {
                    final var ransacEstimator = (RANSACFundamentalMatrixRobustEstimator) estimator;
                    ransacEstimator.setThreshold(configuration.getFundamentalMatrixThreshold());
                    ransacEstimator.setComputeAndKeepInliersEnabled(
                            configuration.getFundamentalMatrixComputeAndKeepInliers());
                    ransacEstimator.setComputeAndKeepResidualsEnabled(
                            configuration.getFundamentalMatrixComputeAndKeepResiduals());
                }
                default -> {
                    // no additional settings are required
                }
            }

            final var fundamentalMatrix = estimator.estimate();

            final var result = new EstimatedFundamentalMatrix();
            result.setFundamentalMatrix(fundamentalMatrix);
            result.setViewId1(viewId1);
            result.setViewId2(viewId2);
            result.setCovariance(estimator.getCovariance());

            // determine quality score and inliers
            setQualityScoreAndInliers(result, estimator.getInliersData(), qualityScores);

            // store left/right samples
            result.setLeftSamples(input.leftSamples);
            result.setRightSamples(input.rightSamples);

            return StepOutcome.success(result);
        } catch (final LockedException | NotReadyException | RobustEstimatorException | RuntimeException e) {
            return StepOutcome.failure(ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED, e);
        }
    }

    /**
     * Estimates fundamental matrix when 3D points lay in a planar 3D scene.
     *
     * @param configuration configuration containing the estimation settings.
     * @param input         gathered samples and points.
     * @param viewId1       id of first view being related by estimated fundamental matrix.
     * @param viewId2       id of second view being related by estimated fundamental matrix.
     * @param intrinsics    supplies the known intrinsic parameters of first and second views as a 2 elements array,
     *                      where unknown parameters are null. It is invoked before the estimation, and its
     *                      exceptions are propagated.
     * @return outcome holding the estimated fundamental matrix, or failing with the exception raised by the estimation.
     */
    static StepOutcome<EstimatedFundamentalMatrix> estimatePlanar(
            final CommonReconstructorConfiguration<?> configuration, final Input input, final int viewId1,
            final int viewId2, final Supplier<PinholeCameraIntrinsicParameters[]> intrinsics) {
        // an exception of the supplier is not a failure of the estimation, so it is not caught
        final var knownIntrinsics = intrinsics.get();
        try {
            final var qualityScores = input.qualityScores;
            final var homographyEstimator = PointCorrespondenceProjectiveTransformation2DRobustEstimator.create(
                    configuration.getRobustPlanarHomographyEstimatorMethod());
            homographyEstimator.setResultRefined(configuration.isPlanarHomographyRefined());
            homographyEstimator.setCovarianceKept(configuration.isPlanarHomographyCovarianceKept());
            homographyEstimator.setConfidence(configuration.getPlanarHomographyConfidence());
            homographyEstimator.setMaxIterations(configuration.getPlanarHomographyMaxIterations());
            homographyEstimator.setSeed(configuration.getSeed());

            switch (configuration.getRobustPlanarHomographyEstimatorMethod()) {
                case LMEDS -> ((LMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                        .setStopThreshold(configuration.getPlanarHomographyThreshold());
                case MSAC -> ((MSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                        .setThreshold(configuration.getPlanarHomographyThreshold());
                case PROMEDS ->
                    ((PROMedSPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator)
                            .setStopThreshold(configuration.getPlanarHomographyThreshold());
                case PROSAC -> {
                    final var prosacHomographyEstimator =
                            (PROSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator;

                    prosacHomographyEstimator.setThreshold(configuration.getPlanarHomographyThreshold());
                    prosacHomographyEstimator.setComputeAndKeepInliersEnabled(
                            configuration.getPlanarHomographyComputeAndKeepInliers());
                    prosacHomographyEstimator.setComputeAndKeepResidualsEnabled(
                            configuration.getPlanarHomographyComputeAndKeepResiduals());
                }
                case RANSAC -> {
                    final var ransacHomographyEstimator =
                            (RANSACPointCorrespondenceProjectiveTransformation2DRobustEstimator) homographyEstimator;

                    ransacHomographyEstimator.setThreshold(configuration.getPlanarHomographyThreshold());
                    ransacHomographyEstimator.setComputeAndKeepInliersEnabled(
                            configuration.getPlanarHomographyComputeAndKeepInliers());
                    ransacHomographyEstimator.setComputeAndKeepResidualsEnabled(
                            configuration.getPlanarHomographyComputeAndKeepResiduals());
                }
                default -> {
                    // no additional settings are required
                }
            }

            final var fundamentalMatrixEstimator = new PlanarBestFundamentalMatrixEstimatorAndReconstructor();
            fundamentalMatrixEstimator.setHomographyEstimator(homographyEstimator);
            fundamentalMatrixEstimator.setLeftAndRightPoints(input.leftPoints, input.rightPoints);
            fundamentalMatrixEstimator.setQualityScores(qualityScores);

            var leftIntrinsic = knownIntrinsics[0];
            var rightIntrinsic = knownIntrinsics[1];
            if (leftIntrinsic == null && rightIntrinsic == null) {
                // estimate homography
                final var homography = homographyEstimator.estimate();

                // estimate intrinsic parameters using the Image of Absolute
                // Conic (IAC)
                final var homographies = new ArrayList<Transformation2D>();
                homographies.add(homography);

                final var iacEstimator = new LMSEImageOfAbsoluteConicEstimator(homographies);
                final var iac = iacEstimator.estimate();

                leftIntrinsic = rightIntrinsic = iac.getIntrinsicParameters();

            } else if (leftIntrinsic == null) {
                // && intrinsic2 != null
                leftIntrinsic = rightIntrinsic;
            } else if (rightIntrinsic == null) {
                // && intrinsic1 != null
                rightIntrinsic = leftIntrinsic;
            }
            fundamentalMatrixEstimator.setLeftIntrinsics(leftIntrinsic);
            fundamentalMatrixEstimator.setRightIntrinsics(rightIntrinsic);

            fundamentalMatrixEstimator.estimateAndReconstruct();

            final var fundamentalMatrix = fundamentalMatrixEstimator.getFundamentalMatrix();

            final var result = new EstimatedFundamentalMatrix();
            result.setFundamentalMatrix(fundamentalMatrix);
            result.setViewId1(viewId1);
            result.setViewId2(viewId2);

            // determine quality score and inliers
            setQualityScoreAndInliers(result, homographyEstimator.getInliersData(), qualityScores);

            // store left/right samples
            result.setLeftSamples(input.leftSamples);
            result.setRightSamples(input.rightSamples);

            return StepOutcome.success(result);
        } catch (final LockedException | InvalidPinholeCameraIntrinsicParametersException | NotReadyException
                | RobustEstimatorException | ImageOfAbsoluteConicEstimatorException
                | FundamentalMatrixEstimatorException | RuntimeException e) {
            return StepOutcome.failure(ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED, e);
        }
    }

    /**
     * Estimates a fundamental matrix, trying a general scene and then a planar one, as allowed by the configuration.
     * <p>
     * When both estimations fail, the cause is that of the general one, with that of the planar one as a suppressed
     * exception. If only one of them has a cause, that one is used.
     *
     * @param configuration configuration containing the estimation settings.
     * @param input         gathered samples and points, or null if they could not be gathered.
     * @param viewId1       id of first view being related by estimated fundamental matrix.
     * @param viewId2       id of second view being related by estimated fundamental matrix.
     * @param intrinsics    supplies the known intrinsic parameters used for a planar scene, as described in
     *                      {@link #estimatePlanar}. Its exceptions are propagated.
     * @return outcome holding the estimated fundamental matrix, or failing with
     * {@link ReconstructionFailureReason#INVALID_SAMPLES_OR_MATCHES} if there is no input, and with
     * {@link ReconstructionFailureReason#FUNDAMENTAL_MATRIX_ESTIMATION_FAILED} if the estimation fails.
     */
    static StepOutcome<EstimatedFundamentalMatrix> estimate(
            final CommonReconstructorConfiguration<?> configuration, final Input input, final int viewId1,
            final int viewId2, final Supplier<PinholeCameraIntrinsicParameters[]> intrinsics) {
        if (input == null) {
            return StepOutcome.failure(ReconstructionFailureReason.INVALID_SAMPLES_OR_MATCHES, null);
        }

        RuntimeException cause = null;
        if (configuration.isGeneralSceneAllowed()) {
            final var general = estimateGeneral(configuration, input, viewId1, viewId2);
            if (!general.isFailure()) {
                return general;
            }
            cause = general.cause();
        }
        if (configuration.isPlanarSceneAllowed()) {
            final var planar = estimatePlanar(configuration, input, viewId1, viewId2, intrinsics);
            if (!planar.isFailure()) {
                return planar;
            }
            if (cause == null) {
                cause = planar.cause();
            } else if (planar.cause() != null && planar.cause() != cause) {
                cause.addSuppressed(planar.cause());
            }
        }
        return StepOutcome.failure(ReconstructionFailureReason.FUNDAMENTAL_MATRIX_ESTIMATION_FAILED, cause);
    }

    /**
     * Gets position of a view id within provided array of view id's.
     *
     * @param viewIds array of view IDs where search is done.
     * @param viewId  view id to be searched.
     * @return position where view id is found or -1 if not found.
     */
    static int getPositionForViewId(final int[] viewIds, final int viewId) {
        final var length = viewIds.length;
        for (var i = 0; i < length; i++) {
            if (viewIds[i] == viewId) {
                return i;
            }
        }
        return -1;
    }

    /**
     * Sets quality score and inliers of an estimated fundamental matrix.
     *
     * @param result        estimated fundamental matrix to be updated.
     * @param inliersData   inliers data resulting from robust estimation. If null, nothing is updated.
     * @param qualityScores quality scores of each match.
     */
    private static void setQualityScoreAndInliers(
            final EstimatedFundamentalMatrix result, final InliersData inliersData,
            final double[] qualityScores) {
        if (inliersData != null) {
            final var numInliers = inliersData.getNumInliers();
            final var inliers = inliersData.getInliers();
            final var length = inliers.length();
            var fundamentalMatrixQualityScore = 0.0;
            for (var i = 0; i < length; i++) {
                if (inliers.get(i)) {
                    // inlier
                    fundamentalMatrixQualityScore += qualityScores[i] / numInliers;
                }
            }
            result.setQualityScore(fundamentalMatrixQualityScore);
            result.setInliers(inliers);
        }
    }

    /**
     * Left and right samples and points of the matches being used to estimate a fundamental matrix.
     */
    static final class Input {
        /**
         * Samples on the left view.
         */
        private final List<Sample2D> leftSamples;

        /**
         * Samples on the right view.
         */
        private final List<Sample2D> rightSamples;

        /**
         * Points on the left view, relative to the principal point.
         */
        private final List<Point2D> leftPoints;

        /**
         * Points on the right view, relative to the principal point.
         */
        private final List<Point2D> rightPoints;

        /**
         * Quality scores of each match.
         */
        private final double[] qualityScores;

        /**
         * Constructor.
         *
         * @param count number of matches.
         */
        private Input(final int count) {
            leftSamples = new ArrayList<>(count);
            rightSamples = new ArrayList<>(count);
            leftPoints = new ArrayList<>(count);
            rightPoints = new ArrayList<>(count);
            qualityScores = new double[count];
        }
    }

    /**
     * Selects the pair of samples of a match to be used to estimate a fundamental matrix.
     */
    @FunctionalInterface
    private interface PairSelector {
        /**
         * Selects the pair of samples of a match.
         *
         * @param match match containing the samples.
         * @return array containing the left and right samples, or null if the match cannot be used.
         */
        Sample2D[] select(MatchedSamples match);
    }
}
