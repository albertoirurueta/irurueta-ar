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

import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;

import java.io.Serial;
import java.io.Serializable;
import java.util.List;
import java.util.Objects;
import java.util.Set;

/**
 * Contains configuration of a bundle adjustment of cameras and 3D points.
 */
public final class BundleAdjusterConfiguration implements Serializable, Copyable<BundleAdjusterConfiguration> {

    /**
     * Default value of maximum number of iterations of an adjustment.
     */
    public static final int DEFAULT_MAX_ITERATIONS = 100;

    /**
     * Default value of the tolerance on the reduced chi square used to decide convergence. A change smaller than
     * {@code max(tolerance, tolerance * chiSquare)} is not significant.
     */
    public static final double DEFAULT_CONVERGENCE_TOLERANCE = 1e-9;

    /**
     * Default value of whether quality scores of samples are used to weigh them.
     */
    public static final boolean DEFAULT_QUALITY_SCORES_USED = false;

    /**
     * Default value of how intrinsic parameters of cameras are treated.
     */
    public static final BundleAdjusterIntrinsicsMode DEFAULT_INTRINSICS_MODE = BundleAdjusterIntrinsicsMode.FIXED;

    /**
     * Default value of whether skewness is refined along with the other intrinsic parameters.
     */
    public static final boolean DEFAULT_SKEWNESS_REFINED = false;

    /**
     * Default value of whether outlier samples are left out of the adjustment.
     */
    public static final boolean DEFAULT_OUTLIERS_IGNORED = false;

    /**
     * Default value of factor determining how large the error of a sample must be to consider it an outlier.
     */
    public static final double DEFAULT_OUTLIER_FACTOR = 14.0;

    /**
     * Default value of maximum number of times the adjustment is repeated to leave outliers out.
     */
    public static final int DEFAULT_MAX_OUTLIER_REPETITIONS = 10;

    /**
     * Default value of whether covariances of cameras and points are computed and kept.
     */
    public static final boolean DEFAULT_COVARIANCES_KEPT = false;

    /**
     * Serialization version. It is the value computed for earlier builds, whose data must still be readable.
     */
    @Serial
    private static final long serialVersionUID = 6332780052689405287L;

    /**
     * Maximum number of iterations of an adjustment.
     */
    private int maxIterations = DEFAULT_MAX_ITERATIONS;

    /**
     * Tolerance on the reduced chi square used to decide convergence: absolute, in squared pixels, while the reduced
     * chi square is below 1, and relative to it above.
     */
    private double convergenceTolerance = DEFAULT_CONVERGENCE_TOLERANCE;

    /**
     * Whether quality scores of samples are used to weigh them.
     */
    private boolean qualityScoresUsed = DEFAULT_QUALITY_SCORES_USED;

    /**
     * How intrinsic parameters of cameras are treated.
     */
    private BundleAdjusterIntrinsicsMode intrinsicsMode = DEFAULT_INTRINSICS_MODE;

    /**
     * Whether skewness is refined along with the other intrinsic parameters.
     */
    private boolean skewnessRefined = DEFAULT_SKEWNESS_REFINED;

    /**
     * Initial intrinsic parameters, only used in {@link BundleAdjusterIntrinsicsMode#SHARED} mode.
     */
    private PinholeCameraIntrinsicParameters initialIntrinsics;

    /**
     * Whether outlier samples are left out of the adjustment.
     */
    private boolean outliersIgnored = DEFAULT_OUTLIERS_IGNORED;

    /**
     * Factor determining how large the error of a sample must be to consider it an outlier.
     */
    private double outlierFactor = DEFAULT_OUTLIER_FACTOR;

    /**
     * Maximum number of times the adjustment is repeated to leave outliers out.
     */
    private int maxOutlierRepetitions = DEFAULT_MAX_OUTLIER_REPETITIONS;

    /**
     * Whether covariances of cameras and points are computed and kept.
     */
    private boolean covariancesKept = DEFAULT_COVARIANCES_KEPT;

    /**
     * Ids of the views whose cameras are held during the adjustment.
     */
    private Set<Integer> heldViewIds = Set.of();

    /**
     * Positions in the input of the points held during the adjustment.
     */
    private Set<Integer> heldPoints = Set.of();

    /**
     * Ids of the points whose joint covariance is requested from the adjustment.
     */
    private List<String> jointCovariancePointIds = List.of();

    /**
     * Creates a configuration with default values.
     */
    public BundleAdjusterConfiguration() {
    }

    /**
     * Creates a configuration copying every option of another one, as done by
     * {@link #copyFrom(BundleAdjusterConfiguration)}.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    public BundleAdjusterConfiguration(final BundleAdjusterConfiguration other) {
        copyState(other);
    }

    /**
     * Creates a configuration with default values.
     *
     * @return configuration instance.
     */
    public static BundleAdjusterConfiguration make() {
        return new BundleAdjusterConfiguration();
    }

    /**
     * Creates a deep copy of this configuration having every option with the same value.
     * <p>
     * Changing either instance does not affect the other one. Initial intrinsic parameters are copied, while the
     * unmodifiable sets of held views and points and the list of requested ids are shared.
     *
     * @return a new configuration with the same options.
     */
    @Override
    public BundleAdjusterConfiguration copy() {
        return new BundleAdjusterConfiguration(this);
    }

    /**
     * Copies every option of provided configuration into this instance, replacing its whole state.
     * <p>
     * Initial intrinsic parameters are replaced by a copy of those of the other configuration, while its
     * unmodifiable sets of held views and points and its list of requested ids are shared.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    @Override
    public void copyFrom(final BundleAdjusterConfiguration other) {
        copyState(other);
    }

    /**
     * Copies every option of this instance into provided configuration, as done by
     * {@link #copyFrom(BundleAdjusterConfiguration)}.
     *
     * @param result configuration to copy into.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    @Override
    public void copyTo(final BundleAdjusterConfiguration result) {
        result.copyFrom(this);
    }

    /**
     * Gets maximum number of iterations of an adjustment.
     *
     * @return maximum number of iterations of an adjustment.
     */
    public int getMaxIterations() {
        return maxIterations;
    }

    /**
     * Sets maximum number of iterations of an adjustment.
     * Must be 1 or greater.
     *
     * @param maxIterations maximum number of iterations of an adjustment.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is less than 1.
     */
    public BundleAdjusterConfiguration setMaxIterations(final int maxIterations) {
        if (maxIterations < 1) {
            throw new IllegalArgumentException("maxIterations must be 1 or greater");
        }
        this.maxIterations = maxIterations;
        return this;
    }

    /**
     * Gets tolerance on the reduced chi square used to decide convergence: absolute, in squared pixels, while the
     * reduced chi square is below 1, and relative to it above.
     *
     * @return tolerance on the reduced chi square used to decide convergence.
     */
    public double getConvergenceTolerance() {
        return convergenceTolerance;
    }

    /**
     * Sets tolerance on the reduced chi square used to decide convergence: absolute, in squared pixels, while the
     * reduced chi square is below 1, and relative to it above.
     * Must be greater than 0.
     *
     * @param convergenceTolerance tolerance on the reduced chi square used to decide convergence.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is not greater than 0.
     */
    public BundleAdjusterConfiguration setConvergenceTolerance(final double convergenceTolerance) {
        if (!(convergenceTolerance > 0.0)) {
            throw new IllegalArgumentException("convergenceTolerance must be greater than 0");
        }
        this.convergenceTolerance = convergenceTolerance;
        return this;
    }

    /**
     * Gets whether quality scores of samples are used to weigh them.
     *
     * @return whether quality scores of samples are used to weigh them.
     */
    public boolean isQualityScoresUsed() {
        return qualityScoresUsed;
    }

    /**
     * Sets whether quality scores of samples are used to weigh them.
     *
     * @param qualityScoresUsed whether quality scores of samples are used to weigh them.
     * @return this instance so that methods can be easily chained.
     */
    public BundleAdjusterConfiguration setQualityScoresUsed(final boolean qualityScoresUsed) {
        this.qualityScoresUsed = qualityScoresUsed;
        return this;
    }

    /**
     * Gets how intrinsic parameters of cameras are treated.
     *
     * @return how intrinsic parameters of cameras are treated.
     */
    public BundleAdjusterIntrinsicsMode getIntrinsicsMode() {
        return intrinsicsMode;
    }

    /**
     * Sets how intrinsic parameters of cameras are treated.
     * Must not be {@code null}.
     *
     * @param intrinsicsMode how intrinsic parameters of cameras are treated.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is {@code null}.
     */
    public BundleAdjusterConfiguration setIntrinsicsMode(final BundleAdjusterIntrinsicsMode intrinsicsMode) {
        if (intrinsicsMode == null) {
            throw new IllegalArgumentException("intrinsicsMode must not be null");
        }
        this.intrinsicsMode = intrinsicsMode;
        return this;
    }

    /**
     * Gets whether skewness is refined along with the other intrinsic parameters.
     *
     * @return whether skewness is refined along with the other intrinsic parameters.
     */
    public boolean isSkewnessRefined() {
        return skewnessRefined;
    }

    /**
     * Sets whether skewness is refined along with the other intrinsic parameters.
     *
     * @param skewnessRefined whether skewness is refined along with the other intrinsic parameters.
     * @return this instance so that methods can be easily chained.
     */
    public BundleAdjusterConfiguration setSkewnessRefined(final boolean skewnessRefined) {
        this.skewnessRefined = skewnessRefined;
        return this;
    }

    /**
     * Gets initial intrinsic parameters, only used in {@link BundleAdjusterIntrinsicsMode#SHARED} mode.
     *
     * @return initial intrinsic parameters, only used in {@link BundleAdjusterIntrinsicsMode#SHARED} mode, or
     * {@code null} if not set.
     */
    public PinholeCameraIntrinsicParameters getInitialIntrinsics() {
        return initialIntrinsics;
    }

    /**
     * Sets initial intrinsic parameters, only used in {@link BundleAdjusterIntrinsicsMode#SHARED} mode.
     * It can be {@code null}. The instance is kept by reference.
     *
     * @param initialIntrinsics initial intrinsic parameters, only used in {@link
     * BundleAdjusterIntrinsicsMode#SHARED} mode.
     * @return this instance so that methods can be easily chained.
     */
    public BundleAdjusterConfiguration setInitialIntrinsics(final PinholeCameraIntrinsicParameters initialIntrinsics) {
        this.initialIntrinsics = initialIntrinsics;
        return this;
    }

    /**
     * Gets whether outlier samples are left out of the adjustment.
     *
     * @return whether outlier samples are left out of the adjustment.
     */
    public boolean isOutliersIgnored() {
        return outliersIgnored;
    }

    /**
     * Sets whether outlier samples are left out of the adjustment.
     *
     * @param outliersIgnored whether outlier samples are left out of the adjustment.
     * @return this instance so that methods can be easily chained.
     */
    public BundleAdjusterConfiguration setOutliersIgnored(final boolean outliersIgnored) {
        this.outliersIgnored = outliersIgnored;
        return this;
    }

    /**
     * Gets factor determining how large the error of a sample must be to consider it an outlier.
     *
     * @return factor determining how large the error of a sample must be to consider it an outlier.
     */
    public double getOutlierFactor() {
        return outlierFactor;
    }

    /**
     * Sets factor determining how large the error of a sample must be to consider it an outlier.
     * Must be greater than 0.
     *
     * @param outlierFactor factor determining how large the error of a sample must be to consider it an
     * outlier.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is not greater than 0.
     */
    public BundleAdjusterConfiguration setOutlierFactor(final double outlierFactor) {
        if (!(outlierFactor > 0.0)) {
            throw new IllegalArgumentException("outlierFactor must be greater than 0");
        }
        this.outlierFactor = outlierFactor;
        return this;
    }

    /**
     * Gets maximum number of times the adjustment is repeated to leave outliers out.
     *
     * @return maximum number of times the adjustment is repeated to leave outliers out.
     */
    public int getMaxOutlierRepetitions() {
        return maxOutlierRepetitions;
    }

    /**
     * Sets maximum number of times the adjustment is repeated to leave outliers out.
     * Must be 1 or greater.
     *
     * @param maxOutlierRepetitions maximum number of times the adjustment is repeated to leave outliers out.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if it is less than 1.
     */
    public BundleAdjusterConfiguration setMaxOutlierRepetitions(final int maxOutlierRepetitions) {
        if (maxOutlierRepetitions < 1) {
            throw new IllegalArgumentException("maxOutlierRepetitions must be 1 or greater");
        }
        this.maxOutlierRepetitions = maxOutlierRepetitions;
        return this;
    }

    /**
     * Gets whether covariances of cameras and points are computed and kept.
     *
     * @return whether covariances of cameras and points are computed and kept.
     */
    public boolean isCovariancesKept() {
        return covariancesKept;
    }

    /**
     * Sets whether covariances of cameras and points are computed and kept.
     *
     * @param covariancesKept whether covariances of cameras and points are computed and kept.
     * @return this instance so that methods can be easily chained.
     */
    public BundleAdjusterConfiguration setCovariancesKept(final boolean covariancesKept) {
        this.covariancesKept = covariancesKept;
        return this;
    }

    /**
     * Gets ids of the views whose cameras are held during the adjustment.
     *
     * @return unmodifiable set with ids of the views whose cameras are held during the adjustment, empty by
     * default.
     */
    public Set<Integer> getHeldViewIds() {
        return heldViewIds;
    }

    /**
     * Sets ids of the views whose cameras are held during the adjustment.
     * The set is copied, and must not be {@code null} nor contain {@code null} elements.
     *
     * @param heldViewIds ids of the views whose cameras are held during the adjustment.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if the set is {@code null} or contains a {@code null} element.
     */
    public BundleAdjusterConfiguration setHeldViewIds(final Set<Integer> heldViewIds) {
        if (heldViewIds == null || heldViewIds.stream().anyMatch(Objects::isNull)) {
            throw new IllegalArgumentException("heldViewIds must not be null nor contain null elements");
        }
        this.heldViewIds = Set.copyOf(heldViewIds);
        return this;
    }

    /**
     * Gets positions in the input of the points held during the adjustment.
     *
     * @return unmodifiable set with positions in the input of the points held during the adjustment, empty by
     * default.
     */
    public Set<Integer> getHeldPoints() {
        return heldPoints;
    }

    /**
     * Sets positions in the input of the points held during the adjustment.
     * The set is copied, and must not be {@code null} nor contain {@code null} or negative elements.
     *
     * @param heldPoints positions in the input of the points held during the adjustment.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if the set is {@code null} or contains a {@code null} or negative
     * element.
     */
    public BundleAdjusterConfiguration setHeldPoints(final Set<Integer> heldPoints) {
        if (heldPoints == null || heldPoints.stream().anyMatch(position -> position == null || position < 0)) {
            throw new IllegalArgumentException("heldPoints must not be null nor contain null or negative elements");
        }
        this.heldPoints = Set.copyOf(heldPoints);
        return this;
    }

    /**
     * Gets ids of the points whose joint covariance is requested from the adjustment.
     *
     * @return unmodifiable list with ids of the points whose joint covariance is requested, in the order requested and
     * with its repetitions, empty by default.
     */
    public List<String> getJointCovariancePointIds() {
        return jointCovariancePointIds;
    }

    /**
     * Sets ids of the points whose joint covariance is requested from the adjustment.
     * The list is copied, and must not be {@code null} nor contain {@code null} elements. Its order is kept and ids can
     * be repeated. An empty list requests nothing.
     * <p>
     * Covariances of cameras and points do not need to be kept (see {@link #setCovariancesKept(boolean)}) for the joint
     * covariance to be computed. Reconstructors ignore this option in the adjustments they run; use their
     * {@link BaseSparseReconstructor#getPointsJointCovariance(List)} method instead.
     *
     * @param jointCovariancePointIds ids of the points whose joint covariance is requested.
     * @return this instance so that methods can be easily chained.
     * @throws IllegalArgumentException if the list is {@code null} or contains a {@code null} element.
     */
    public BundleAdjusterConfiguration setJointCovariancePointIds(final List<String> jointCovariancePointIds) {
        if (jointCovariancePointIds == null || jointCovariancePointIds.stream().anyMatch(Objects::isNull)) {
            throw new IllegalArgumentException("jointCovariancePointIds must not be null nor contain null elements");
        }
        this.jointCovariancePointIds = List.copyOf(jointCovariancePointIds);
        return this;
    }

    /**
     * Copies every option of provided configuration into this instance. Copying a configuration into itself has no
     * effect.
     *
     * @param other configuration to copy from.
     * @throws NullPointerException if the provided configuration is {@code null}.
     */
    private void copyState(final BundleAdjusterConfiguration other) {
        if (other == this) {
            return;
        }
        // the nested copy is built before any field is assigned, so that a failure leaves this instance unmodified
        final var initialIntrinsicsCopy = other.initialIntrinsics != null ? other.initialIntrinsics.copy() : null;

        maxIterations = other.maxIterations;
        convergenceTolerance = other.convergenceTolerance;
        qualityScoresUsed = other.qualityScoresUsed;
        intrinsicsMode = other.intrinsicsMode;
        skewnessRefined = other.skewnessRefined;
        initialIntrinsics = initialIntrinsicsCopy;
        outliersIgnored = other.outliersIgnored;
        outlierFactor = other.outlierFactor;
        maxOutlierRepetitions = other.maxOutlierRepetitions;
        covariancesKept = other.covariancesKept;
        // held sets and requested ids are unmodifiable, so they can be shared
        heldViewIds = other.heldViewIds;
        heldPoints = other.heldPoints;
        jointCovariancePointIds = other.jointCovariancePointIds;
    }
}
