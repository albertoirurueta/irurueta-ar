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

import com.irurueta.ar.SerializationHelper;
import com.irurueta.geometry.Copyable;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Tests for {@link BundleAdjusterConfiguration}.
 */
class BundleAdjusterConfigurationTest {

    /**
     * Value assigned to the skewness of the initial intrinsics.
     */
    private static final double SKEWNESS = 0.5;

    /**
     * Value assigned to the principal point of the initial intrinsics.
     */
    private static final double PRINCIPAL_POINT = 320.0;

    /**
     * Value assigned to the maximum number of iterations.
     */
    private static final int NEW_MAX_ITERATIONS = 50;

    /**
     * Value assigned to the convergence tolerance.
     */
    private static final double NEW_CONVERGENCE_TOLERANCE = 1e-6;

    /**
     * Value assigned to the outlier factor.
     */
    private static final double NEW_OUTLIER_FACTOR = 5.0;

    /**
     * Value assigned to the maximum number of outlier repetitions.
     */
    private static final int NEW_MAX_OUTLIER_REPETITIONS = 3;

    /**
     * Value assigned to the focal length of the initial intrinsics.
     */
    private static final double FOCAL_LENGTH = 800.0;

    /**
     * First id of a held view.
     */
    private static final int FIRST_VIEW_ID = 3;

    /**
     * Second id of a held view.
     */
    private static final int SECOND_VIEW_ID = 7;

    /**
     * Position of a held point.
     */
    private static final int FIRST_POINT = 0;

    /**
     * Position of another held point.
     */
    private static final int SECOND_POINT = 5;

    /**
     * Id of a point whose joint covariance is requested.
     */
    private static final String FIRST_POINT_ID = "first";

    /**
     * Id of another point whose joint covariance is requested.
     */
    private static final String SECOND_POINT_ID = "second";

    /**
     * Requested ids, not sorted and with a repetition.
     */
    private static final List<String> REQUESTED_POINT_IDS =
            List.of(SECOND_POINT_ID, FIRST_POINT_ID, SECOND_POINT_ID);

    /**
     * Expected default: max iterations.
     */
    private static final int EXPECTED_MAX_ITERATIONS = 100;

    /**
     * Expected default: convergence tolerance.
     */
    private static final double EXPECTED_CONVERGENCE_TOLERANCE = 1e-9;

    /**
     * Expected default: outlier factor.
     */
    private static final double EXPECTED_OUTLIER_FACTOR = 14.0;

    /**
     * Expected default: max outlier repetitions.
     */
    private static final int EXPECTED_MAX_OUTLIER_REPETITIONS = 10;

    /**
     * A new configuration has the default values.
     */
    @Test
    void constructor_whenCalled_setsDefaultValues() {
        final var configuration = new BundleAdjusterConfiguration();

        assertEquals(EXPECTED_MAX_ITERATIONS, configuration.getMaxIterations());
        assertEquals(EXPECTED_CONVERGENCE_TOLERANCE, configuration.getConvergenceTolerance(), 0.0);
        assertFalse(configuration.isQualityScoresUsed());
        assertEquals(BundleAdjusterIntrinsicsMode.FIXED, configuration.getIntrinsicsMode());
        assertFalse(configuration.isSkewnessRefined());
        assertNull(configuration.getInitialIntrinsics());
        assertFalse(configuration.isOutliersIgnored());
        assertEquals(EXPECTED_OUTLIER_FACTOR, configuration.getOutlierFactor(), 0.0);
        assertEquals(EXPECTED_MAX_OUTLIER_REPETITIONS, configuration.getMaxOutlierRepetitions());
        assertFalse(configuration.isCovariancesKept());
        assertTrue(configuration.getHeldViewIds().isEmpty());
        assertTrue(configuration.getHeldPoints().isEmpty());
        assertTrue(configuration.getJointCovariancePointIds().isEmpty());
    }

    /**
     * The factory method creates a configuration with default values.
     */
    @Test
    void make_whenCalled_createsConfiguration() {
        final var configuration = BundleAdjusterConfiguration.make();

        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_ITERATIONS, configuration.getMaxIterations());
    }

    /**
     * The copy of a configuration with non default values has every option with the same value.
     */
    @Test
    void copy_whenOptionsAreSet_copiesEveryOption() {
        final var intrinsics = new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, 0.0, 0.0, 0.0);
        final var configuration = newNonDefaultConfiguration().setInitialIntrinsics(intrinsics);

        final var copy = configuration.copy();

        assertNotSame(configuration, copy);
        assertEquals(NEW_MAX_ITERATIONS, copy.getMaxIterations());
        assertEquals(NEW_CONVERGENCE_TOLERANCE, copy.getConvergenceTolerance(), 0.0);
        assertTrue(copy.isQualityScoresUsed());
        assertEquals(BundleAdjusterIntrinsicsMode.PER_VIEW, copy.getIntrinsicsMode());
        assertTrue(copy.isSkewnessRefined());
        assertNotSame(intrinsics, copy.getInitialIntrinsics());
        assertIntrinsicsEquals(intrinsics, copy.getInitialIntrinsics());
        assertTrue(copy.isOutliersIgnored());
        assertEquals(NEW_OUTLIER_FACTOR, copy.getOutlierFactor(), 0.0);
        assertEquals(NEW_MAX_OUTLIER_REPETITIONS, copy.getMaxOutlierRepetitions());
        assertTrue(copy.isCovariancesKept());
        assertEquals(Set.of(FIRST_VIEW_ID, SECOND_VIEW_ID), copy.getHeldViewIds());
        assertEquals(Set.of(FIRST_POINT, SECOND_POINT), copy.getHeldPoints());
        assertEquals(REQUESTED_POINT_IDS, copy.getJointCovariancePointIds());
    }

    /**
     * Changing the options of a copy does not change the original configuration.
     */
    @Test
    void copy_whenCopyIsModified_keepsOriginalOptions() {
        final var configuration = newNonDefaultConfiguration();
        final var copy = configuration.copy();

        copy.setMaxIterations(BundleAdjusterConfiguration.DEFAULT_MAX_ITERATIONS)
                .setHeldViewIds(Set.of())
                .setHeldPoints(Set.of())
                .setJointCovariancePointIds(List.of());

        assertEquals(NEW_MAX_ITERATIONS, configuration.getMaxIterations());
        assertEquals(Set.of(FIRST_VIEW_ID, SECOND_VIEW_ID), configuration.getHeldViewIds());
        assertEquals(Set.of(FIRST_POINT, SECOND_POINT), configuration.getHeldPoints());
        assertEquals(REQUESTED_POINT_IDS, configuration.getJointCovariancePointIds());
    }

    /**
     * A configuration is copyable.
     */
    @Test
    void constructor_whenCalled_isCopyable() {
        assertInstanceOf(Copyable.class, new BundleAdjusterConfiguration());
    }

    /**
     * The copy constructor creates a configuration having every option with the same value.
     */
    @Test
    void constructor_whenCopy_copiesEveryOption() {
        final var configuration = newNonDefaultConfiguration().setInitialIntrinsics(newIntrinsics());

        final var copy = new BundleAdjusterConfiguration(configuration);

        assertOptionsEquals(configuration, copy);
        assertNotSame(configuration.getInitialIntrinsics(), copy.getInitialIntrinsics());
    }

    /**
     * The copy constructor keeps unset initial intrinsics unset.
     */
    @Test
    void constructor_whenCopyWithoutIntrinsics_keepsNullIntrinsics() {
        final var copy = new BundleAdjusterConfiguration(new BundleAdjusterConfiguration());

        assertNull(copy.getInitialIntrinsics());
    }

    /**
     * The copy constructor rejects {@code null}.
     */
    @Test
    void constructor_whenCopyOfNull_throwsException() {
        assertThrows(NullPointerException.class, () -> new BundleAdjusterConfiguration(null));
    }

    /**
     * Changing the intrinsic parameters of a copy does not change those of the original configuration.
     */
    @Test
    void copy_whenCopyIntrinsicsAreModified_keepsOriginalIntrinsics() {
        final var configuration = new BundleAdjusterConfiguration().setInitialIntrinsics(newIntrinsics());
        final var copy = configuration.copy();

        copy.getInitialIntrinsics().setSkewness(0.0);

        assertEquals(SKEWNESS, configuration.getInitialIntrinsics().getSkewness(), 0.0);
    }

    /**
     * Copying from another configuration replaces every option and the intrinsic parameters instance.
     */
    @Test
    void copyFrom_whenOtherHasOptions_replacesWholeState() {
        final var other = newNonDefaultConfiguration().setInitialIntrinsics(newIntrinsics());
        final var previous = new PinholeCameraIntrinsicParameters();
        final var configuration = new BundleAdjusterConfiguration().setInitialIntrinsics(previous);

        configuration.copyFrom(other);

        assertOptionsEquals(other, configuration);
        assertNotSame(other.getInitialIntrinsics(), configuration.getInitialIntrinsics());
        assertNotSame(previous, configuration.getInitialIntrinsics());
        assertEquals(0.0, previous.getSkewness(), 0.0);
    }

    /**
     * Copying from a configuration with default values removes the previous intrinsic parameters.
     */
    @Test
    void copyFrom_whenOtherHasNoIntrinsics_removesIntrinsics() {
        final var configuration = new BundleAdjusterConfiguration().setInitialIntrinsics(newIntrinsics());

        configuration.copyFrom(new BundleAdjusterConfiguration());

        assertNull(configuration.getInitialIntrinsics());
    }

    /**
     * Copying a configuration into itself keeps its state.
     */
    @Test
    void copyFrom_whenSelf_keepsState() {
        final var intrinsics = newIntrinsics();
        final var configuration = newNonDefaultConfiguration().setInitialIntrinsics(intrinsics);

        configuration.copyFrom(configuration);

        assertSame(intrinsics, configuration.getInitialIntrinsics());
        assertEquals(NEW_MAX_ITERATIONS, configuration.getMaxIterations());
    }

    /**
     * Copying from {@code null} is rejected.
     */
    @Test
    void copyFrom_whenNull_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(NullPointerException.class, () -> configuration.copyFrom(null));
    }

    /**
     * Copying into another configuration replaces its whole state.
     */
    @Test
    void copyTo_whenResultProvided_copiesEveryOption() {
        final var configuration = newNonDefaultConfiguration().setInitialIntrinsics(newIntrinsics());
        final var result = new BundleAdjusterConfiguration();

        configuration.copyTo(result);

        assertOptionsEquals(configuration, result);
        assertNotSame(configuration.getInitialIntrinsics(), result.getInitialIntrinsics());
    }

    /**
     * Copying into {@code null} is rejected.
     */
    @Test
    void copyTo_whenNull_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(NullPointerException.class, () -> configuration.copyTo(null));
    }

    /**
     * The setter stores a valid value and returns the same instance.
     */
    @Test
    void setMaxIterations_whenValid_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setMaxIterations(NEW_MAX_ITERATIONS);

        assertSame(configuration, result);
        assertEquals(NEW_MAX_ITERATIONS, configuration.getMaxIterations());
    }

    /**
     * The setter stores a valid value and returns the same instance.
     */
    @Test
    void setConvergenceTolerance_whenValid_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setConvergenceTolerance(NEW_CONVERGENCE_TOLERANCE);

        assertSame(configuration, result);
        assertEquals(NEW_CONVERGENCE_TOLERANCE, configuration.getConvergenceTolerance(), 0.0);
    }

    /**
     * The setter enables the flag and returns the same instance.
     */
    @Test
    void setQualityScoresUsed_whenTrue_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setQualityScoresUsed(true);

        assertSame(configuration, result);
        assertTrue(configuration.isQualityScoresUsed());
    }

    /**
     * The setter stores a valid value and returns the same instance.
     */
    @Test
    void setIntrinsicsMode_whenValid_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW);

        assertSame(configuration, result);
        assertEquals(BundleAdjusterIntrinsicsMode.PER_VIEW, configuration.getIntrinsicsMode());
    }

    /**
     * The setter enables the flag and returns the same instance.
     */
    @Test
    void setSkewnessRefined_whenTrue_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setSkewnessRefined(true);

        assertSame(configuration, result);
        assertTrue(configuration.isSkewnessRefined());
    }

    /**
     * The setter enables the flag and returns the same instance.
     */
    @Test
    void setOutliersIgnored_whenTrue_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setOutliersIgnored(true);

        assertSame(configuration, result);
        assertTrue(configuration.isOutliersIgnored());
    }

    /**
     * The setter stores a valid value and returns the same instance.
     */
    @Test
    void setOutlierFactor_whenValid_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setOutlierFactor(NEW_OUTLIER_FACTOR);

        assertSame(configuration, result);
        assertEquals(NEW_OUTLIER_FACTOR, configuration.getOutlierFactor(), 0.0);
    }

    /**
     * The setter stores a valid value and returns the same instance.
     */
    @Test
    void setMaxOutlierRepetitions_whenValid_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setMaxOutlierRepetitions(NEW_MAX_OUTLIER_REPETITIONS);

        assertSame(configuration, result);
        assertEquals(NEW_MAX_OUTLIER_REPETITIONS, configuration.getMaxOutlierRepetitions());
    }

    /**
     * The setter enables the flag and returns the same instance.
     */
    @Test
    void setCovariancesKept_whenTrue_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setCovariancesKept(true);

        assertSame(configuration, result);
        assertTrue(configuration.isCovariancesKept());
    }

    /**
     * The setter stores the initial intrinsics and returns the same instance.
     */
    @Test
    void setInitialIntrinsics_whenValid_setsValue() {
        final var configuration = new BundleAdjusterConfiguration();

        final var intrinsics = new PinholeCameraIntrinsicParameters();
        final var result = configuration.setInitialIntrinsics(intrinsics);

        assertSame(configuration, result);
        assertSame(intrinsics, configuration.getInitialIntrinsics());
    }

    /**
     * A {@code null} value removes the initial intrinsics.
     */
    @Test
    void setInitialIntrinsics_whenNull_removesValue() {
        final var configuration = new BundleAdjusterConfiguration();

        configuration.setInitialIntrinsics(new PinholeCameraIntrinsicParameters());

        configuration.setInitialIntrinsics(null);

        assertNull(configuration.getInitialIntrinsics());
    }

    /**
     * The setter rejects zero and keeps the previous value.
     */
    @Test
    void setMaxIterations_whenZero_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setMaxIterations(0));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_ITERATIONS, configuration.getMaxIterations());
    }

    /**
     * The setter rejects a negative value and keeps the previous value.
     */
    @Test
    void setMaxIterations_whenNegative_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setMaxIterations(-1));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_ITERATIONS, configuration.getMaxIterations());
    }

    /**
     * The setter rejects zero and keeps the previous value.
     */
    @Test
    void setConvergenceTolerance_whenZero_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setConvergenceTolerance(0.0));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_CONVERGENCE_TOLERANCE,
                configuration.getConvergenceTolerance(), 0.0);
    }

    /**
     * The setter rejects a negative value and keeps the previous value.
     */
    @Test
    void setConvergenceTolerance_whenNegative_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setConvergenceTolerance(-1.0));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_CONVERGENCE_TOLERANCE,
                configuration.getConvergenceTolerance(), 0.0);
    }

    /**
     * The setter rejects NaN and keeps the previous value.
     */
    @Test
    void setConvergenceTolerance_whenNotANumber_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setConvergenceTolerance(Double.NaN));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_CONVERGENCE_TOLERANCE,
                configuration.getConvergenceTolerance(), 0.0);
    }

    /**
     * The setter rejects {@code null} and keeps the previous value.
     */
    @Test
    void setIntrinsicsMode_whenNull_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setIntrinsicsMode(null));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_INTRINSICS_MODE, configuration.getIntrinsicsMode());
    }

    /**
     * The setter rejects zero and keeps the previous value.
     */
    @Test
    void setOutlierFactor_whenZero_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setOutlierFactor(0.0));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_OUTLIER_FACTOR, configuration.getOutlierFactor(), 0.0);
    }

    /**
     * The setter rejects a negative value and keeps the previous value.
     */
    @Test
    void setOutlierFactor_whenNegative_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setOutlierFactor(-1.0));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_OUTLIER_FACTOR, configuration.getOutlierFactor(), 0.0);
    }

    /**
     * The setter rejects NaN and keeps the previous value.
     */
    @Test
    void setOutlierFactor_whenNotANumber_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setOutlierFactor(Double.NaN));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_OUTLIER_FACTOR, configuration.getOutlierFactor(), 0.0);
    }

    /**
     * The setter rejects zero and keeps the previous value.
     */
    @Test
    void setMaxOutlierRepetitions_whenZero_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setMaxOutlierRepetitions(0));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_OUTLIER_REPETITIONS,
                configuration.getMaxOutlierRepetitions());
    }

    /**
     * The setter rejects a negative value and keeps the previous value.
     */
    @Test
    void setMaxOutlierRepetitions_whenNegative_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setMaxOutlierRepetitions(-1));
        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_OUTLIER_REPETITIONS,
                configuration.getMaxOutlierRepetitions());
    }

    /**
     * The setter copies the set, so that later changes have no effect.
     */
    @Test
    void setHeldViewIds_whenSetChanges_keepsCopy() {
        final var configuration = new BundleAdjusterConfiguration();

        final var values = new HashSet<Integer>();
        values.add(FIRST_VIEW_ID);
        final var result = configuration.setHeldViewIds(values);

        values.add(SECOND_VIEW_ID);

        assertSame(configuration, result);
        assertEquals(Set.of(FIRST_VIEW_ID), configuration.getHeldViewIds());
    }

    /**
     * The returned set cannot be modified.
     */
    @Test
    void getHeldViewIds_whenModified_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        configuration.setHeldViewIds(new HashSet<>(Set.of(FIRST_VIEW_ID)));
        final var values = configuration.getHeldViewIds();

        assertThrows(UnsupportedOperationException.class, () -> values.add(SECOND_VIEW_ID));
    }

    /**
     * The setter rejects a {@code null} set and keeps the previous value.
     */
    @Test
    void setHeldViewIds_whenNull_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setHeldViewIds(null));
        assertTrue(configuration.getHeldViewIds().isEmpty());
    }

    /**
     * The setter rejects a set with a {@code null} element and keeps the previous value.
     */
    @Test
    void setHeldViewIds_whenNullElement_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setHeldViewIds(Collections.singleton(null)));
        assertTrue(configuration.getHeldViewIds().isEmpty());
    }

    /**
     * The setter copies the set, so that later changes have no effect.
     */
    @Test
    void setHeldPoints_whenSetChanges_keepsCopy() {
        final var configuration = new BundleAdjusterConfiguration();

        final var values = new HashSet<Integer>();
        values.add(FIRST_POINT);
        final var result = configuration.setHeldPoints(values);

        values.add(SECOND_POINT);

        assertSame(configuration, result);
        assertEquals(Set.of(FIRST_POINT), configuration.getHeldPoints());
    }

    /**
     * The returned set cannot be modified.
     */
    @Test
    void getHeldPoints_whenModified_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        configuration.setHeldPoints(new HashSet<>(Set.of(FIRST_POINT)));
        final var values = configuration.getHeldPoints();

        assertThrows(UnsupportedOperationException.class, () -> values.add(SECOND_POINT));
    }

    /**
     * The setter rejects a {@code null} set and keeps the previous value.
     */
    @Test
    void setHeldPoints_whenNull_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setHeldPoints(null));
        assertTrue(configuration.getHeldPoints().isEmpty());
    }

    /**
     * The setter rejects a set with a {@code null} element and keeps the previous value.
     */
    @Test
    void setHeldPoints_whenNullElement_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setHeldPoints(Collections.singleton(null)));
        assertTrue(configuration.getHeldPoints().isEmpty());
    }

    /**
     * The setter rejects a negative position and keeps the previous value.
     */
    @Test
    void setHeldPoints_whenNegativeElement_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        assertThrows(IllegalArgumentException.class, () -> configuration.setHeldPoints(Set.of(-1)));
        assertTrue(configuration.getHeldPoints().isEmpty());
    }

    /**
     * The setter stores the ids, keeping their order and repetitions, and returns the same instance.
     */
    @Test
    void setJointCovariancePointIds_whenValid_keepsOrderAndRepetitions() {
        final var configuration = new BundleAdjusterConfiguration();

        final var result = configuration.setJointCovariancePointIds(REQUESTED_POINT_IDS);

        assertSame(configuration, result);
        assertEquals(REQUESTED_POINT_IDS, configuration.getJointCovariancePointIds());
    }

    /**
     * An empty list removes a previous request.
     */
    @Test
    void setJointCovariancePointIds_whenEmpty_requestsNothing() {
        final var configuration = new BundleAdjusterConfiguration()
                .setJointCovariancePointIds(REQUESTED_POINT_IDS);

        configuration.setJointCovariancePointIds(List.of());

        assertTrue(configuration.getJointCovariancePointIds().isEmpty());
    }

    /**
     * The setter copies the list, so that later changes have no effect.
     */
    @Test
    void setJointCovariancePointIds_whenListChanges_keepsCopy() {
        final var configuration = new BundleAdjusterConfiguration();

        final var values = new ArrayList<String>();
        values.add(FIRST_POINT_ID);
        configuration.setJointCovariancePointIds(values);

        values.add(SECOND_POINT_ID);

        assertEquals(List.of(FIRST_POINT_ID), configuration.getJointCovariancePointIds());
    }

    /**
     * The returned list cannot be modified.
     */
    @Test
    void getJointCovariancePointIds_whenModified_throwsException() {
        final var configuration = new BundleAdjusterConfiguration();

        configuration.setJointCovariancePointIds(new ArrayList<>(List.of(FIRST_POINT_ID)));
        final var values = configuration.getJointCovariancePointIds();

        assertThrows(UnsupportedOperationException.class, () -> values.add(SECOND_POINT_ID));
    }

    /**
     * The setter rejects a {@code null} list and keeps the previous value.
     */
    @Test
    void setJointCovariancePointIds_whenNull_throwsException() {
        final var configuration = new BundleAdjusterConfiguration()
                .setJointCovariancePointIds(REQUESTED_POINT_IDS);

        assertThrows(IllegalArgumentException.class, () -> configuration.setJointCovariancePointIds(null));
        assertEquals(REQUESTED_POINT_IDS, configuration.getJointCovariancePointIds());
    }

    /**
     * The setter rejects a list with a {@code null} id and keeps the previous value.
     */
    @Test
    void setJointCovariancePointIds_whenNullElement_throwsException() {
        final var configuration = new BundleAdjusterConfiguration()
                .setJointCovariancePointIds(REQUESTED_POINT_IDS);
        final var values = Collections.<String>singletonList(null);

        assertThrows(IllegalArgumentException.class, () -> configuration.setJointCovariancePointIds(values));
        assertEquals(REQUESTED_POINT_IDS, configuration.getJointCovariancePointIds());
    }

    /**
     * A serialized configuration keeps all its values.
     *
     * @throws IOException            if serialization fails.
     * @throws ClassNotFoundException if a class is not found.
     */
    @Test
    void serialize_whenDeserialized_keepsValues() throws IOException, ClassNotFoundException {
        final var configuration = new BundleAdjusterConfiguration();

        final var intrinsics = new PinholeCameraIntrinsicParameters();
        intrinsics.setHorizontalFocalLength(FOCAL_LENGTH);
        configuration.setMaxIterations(NEW_MAX_ITERATIONS)
                .setConvergenceTolerance(NEW_CONVERGENCE_TOLERANCE)
                .setQualityScoresUsed(true)
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.SHARED)
                .setSkewnessRefined(true)
                .setInitialIntrinsics(intrinsics)
                .setOutliersIgnored(true)
                .setOutlierFactor(NEW_OUTLIER_FACTOR)
                .setMaxOutlierRepetitions(NEW_MAX_OUTLIER_REPETITIONS)
                .setCovariancesKept(true)
                .setHeldViewIds(Set.of(FIRST_VIEW_ID, SECOND_VIEW_ID))
                .setHeldPoints(Set.of(FIRST_POINT, SECOND_POINT))
                .setJointCovariancePointIds(REQUESTED_POINT_IDS);

        final var bytes = SerializationHelper.serialize(configuration);
        final var result = SerializationHelper.<BundleAdjusterConfiguration>deserialize(bytes);

        assertEquals(configuration.getMaxIterations(), result.getMaxIterations());
        assertEquals(configuration.getConvergenceTolerance(),
                result.getConvergenceTolerance(), 0.0);
        assertEquals(configuration.isQualityScoresUsed(), result.isQualityScoresUsed());
        assertEquals(configuration.getIntrinsicsMode(), result.getIntrinsicsMode());
        assertEquals(configuration.isSkewnessRefined(), result.isSkewnessRefined());
        assertEquals(FOCAL_LENGTH, result.getInitialIntrinsics().getHorizontalFocalLength(), 0.0);
        assertEquals(configuration.isOutliersIgnored(), result.isOutliersIgnored());
        assertEquals(configuration.getOutlierFactor(),
                result.getOutlierFactor(), 0.0);
        assertEquals(configuration.getMaxOutlierRepetitions(), result.getMaxOutlierRepetitions());
        assertEquals(configuration.isCovariancesKept(), result.isCovariancesKept());
        assertEquals(configuration.getHeldViewIds(), result.getHeldViewIds());
        assertEquals(configuration.getHeldPoints(), result.getHeldPoints());
        assertEquals(configuration.getJointCovariancePointIds(), result.getJointCovariancePointIds());
    }

    /**
     * Creates a configuration where every option except initial intrinsics differs from its default value.
     *
     * @return a new configuration.
     */
    private static BundleAdjusterConfiguration newNonDefaultConfiguration() {
        return new BundleAdjusterConfiguration()
                .setMaxIterations(NEW_MAX_ITERATIONS)
                .setConvergenceTolerance(NEW_CONVERGENCE_TOLERANCE)
                .setQualityScoresUsed(true)
                .setIntrinsicsMode(BundleAdjusterIntrinsicsMode.PER_VIEW)
                .setSkewnessRefined(true)
                .setOutliersIgnored(true)
                .setOutlierFactor(NEW_OUTLIER_FACTOR)
                .setMaxOutlierRepetitions(NEW_MAX_OUTLIER_REPETITIONS)
                .setCovariancesKept(true)
                .setHeldViewIds(Set.of(FIRST_VIEW_ID, SECOND_VIEW_ID))
                .setHeldPoints(Set.of(FIRST_POINT, SECOND_POINT))
                .setJointCovariancePointIds(REQUESTED_POINT_IDS);
    }

    /**
     * Creates intrinsic parameters with non default values.
     *
     * @return new intrinsic parameters.
     */
    private static PinholeCameraIntrinsicParameters newIntrinsics() {
        return new PinholeCameraIntrinsicParameters(FOCAL_LENGTH, FOCAL_LENGTH, PRINCIPAL_POINT, PRINCIPAL_POINT,
                SKEWNESS);
    }

    /**
     * Checks that two sets of intrinsic parameters have the same values.
     *
     * @param expected expected intrinsic parameters.
     * @param actual   actual intrinsic parameters.
     */
    private static void assertIntrinsicsEquals(final PinholeCameraIntrinsicParameters expected,
                                               final PinholeCameraIntrinsicParameters actual) {
        assertEquals(expected.getHorizontalFocalLength(), actual.getHorizontalFocalLength(), 0.0);
        assertEquals(expected.getVerticalFocalLength(), actual.getVerticalFocalLength(), 0.0);
        assertEquals(expected.getHorizontalPrincipalPoint(), actual.getHorizontalPrincipalPoint(), 0.0);
        assertEquals(expected.getVerticalPrincipalPoint(), actual.getVerticalPrincipalPoint(), 0.0);
        assertEquals(expected.getSkewness(), actual.getSkewness(), 0.0);
    }

    /**
     * Checks that two configurations have the same options.
     *
     * @param expected expected configuration.
     * @param actual   actual configuration.
     */
    private static void assertOptionsEquals(final BundleAdjusterConfiguration expected,
                                            final BundleAdjusterConfiguration actual) {
        assertEquals(expected.getMaxIterations(), actual.getMaxIterations());
        assertEquals(expected.getConvergenceTolerance(), actual.getConvergenceTolerance(), 0.0);
        assertEquals(expected.isQualityScoresUsed(), actual.isQualityScoresUsed());
        assertEquals(expected.getIntrinsicsMode(), actual.getIntrinsicsMode());
        assertEquals(expected.isSkewnessRefined(), actual.isSkewnessRefined());
        assertIntrinsicsEquals(expected.getInitialIntrinsics(), actual.getInitialIntrinsics());
        assertEquals(expected.isOutliersIgnored(), actual.isOutliersIgnored());
        assertEquals(expected.getOutlierFactor(), actual.getOutlierFactor(), 0.0);
        assertEquals(expected.getMaxOutlierRepetitions(), actual.getMaxOutlierRepetitions());
        assertEquals(expected.isCovariancesKept(), actual.isCovariancesKept());
        assertEquals(expected.getHeldViewIds(), actual.getHeldViewIds());
        assertEquals(expected.getHeldPoints(), actual.getHeldPoints());
        assertEquals(expected.getJointCovariancePointIds(), actual.getJointCovariancePointIds());
    }
}
