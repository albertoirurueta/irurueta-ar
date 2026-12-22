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

import com.irurueta.ar.epipolar.CorrectorType;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests for {@link BasePairedViewsSparseReconstructorConfiguration}.
 */
class BasePairedViewsSparseReconstructorConfigurationTest {

    /**
     * Value assigned to double properties.
     */
    private static final double NEW_VALUE = 0.5;

    /**
     * Checks the default values of the properties declared by the class.
     */
    @Test
    void constructor_whenCalled_setsPairedCamerasDefaultValues() {
        final var configuration = createConfiguration();

        assertEquals(BasePairedViewsSparseReconstructorConfiguration.DEFAULT_PAIRED_CAMERAS_ESTIMATOR_METHOD,
                configuration.getPairedCamerasEstimatorMethod());
        assertEquals(BasePairedViewsSparseReconstructorConfiguration.DEFAULT_PAIRED_CAMERAS_ASPECT_RATIO,
                configuration.getPairedCamerasAspectRatio(), 0.0);
        assertEquals(BasePairedViewsSparseReconstructorConfiguration.DEFAULT_PAIRED_CAMERAS_PRINCIPAL_POINT_X,
                configuration.getPrincipalPointX(), 0.0);
        assertEquals(BasePairedViewsSparseReconstructorConfiguration.DEFAULT_PAIRED_CAMERAS_PRINCIPAL_POINT_Y,
                configuration.getPrincipalPointY(), 0.0);
        assertEquals(BasePairedViewsSparseReconstructorConfiguration.DEFAULT_PAIRED_CAMERAS_CORRECTOR_TYPE,
                configuration.getPairedCamerasCorrectorType());
        assertEquals(
                BasePairedViewsSparseReconstructorConfiguration.DEFAULT_PAIRED_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                configuration.getPairedCamerasMarkValidTriangulatedPoints());
        assertEquals(BasePairedViewsSparseReconstructorConfiguration.DEFAULT_KNOWN_INTRINSIC_PARAMETERS,
                configuration.areIntrinsicParametersKnown());
    }

    /**
     * Checks that every setter declared by the class returns the configuration to allow chaining.
     */
    @Test
    void setters_whenCalled_returnSameInstance() {
        final var configuration = createConfiguration();

        assertSame(
                configuration,
                configuration.setPairedCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX));
        assertSame(configuration, configuration.setPairedCamerasAspectRatio(NEW_VALUE));
        assertSame(configuration, configuration.setPrincipalPointX(NEW_VALUE));
        assertSame(configuration, configuration.setPrincipalPointY(NEW_VALUE));
        assertSame(configuration, configuration.setPairedCamerasCorrectorType(CorrectorType.GOLD_STANDARD));
        assertSame(configuration, configuration.setPairedCamerasMarkValidTriangulatedPoints(true));
        assertSame(configuration, configuration.setIntrinsicParametersKnown(true));
    }

    /**
     * Creates a configuration running the real methods of the abstract class.
     *
     * @return a new configuration.
     */
    private static BasePairedViewsSparseReconstructorConfiguration createConfiguration() {
        return mock(BasePairedViewsSparseReconstructorConfiguration.class,
                withSettings().useConstructor().defaultAnswer(CALLS_REAL_METHODS));
    }
}
