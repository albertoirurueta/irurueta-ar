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

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

/**
 * Tests for {@link BaseTwoViewsSparseReconstructorConfiguration}.
 */
class BaseTwoViewsSparseReconstructorConfigurationTest {

    /**
     * Checks that the class, which adds no properties, keeps the inherited default values.
     */
    @Test
    void constructor_whenCalled_setsInheritedDefaultValues() {
        final var configuration = createConfiguration();

        assertEquals(BaseTwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ESTIMATOR_METHOD,
                configuration.getInitialCamerasEstimatorMethod());
        assertEquals(BaseTwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_ASPECT_RATIO,
                configuration.getInitialCamerasAspectRatio(), 0.0);
        assertEquals(BaseTwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_X,
                configuration.getPrincipalPointX(), 0.0);
        assertEquals(BaseTwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_PRINCIPAL_POINT_Y,
                configuration.getPrincipalPointY(), 0.0);
        assertEquals(BaseTwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_CORRECTOR_TYPE,
                configuration.getInitialCamerasCorrectorType());
        assertEquals(
                BaseTwoViewsSparseReconstructorConfiguration.DEFAULT_INITIAL_CAMERAS_MARK_VALID_TRIANGULATED_POINTS,
                configuration.getInitialCamerasMarkValidTriangulatedPoints());
        assertNull(configuration.getInitialIntrinsic1());
        assertNull(configuration.getInitialIntrinsic2());
    }

    /**
     * Checks that inherited setters return the two views configuration to allow chaining.
     */
    @Test
    void setters_whenCalled_returnSameInstance() {
        final var configuration = createConfiguration();

        assertSame(
                configuration,
                configuration.setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX));
        assertSame(configuration, configuration.setInitialIntrinsic1(null));
        assertSame(configuration, configuration.setSeed(null));
    }

    /**
     * Creates a configuration running the real methods of the abstract class.
     *
     * @return a new configuration.
     */
    private static BaseTwoViewsSparseReconstructorConfiguration createConfiguration() {
        return mock(BaseTwoViewsSparseReconstructorConfiguration.class,
                withSettings().useConstructor().defaultAnswer(CALLS_REAL_METHODS));
    }
}
