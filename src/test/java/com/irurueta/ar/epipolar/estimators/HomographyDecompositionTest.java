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
package com.irurueta.ar.epipolar.estimators;

import com.irurueta.geometry.EuclideanTransformation3D;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

    /**
     * Unit tests for {@link HomographyDecomposition}.
     */
class HomographyDecompositionTest {

    /**
     * Plane distance provided to the constructor.
     */
    private static final double PLANE_DISTANCE = 5.0;

    /**
     * Plane distance used with a wrong plane normal.
     */
    private static final double OTHER_PLANE_DISTANCE = 3.0;

    /**
     * Plane distance set by tests.
     */
    private static final double NEW_PLANE_DISTANCE = 10.0;

    /**
     * Checks the default values of an empty decomposition.
     */
    @Test
    void constructor_whenNoArguments_setsDefaultValues() {
        final var decomposition = new HomographyDecomposition();

        assertNull(decomposition.getTransformation());
        assertNull(decomposition.getPlaneNormal());
        assertEquals(0.0, decomposition.getPlaneDistance(), 0.0);
    }

    /**
     * Checks that the constructor keeps the provided values.
     */
    @Test
    void constructor_whenValidArguments_setsValues() {
        final var transformation = new EuclideanTransformation3D();
        final var planeNormal = new double[HomographyDecomposition.PLANE_NORMAL_LENGTH];
        final var decomposition = new HomographyDecomposition(transformation, planeNormal, PLANE_DISTANCE);

        assertSame(transformation, decomposition.getTransformation());
        assertSame(planeNormal, decomposition.getPlaneNormal());
        assertEquals(PLANE_DISTANCE, decomposition.getPlaneDistance(), 0.0);
    }

    /**
     * Checks that a plane normal of wrong length is rejected.
     */
    @Test
    void constructor_whenPlaneNormalHasWrongLength_throwsIllegalArgumentException() {
        final var transformation = new EuclideanTransformation3D();
        final var wrong = new double[1];

        assertThrows(IllegalArgumentException.class,
                () -> new HomographyDecomposition(transformation, wrong, OTHER_PLANE_DISTANCE));
    }

    /**
     * Checks that there is no transformation by default.
     */
    @Test
    void getTransformation_whenDefault_returnsNull() {
        final var decomposition = new HomographyDecomposition();

        assertNull(decomposition.getTransformation());
    }

    /**
     * Checks that the transformation can be set.
     */
    @Test
    void setTransformation_whenValid_updatesValue() {
        final var decomposition = new HomographyDecomposition();

        final var transformation = new EuclideanTransformation3D();
        decomposition.setTransformation(transformation);

        assertSame(decomposition.getTransformation(), transformation);
    }

    /**
     * Checks that there is no plane normal by default.
     */
    @Test
    void getPlaneNormal_whenDefault_returnsNull() {
        final var decomposition = new HomographyDecomposition();

        assertNull(decomposition.getPlaneNormal());
    }

    /**
     * Checks that the plane normal can be set.
     */
    @Test
    void setPlaneNormal_whenValid_updatesValue() {
        final var decomposition = new HomographyDecomposition();

        final var planeNormal = new double[HomographyDecomposition.PLANE_NORMAL_LENGTH];
        decomposition.setPlaneNormal(planeNormal);

        assertSame(planeNormal, decomposition.getPlaneNormal());
    }

    /**
     * Checks that a plane normal of wrong length is rejected.
     */
    @Test
    void setPlaneNormal_whenWrongLength_throwsIllegalArgumentException() {
        final var decomposition = new HomographyDecomposition();

        final var wrong = new double[1];

        assertThrows(IllegalArgumentException.class, () -> decomposition.setPlaneNormal(wrong));
    }

    /**
     * Checks the default plane distance.
     */
    @Test
    void getPlaneDistance_whenDefault_returnsZero() {
        final var decomposition = new HomographyDecomposition();

        assertEquals(0.0, decomposition.getPlaneDistance(), 0.0);
    }

    /**
     * Checks that the plane distance can be set.
     */
    @Test
    void setPlaneDistance_whenValid_updatesValue() {
        final var decomposition = new HomographyDecomposition();

        decomposition.setPlaneDistance(NEW_PLANE_DISTANCE);

        assertEquals(NEW_PLANE_DISTANCE, decomposition.getPlaneDistance(), 0.0);
    }
}
