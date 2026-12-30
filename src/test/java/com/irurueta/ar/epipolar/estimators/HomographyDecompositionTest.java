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
import org.mockito.MockMakers;

import static org.junit.jupiter.api.Assertions.*;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.withSettings;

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
     * Value of each translation coordinate of copied transformations.
     */
    private static final double TRANSLATION_VALUE = 2.0;

    /**
     * Value of each plane normal coordinate of copied decompositions.
     */
    private static final double NORMAL_VALUE = 1.0;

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

    /**
     * Checks that the copy constructor copies every value into another instance.
     */
    @Test
    void constructor_whenCopy_copiesValues() {
        final var source = createDecomposition();

        final var result = new HomographyDecomposition(source);

        assertDecompositionEquals(source, result);
    }

    /**
     * Checks that the copy constructor does not share mutable state with the source.
     */
    @Test
    void constructor_whenCopy_createsDeepCopy() {
        final var source = createDecomposition();

        final var result = new HomographyDecomposition(source);

        assertIndependent(source, result);
    }

    /**
     * Checks that the copy constructor keeps null values.
     */
    @Test
    void constructor_whenCopyOfEmptyInstance_keepsNullValues() {
        final var result = new HomographyDecomposition(new HomographyDecomposition());

        assertNull(result.getTransformation());
        assertNull(result.getPlaneNormal());
        assertEquals(0.0, result.getPlaneDistance(), 0.0);
    }

    /**
     * Checks that the copy constructor rejects a null source.
     */
    @Test
    void constructor_whenCopyOfNull_throwsNullPointerException() {
        assertThrows(NullPointerException.class, () -> new HomographyDecomposition(null));
    }

    /**
     * Checks that copy returns another instance of the same class with the same values.
     */
    @Test
    void copy_whenValuesSet_returnsCopy() {
        final var source = createDecomposition();

        final var result = source.copy();

        assertSame(HomographyDecomposition.class, result.getClass());
        assertDecompositionEquals(source, result);
    }

    /**
     * Checks that copy does not share mutable state with the source.
     */
    @Test
    void copy_whenValuesSet_returnsDeepCopy() {
        final var source = createDecomposition();

        final var result = source.copy();

        assertIndependent(source, result);
    }

    /**
     * Checks that copyFrom replaces the whole state, without writing into previously held objects.
     */
    @Test
    void copyFrom_whenValid_replacesState() {
        final var source = createDecomposition();
        final var transformation = new EuclideanTransformation3D();
        final var planeNormal = new double[HomographyDecomposition.PLANE_NORMAL_LENGTH];
        final var result = new HomographyDecomposition(transformation, planeNormal, OTHER_PLANE_DISTANCE);

        result.copyFrom(source);

        assertDecompositionEquals(source, result);
        assertIndependent(source, result);
        assertNotSame(transformation, result.getTransformation());
        assertNotSame(planeNormal, result.getPlaneNormal());
        assertArrayEquals(new double[HomographyDecomposition.PLANE_NORMAL_LENGTH], transformation.getTranslation(),
                0.0);
        assertArrayEquals(new double[HomographyDecomposition.PLANE_NORMAL_LENGTH], planeNormal, 0.0);
    }

    /**
     * Checks that copying an empty decomposition clears the state.
     */
    @Test
    void copyFrom_whenSourceIsEmpty_setsNullValues() {
        final var result = createDecomposition();

        result.copyFrom(new HomographyDecomposition());

        assertNull(result.getTransformation());
        assertNull(result.getPlaneNormal());
        assertEquals(0.0, result.getPlaneDistance(), 0.0);
    }

    /**
     * Checks that copying an instance into itself keeps its state.
     */
    @Test
    void copyFrom_whenSameInstance_keepsState() {
        final var decomposition = createDecomposition();
        final var transformation = decomposition.getTransformation();
        final var planeNormal = decomposition.getPlaneNormal();

        decomposition.copyFrom(decomposition);

        assertSame(transformation, decomposition.getTransformation());
        assertSame(planeNormal, decomposition.getPlaneNormal());
        assertEquals(PLANE_DISTANCE, decomposition.getPlaneDistance(), 0.0);
    }

    /**
     * Checks that a null source is rejected.
     */
    @Test
    void copyFrom_whenNull_throwsNullPointerException() {
        final var decomposition = new HomographyDecomposition();

        assertThrows(NullPointerException.class, () -> decomposition.copyFrom(null));
    }

    /**
     * Checks that a source of another class is rejected and the state is kept.
     */
    @Test
    void copyFrom_whenDifferentClass_throwsIllegalArgumentException() {
        final var decomposition = createDecomposition();
        final var other = mock(HomographyDecomposition.class, withSettings().mockMaker(MockMakers.SUBCLASS));

        assertThrows(IllegalArgumentException.class, () -> decomposition.copyFrom(other));

        assertDecompositionEquals(createDecomposition(), decomposition);
    }

    /**
     * Checks that copyTo stores a deep copy into the result.
     */
    @Test
    void copyTo_whenValid_copiesState() {
        final var source = createDecomposition();
        final var result = new HomographyDecomposition();

        source.copyTo(result);

        assertDecompositionEquals(source, result);
        assertIndependent(source, result);
    }

    /**
     * Checks that a null result is rejected.
     */
    @Test
    void copyTo_whenNull_throwsNullPointerException() {
        final var decomposition = new HomographyDecomposition();

        assertThrows(NullPointerException.class, () -> decomposition.copyTo(null));
    }

    /**
     * Creates a decomposition having all of its values set.
     *
     * @return a new decomposition.
     */
    private static HomographyDecomposition createDecomposition() {
        final var transformation = new EuclideanTransformation3D(
                new double[]{TRANSLATION_VALUE, TRANSLATION_VALUE, TRANSLATION_VALUE});
        final var planeNormal = new double[]{NORMAL_VALUE, NORMAL_VALUE, NORMAL_VALUE};

        return new HomographyDecomposition(transformation, planeNormal, PLANE_DISTANCE);
    }

    /**
     * Asserts that both decompositions hold equal values.
     *
     * @param expected decomposition holding the expected values.
     * @param actual   decomposition to be checked.
     */
    private static void assertDecompositionEquals(final HomographyDecomposition expected,
                                                  final HomographyDecomposition actual) {
        assertEquals(expected.getTransformation().getRotation().asInhomogeneousMatrix(),
                actual.getTransformation().getRotation().asInhomogeneousMatrix());
        assertArrayEquals(expected.getTransformation().getTranslation(),
                actual.getTransformation().getTranslation(), 0.0);
        assertArrayEquals(expected.getPlaneNormal(), actual.getPlaneNormal(), 0.0);
        assertEquals(expected.getPlaneDistance(), actual.getPlaneDistance(), 0.0);
    }

    /**
     * Asserts that both decompositions share no mutable state.
     *
     * @param source source of a copy.
     * @param result result of a copy.
     */
    private static void assertIndependent(final HomographyDecomposition source,
                                          final HomographyDecomposition result) {
        assertNotSame(source, result);
        assertNotSame(source.getTransformation(), result.getTransformation());
        assertNotSame(source.getTransformation().getRotation(), result.getTransformation().getRotation());
        assertNotSame(source.getTransformation().getTranslation(), result.getTransformation().getTranslation());
        assertNotSame(source.getPlaneNormal(), result.getPlaneNormal());

        result.getTransformation().getTranslation()[0] = NEW_PLANE_DISTANCE;
        result.getPlaneNormal()[0] = NEW_PLANE_DISTANCE;

        assertEquals(TRANSLATION_VALUE, source.getTransformation().getTranslation()[0], 0.0);
        assertEquals(NORMAL_VALUE, source.getPlaneNormal()[0], 0.0);
    }
}
