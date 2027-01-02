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

import com.irurueta.geometry.InhomogeneousPoint2D;
import com.irurueta.geometry.PinholeCameraIntrinsicParameters;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Helper to test the copies of the reconstructor configurations. It walks by reflection all the instance fields of a
 * configuration class and of its parent classes, so that a field forgotten when copying is detected. A field of a type
 * not supported by this helper makes the tests fail, so that its copy is checked when it is added.
 */
final class ReconstructorConfigurationCopyHelper {

    /** Skewness of the intrinsic parameters set into the configurations. */
    private static final double SKEWNESS = 0.5;

    /** Skewness set into the intrinsic parameters when they are modified. */
    private static final double MODIFIED_SKEWNESS = 2.5;

    /** Horizontal coordinate of the points set into the configurations. */
    private static final double INHOM_X = 3.0;

    /** Horizontal coordinate set into the points when they are modified. */
    private static final double MODIFIED_INHOM_X = 7.0;

    /** Vertical coordinate of the points set into the configurations. */
    private static final double INHOM_Y = 4.0;

    /** Amount added to the default value of every double field. */
    private static final double DOUBLE_INCREMENT = 1.5;

    /** Seed set into the configurations. */
    private static final long SEED = 1234L;

    /** Constructor. Prevents instantiation. */
    private ReconstructorConfigurationCopyHelper() {
    }

    /**
     * Sets every instance field of a configuration having default values to a value different from the default one.
     * The assigned values are always the same for configurations of the same class.
     *
     * @param configuration configuration having default values.
     * @param <T>           type of configuration.
     * @return the provided configuration.
     * @throws IllegalAccessException if a field cannot be accessed.
     */
    static <T> T setNonDefaultValues(final T configuration) throws IllegalAccessException {
        for (final var field : instanceFields(configuration.getClass())) {
            field.set(configuration, nonDefaultValue(field, field.get(configuration)));
        }
        return configuration;
    }

    /**
     * Asserts that two configurations are of the same class and have equal values in all their instance fields.
     *
     * @param expected configuration containing the expected values.
     * @param actual   configuration to be checked.
     * @throws IllegalAccessException if a field cannot be accessed.
     */
    static void assertSameState(final Object expected, final Object actual) throws IllegalAccessException {
        assertEquals(expected.getClass(), actual.getClass());
        for (final var field : instanceFields(expected.getClass())) {
            assertValue(field.get(expected), field.get(actual), field.getName());
        }
    }

    /**
     * Asserts that no nested mutable object of a configuration is shared with another configuration.
     *
     * @param first  first configuration.
     * @param second second configuration, of the same class as the first one.
     * @throws IllegalAccessException if a field cannot be accessed.
     */
    static void assertNestedObjectsNotShared(final Object first, final Object second) throws IllegalAccessException {
        for (final var field : instanceFields(first.getClass())) {
            final var value = field.get(first);
            if (isNested(field) && value != null) {
                assertNotSame(value, field.get(second), field.getName());
            }
        }
    }

    /**
     * Gets the nested mutable objects of a configuration.
     *
     * @param configuration a configuration.
     * @return nested mutable objects, including null ones, in the order of the fields.
     * @throws IllegalAccessException if a field cannot be accessed.
     */
    static List<Object> nestedObjects(final Object configuration) throws IllegalAccessException {
        final var result = new ArrayList<>();
        for (final var field : instanceFields(configuration.getClass())) {
            if (isNested(field)) {
                result.add(field.get(configuration));
            }
        }
        return result;
    }

    /**
     * Asserts that two lists of nested objects contain other instances having equal values.
     *
     * @param expected expected nested objects.
     * @param actual   nested objects to be checked.
     */
    static void assertEqualNestedObjects(final List<Object> expected, final List<Object> actual) {
        assertEquals(expected.size(), actual.size());
        for (var i = 0; i < expected.size(); i++) {
            assertValue(expected.get(i), actual.get(i), "nested object " + i);
        }
    }

    /**
     * Modifies in place all the nested mutable objects of a configuration.
     *
     * @param configuration a configuration.
     * @throws IllegalAccessException if a field cannot be accessed.
     */
    static void modifyNestedObjects(final Object configuration) throws IllegalAccessException {
        for (final var value : nestedObjects(configuration)) {
            if (value instanceof PinholeCameraIntrinsicParameters intrinsics) {
                intrinsics.setSkewness(MODIFIED_SKEWNESS);
            } else if (value instanceof InhomogeneousPoint2D point) {
                point.setInhomX(MODIFIED_INHOM_X);
            }
        }
    }

    /**
     * Asserts that two field values are equal. Nested mutable objects are compared by their contents.
     *
     * @param expected expected value.
     * @param actual   value to be checked.
     * @param name     name of the value being checked.
     */
    private static void assertValue(final Object expected, final Object actual, final String name) {
        if (expected instanceof PinholeCameraIntrinsicParameters intrinsics) {
            final var other = assertInstanceOf(PinholeCameraIntrinsicParameters.class, actual, name);
            assertEquals(intrinsics.getInternalMatrix(), other.getInternalMatrix(), name);
        } else {
            assertEquals(expected, actual, name);
        }
    }

    /**
     * Gets the instance fields declared by a class and all its parent classes.
     *
     * @param type a class.
     * @return accessible instance fields.
     */
    private static List<Field> instanceFields(final Class<?> type) {
        final var result = new ArrayList<Field>();
        for (Class<?> current = type; current != Object.class; current = current.getSuperclass()) {
            for (final var field : current.getDeclaredFields()) {
                if (!Modifier.isStatic(field.getModifiers()) && !field.isSynthetic()) {
                    field.setAccessible(true);
                    result.add(field);
                }
            }
        }
        return result;
    }

    /**
     * Indicates whether a field contains a nested mutable object.
     *
     * @param field a field.
     * @return true if the field contains a nested mutable object.
     */
    private static boolean isNested(final Field field) {
        return field.getType() == PinholeCameraIntrinsicParameters.class
                || field.getType() == InhomogeneousPoint2D.class;
    }

    /**
     * Creates a value for a field different from its current one.
     *
     * @param field   a field.
     * @param current current value of the field.
     * @return a different value.
     */
    private static Object nonDefaultValue(final Field field, final Object current) {
        final var type = field.getType();
        if (type == boolean.class) {
            return !(Boolean) current;
        }
        if (type == int.class) {
            return (Integer) current + 1;
        }
        if (type == double.class) {
            final var value = (Double) current;
            // an infinite default would not change by adding an amount to it
            return Double.isInfinite(value) ? DOUBLE_INCREMENT : value + DOUBLE_INCREMENT;
        }
        if (type == Long.class) {
            return SEED;
        }
        if (type.isEnum()) {
            final var constants = type.getEnumConstants();
            final var ordinal = current != null ? ((Enum<?>) current).ordinal() : -1;
            return constants[(ordinal + 1) % constants.length];
        }
        if (type == PinholeCameraIntrinsicParameters.class) {
            final var intrinsics = new PinholeCameraIntrinsicParameters();
            intrinsics.setSkewness(SKEWNESS);
            return intrinsics;
        }
        if (type == InhomogeneousPoint2D.class) {
            return new InhomogeneousPoint2D(INHOM_X, INHOM_Y);
        }
        return fail("Unsupported field " + field.getName() + " of type " + type.getName());
    }
}
