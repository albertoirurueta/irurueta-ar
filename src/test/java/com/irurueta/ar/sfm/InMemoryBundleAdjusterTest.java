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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.mockito.Mockito.mock;

/**
 * Tests {@link InMemoryBundleAdjuster}.
 */
class InMemoryBundleAdjusterTest extends BaseBundleAdjusterTest {

    /**
     * Checks that a new adjuster has the default configuration, no listener and is not locked.
     */
    @Test
    void constructor_whenNoArguments_setsDefaults() {
        final var adjuster = new InMemoryBundleAdjuster();

        assertEquals(BundleAdjusterConfiguration.DEFAULT_MAX_ITERATIONS,
                adjuster.getConfiguration().getMaxIterations());
        assertNull(adjuster.getListener());
        assertFalse(adjuster.isLocked());
    }

    /**
     * Checks that the given configuration is set.
     */
    @Test
    void constructor_whenConfiguration_setsIt() {
        final var configuration = BundleAdjusterConfiguration.make();

        final var adjuster = new InMemoryBundleAdjuster(configuration);

        assertSame(configuration, adjuster.getConfiguration());
        assertNull(adjuster.getListener());
    }

    /**
     * Checks that the given listener is set, together with a default configuration.
     */
    @Test
    void constructor_whenListener_setsIt() {
        final var listener = mock(BundleAdjusterListener.class);

        final var adjuster = new InMemoryBundleAdjuster(listener);

        assertSame(listener, adjuster.getListener());
        assertNotNull(adjuster.getConfiguration());
    }

    /**
     * Checks that the given configuration and listener are set.
     */
    @Test
    void constructor_whenConfigurationAndListener_setsThem() {
        final var configuration = BundleAdjusterConfiguration.make();
        final var listener = mock(BundleAdjusterListener.class);

        final var adjuster = new InMemoryBundleAdjuster(configuration, listener);

        assertSame(configuration, adjuster.getConfiguration());
        assertSame(listener, adjuster.getListener());
    }

    /**
     * Creates an in-memory adjuster.
     *
     * @param configuration configuration of the adjustment.
     * @param listener      listener to be notified of events, or null.
     * @return a new adjuster.
     */
    @Override
    BundleAdjuster createAdjuster(
            final BundleAdjusterConfiguration configuration, final BundleAdjusterListener listener) {
        return new InMemoryBundleAdjuster(configuration, listener);
    }

    /**
     * Gives the data in its single group.
     *
     * @param input all the data of the adjustment.
     * @return the same input.
     */
    @Override
    BundleAdjusterInput createInput(final InMemoryBundleAdjusterInput input) {
        return input;
    }
}
