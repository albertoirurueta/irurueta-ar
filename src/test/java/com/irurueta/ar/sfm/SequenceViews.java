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

import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;

import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.Mockito.lenient;

/**
 * Makes a mocked listener supply the views of a {@link SequenceScene}, and configures the reconstruction of such a
 * sequence.
 */
final class SequenceViews {

    /**
     * Position of the id of the current view when samples are requested.
     */
    private static final int CURRENT_VIEW_ARGUMENT = 2;

    /**
     * Position of the tracked samples of the current view when samples are requested.
     */
    private static final int CURRENT_SAMPLES_ARGUMENT = 4;

    /**
     * Position of the id of the current view when matches are requested.
     */
    private static final int MATCHES_VIEW_ARGUMENT = 5;

    /**
     * Position of the list of matches when matches are requested.
     */
    private static final int MATCHES_ARGUMENT = 6;

    /**
     * Threshold, in pixels, used to triangulate points and to decide which samples are outliers.
     */
    private static final double THRESHOLD = 3.0;

    /**
     * Seed of the robust estimators.
     */
    private static final long SEED = 1L;

    /**
     * Constructor.
     */
    private SequenceViews() {
    }

    /**
     * Makes a mocked listener supply all the views of a scene. No more views are requested than the scene has, even if
     * any of them is rejected.
     *
     * @param listener a mock of a listener.
     * @param scene    scene to be reconstructed, without displaced samples or with them.
     * @param <R>      type of re-constructor.
     */
    static <R extends BaseSparseReconstructor<?, ?, ?>> void supply(
            final BaseSparseReconstructorListener<R> listener, final SequenceScene scene) {
        final var requestedViews = new AtomicInteger();
        lenient().when(listener.hasMoreViewsAvailable(any()))
                .thenAnswer(invocation -> requestedViews.get() < scene.getNumberOfViews());
        lenient().doAnswer(invocation -> {
            requestedViews.incrementAndGet();
            final var samples = invocation.<List<Sample2D>>getArgument(CURRENT_SAMPLES_ARGUMENT);
            samples.addAll(scene.createViewSamples(invocation.<Integer>getArgument(CURRENT_VIEW_ARGUMENT)));
            return null;
        }).when(listener).onRequestSamples(any(), anyInt(), anyInt(), anyList(), anyList(), anyList());
        lenient().doAnswer(invocation -> {
            final var matches = invocation.<List<MatchedSamples>>getArgument(MATCHES_ARGUMENT);
            matches.addAll(scene.createMatches(invocation.<Integer>getArgument(MATCHES_VIEW_ARGUMENT)));
            return null;
        }).when(listener).onRequestMatches(any(), anyList(), anyList(), anyList(), anyInt(), anyInt(), anyList());
    }

    /**
     * Configures a re-constructor to use the essential matrix for the initial pair and EPnP for additional views, with
     * the intrinsic parameters of a scene.
     *
     * @param configuration configuration to be set up.
     * @param scene         scene to be reconstructed.
     * @param <C>           type of configuration.
     * @return the given configuration.
     */
    static <C extends BaseSparseReconstructorConfiguration<C>> C configure(
            final C configuration, final SequenceScene scene) {
        return configuration.setSeed(SEED)
                .setInitialCamerasEstimatorMethod(InitialCamerasEstimatorMethod.ESSENTIAL_MATRIX)
                .setInitialIntrinsic1(scene.getIntrinsics())
                .setInitialIntrinsic2(scene.getIntrinsics())
                .setUseEPnPForAdditionalCamerasEstimation(true)
                .setUseUPnPForAdditionalCamerasEstimation(false)
                .setUseDAQForAdditionalCamerasIntrinics(false)
                .setUseDIACForAdditionalCamerasIntrinsics(false)
                .setAdditionalCamerasIntrinsics(scene.getIntrinsics())
                .setAdditionalCamerasThreshold(THRESHOLD)
                .setPointTriangulatorThreshold(THRESHOLD);
    }
}
