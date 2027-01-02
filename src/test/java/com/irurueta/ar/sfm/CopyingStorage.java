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

import com.irurueta.geometry.InhomogeneousPoint3D;

import java.util.List;

import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyInt;
import static org.mockito.ArgumentMatchers.anyList;
import static org.mockito.ArgumentMatchers.anyString;
import static org.mockito.ArgumentMatchers.nullable;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.mock;

/**
 * Creates storages for tests that keep all data in memory and copy everything that is put and returned, so that code
 * that depends on getting the same instances that were stored fails.
 */
final class CopyingStorage {

    /**
     * Constructor.
     */
    private CopyingStorage() {
    }

    /**
     * Creates a storage that copies all data.
     *
     * @return a mock of a storage backed by an in-memory storage.
     */
    static ReconstructionStorage create() {
        final var delegate = new InMemoryReconstructionStorage();
        final var storage = mock(ReconstructionStorage.class);
        doAnswer(invocation -> delegate.getMaxPointsInMemory()).when(storage).getMaxPointsInMemory();
        doAnswer(invocation -> delegate.getMaxSamplesInMemory()).when(storage).getMaxSamplesInMemory();
        doAnswer(invocation -> {
            delegate.putCamera(copy(invocation.<EstimatedCamera>getArgument(0)));
            return null;
        }).when(storage).putCamera(any());
        doAnswer(invocation -> copy(delegate.getCamera(invocation.<Integer>getArgument(0))))
                .when(storage).getCamera(anyInt());
        doAnswer(invocation -> delegate.getViewIds()).when(storage).getViewIds();
        doAnswer(invocation -> {
            delegate.removeCamera(invocation.<Integer>getArgument(0));
            return null;
        }).when(storage).removeCamera(anyInt());
        doAnswer(invocation -> {
            delegate.removeViewSamples(invocation.<Integer>getArgument(0));
            return null;
        }).when(storage).removeViewSamples(anyInt());
        doAnswer(invocation -> {
            delegate.putPoints(invocation.<List<ReconstructedPoint3D>>getArgument(0).stream()
                    .map(CopyingStorage::copy).toList());
            return null;
        }).when(storage).putPoints(anyList());
        doAnswer(invocation -> {
            delegate.removePoint(invocation.getArgument(0));
            return null;
        }).when(storage).removePoint(anyString());
        doAnswer(invocation -> delegate.getPointIds()).when(storage).getPointIds();
        doAnswer(invocation -> delegate.getPoints(invocation.getArgument(0)).stream()
                .map(CopyingStorage::copy).toList()).when(storage).getPoints(anyList());
        doAnswer(invocation -> {
            delegate.putSamples(invocation.<List<Sample2D>>getArgument(0).stream()
                    .map(CopyingStorage::copy).toList());
            return null;
        }).when(storage).putSamples(anyList());
        doAnswer(invocation -> copy(delegate.getSample(invocation.<Integer>getArgument(0), invocation.getArgument(1))))
                .when(storage).getSample(anyInt(), nullable(String.class));
        doAnswer(invocation -> delegate.getViewSamples(invocation.<Integer>getArgument(0)).stream()
                .map(CopyingStorage::copy).toList()).when(storage).getViewSamples(anyInt());
        doAnswer(invocation -> delegate.getPointSamples(invocation.getArgument(0)).stream()
                .map(samples -> samples.stream().map(CopyingStorage::copy).toList()).toList())
                .when(storage).getPointSamples(anyList());
        doAnswer(invocation -> {
            delegate.clear();
            return null;
        }).when(storage).clear();
        return storage;
    }

    /**
     * Copies a camera.
     *
     * @param camera a camera, or null.
     * @return the copy, or null if the camera is null.
     */
    private static EstimatedCamera copy(final EstimatedCamera camera) {
        if (camera == null) {
            return null;
        }

        final var result = new EstimatedCamera();
        result.setId(camera.getId());
        result.setViewId(camera.getViewId());
        result.setCamera(camera.getCamera().copy());
        result.setQualityScore(camera.getQualityScore());
        result.setCovariance(camera.getCovariance());
        return result;
    }

    /**
     * Copies a point.
     *
     * @param point a point, or null.
     * @return the copy, or null if the point is null.
     */
    private static ReconstructedPoint3D copy(final ReconstructedPoint3D point) {
        if (point == null) {
            return null;
        }

        final var result = new ReconstructedPoint3D();
        result.setId(point.getId());
        result.setPoint(new InhomogeneousPoint3D(point.getPoint()));
        result.setInlier(point.isInlier());
        result.setQualityScore(point.getQualityScore());
        result.setCovariance(point.getCovariance());
        result.setColorData(point.getColorData());
        return result;
    }

    /**
     * Copies a sample, without its reconstructed point.
     *
     * @param sample a sample, or null.
     * @return the copy, or null if the sample is null.
     */
    private static Sample2D copy(final Sample2D sample) {
        return sample != null ? Sample2D.shallowCopyWithoutPoint(sample) : null;
    }
}
