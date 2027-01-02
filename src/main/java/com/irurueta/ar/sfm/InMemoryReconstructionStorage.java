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

import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.NavigableMap;
import java.util.Objects;
import java.util.Set;
import java.util.TreeMap;

/**
 * Default {@link ReconstructionStorage}, which keeps all data in memory.
 * <p>
 * The instances that are put are kept and returned, without being copied. A change made to one of them is therefore
 * seen when it is retrieved, but the point a sample belongs to is only updated when the sample is put again. The view
 * id and id of a stored sample or camera, and the id of a stored point, must not be changed.
 * <p>
 * Returned lists cannot be modified, and do not change when the storage changes.
 * <p>
 * This class is not thread safe.
 */
public final class InMemoryReconstructionStorage implements ReconstructionStorage {

    /**
     * Cameras by view id.
     */
    private final NavigableMap<Integer, EstimatedCamera> cameras = new TreeMap<>();

    /**
     * Points by id, in the order they were first put.
     */
    private final Map<String, ReconstructedPoint3D> points = new LinkedHashMap<>();

    /**
     * Samples by view id and sample id. Samples of a view are kept in the order they were first put.
     */
    private final Map<Integer, Map<String, Sample2D>> samples = new HashMap<>();

    /**
     * Id of the point under which each sample is indexed. It is kept apart from the sample, because the point id of a
     * stored instance can be changed before the sample is put again. Samples without point have no entry.
     */
    private final Map<SampleKey, String> indexedPointIds = new HashMap<>();

    /**
     * Index of samples by point: for each point id, the ids of its samples by view id.
     */
    private final Map<String, NavigableMap<Integer, Set<String>>> pointSamples = new HashMap<>();

    /**
     * Creates an empty storage.
     */
    public InMemoryReconstructionStorage() {
        // fields are initialized at declaration
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the camera is null.
     */
    @Override
    public void putCamera(final EstimatedCamera camera) {
        cameras.put(camera.getViewId(), camera);
    }

    @Override
    public EstimatedCamera getCamera(final int viewId) {
        return cameras.get(viewId);
    }

    @Override
    public List<Integer> getViewIds() {
        return List.copyOf(cameras.keySet());
    }

    @Override
    public void removeCamera(final int viewId) {
        cameras.remove(viewId);
    }

    /**
     * {@inheritDoc}
     * Nothing is stored if any point has no id.
     *
     * @throws NullPointerException           if the list or any of its points is null.
     * @throws ReconstructionStorageException if a point has no id.
     */
    @Override
    public void putPoints(final List<ReconstructedPoint3D> newPoints) {
        for (final var point : newPoints) {
            if (point.getId() == null) {
                throw new ReconstructionStorageException("point without id");
            }
        }

        for (final var point : newPoints) {
            points.put(point.getId(), point);
        }
    }

    @Override
    public void removePoint(final String pointId) {
        points.remove(pointId);
    }

    @Override
    public List<String> getPointIds() {
        return List.copyOf(points.keySet());
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the list is null.
     */
    @Override
    public List<ReconstructedPoint3D> getPoints(final List<String> pointIds) {
        return pointIds.stream().map(points::get).toList();
    }

    /**
     * {@inheritDoc}
     * Nothing is stored if any sample has no id.
     *
     * @throws NullPointerException           if the list or any of its samples is null.
     * @throws ReconstructionStorageException if a sample has no id.
     */
    @Override
    public void putSamples(final List<Sample2D> newSamples) {
        for (final var sample : newSamples) {
            if (sample.getId() == null) {
                throw new ReconstructionStorageException("sample without id");
            }
        }

        newSamples.forEach(this::putSample);
    }

    @Override
    public Sample2D getSample(final int viewId, final String sampleId) {
        final var viewSamples = samples.get(viewId);
        return viewSamples != null ? viewSamples.get(sampleId) : null;
    }

    @Override
    public List<Sample2D> getViewSamples(final int viewId) {
        final var viewSamples = samples.get(viewId);
        return viewSamples != null ? List.copyOf(viewSamples.values()) : List.of();
    }

    /**
     * {@inheritDoc}
     *
     * @throws NullPointerException if the list is null.
     */
    @Override
    public List<List<Sample2D>> getPointSamples(final List<String> pointIds) {
        return pointIds.stream().map(this::samplesOfPoint).toList();
    }

    @Override
    public void removeViewSamples(final int viewId) {
        final var viewSamples = samples.remove(viewId);
        if (viewSamples == null) {
            return;
        }

        for (final var sampleId : viewSamples.keySet()) {
            final var key = new SampleKey(viewId, sampleId);
            final var pointId = indexedPointIds.remove(key);
            if (pointId != null) {
                removeFromIndex(pointId, key);
            }
        }
    }

    @Override
    public void clear() {
        cameras.clear();
        points.clear();
        samples.clear();
        indexedPointIds.clear();
        pointSamples.clear();
    }

    /**
     * Removes all data. The storage can still be used afterwards.
     */
    @Override
    public void close() {
        clear();
    }

    /**
     * Stores a sample and updates the index of samples by point.
     *
     * @param sample sample to be stored, having an id.
     */
    private void putSample(final Sample2D sample) {
        final var viewId = sample.getViewId();
        final var sampleId = sample.getId();
        samples.computeIfAbsent(viewId, key -> new LinkedHashMap<>()).put(sampleId, sample);

        final var key = new SampleKey(viewId, sampleId);
        final var pointId = sample.getPointId();
        final var previousPointId = pointId != null ? indexedPointIds.put(key, pointId) : indexedPointIds.remove(key);
        if (Objects.equals(previousPointId, pointId)) {
            return;
        }

        if (previousPointId != null) {
            removeFromIndex(previousPointId, key);
        }
        if (pointId != null) {
            pointSamples.computeIfAbsent(pointId, id -> new TreeMap<>())
                    .computeIfAbsent(viewId, id -> new LinkedHashSet<>())
                    .add(sampleId);
        }
    }

    /**
     * Removes a sample from the index of a point, dropping the entries that become empty.
     *
     * @param pointId id of the point under which the sample is indexed.
     * @param key     identifies the sample.
     */
    private void removeFromIndex(final String pointId, final SampleKey key) {
        final var views = pointSamples.get(pointId);
        final var sampleIds = views.get(key.viewId());
        sampleIds.remove(key.sampleId());
        if (sampleIds.isEmpty()) {
            views.remove(key.viewId());
            if (views.isEmpty()) {
                pointSamples.remove(pointId);
            }
        }
    }

    /**
     * Gets the samples indexed under a point.
     *
     * @param pointId id of the point.
     * @return samples of the point, in ascending order of view id. Empty if the point has no samples.
     */
    private List<Sample2D> samplesOfPoint(final String pointId) {
        final var views = pointSamples.get(pointId);
        if (views == null) {
            return List.of();
        }

        return views.entrySet().stream()
                .flatMap(view -> view.getValue().stream().map(samples.get(view.getKey())::get))
                .toList();
    }

    /**
     * Identifies a sample.
     *
     * @param viewId   id of the view of the sample.
     * @param sampleId id of the sample within the view.
     */
    private record SampleKey(int viewId, String sampleId) {
    }
}
