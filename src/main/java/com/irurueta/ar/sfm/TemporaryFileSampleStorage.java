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

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.IntConsumer;

/**
 * Keeps samples in temporary files, with a cache of the ones used last.
 * <p>
 * The index of the samples has no object for each sample, so that it stays small: a hash table of records, whose
 * matches are checked against the id held by the record, and arrays with the view of each sample and the links to the
 * next sample of its view and of its point. Besides the cache, memory only has these arrays and one object for each
 * view and for each point that has samples.
 * <p>
 * Returned instances must not be modified. Any method can throw {@link ReconstructionStorageException}.
 * <p>
 * This class is not thread safe.
 */
final class TemporaryFileSampleStorage implements SampleStorage {

    /**
     * Converts samples.
     */
    private static final CachedRecords.Format<Sample2D> FORMAT = new CachedRecords.Format<>() {
        @Override
        public byte[] encode(final Sample2D sample, final int colorPosition) {
            return ReconstructionCodec.encode(sample, colorPosition);
        }

        @Override
        public Sample2D decode(final byte[] data) {
            return ReconstructionCodec.decodeSample(data);
        }

        @Override
        public int getColorPosition(final byte[] data) {
            return ReconstructionCodec.getColorPosition(data);
        }

        @Override
        public PointColorData getColorData(final Sample2D sample) {
            return sample.getColorData();
        }

        @Override
        public void setColorData(final Sample2D sample, final PointColorData colorData) {
            sample.setColorData(colorData);
        }
    };

    /**
     * Number of samples for which there is room before the arrays grow for the first time.
     */
    private static final int INITIAL_SAMPLES = 16;

    /**
     * Initial number of slots of the hash table, which must be a power of two.
     */
    private static final int INITIAL_SLOTS = 2 * INITIAL_SAMPLES;

    /**
     * Value of a link that leads to no sample.
     */
    private static final int END = -1;

    /**
     * Factor used to spread the view ids over the hash values.
     */
    private static final int VIEW_FACTOR = 0x9E3779B9;

    /**
     * First factor used to mix the bits of a hash value.
     */
    private static final int FIRST_MIX_FACTOR = 0x85EBCA6B;

    /**
     * Second factor used to mix the bits of a hash value.
     */
    private static final int SECOND_MIX_FACTOR = 0xC2B2AE35;

    /**
     * Number of bits of the first and last shifts used to mix a hash value.
     */
    private static final int LONG_SHIFT = 16;

    /**
     * Number of bits of the second shift used to mix a hash value.
     */
    private static final int SHORT_SHIFT = 13;

    /**
     * Samples.
     */
    private final CachedRecords<Sample2D> samples;

    /**
     * Samples of each view.
     */
    private final Map<Integer, ViewSamples> viewSamples = new HashMap<>();

    /**
     * Samples of each point that has any.
     */
    private final Map<String, PointLink> pointSamples = new HashMap<>();

    /**
     * Hash table by view id and sample id, with the record of each sample plus one. Empty slots are zero.
     */
    private int[] slots;

    /**
     * Hash value of each sample.
     */
    private int[] hashes;

    /**
     * View id of each sample.
     */
    private int[] views;

    /**
     * Next sample of the same view for each sample.
     */
    private int[] nextOfView;

    /**
     * Next sample of the same point for each sample.
     */
    private int[] nextOfPoint;

    /**
     * Point under which each sample is indexed, or null if it has none.
     */
    private PointLink[] points;

    /**
     * Number of samples.
     */
    private int size;

    /**
     * Creates an empty storage without creating any file.
     *
     * @param directory directory of the files, or null to use the temporary directory of the system.
     * @param factory   creates and opens the files.
     * @param maxSize   maximum number of samples kept in memory, which must be 1 or greater.
     */
    TemporaryFileSampleStorage(final Path directory, final TemporaryFileFactory factory, final int maxSize) {
        samples = new CachedRecords<>(FORMAT, directory, "samples", factory, maxSize);
        reset();
    }

    /**
     * {@inheritDoc}
     * Nothing is stored if any sample has no id.
     *
     * @throws NullPointerException           if the list or any of its samples is null.
     * @throws ReconstructionStorageException if a sample has no id or cannot be written.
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
        if (sampleId == null) {
            return null;
        }

        final var record = find(viewId, sampleId, hash(viewId, sampleId));
        return record != CachedRecords.NO_RECORD ? samples.get(record) : null;
    }

    @Override
    public List<Sample2D> getViewSamples(final int viewId) {
        final var view = viewSamples.get(viewId);
        if (view == null) {
            return List.of();
        }

        final var records = new int[view.count];
        var record = view.first;
        for (var i = 0; i < records.length; i++) {
            records[i] = record;
            record = nextOfView[record];
        }
        return samples.get(records);
    }

    /**
     * {@inheritDoc}
     * The samples of all points are read at once.
     *
     * @throws NullPointerException if the list is null.
     */
    @Override
    public List<List<Sample2D>> getPointSamples(final List<String> pointIds) {
        final var counts = new int[pointIds.size()];
        var total = 0;
        for (var i = 0; i < counts.length; i++) {
            final var point = pointSamples.get(pointIds.get(i));
            counts[i] = point != null ? point.count : 0;
            total += counts[i];
        }

        final var records = new int[total];
        final var position = new int[1];
        for (final var pointId : pointIds) {
            forEachOfPoint(pointId, record -> records[position[0]++] = record);
        }

        final var all = samples.get(records);
        final var result = new ArrayList<List<Sample2D>>(counts.length);
        var start = 0;
        for (final var count : counts) {
            result.add(all.subList(start, start + count));
            start += count;
        }
        return List.copyOf(result);
    }

    @Override
    public int getMaxSamplesInMemory() {
        return samples.getMaxCachedCount();
    }

    @Override
    public void clear() {
        reset();
        samples.clear();
    }

    /**
     * Removes all samples and deletes the files.
     */
    @Override
    public void close() {
        clear();
    }

    /**
     * Gets the highest number of samples that have been kept in memory at once.
     *
     * @return highest number of samples kept in memory.
     */
    int getHighestCachedCount() {
        return samples.getHighestCachedCount();
    }

    /**
     * Empties the index.
     */
    private void reset() {
        viewSamples.clear();
        pointSamples.clear();
        slots = new int[INITIAL_SLOTS];
        hashes = new int[INITIAL_SAMPLES];
        views = new int[INITIAL_SAMPLES];
        nextOfView = new int[INITIAL_SAMPLES];
        nextOfPoint = new int[INITIAL_SAMPLES];
        points = new PointLink[INITIAL_SAMPLES];
        size = 0;
    }

    /**
     * Stores a sample and updates the index of samples by point.
     *
     * @param sample sample to be stored, having an id.
     * @throws ReconstructionStorageException if the sample cannot be written.
     */
    private void putSample(final Sample2D sample) {
        final var viewId = sample.getViewId();
        final var sampleId = sample.getId();
        final var hash = hash(viewId, sampleId);

        var record = find(viewId, sampleId, hash);
        if (record != CachedRecords.NO_RECORD) {
            samples.set(record, sample);
        } else {
            record = samples.add(sample);
            index(record, viewId, hash);
        }

        final var pointId = sample.getPointId();
        final var previous = points[record];
        if (Objects.equals(previous != null ? previous.pointId : null, pointId)) {
            return;
        }

        if (previous != null) {
            unlink(previous, record);
        }
        if (pointId != null) {
            link(pointSamples.computeIfAbsent(pointId, PointLink::new), record);
        }
    }

    /**
     * Searches a sample.
     *
     * @param viewId   id of the view of the sample.
     * @param sampleId id of the sample within the view.
     * @param hash     hash value of both ids.
     * @return record of the sample, or {@link CachedRecords#NO_RECORD}.
     * @throws ReconstructionStorageException if a record cannot be read.
     */
    private int find(final int viewId, final String sampleId, final int hash) {
        final var mask = slots.length - 1;
        for (var slot = hash & mask; slots[slot] != 0; slot = (slot + 1) & mask) {
            final var record = slots[slot] - 1;
            if (hashes[record] == hash && views[record] == viewId
                    && sampleId.equals(samples.peek(record).getId())) {
                return record;
            }
        }
        return CachedRecords.NO_RECORD;
    }

    /**
     * Adds a new sample to the hash table and to the samples of its view.
     *
     * @param record record of the sample.
     * @param viewId id of the view of the sample.
     * @param hash   hash value of the sample.
     */
    private void index(final int record, final int viewId, final int hash) {
        if (record >= hashes.length) {
            final var length = Math.max(2 * hashes.length, record + 1);
            hashes = Arrays.copyOf(hashes, length);
            views = Arrays.copyOf(views, length);
            nextOfView = Arrays.copyOf(nextOfView, length);
            nextOfPoint = Arrays.copyOf(nextOfPoint, length);
            points = Arrays.copyOf(points, length);
        }
        hashes[record] = hash;
        views[record] = viewId;
        nextOfView[record] = END;
        nextOfPoint[record] = END;

        size++;
        // at most half of the slots are used, so that searches are short
        if (2 * size > slots.length) {
            final var previous = slots;
            slots = new int[2 * previous.length];
            for (final var value : previous) {
                if (value != 0) {
                    insert(value - 1);
                }
            }
        }
        insert(record);

        final var view = viewSamples.computeIfAbsent(viewId, id -> new ViewSamples());
        if (view.count == 0) {
            view.first = record;
        } else {
            nextOfView[view.last] = record;
        }
        view.last = record;
        view.count++;
    }

    /**
     * Adds a record to the first free slot of the hash table for its hash value.
     *
     * @param record record of the sample.
     */
    private void insert(final int record) {
        final var mask = slots.length - 1;
        var slot = hashes[record] & mask;
        while (slots[slot] != 0) {
            slot = (slot + 1) & mask;
        }
        slots[slot] = record + 1;
    }

    /**
     * Adds a sample to the samples of a point, which are kept in ascending order of view id.
     *
     * @param point  samples of the point.
     * @param record record of the sample.
     */
    private void link(final PointLink point, final int record) {
        var previous = END;
        var next = point.first;
        while (next != END && views[next] <= views[record]) {
            previous = next;
            next = nextOfPoint[next];
        }

        nextOfPoint[record] = next;
        if (previous == END) {
            point.first = record;
        } else {
            nextOfPoint[previous] = record;
        }
        point.count++;
        points[record] = point;
    }

    /**
     * Removes a sample from the samples of a point, forgetting the point if it has no more samples.
     *
     * @param point  samples of the point, which include the sample.
     * @param record record of the sample.
     */
    private void unlink(final PointLink point, final int record) {
        if (point.first == record) {
            point.first = nextOfPoint[record];
        } else {
            var previous = point.first;
            while (nextOfPoint[previous] != record) {
                previous = nextOfPoint[previous];
            }
            nextOfPoint[previous] = nextOfPoint[record];
        }
        nextOfPoint[record] = END;
        points[record] = null;
        if (--point.count == 0) {
            pointSamples.remove(point.pointId);
        }
    }

    /**
     * Visits the samples of a point in ascending order of view id.
     *
     * @param pointId id of the point.
     * @param visitor receives the record of each sample.
     */
    private void forEachOfPoint(final String pointId, final IntConsumer visitor) {
        final var point = pointSamples.get(pointId);
        if (point == null) {
            return;
        }

        for (var record = point.first; record != END; record = nextOfPoint[record]) {
            visitor.accept(record);
        }
    }

    /**
     * Computes the hash value of the ids of a sample.
     *
     * @param viewId   id of the view of the sample.
     * @param sampleId id of the sample within the view.
     * @return hash value.
     */
    private static int hash(final int viewId, final String sampleId) {
        var result = viewId * VIEW_FACTOR ^ sampleId.hashCode();
        result = (result ^ (result >>> LONG_SHIFT)) * FIRST_MIX_FACTOR;
        result = (result ^ (result >>> SHORT_SHIFT)) * SECOND_MIX_FACTOR;
        return result ^ (result >>> LONG_SHIFT);
    }

    /**
     * Samples of a view, linked in the order they were first put.
     */
    private static final class ViewSamples {

        /**
         * Record of the first sample.
         */
        private int first;

        /**
         * Record of the last sample.
         */
        private int last;

        /**
         * Number of samples.
         */
        private int count;
    }

    /**
     * Samples of a point, linked in ascending order of view id.
     */
    private static final class PointLink {

        /**
         * Id of the point.
         */
        private final String pointId;

        /**
         * Record of the first sample.
         */
        private int first = END;

        /**
         * Number of samples.
         */
        private int count;

        /**
         * Creates the samples of a point, without any sample.
         *
         * @param pointId id of the point.
         */
        private PointLink(final String pointId) {
            this.pointId = pointId;
        }
    }
}
