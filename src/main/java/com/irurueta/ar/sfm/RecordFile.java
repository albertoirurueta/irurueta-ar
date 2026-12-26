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

import java.io.EOFException;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.channels.FileChannel;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Objects;
import java.util.stream.IntStream;

/**
 * A temporary file of records of bytes of variable length, each identified by the {@code int} given when it is
 * appended. Ids are consecutive and start at zero.
 * <p>
 * The file is created with the first record. In memory only the position, length and capacity of each record are kept,
 * in arrays of primitives. A record that is replaced is written in place when it fits in its capacity, otherwise it is
 * written at the end of the file and its previous space is not reused.
 * <p>
 * A {@link FileChannel} closes itself when the thread that uses it is interrupted, so after an interruption all
 * operations fail until {@link #delete()} is called.
 * <p>
 * This class is not thread safe.
 */
final class RecordFile {

    /**
     * Capacities of records are multiples of this value.
     */
    static final int CAPACITY_GRANULARITY = 64;

    /**
     * Maximum number of bytes read at once to get several records.
     */
    static final int MAX_READ_SIZE = 64 * 1024;

    /**
     * Records separated by at most this number of bytes are read at once.
     */
    static final int MAX_GAP = 4 * 1024;

    /**
     * Number of records for which there is room before the arrays grow for the first time.
     */
    private static final int INITIAL_RECORDS = 16;

    /**
     * Directory where the file is created, or null to use the temporary directory of the system.
     */
    private final Path directory;

    /**
     * Prefix of the name of the file.
     */
    private final String prefix;

    /**
     * Creates and opens the file.
     */
    private final TemporaryFileFactory factory;

    /**
     * Registry that deletes the file if the virtual machine ends before it is deleted.
     */
    private final TemporaryFileRegistry registry;

    /**
     * Path of the file, or null if there is none.
     */
    private Path path;

    /**
     * Channel of the file, or null if it is not open.
     */
    private FileChannel channel;

    /**
     * Position of each record in the file.
     */
    private long[] offsets = new long[INITIAL_RECORDS];

    /**
     * Length of each record.
     */
    private int[] lengths = new int[INITIAL_RECORDS];

    /**
     * Number of bytes reserved in the file for each record.
     */
    private int[] capacities = new int[INITIAL_RECORDS];

    /**
     * Number of records.
     */
    private int size;

    /**
     * Position where the next record that does not fit in its place is written.
     */
    private long end;

    /**
     * Buffer reused to read several records at once, or null until it is needed.
     */
    private ByteBuffer readBuffer;

    /**
     * Creates an instance without creating any file.
     *
     * @param directory directory where the file is created, or null to use the temporary directory of the system.
     * @param prefix    prefix of the name of the file.
     * @param factory   creates and opens the file.
     */
    RecordFile(final Path directory, final String prefix, final TemporaryFileFactory factory) {
        this(directory, prefix, factory, TemporaryFileRegistry.INSTANCE);
    }

    /**
     * Creates an instance without creating any file, using a given registry.
     *
     * @param directory directory where the file is created, or null to use the temporary directory of the system.
     * @param prefix    prefix of the name of the file.
     * @param factory   creates and opens the file.
     * @param registry  registry that deletes the file if the virtual machine ends before it is deleted.
     */
    RecordFile(final Path directory, final String prefix, final TemporaryFileFactory factory,
               final TemporaryFileRegistry registry) {
        this.directory = directory;
        this.prefix = prefix;
        this.factory = factory;
        this.registry = registry;
    }

    /**
     * Adds a record, creating the file if it does not exist.
     *
     * @param data content of the record, which must not be empty.
     * @return id of the record.
     * @throws IllegalArgumentException       if the record is empty.
     * @throws ReconstructionStorageException if the file cannot be created or written.
     */
    int append(final byte[] data) {
        checkNotEmpty(data);

        final var capacity = roundUp(data.length);
        try {
            open();
            write(data, end);
        } catch (final IOException e) {
            throw new ReconstructionStorageException("cannot append record", e);
        }

        if (size == offsets.length) {
            final var newLength = 2 * size;
            offsets = Arrays.copyOf(offsets, newLength);
            lengths = Arrays.copyOf(lengths, newLength);
            capacities = Arrays.copyOf(capacities, newLength);
        }
        offsets[size] = end;
        lengths[size] = data.length;
        capacities[size] = capacity;
        end += capacity;
        return size++;
    }

    /**
     * Replaces the content of a record.
     *
     * @param id   id of the record.
     * @param data new content of the record, which must not be empty.
     * @throws IllegalArgumentException       if the record is empty.
     * @throws IndexOutOfBoundsException      if there is no record with the provided id.
     * @throws ReconstructionStorageException if the file cannot be written.
     */
    void replace(final int id, final byte[] data) {
        Objects.checkIndex(id, size);
        checkNotEmpty(data);

        final var fits = data.length <= capacities[id];
        final var offset = fits ? offsets[id] : end;
        try {
            open();
            write(data, offset);
        } catch (final IOException e) {
            throw new ReconstructionStorageException("cannot replace record", e);
        }

        lengths[id] = data.length;
        if (!fits) {
            // a record that has grown once is likely to grow again, so spare room is left
            final var capacity = roundUp(data.length + CAPACITY_GRANULARITY);
            offsets[id] = offset;
            capacities[id] = capacity;
            end += capacity;
        }
    }

    /**
     * Gets the content of a record.
     *
     * @param id id of the record.
     * @return content of the record.
     * @throws IndexOutOfBoundsException      if there is no record with the provided id.
     * @throws ReconstructionStorageException if the file cannot be read.
     */
    byte[] read(final int id) {
        Objects.checkIndex(id, size);

        final var result = new byte[lengths[id]];
        try {
            readFully(ByteBuffer.wrap(result), offsets[id]);
        } catch (final IOException e) {
            throw new ReconstructionStorageException("cannot read record", e);
        }
        return result;
    }

    /**
     * Gets the content of several records. Records that are near in the file are read at once.
     *
     * @param ids ids of the records, in any order.
     * @return content of the records, in the order of the ids.
     * @throws IndexOutOfBoundsException      if there is no record with one of the provided ids.
     * @throws ReconstructionStorageException if the file cannot be read.
     */
    List<byte[]> read(final int[] ids) {
        for (final var id : ids) {
            Objects.checkIndex(id, size);
        }

        // positions of the requested ids, sorted by the position of their records in the file
        final var order = IntStream.range(0, ids.length).boxed()
                .sorted(Comparator.comparingLong((Integer i) -> offsets[ids[i]]))
                .mapToInt(Integer::intValue)
                .toArray();

        final var result = new byte[ids.length][];
        var first = 0;
        while (first < order.length) {
            first = readGroup(ids, order, first, result);
        }
        return Arrays.asList(result);
    }

    /**
     * Closes and deletes the file and forgets all records. A new file is created by the next record that is appended.
     * Nothing is done if there is no file.
     *
     * @throws ReconstructionStorageException if the file cannot be closed or deleted. Calling this method again tries
     *                                        to delete it again.
     */
    void delete() {
        size = 0;
        end = 0;
        if (path == null) {
            return;
        }

        final var oldChannel = channel;
        channel = null;
        try {
            try {
                if (oldChannel != null) {
                    oldChannel.close();
                }
            } finally {
                registry.delete(path);
                path = null;
            }
        } catch (final IOException e) {
            throw new ReconstructionStorageException("cannot delete file", e);
        }
    }

    /**
     * Creates and opens the file, if it is not open. Nothing is left on disk if this fails.
     *
     * @throws IOException if the file cannot be created or opened.
     */
    private void open() throws IOException {
        if (channel != null) {
            return;
        }

        final var newPath = factory.create(directory, prefix);
        registry.register(newPath);
        var opened = false;
        try {
            final var newChannel = factory.open(newPath);
            registry.attach(newPath, newChannel);
            path = newPath;
            channel = newChannel;
            opened = true;
        } finally {
            if (!opened) {
                registry.delete(newPath);
            }
        }
    }

    /**
     * Reads at once a record and the following ones that are near to it.
     *
     * @param ids    ids of the requested records.
     * @param order  positions within ids, sorted by the position of their records in the file.
     * @param first  position within order of the first record to be read.
     * @param result where the content of each record is set, at the position of its id.
     * @return position within order of the first record that has not been read.
     * @throws ReconstructionStorageException if the file cannot be read.
     */
    private int readGroup(final int[] ids, final int[] order, final int first, final byte[][] result) {
        final var start = offsets[ids[order[first]]];
        var stop = start + lengths[ids[order[first]]];
        var last = first + 1;
        while (last < order.length) {
            final var id = ids[order[last]];
            final var nextStop = offsets[id] + lengths[id];
            if (offsets[id] - stop > MAX_GAP || nextStop - start > MAX_READ_SIZE) {
                break;
            }
            stop = Math.max(stop, nextStop);
            last++;
        }

        final var buffer = bufferFor((int) (stop - start));
        try {
            readFully(buffer, start);
        } catch (final IOException e) {
            throw new ReconstructionStorageException("cannot read records", e);
        }

        for (var i = first; i < last; i++) {
            final var id = ids[order[i]];
            final var from = (int) (offsets[id] - start);
            result[order[i]] = Arrays.copyOfRange(buffer.array(), from, from + lengths[id]);
        }
        return last;
    }

    /**
     * Gets a buffer for a read. The reused buffer is returned unless a single record is longer than it.
     *
     * @param length number of bytes to be read.
     * @return buffer whose remaining bytes are the ones to be read.
     */
    private ByteBuffer bufferFor(final int length) {
        if (length > MAX_READ_SIZE) {
            return ByteBuffer.allocate(length);
        }

        if (readBuffer == null) {
            readBuffer = ByteBuffer.allocate(MAX_READ_SIZE);
        }
        return readBuffer.clear().limit(length);
    }

    /**
     * Fills a buffer with the content of the file.
     *
     * @param buffer   buffer to be filled.
     * @param position position of the file where reading starts.
     * @throws IOException if the file cannot be read or ends before the buffer is filled.
     */
    private void readFully(final ByteBuffer buffer, final long position) throws IOException {
        var current = position;
        while (buffer.hasRemaining()) {
            final var count = channel.read(buffer, current);
            if (count < 0) {
                throw new EOFException("unexpected end of file: " + path);
            }
            current += count;
        }
    }

    /**
     * Writes all bytes into the file.
     *
     * @param data     bytes to be written.
     * @param position position of the file where writing starts.
     * @throws IOException if the file cannot be written.
     */
    private void write(final byte[] data, final long position) throws IOException {
        final var buffer = ByteBuffer.wrap(data);
        var current = position;
        while (buffer.hasRemaining()) {
            current += channel.write(buffer, current);
        }
    }

    /**
     * Checks that a record has content.
     *
     * @param data content of the record.
     * @throws IllegalArgumentException if the record is empty.
     */
    private static void checkNotEmpty(final byte[] data) {
        if (data.length == 0) {
            throw new IllegalArgumentException("record must not be empty");
        }
    }

    /**
     * Rounds a length up to a multiple of {@link #CAPACITY_GRANULARITY}.
     *
     * @param length length to be rounded.
     * @return rounded length.
     */
    private static int roundUp(final int length) {
        return Math.multiplyExact(Math.ceilDiv(length, CAPACITY_GRANULARITY), CAPACITY_GRANULARITY);
    }
}
