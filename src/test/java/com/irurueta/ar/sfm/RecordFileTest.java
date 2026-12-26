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

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.channels.FileChannel;
import java.nio.file.FileSystems;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.PosixFilePermissions;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Consumer;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;
import static org.mockito.AdditionalAnswers.delegatesTo;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.ArgumentMatchers.anyLong;
import static org.mockito.ArgumentMatchers.anyString;
import static org.mockito.Mockito.CALLS_REAL_METHODS;
import static org.mockito.Mockito.doAnswer;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;

/**
 * Tests {@link RecordFile}.
 */
class RecordFileTest {

    /**
     * Prefix of the name of the files.
     */
    private static final String PREFIX = "record-";

    /**
     * Length of a short record.
     */
    private static final int SHORT_LENGTH = 10;

    /**
     * Length of a record.
     */
    private static final int LENGTH = 100;

    /**
     * Length of a record that does not fit in the place of the previous one.
     */
    private static final int LONG_LENGTH = 300;

    /**
     * Length of a record longer than the buffer used to read several records.
     */
    private static final int HUGE_LENGTH = RecordFile.MAX_READ_SIZE + 1;

    /**
     * Number of records, enough to make the arrays grow and to need several reads.
     */
    private static final int MANY_RECORDS = 2000;

    /**
     * Maximum number of bytes written by each call when writes are partial.
     */
    private static final int PARTIAL_WRITE = 7;

    /**
     * Content of the third record written by a test.
     */
    private static final int THIRD = 3;

    /**
     * Content of the fourth record written by a test.
     */
    private static final int FOURTH = 4;

    /**
     * Content of the fifth record written by a test.
     */
    private static final int FIFTH = 5;

    /**
     * Permissions of a file that only its owner can read and write.
     */
    private static final String OWNER_ONLY = "rw-------";

    /**
     * Directory of the files of each test.
     */
    @TempDir
    private Path directory;

    /**
     * Factory whose methods can be made to fail.
     */
    private TemporaryFileFactory factory;

    /**
     * File under test.
     */
    private RecordFile file;

    /**
     * Creates the file under test.
     */
    @BeforeEach
    void setUp() {
        factory = mock(TemporaryFileFactory.class, CALLS_REAL_METHODS);
        file = new RecordFile(directory, PREFIX, factory);
    }

    /**
     * Deletes the file.
     */
    @AfterEach
    void tearDown() {
        file.delete();
    }

    /**
     * No file exists before the first record.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void constructor_whenCalled_createsNoFile() throws IOException {
        assertEquals(List.of(), files());
        assertEquals(List.of(), file.read(new int[0]));
    }

    /**
     * Appended records have consecutive ids and are read back.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenSeveralRecords_readsThemBack() throws IOException {
        final var first = record(SHORT_LENGTH, 1);
        final var second = record(LENGTH, 2);

        assertEquals(0, file.append(first));
        assertEquals(1, file.append(second));

        assertArrayEquals(first, file.read(0));
        assertArrayEquals(second, file.read(1));
        assertEquals(1, files().size());
    }

    /**
     * Without a directory, the file is created in the temporary directory of the system.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenNoDirectory_usesSystemTemporaryDirectory() throws IOException {
        final var created = new AtomicReference<Path>();
        doAnswer(invocation -> {
            final var path = (Path) invocation.callRealMethod();
            created.set(path);
            return path;
        }).when(factory).create(any(), anyString());
        file = new RecordFile(null, PREFIX, factory);

        file.append(record(LENGTH, 1));

        final var temporaryDirectory = Path.of(System.getProperty("java.io.tmpdir"));
        assertTrue(Files.isSameFile(temporaryDirectory, created.get().getParent()));
    }

    /**
     * An empty record cannot be appended and no file is created.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenRecordIsEmpty_throwsIllegalArgumentException() throws IOException {
        assertThrows(IllegalArgumentException.class, () -> file.append(new byte[0]));

        assertEquals(List.of(), files());
    }

    /**
     * On POSIX systems, only the owner can read and write the file.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenPosixSystem_createsOwnerOnlyFile() throws IOException {
        assumeTrue(FileSystems.getDefault().supportedFileAttributeViews().contains("posix"));

        file.append(record(LENGTH, 1));

        final var permissions = Files.getPosixFilePermissions(files().getFirst());
        assertEquals(PosixFilePermissions.fromString(OWNER_ONLY), permissions);
    }

    /**
     * Records written by several partial writes are complete.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenWritesArePartial_writesWholeRecord() throws IOException {
        final var channels = spyChannels(channel -> {
        });
        final var expected = record(LENGTH, 1);
        file.append(record(SHORT_LENGTH, 2));
        final var channel = channels.get();
        doAnswer(invocation -> {
            final var source = invocation.<ByteBuffer>getArgument(0);
            final var limit = source.limit();
            source.limit(Math.min(limit, source.position() + PARTIAL_WRITE));
            final var written = (int) delegatesTo(channels.real()).answer(invocation);
            source.limit(limit);
            return written;
        }).when(channel).write(any(ByteBuffer.class), anyLong());

        final var id = file.append(expected);

        assertArrayEquals(expected, file.read(id));
    }

    /**
     * A missing directory makes the append fail without creating any file.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenDirectoryDoesNotExist_throwsAndCreatesNoFile() throws IOException {
        final var missing = directory.resolve("missing");
        file = new RecordFile(missing, PREFIX, factory);

        final var exception = assertThrows(ReconstructionStorageException.class,
                () -> file.append(record(LENGTH, 1)));

        assertInstanceOf(IOException.class, exception.getCause());
        assertEquals(List.of(), files());
    }

    /**
     * A file that cannot be opened is deleted.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenOpenFails_throwsAndLeavesNoFile() throws IOException {
        doThrow(IOException.class).when(factory).open(any());

        final var exception = assertThrows(ReconstructionStorageException.class,
                () -> file.append(record(LENGTH, 1)));

        assertInstanceOf(IOException.class, exception.getCause());
        assertEquals(List.of(), files());
    }

    /**
     * A record that cannot be written is not added.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenWriteFails_throwsAndAddsNoRecord() throws IOException {
        spyChannels(RecordFileTest::failWrites);

        final var exception = assertThrows(ReconstructionStorageException.class,
                () -> file.append(record(LENGTH, 1)));

        assertInstanceOf(IOException.class, exception.getCause());
        assertThrows(IndexOutOfBoundsException.class, () -> file.read(0));
    }

    /**
     * A file cannot be created once the virtual machine is shutting down, and none is left.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void append_whenShuttingDown_throwsAndLeavesNoFile() throws IOException {
        final Consumer<Thread> registrar = hook -> {
            throw new IllegalStateException();
        };
        file = new RecordFile(directory, PREFIX, factory, new TemporaryFileRegistry(registrar));

        assertThrows(ReconstructionStorageException.class, () -> file.append(record(LENGTH, 1)));

        assertEquals(List.of(), files());
    }

    /**
     * Records replaced by others of equal, shorter and longer length are read back, without changing their neighbours.
     */
    @Test
    void replace_whenDifferentLengths_readsNewContent() {
        final var previous = record(LENGTH, 1);
        final var next = record(LENGTH, 2);
        file.append(previous);
        final var id = file.append(record(LENGTH, 3));
        file.append(next);

        for (final var length : new int[]{LENGTH, SHORT_LENGTH, LENGTH, LONG_LENGTH, LONG_LENGTH + SHORT_LENGTH}) {
            final var expected = record(length, length);

            file.replace(id, expected);

            assertArrayEquals(expected, file.read(id));
            assertArrayEquals(previous, file.read(0));
            assertArrayEquals(next, file.read(2));
        }
    }

    /**
     * A record that fits in its capacity is written in place, and one that has moved has room to grow.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void replace_whenRecordFits_doesNotGrowFile() throws IOException {
        final var id = file.append(record(SHORT_LENGTH, 1));
        file.append(record(SHORT_LENGTH, 2));
        file.replace(id, record(LENGTH, THIRD));
        final var size = Files.size(files().getFirst());

        file.replace(id, record(LENGTH + RecordFile.CAPACITY_GRANULARITY, FOURTH));
        file.replace(id, record(SHORT_LENGTH, FIFTH));

        assertTrue(Files.size(files().getFirst()) <= size + RecordFile.CAPACITY_GRANULARITY);
        assertArrayEquals(record(SHORT_LENGTH, FIFTH), file.read(id));
    }

    /**
     * An empty record cannot replace another one.
     */
    @Test
    void replace_whenRecordIsEmpty_throwsIllegalArgumentException() {
        final var id = file.append(record(LENGTH, 1));

        assertThrows(IllegalArgumentException.class, () -> file.replace(id, new byte[0]));
    }

    /**
     * A record that does not exist cannot be replaced.
     */
    @Test
    void replace_whenUnknownId_throwsIndexOutOfBoundsException() {
        final var data = record(LENGTH, 1);

        assertThrows(IndexOutOfBoundsException.class, () -> file.replace(0, data));
    }

    /**
     * A failed write makes the replacement fail.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void replace_whenWriteFails_throwsReconstructionStorageException() throws IOException {
        final var channels = spyChannels(channel -> {
        });
        final var id = file.append(record(LENGTH, 1));
        failWrites(channels.get());

        final var exception = assertThrows(ReconstructionStorageException.class,
                () -> file.replace(id, record(LONG_LENGTH, 2)));

        assertInstanceOf(IOException.class, exception.getCause());
        assertArrayEquals(record(LENGTH, 1), file.read(id));
    }

    /**
     * A record that does not exist cannot be read, either alone or with others.
     */
    @Test
    void read_whenUnknownId_throwsIndexOutOfBoundsException() {
        file.append(record(LENGTH, 1));

        assertThrows(IndexOutOfBoundsException.class, () -> file.read(1));
        assertThrows(IndexOutOfBoundsException.class, () -> file.read(new int[]{0, -1}));
    }

    /**
     * Several records are given in the requested order, including repeated, moved, far and very long ones.
     */
    @Test
    void read_whenSeveralIds_givesRecordsInRequestedOrder() {
        for (var i = 0; i < MANY_RECORDS; i++) {
            file.append(record(LENGTH, i));
        }
        file.replace(1, record(LONG_LENGTH, 1));
        file.replace(2, record(HUGE_LENGTH, 2));
        final var ids = new int[]{MANY_RECORDS - 1, 2, 0, 1, 3, 3, MANY_RECORDS / 2, 4};

        final var result = file.read(ids);

        assertEquals(ids.length, result.size());
        for (var i = 0; i < ids.length; i++) {
            assertArrayEquals(file.read(ids[i]), result.get(i));
        }
        assertArrayEquals(record(HUGE_LENGTH, 2), result.get(1));
    }

    /**
     * Records that are near in the file are read at once.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void read_whenRecordsAreNear_readsOnce() throws IOException {
        final var channels = spyChannels(channel -> {
        });
        file.append(record(LENGTH, 0));
        file.append(record(LENGTH, 1));
        file.append(record(LENGTH, 2));

        final var result = file.read(new int[]{2, 0, 1});

        assertArrayEquals(record(LENGTH, 2), result.getFirst());
        verify(channels.get(), times(1)).read(any(ByteBuffer.class), anyLong());
    }

    /**
     * A failed read, of one record or several, is reported with its cause.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void read_whenReadFails_throwsReconstructionStorageException() throws IOException {
        final var channels = spyChannels(channel -> {
        });
        file.append(record(LENGTH, 1));
        doThrow(IOException.class).when(channels.get()).read(any(ByteBuffer.class), anyLong());
        final var ids = new int[]{0};

        final var single = assertThrows(ReconstructionStorageException.class, () -> file.read(0));
        final var several = assertThrows(ReconstructionStorageException.class, () -> file.read(ids));

        assertInstanceOf(IOException.class, single.getCause());
        assertInstanceOf(IOException.class, several.getCause());
    }

    /**
     * A file that has been truncated is reported.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void read_whenFileIsTruncated_throwsReconstructionStorageException() throws IOException {
        file.append(record(LENGTH, 1));
        Files.write(files().getFirst(), new byte[0]);

        assertThrows(ReconstructionStorageException.class, () -> file.read(0));
    }

    /**
     * The file is deleted, records are forgotten and calling again does nothing.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenCalledTwice_deletesFile() throws IOException {
        file.append(record(LENGTH, 1));

        file.delete();

        assertEquals(List.of(), files());
        assertThrows(IndexOutOfBoundsException.class, () -> file.read(0));
        assertDoesNotThrow(file::delete);
    }

    /**
     * After deleting, the next record creates a new file and ids start again.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenAppendingAgain_createsNewFile() throws IOException {
        file.append(record(LENGTH, 1));
        file.delete();
        final var expected = record(SHORT_LENGTH, 2);

        assertEquals(0, file.append(expected));

        assertArrayEquals(expected, file.read(0));
        assertEquals(1, files().size());
    }

    /**
     * Without records, nothing is done.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenNoFile_doesNothing() throws IOException {
        file.delete();

        verify(factory, never()).create(any(), anyString());
    }

    /**
     * The file is deleted after a failed operation.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenAfterFailure_deletesFile() throws IOException {
        spyChannels(RecordFileTest::failWrites);
        assertThrows(ReconstructionStorageException.class, () -> file.append(record(LENGTH, 1)));

        file.delete();

        assertEquals(List.of(), files());
    }

    /**
     * The file is deleted even if closing its channel fails.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenCloseFails_throwsAndDeletesFile() throws IOException {
        final var channels = spyChannels(channel -> {
        });
        file.append(record(LENGTH, 1));
        doThrow(IOException.class).when(channels.get()).close();

        final var exception = assertThrows(ReconstructionStorageException.class, file::delete);

        assertInstanceOf(IOException.class, exception.getCause());
        assertEquals(List.of(), files());
        channels.real().close();
    }

    /**
     * A failed deletion is reported, and it is tried again by the next call.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenDeletionFails_canBeRetried() throws IOException {
        file.append(record(LENGTH, 1));
        final var path = files().getFirst();
        Files.delete(path);
        final var child = Files.createFile(Files.createDirectory(path).resolve("child"));

        assertThrows(ReconstructionStorageException.class, file::delete);
        Files.delete(child);
        file.delete();

        assertEquals(List.of(), files());
    }

    /**
     * Makes the factory open channels that forward to real ones and whose methods can be stubbed.
     *
     * @param setUp configures each new channel.
     * @return the last opened channel.
     * @throws IOException never, it is only declared by the stubbed method.
     */
    private Channels spyChannels(final ChannelSetUp setUp) throws IOException {
        final var channels = new Channels(new AtomicReference<>(), new AtomicReference<>());
        doAnswer(invocation -> {
            final var real = (FileChannel) invocation.callRealMethod();
            final var channel = mock(FileChannel.class, delegatesTo(real));
            setUp.apply(channel);
            channels.realReference().set(real);
            channels.spyReference().set(channel);
            return channel;
        }).when(factory).open(any());
        return channels;
    }

    /**
     * Gets the files of the directory of the test.
     *
     * @return files of the directory.
     * @throws IOException if the directory cannot be listed.
     */
    private List<Path> files() throws IOException {
        try (final var paths = Files.list(directory)) {
            return paths.toList();
        }
    }

    /**
     * Makes all writes of a channel fail.
     *
     * @param channel mocked channel.
     * @throws IOException never, it is only declared by the stubbed method.
     */
    private static void failWrites(final FileChannel channel) throws IOException {
        doThrow(IOException.class).when(channel).write(any(ByteBuffer.class), anyLong());
    }

    /**
     * Creates the content of a record.
     *
     * @param length number of bytes.
     * @param value  value of all bytes.
     * @return content of the record.
     */
    private static byte[] record(final int length, final int value) {
        final var result = new byte[length];
        Arrays.fill(result, (byte) value);
        return result;
    }

    /**
     * Configures a mocked channel.
     */
    @FunctionalInterface
    private interface ChannelSetUp {

        /**
         * Configures a channel.
         *
         * @param channel mocked channel.
         * @throws IOException if stubbing a method that declares it.
         */
        void apply(FileChannel channel) throws IOException;
    }

    /**
     * The last opened channel.
     *
     * @param spyReference  mocked channel used by the file under test.
     * @param realReference channel to which the mocked one forwards.
     */
    private record Channels(AtomicReference<FileChannel> spyReference, AtomicReference<FileChannel> realReference) {

        /**
         * Gets the mocked channel.
         *
         * @return the mocked channel.
         */
        private FileChannel get() {
            return spyReference.get();
        }

        /**
         * Gets the real channel.
         *
         * @return the real channel.
         */
        private FileChannel real() {
            return realReference.get();
        }
    }
}
