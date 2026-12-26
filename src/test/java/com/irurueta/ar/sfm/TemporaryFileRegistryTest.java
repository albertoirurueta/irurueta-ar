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

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.mockito.ArgumentCaptor;

import java.io.Closeable;
import java.io.IOException;
import java.nio.file.DirectoryNotEmptyException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.function.Consumer;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.doThrow;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;

/**
 * Tests {@link TemporaryFileRegistry}.
 */
class TemporaryFileRegistryTest {

    /**
     * Name of a file.
     */
    private static final String FIRST = "first";

    /**
     * Name of another file.
     */
    private static final String SECOND = "second";

    /**
     * Directory of the files of each test.
     */
    @TempDir
    private Path directory;

    /**
     * Receives the shutdown hook.
     */
    private Consumer<Thread> registrar;

    /**
     * Registry under test.
     */
    private TemporaryFileRegistry registry;

    /**
     * Creates the registry.
     */
    @BeforeEach
    @SuppressWarnings("unchecked")
    void setUp() {
        registrar = mock(Consumer.class);
        registry = new TemporaryFileRegistry(registrar);
    }

    /**
     * No hook is registered before the first file.
     */
    @Test
    void constructor_whenCalled_registersNoHook() {
        verify(registrar, never()).accept(any());
    }

    /**
     * A registered file is contained in the registry.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void register_whenFileCreated_containsIt() throws IOException {
        final var path = createFile(FIRST);

        registry.register(path);

        assertTrue(registry.contains(path));
    }

    /**
     * Only one hook is registered for several files.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void register_whenSeveralFiles_registersOneHook() throws IOException {
        registry.register(createFile(FIRST));
        registry.register(createFile(SECOND));

        verify(registrar, times(1)).accept(any());
    }

    /**
     * A file registered after the hook has run is deleted and an exception is thrown.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void register_whenHookHasRun_deletesFileAndThrowsIOException() throws IOException {
        registry.register(createFile(FIRST));
        runHook();
        final var path = createFile(SECOND);

        assertThrows(IOException.class, () -> registry.register(path));

        assertFalse(Files.exists(path));
        assertFalse(registry.contains(path));
    }

    /**
     * If the hook cannot be registered because the virtual machine is shutting down, the file is deleted and an
     * exception is thrown.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void register_whenShuttingDown_deletesFileAndThrowsIOException() throws IOException {
        doThrow(IllegalStateException.class).when(registrar).accept(any());
        final var path = createFile(FIRST);

        assertThrows(IOException.class, () -> registry.register(path));

        assertFalse(Files.exists(path));
        assertFalse(registry.contains(path));
    }

    /**
     * A channel attached to a file that is not registered is closed and an exception is thrown.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void attach_whenNotRegistered_closesChannelAndThrowsIOException() throws IOException {
        final var channel = mock(Closeable.class);
        final var path = createFile(FIRST);

        assertThrows(IOException.class, () -> registry.attach(path, channel));

        verify(channel).close();
    }

    /**
     * The hook closes the channels and deletes the files.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void register_whenHookRuns_closesChannelsAndDeletesFiles() throws IOException {
        final var channel = mock(Closeable.class);
        final var open = createFile(FIRST);
        final var notOpen = createFile(SECOND);
        registry.register(open);
        registry.attach(open, channel);
        registry.register(notOpen);

        runHook();

        verify(channel).close();
        assertFalse(Files.exists(open));
        assertFalse(Files.exists(notOpen));
        assertFalse(registry.contains(open));
        assertFalse(registry.contains(notOpen));
    }

    /**
     * A channel that cannot be closed does not prevent the hook from deleting all files.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void register_whenHookCannotCloseChannel_deletesAllFiles() throws IOException {
        final var channel = mock(Closeable.class);
        doThrow(IOException.class).when(channel).close();
        final var first = createFile(FIRST);
        final var second = createFile(SECOND);
        registry.register(first);
        registry.attach(first, channel);
        registry.register(second);

        runHook();

        assertFalse(Files.exists(first));
        assertFalse(Files.exists(second));
    }

    /**
     * A deleted file is removed from the registry.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenRegistered_deletesAndRemovesFile() throws IOException {
        final var path = createFile(FIRST);
        registry.register(path);

        registry.delete(path);

        assertFalse(Files.exists(path));
        assertFalse(registry.contains(path));
    }

    /**
     * A file that does not exist anymore is removed from the registry.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenFileDoesNotExist_removesFile() throws IOException {
        final var path = createFile(FIRST);
        registry.register(path);
        Files.delete(path);

        registry.delete(path);

        assertFalse(registry.contains(path));
    }

    /**
     * A file that cannot be deleted is kept in the registry.
     *
     * @throws IOException if the files cannot be accessed.
     */
    @Test
    void delete_whenDeletionFails_keepsFile() throws IOException {
        final var path = Files.createDirectory(directory.resolve(FIRST));
        Files.createFile(path.resolve(SECOND));
        registry.register(path);

        assertThrows(DirectoryNotEmptyException.class, () -> registry.delete(path));

        assertTrue(registry.contains(path));
    }

    /**
     * Creates an empty file.
     *
     * @param name name of the file.
     * @return path of the file.
     * @throws IOException if the file cannot be created.
     */
    private Path createFile(final String name) throws IOException {
        return Files.createFile(directory.resolve(name));
    }

    /**
     * Runs the registered shutdown hook in the current thread.
     */
    private void runHook() {
        final var captor = ArgumentCaptor.forClass(Thread.class);
        verify(registrar).accept(captor.capture());
        captor.getValue().run();
    }
}
