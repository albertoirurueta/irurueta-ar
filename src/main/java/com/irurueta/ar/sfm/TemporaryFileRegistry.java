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

import java.io.Closeable;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.Consumer;

/**
 * Keeps the temporary files that exist, so that they are deleted when the virtual machine ends normally without them
 * having been deleted before.
 * <p>
 * A single shutdown hook, registered with the first file, closes and deletes all of them. {@code DELETE_ON_CLOSE} is
 * not used because on Unix it removes a file as soon as it is opened, and {@code File.deleteOnExit} is not used
 * because it never frees its entries.
 * <p>
 * This class is thread safe.
 */
final class TemporaryFileRegistry {

    /**
     * Registry of the files of this virtual machine.
     */
    static final TemporaryFileRegistry INSTANCE =
            new TemporaryFileRegistry(Runtime.getRuntime()::addShutdownHook);

    /**
     * Value kept for a file that has not been opened yet.
     */
    private static final Closeable NOT_OPEN = () -> {
    };

    /**
     * Files that exist, each with what must be closed before deleting it.
     */
    private final Map<Path, Closeable> files = new ConcurrentHashMap<>();

    /**
     * Registers a shutdown hook.
     */
    private final Consumer<Thread> hookRegistrar;

    /**
     * Indicates whether the shutdown hook has been registered.
     */
    private boolean hookRegistered;

    /**
     * Indicates whether the shutdown hook has started to run.
     */
    private boolean shuttingDown;

    /**
     * Creates an empty registry.
     *
     * @param hookRegistrar registers the shutdown hook. It throws {@link IllegalStateException} if the virtual machine
     *                      is already shutting down.
     */
    TemporaryFileRegistry(final Consumer<Thread> hookRegistrar) {
        this.hookRegistrar = hookRegistrar;
    }

    /**
     * Adds a file that has just been created.
     *
     * @param path path of the file.
     * @throws IOException if the virtual machine is shutting down, in which case the file is deleted.
     */
    synchronized void register(final Path path) throws IOException {
        if (!shuttingDown && !hookRegistered) {
            try {
                hookRegistrar.accept(new Thread(this::deleteAll, "temporary-file-cleanup"));
                hookRegistered = true;
            } catch (final IllegalStateException e) {
                shuttingDown = true;
            }
        }

        if (shuttingDown) {
            Files.deleteIfExists(path);
            throw new IOException("virtual machine is shutting down");
        }

        files.put(path, NOT_OPEN);
    }

    /**
     * Sets what must be closed before deleting a registered file, because on Windows an open file cannot be deleted.
     *
     * @param path    path of a registered file.
     * @param channel channel of the file.
     * @throws IOException if the file is no longer registered because the virtual machine is shutting down, in which
     *                     case the channel is closed.
     */
    synchronized void attach(final Path path, final Closeable channel) throws IOException {
        if (files.replace(path, channel) == null) {
            channel.close();
            throw new IOException("file is no longer registered: " + path);
        }
    }

    /**
     * Deletes a file, if it exists, and removes it from this registry. Its channel must have been closed before.
     * If the file cannot be deleted, it is kept in the registry, so that it is tried again when the virtual machine
     * ends.
     *
     * @param path path of the file.
     * @throws IOException if the file cannot be deleted.
     */
    void delete(final Path path) throws IOException {
        Files.deleteIfExists(path);
        files.remove(path);
    }

    /**
     * Indicates whether a file is registered.
     *
     * @param path path of the file.
     * @return true if the file is registered, false otherwise.
     */
    boolean contains(final Path path) {
        return files.containsKey(path);
    }

    /**
     * Closes and deletes all registered files. It is run by the shutdown hook. A failure with a file does not prevent
     * deleting the others.
     */
    private synchronized void deleteAll() {
        shuttingDown = true;
        files.forEach(this::closeAndDelete);
    }

    /**
     * Closes and deletes one file. Failures are ignored, since nothing can be done about them while the virtual machine
     * ends, but the file is deleted even if it cannot be closed.
     *
     * @param path    path of the file.
     * @param channel channel of the file.
     */
    private void closeAndDelete(final Path path, final Closeable channel) {
        try {
            try {
                channel.close();
            } finally {
                delete(path);
            }
        } catch (final IOException ignored) {
            // the file is kept in the registry, and there is nothing else to do
        }
    }
}
