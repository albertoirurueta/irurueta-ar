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

import java.io.IOException;
import java.nio.channels.FileChannel;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;

/**
 * Creates and opens the temporary files where data of a reconstruction is stored.
 * <p>
 * It is an interface whose methods have a default implementation, so that the failures of the disk can be reproduced.
 */
interface TemporaryFileFactory {

    /**
     * Factory using the default implementation of all methods.
     */
    TemporaryFileFactory DEFAULT = new TemporaryFileFactory() {
    };

    /**
     * Suffix of the names of the files.
     */
    String SUFFIX = ".tmp";

    /**
     * Creates a new empty file. On POSIX systems, only its owner can read and write it.
     *
     * @param directory directory where the file is created, or null to use the temporary directory of the system.
     * @param prefix    prefix of the name of the file.
     * @return path of the new file.
     * @throws IOException if the file cannot be created, for instance because the directory does not exist.
     */
    default Path create(final Path directory, final String prefix) throws IOException {
        return directory != null
                ? Files.createTempFile(directory, prefix, SUFFIX) : Files.createTempFile(prefix, SUFFIX);
    }

    /**
     * Opens an existing file for reading and writing.
     *
     * @param path path of the file.
     * @return channel of the file, which must be closed by the caller.
     * @throws IOException if the file cannot be opened.
     */
    default FileChannel open(final Path path) throws IOException {
        return FileChannel.open(path, StandardOpenOption.READ, StandardOpenOption.WRITE);
    }
}
