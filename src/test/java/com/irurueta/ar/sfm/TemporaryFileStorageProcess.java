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
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.logging.Level;
import java.util.logging.Logger;

/**
 * A process that stores data in a {@link TemporaryFileReconstructionStorage} and ends without closing it.
 */
final class TemporaryFileStorageProcess {

    /**
     * Value of the second argument that makes the process end with {@code System.exit(0)} instead of returning.
     */
    static final String EXIT = "exit";

    /**
     * Value of the second argument that makes the process end by returning from its main method.
     */
    static final String RETURN = "return";

    /**
     * Text preceding the number of files in the output.
     */
    static final String FILES_PREFIX = "files=";

    /**
     * Logger of the number of files.
     */
    private static final Logger LOGGER = Logger.getLogger(TemporaryFileStorageProcess.class.getName());

    /**
     * Constructor.
     */
    private TemporaryFileStorageProcess() {
    }

    /**
     * Stores a camera, a point and a sample on disk, logs how many files there are and ends without closing the
     * storage.
     *
     * @param args directory of the files and how to end, either {@value #RETURN} or {@value #EXIT}.
     * @throws IOException if the directory cannot be listed.
     */
    public static void main(final String[] args) throws IOException {
        final var directory = Path.of(args[0]);
        final var storage = new TemporaryFileReconstructionStorage(TemporaryFileReconstructionStorageConfiguration
                .make()
                .setCamerasOnDisk(true)
                .setPointsOnDisk(true)
                .setSamplesOnDisk(true)
                .setDirectory(directory));
        storage.putCamera(new EstimatedCamera());
        final var point = new ReconstructedPoint3D();
        point.setId("0");
        storage.putPoints(List.of(point));
        final var sample = new Sample2D();
        sample.setId("0");
        storage.putSamples(List.of(sample));

        try (var files = Files.list(directory)) {
            final var message = FILES_PREFIX + files.count();
            LOGGER.log(Level.INFO, message);
        }

        if (EXIT.equals(args[1])) {
            System.exit(0);
        }
    }
}
