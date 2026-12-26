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

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Duration;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

import static org.junit.jupiter.api.Assertions.fail;

/**
 * Runs a class with a {@code main} method in another virtual machine, with the class path of the tests.
 */
final class JavaProcess {

    /**
     * Constructor.
     */
    private JavaProcess() {
    }

    /**
     * Runs a class in a new virtual machine and waits for it to end. A process that does not end within the time limit
     * is destroyed and makes the test fail.
     *
     * @param mainClass  class with the main method.
     * @param jvmOptions options of the virtual machine, such as the maximum size of the heap.
     * @param arguments  arguments of the main method.
     * @param timeLimit  maximum duration of the process.
     * @return exit code and output of the process.
     * @throws IOException          if the process cannot be started or its output cannot be read.
     * @throws InterruptedException if the thread is interrupted while waiting.
     */
    static Result run(final Class<?> mainClass, final List<String> jvmOptions, final List<String> arguments,
                      final Duration timeLimit) throws IOException, InterruptedException {
        final var command = new ArrayList<String>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        command.addAll(jvmOptions);
        command.add("-cp");
        command.add(System.getProperty("java.class.path"));
        command.add(mainClass.getName());
        command.addAll(arguments);

        // the output goes to a file, so that the process never blocks on a full pipe
        final var output = Files.createTempFile("java-process", ".log");
        try {
            final var process = new ProcessBuilder(command)
                    .redirectErrorStream(true)
                    .redirectOutput(new File(output.toString()))
                    .start();
            try {
                if (!process.waitFor(timeLimit.toMillis(), TimeUnit.MILLISECONDS)) {
                    fail("process did not end within " + timeLimit + ":\n" + Files.readString(output));
                }
                return new Result(process.exitValue(), Files.readString(output));
            } finally {
                process.destroyForcibly().waitFor();
            }
        } finally {
            Files.delete(output);
        }
    }

    /**
     * How a process ended.
     *
     * @param exitCode exit code of the process.
     * @param output   standard output and standard error of the process.
     */
    record Result(int exitCode, String output) {
    }
}
