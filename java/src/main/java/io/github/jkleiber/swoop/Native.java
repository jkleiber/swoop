package io.github.jkleiber.swoop;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.Locale;

/** JNI entry points and native library loading. */
final class Native {
  private Native() {}

  static {
    load();
  }

  /** Mirrors the constructor call in bindings/jni/jni.cpp. */
  static final class RawResult {
    final int status;
    final String message;
    final double[] controlPoints;
    final double segmentTime;
    final double solveTime;
    final double minDistance;
    final int closestPair;
    final int iterations;

    RawResult(
        int status,
        byte[] message,
        double[] controlPoints,
        double segmentTime,
        double solveTime,
        double minDistance,
        int closestPair,
        int iterations) {
      this.status = status;
      this.message = new String(message, StandardCharsets.UTF_8);
      this.controlPoints = controlPoints;
      this.segmentTime = segmentTime;
      this.solveTime = solveTime;
      this.minDistance = minDistance;
      this.closestPair = closestPair;
      this.iterations = iterations;
    }
  }

  static native long create(byte[] json);

  static native void destroy(long handle);

  static native byte[] describe(long handle);

  static native double[] contacts(long handle, double[] position);

  static native RawResult plan(
      long handle,
      double[] startPosition,
      double[] startVelocity,
      double[] startAcceleration,
      double[] goalPosition,
      double[] goalVelocity,
      double velocityScale,
      double accelerationScale);

  /**
   * Loads the library named by -Dswoop.library, else the one bundled in the jar for this
   * platform, else one on java.library.path.
   */
  private static void load() {
    String explicit = System.getProperty("swoop.library");
    if (explicit != null) {
      System.load(Path.of(explicit).toAbsolutePath().toString());
      return;
    }

    String file = System.mapLibraryName("swoop_jni");
    String resource = "/native/" + platform() + "/" + file;
    try (InputStream library = Native.class.getResourceAsStream(resource)) {
      // Not in the jar: try the system's library path.
      if (library == null) {
        try {
          System.loadLibrary("swoop_jni");
          return;
        } catch (UnsatisfiedLinkError error) {
          throw new UnsatisfiedLinkError(
              "no swoop native library for " + platform() + " in the jar or on java.library.path");
        }
      }

      // A library can only be loaded from a real file, so copy it out.
      Path dir = Files.createTempDirectory("swoop");
      Path target = dir.resolve(file);
      try {
        Files.copy(library, target, StandardCopyOption.REPLACE_EXISTING);
        System.load(target.toString());
      } finally {
        // Linux and macOS keep a loaded library after its file is gone, so nothing is left behind
        // even if the program is killed. Windows refuses to delete it, and leaves it in the
        // temporary folder.
        target.toFile().delete();
        dir.toFile().delete();
      }
    } catch (IOException error) {
      throw new IllegalStateException("could not extract " + resource, error);
    }
  }

  static String platform() {
    String system = System.getProperty("os.name").toLowerCase(Locale.ROOT);
    String processor = System.getProperty("os.arch").toLowerCase(Locale.ROOT);

    String osName = "linux";
    if (system.contains("win")) {
      osName = "windows";
    } else if (system.contains("mac")) {
      osName = "macos";
    }
    String archName =
        switch (processor) {
          case "amd64", "x86_64" -> "x86_64";
          case "aarch64", "arm64" -> "arm64";
          default -> processor;
        };
    return osName + "-" + archName;
  }
}
