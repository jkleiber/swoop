package io.github.jkleiber.trajopt;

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
    final double dt;
    final double solveTime;
    final double minDistance;
    final int closestPair;
    final int iterations;

    RawResult(
        int status,
        byte[] message,
        double[] controlPoints,
        double dt,
        double solveTime,
        double minDistance,
        int closestPair,
        int iterations) {
      this.status = status;
      this.message = new String(message, StandardCharsets.UTF_8);
      this.controlPoints = controlPoints;
      this.dt = dt;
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
   * Loads the library named by -Dtrajopt.library, else the one bundled in the jar for this
   * platform, else one on java.library.path.
   */
  private static void load() {
    String explicit = System.getProperty("trajopt.library");
    if (explicit != null) {
      System.load(Path.of(explicit).toAbsolutePath().toString());
      return;
    }

    String file = System.mapLibraryName("trajopt_jni");
    String resource = "/native/" + platform() + "/" + file;
    try (InputStream in = Native.class.getResourceAsStream(resource)) {
      // Not in the jar: try the system's library path.
      if (in == null) {
        try {
          System.loadLibrary("trajopt_jni");
          return;
        } catch (UnsatisfiedLinkError e) {
          throw new UnsatisfiedLinkError(
              "no trajopt native library for " + platform() + " in the jar or on java.library.path");
        }
      }

      // A library can only be loaded from a real file, so copy it out.
      Path dir = Files.createTempDirectory("trajopt");
      Path target = dir.resolve(file);
      target.toFile().deleteOnExit();
      dir.toFile().deleteOnExit();
      Files.copy(in, target, StandardCopyOption.REPLACE_EXISTING);
      System.load(target.toString());
    } catch (IOException e) {
      throw new IllegalStateException("could not extract " + resource, e);
    }
  }

  static String platform() {
    String os = System.getProperty("os.name").toLowerCase(Locale.ROOT);
    String arch = System.getProperty("os.arch").toLowerCase(Locale.ROOT);

    String osName = "linux";
    if (os.contains("win")) {
      osName = "windows";
    } else if (os.contains("mac")) {
      osName = "macos";
    }
    String archName =
        switch (arch) {
          case "amd64", "x86_64" -> "x86_64";
          case "aarch64", "arm64" -> "arm64";
          default -> arch;
        };
    return osName + "-" + archName;
  }
}
