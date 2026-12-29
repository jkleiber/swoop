package io.github.jkleiber.swoop;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.RejectedExecutionException;
import java.util.concurrent.locks.ReadWriteLock;
import java.util.concurrent.locks.ReentrantReadWriteLock;

/**
 * Plans fast, collision-free arm motions using the native C++ optimizer.
 *
 * <p>Thread safe. Create one planner per arm configuration at startup and keep it. Planning takes
 * milliseconds or more, so control loops should use {@link #planAsync} and keep following the
 * current trajectory until the new one arrives.
 */
public final class TrajectoryPlanner implements AutoCloseable {
  /**
   * Two collision shapes closer than their margin.
   *
   * @param pair as in {@link #collisionPairs()}
   * @param distance in metres, negative when they overlap
   */
  public record Contact(String pair, double distance) {}

  private final List<String> jointNames;
  private final List<String> collisionPairs;
  private final ReadWriteLock lock = new ReentrantReadWriteLock(); // write = free the handle
  private final ExecutorService executor =
      Executors.newSingleThreadExecutor(
          task -> {
            Thread thread = new Thread(task, "swoop-planner");
            thread.setDaemon(true);
            return thread;
          });
  private long handle;

  /**
   * @throws IllegalArgumentException naming the offending field if the configuration is invalid
   */
  public TrajectoryPlanner(ArmConfig config) {
    handle = Native.create(config.toJson().getBytes(StandardCharsets.UTF_8));
    try {
      String[] parts =
          new String(Native.describe(handle), StandardCharsets.UTF_8).split("\n\n", 2);
      jointNames = List.of(parts[0].split("\n"));
      collisionPairs = parts[1].isBlank() ? List.of() : List.of(parts[1].strip().split("\n"));
    } catch (RuntimeException | Error error) {
      // The caller gets no planner to close, so free the native one here.
      Native.destroy(handle);
      throw error;
    }
  }

  /** Actuated joints, in the order used by every array in this API. */
  public List<String> jointNames() {
    return jointNames;
  }

  /** Every pair of shapes being checked; print this to confirm the collision setup. */
  public List<String> collisionPairs() {
    return collisionPairs;
  }

  /** Plans on the calling thread. */
  public PlanResult plan(PlanRequest request) {
    lock.readLock().lock();
    try {
      Native.RawResult raw =
          Native.plan(
              openHandle(),
              request.start().position(),
              request.start().velocity(),
              request.start().acceleration(),
              request.goalPosition(),
              request.goalVelocity(),
              request.velocityScale(),
              request.accelerationScale());

      // Only a success has a trajectory. Status 0 is SUCCESS.
      Optional<Trajectory> trajectory =
          raw.status == 0
              ? Optional.of(new Trajectory(raw.controlPoints, jointNames.size(), raw.segmentTime))
              : Optional.empty();
      return new PlanResult(
          PlanResult.Status.values()[raw.status],
          raw.message,
          trajectory,
          raw.solveTime,
          raw.minDistance,
          raw.closestPair < 0 ? "" : collisionPairs.get(raw.closestPair));
    } finally {
      lock.readLock().unlock();
    }
  }

  /**
   * Plans on a background thread. Requests run one at a time, in order. The request is copied, so
   * its arrays may be reused as soon as this returns.
   *
   * <p>If the planner is closed before a request starts, its future fails with an {@link
   * IllegalStateException}.
   *
   * @throws IllegalStateException if the planner is already closed
   */
  public CompletableFuture<PlanResult> planAsync(PlanRequest request) {
    PlanRequest copy = request.copy();
    try {
      return CompletableFuture.supplyAsync(() -> plan(copy), executor);
    } catch (RejectedExecutionException error) {
      // Only close() shuts the executor down, and nothing limits the length of its queue.
      throw new IllegalStateException("planner is closed", error);
    }
  }

  /** Pairs closer than their margin at a joint position, closest first; empty means clear. */
  public List<Contact> contacts(double... position) {
    lock.readLock().lock();
    try {
      // The result alternates between pair number and distance.
      double[] raw = Native.contacts(openHandle(), position);
      List<Contact> out = new ArrayList<>();
      for (int i = 0; i < raw.length; i += 2) {
        out.add(new Contact(collisionPairs.get((int) raw[i]), raw[i + 1]));
      }
      return out;
    } finally {
      lock.readLock().unlock();
    }
  }

  private long openHandle() {
    if (handle == 0) {
      throw new IllegalStateException("planner is closed");
    }
    return handle;
  }

  /** Frees native memory, after waiting for any plan in progress. */
  @Override
  public void close() {
    executor.shutdown();
    lock.writeLock().lock();
    try {
      if (handle != 0) {
        Native.destroy(handle);
        handle = 0;
      }
    } finally {
      lock.writeLock().unlock();
    }
  }
}
