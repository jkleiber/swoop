package io.github.jkleiber.swoop;

import java.util.Optional;

/**
 * Outcome of a planning request.
 *
 * @param message explanation when planning failed
 * @param trajectory present only on success, and then verified against every limit and collision
 *     pair
 * @param solveTime planning time in seconds
 * @param minDistance smallest distance between the {@code closestPair} shapes in metres,
 *     or infinity if planning failed or no pairs are checked
 * @param closestPair the pair that comes nearest to its margin during the motion, or empty if
 *     planning failed or no pairs are checked
 */
public record PlanResult(
    Status status,
    String message,
    Optional<Trajectory> trajectory,
    double solveTime,
    double minDistance,
    String closestPair) {

  /** Order matches PlanStatus in planner.hpp. */
  public enum Status {
    SUCCESS,
    INVALID_REQUEST,
    START_IN_COLLISION,
    GOAL_IN_COLLISION,
    NO_SOLUTION,
    TIMEOUT
  }

  public boolean isSuccess() {
    return status == Status.SUCCESS;
  }
}
