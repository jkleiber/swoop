package io.github.jkleiber.trajopt;

import java.util.Optional;

/**
 * Outcome of a planning request.
 *
 * @param message explanation when planning failed
 * @param trajectory present only on success, and then verified against every limit and collision
 *     pair
 * @param solveTime planning time in seconds
 * @param minDistance smallest clearance along the motion in metres (a lower bound when large)
 * @param closestPair the shapes that come closest, or empty if there are no collision pairs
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
