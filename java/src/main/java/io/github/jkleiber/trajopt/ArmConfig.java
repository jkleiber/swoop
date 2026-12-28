package io.github.jkleiber.trajopt;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * Description of an arm: its stages, limits and collision rules.
 *
 * <p>Load the same JSON file used by the visualizer with {@link #fromFile}, or assemble one in code
 * with {@link #builder}. The format is documented in docs/configuration.md. Contents are validated
 * when a {@link TrajectoryPlanner} is created.
 */
public final class ArmConfig {
  private final String json;

  private ArmConfig(String json) {
    this.json = json;
  }

  public static ArmConfig fromJson(String json) {
    return new ArmConfig(json);
  }

  public static ArmConfig fromFile(Path path) throws IOException {
    return new ArmConfig(Files.readString(path));
  }

  public static Builder builder(String name) {
    return new Builder(name);
  }

  public String toJson() {
    return json;
  }

  /** Assembles a configuration in code. May be modified and built again to make variants. */
  public static final class Builder {
    private final String name;
    private final List<Json> stages = new ArrayList<>();
    private final List<Json> baseShapes = new ArrayList<>();
    private final List<Json> obstacles = new ArrayList<>();
    private final List<Object> ignored = new ArrayList<>();
    private final List<Json> pairs = new ArrayList<>();
    private final Json collision = new Json();
    private final Json planner = new Json();
    private double[] gravity = {0, 0, -9.81};

    private Builder(String name) {
      this.name = name;
    }

    /** Adds a stage, attached to the previous one unless {@link Stage#parent} says otherwise. */
    public Builder stage(Stage stage) {
      stages.add(stage.json);
      return this;
    }

    /** Adds a shape fixed to the base. Not checked against stages attached directly to the base. */
    public Builder baseShape(Shape shape) {
      baseShapes.add(shape.json);
      return this;
    }

    /** Adds a fixed object in the world, checked against every stage. */
    public Builder obstacle(Shape shape) {
      obstacles.add(shape.json);
      return this;
    }

    public Builder gravity(double x, double y, double z) {
      gravity = new double[] {x, y, z};
      return this;
    }

    /** Default clearance in metres to keep between shapes. */
    public Builder collisionMargin(double metres) {
      collision.put("margin", metres);
      return this;
    }

    /** Checks only pairs added with {@link #checkCollision}, instead of all non-adjacent ones. */
    public Builder onlyExplicitCollisions() {
      collision.put("default", "none");
      return this;
    }

    /**
     * Stops checking two things against each other. Each is a "stage", "stage/shape", "base",
     * "base/shape", "world" or "world/obstacle".
     */
    public Builder ignoreCollision(String a, String b) {
      ignored.add(List.of(a, b));
      return this;
    }

    /** Checks two things (named as in {@link #ignoreCollision}) with their own margin. */
    public Builder checkCollision(String a, String b, double margin) {
      pairs.add(new Json().put("a", a).put("b", b).put("margin", margin));
      return this;
    }

    /** Sets a planner option such as "max_time" or "segments". */
    public Builder plannerOption(String option, double value) {
      planner.put(option, value);
      return this;
    }

    public ArmConfig build() {
      Json c = new Json().putAll(collision).put("ignore", ignored).put("pairs", pairs);
      return new ArmConfig(
          new Json()
              .put("name", name)
              .put("gravity", gravity)
              .put("base", new Json().put("collision", baseShapes))
              .put("obstacles", obstacles)
              .put("stages", stages)
              .put("collision", c)
              .put("planner", planner)
              .toString());
    }
  }

  /** One joint and the rigid link it moves. Distances in metres, angles in radians. */
  public static final class Stage {
    final Json json = new Json();
    private final List<Json> shapes = new ArrayList<>();

    private Stage(String name, String type, double x, double y, double z) {
      json.put("name", name).put("type", type).put("axis", new double[] {x, y, z});
      json.put("collision", shapes);
    }

    /** A stage that slides along an axis. */
    public static Stage linear(String name, double axisX, double axisY, double axisZ) {
      return new Stage(name, "linear", axisX, axisY, axisZ);
    }

    /** A stage that turns about an axis (right-hand rule). */
    public static Stage rotational(String name, double axisX, double axisY, double axisZ) {
      return new Stage(name, "rotational", axisX, axisY, axisZ);
    }

    /** Attaches to an earlier stage by name, or to "base". */
    public Stage parent(String stage) {
      json.put("parent", stage);
      return this;
    }

    /** Joint location in the parent stage's frame when the parent is at zero. */
    public Stage origin(double x, double y, double z) {
      return origin(x, y, z, 0, 0, 0);
    }

    public Stage origin(double x, double y, double z, double roll, double pitch, double yaw) {
      json.put("origin", pose(x, y, z, roll, pitch, yaw));
      return this;
    }

    public Stage limits(double min, double max, double velocity, double acceleration) {
      return limits(min, max, velocity, acceleration, Double.POSITIVE_INFINITY);
    }

    public Stage limits(
        double min, double max, double velocity, double acceleration, double jerk) {
      Json l = new Json().put("position", new double[] {min, max});
      l.put("velocity", velocity).put("acceleration", acceleration);
      if (jerk != Double.POSITIVE_INFINITY) {
        l.put("jerk", jerk);
      }
      json.put("limits", l);
      return this;
    }

    /** Moves with another stage's motor: position = ratio * leader + offset. */
    public Stage follow(String leader, double ratio, double offset) {
      json.put("follow", new Json().put("stage", leader).put("ratio", ratio).put("offset", offset));
      return this;
    }

    public Stage motor(Motor motor) {
      json.put("motor", motor.json);
      return this;
    }

    /** Mass in kg and centre of mass in this stage's frame. */
    public Stage mass(double mass, double comX, double comY, double comZ) {
      json.put("mass", mass).put("com", new double[] {comX, comY, comZ});
      return this;
    }

    /** Principal moments of inertia about the centre of mass, kg m^2. */
    public Stage inertia(double ixx, double iyy, double izz) {
      json.put("inertia", new double[] {ixx, iyy, izz});
      return this;
    }

    /** Adds a collision shape that moves with this stage. */
    public Stage shape(Shape shape) {
      shapes.add(shape.json);
      return this;
    }
  }

  /** Motors driving a stage. Current limits are per motor. */
  public static final class Motor {
    final Json json = new Json();

    private Motor() {}

    /** A known motor, e.g. "kraken_x60", "falcon_500", "neo" or "neo_vortex". */
    public static Motor preset(String type) {
      Motor m = new Motor();
      m.json.put("type", type);
      return m;
    }

    /** From a datasheet: N m, A, A, rad/s and V. */
    public static Motor custom(
        double stallTorque,
        double stallCurrent,
        double freeCurrent,
        double freeSpeed,
        double nominalVoltage) {
      Motor m = new Motor();
      m.json.put("stall_torque", stallTorque).put("stall_current", stallCurrent);
      m.json.put("free_current", freeCurrent).put("free_speed", freeSpeed);
      m.json.put("nominal_voltage", nominalVoltage);
      return m;
    }

    public Motor count(int motors) {
      json.put("count", motors);
      return this;
    }

    /** Motor turns per output turn. */
    public Motor gearRatio(double ratio) {
      json.put("gear_ratio", ratio);
      return this;
    }

    /** Converts rotation to travel for a linear stage. */
    public Motor drumRadius(double metres) {
      json.put("drum_radius", metres);
      return this;
    }

    public Motor efficiency(double fraction) {
      json.put("efficiency", fraction);
      return this;
    }

    public Motor rotorInertia(double kgM2) {
      json.put("rotor_inertia", kgM2);
      return this;
    }

    public Motor maxVoltage(double volts) {
      json.put("max_voltage", volts);
      return this;
    }

    public Motor currentLimits(double statorAmps, double supplyAmps) {
      json.put("stator_current", statorAmps).put("supply_current", supplyAmps);
      return this;
    }
  }

  /** Collision geometry in the owning stage's frame. */
  public static final class Shape {
    final Json json = new Json();

    private Shape(String name, String type) {
      json.put("name", name).put("type", type);
    }

    public static Shape sphere(String name, double x, double y, double z, double radius) {
      Shape s = new Shape(name, "sphere");
      s.json.put("center", new double[] {x, y, z}).put("radius", radius);
      return s;
    }

    /** All points within {@code radius} of the segment from one point to another. */
    public static Shape capsule(
        String name,
        double fromX,
        double fromY,
        double fromZ,
        double toX,
        double toY,
        double toZ,
        double radius) {
      Shape s = new Shape(name, "capsule");
      s.json.put("from", new double[] {fromX, fromY, fromZ});
      s.json.put("to", new double[] {toX, toY, toZ}).put("radius", radius);
      return s;
    }

    /** A box of the given full side lengths, centred on the frame until {@link #at} moves it. */
    public static Shape box(String name, double sizeX, double sizeY, double sizeZ) {
      Shape s = new Shape(name, "box");
      s.json.put("size", new double[] {sizeX, sizeY, sizeZ});
      return s;
    }

    /** Places a box. */
    public Shape at(double x, double y, double z, double roll, double pitch, double yaw) {
      json.put("origin", pose(x, y, z, roll, pitch, yaw));
      return this;
    }
  }

  private static Json pose(double x, double y, double z, double roll, double pitch, double yaw) {
    return new Json()
        .put("xyz", new double[] {x, y, z})
        .put("rpy", new double[] {roll, pitch, yaw});
  }
}
