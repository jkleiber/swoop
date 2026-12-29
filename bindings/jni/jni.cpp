// Native side of io.github.jkleiber.swoop.TrajectoryPlanner.
#include <jni.h>

#include <stdexcept>

#include "swoop/config.hpp"

using namespace swoop;

namespace {

std::string toString(JNIEnv* env, jbyteArray utf8) {
  std::string out(env->GetArrayLength(utf8), '\0');
  env->GetByteArrayRegion(utf8, 0, static_cast<jsize>(out.size()),
                          reinterpret_cast<jbyte*>(out.data()));
  return out;
}

VecX toVector(JNIEnv* env, jdoubleArray array) {
  if (!array) {
    return {};
  }
  VecX vector(env->GetArrayLength(array));
  env->GetDoubleArrayRegion(array, 0, static_cast<jsize>(vector.size()), vector.data());
  return vector;
}

jdoubleArray toArray(JNIEnv* env, const double* data, size_t size) {
  jdoubleArray array = env->NewDoubleArray(static_cast<jsize>(size));
  if (array) {
    env->SetDoubleArrayRegion(array, 0, static_cast<jsize>(size), data);
  }
  return array;
}

// UTF-8 bytes, because JNI strings use a different "modified" encoding.
jbyteArray toBytes(JNIEnv* env, const std::string& text) {
  jbyteArray array = env->NewByteArray(static_cast<jsize>(text.size()));
  if (array) {
    env->SetByteArrayRegion(array, 0, static_cast<jsize>(text.size()),
                            reinterpret_cast<const jbyte*>(text.data()));
  }
  return array;
}

// Runs `action`, turning C++ exceptions into Java ones.
template <class F>
auto guarded(JNIEnv* env, F&& action) -> decltype(action()) {
  const char* type = "java/lang/IllegalStateException";
  std::string message;
  try {
    return action();
  } catch (const std::invalid_argument& error) {
    type = "java/lang/IllegalArgumentException";
    message = error.what();
  } catch (const std::exception& error) {
    message = error.what();
  } catch (...) {
    message = "unknown native error";
  }
  if (env->ExceptionCheck()) {
    return {};
  }

  // FindClass throws an exception of its own if it fails.
  jclass exception = env->FindClass(type);
  if (exception) {
    env->ThrowNew(exception, message.c_str());
  }
  return {};
}

const Planner& planner(jlong handle) { return *reinterpret_cast<const Planner*>(handle); }

}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_io_github_jkleiber_swoop_Native_create(JNIEnv* env, jclass,
                                                                    jbyteArray json) {
  return guarded(env, [&]() -> jlong {
    Config config = parseConfig(toString(env, json));
    return reinterpret_cast<jlong>(new Planner(std::move(config.model), config.options));
  });
}

JNIEXPORT void JNICALL Java_io_github_jkleiber_swoop_Native_destroy(JNIEnv*, jclass, jlong handle) {
  delete reinterpret_cast<Planner*>(handle);
}

// Newline-separated names: joints, then a blank line, then collision pairs.
JNIEXPORT jbyteArray JNICALL Java_io_github_jkleiber_swoop_Native_describe(JNIEnv* env, jclass,
                                                                           jlong handle) {
  return guarded(env, [&] {
    const RobotModel& model = planner(handle).model();
    std::string text;
    for (const Dof& dof : model.dofs) {
      text += dof.name + "\n";
    }
    text += "\n";
    for (size_t i = 0; i < model.pairs.size(); ++i) {
      text += model.pairName(static_cast<int>(i)) + "\n";
    }
    return toBytes(env, text);
  });
}

// Flat [pair index, distance, ...].
JNIEXPORT jdoubleArray JNICALL Java_io_github_jkleiber_swoop_Native_contacts(
    JNIEnv* env, jclass, jlong handle, jdoubleArray position) {
  return guarded(env, [&] {
    const RobotModel& model = planner(handle).model();
    const VecX pose = toVector(env, position);
    if (pose.size() != model.numDofs() || !pose.allFinite()) {
      throw std::invalid_argument("position needs " + std::to_string(model.numDofs()) +
                                  " finite values");
    }

    std::vector<double> out;
    for (const auto& contact : model.contacts(pose)) {
      out.insert(out.end(), {static_cast<double>(contact.pair), contact.distance});
    }
    return toArray(env, out.data(), out.size());
  });
}

JNIEXPORT jobject JNICALL Java_io_github_jkleiber_swoop_Native_plan(
    JNIEnv* env, jclass, jlong handle, jdoubleArray start_position, jdoubleArray start_velocity,
    jdoubleArray start_acceleration, jdoubleArray goal_position, jdoubleArray goal_velocity,
    jdouble velocity_scale, jdouble acceleration_scale) {
  return guarded(env, [&]() -> jobject {
    // Convert the request. A null array becomes an empty vector, meaning "not given".
    PlanRequest req;
    req.start_position = toVector(env, start_position);
    req.start_velocity = toVector(env, start_velocity);
    req.start_acceleration = toVector(env, start_acceleration);
    req.goal_position = toVector(env, goal_position);
    req.goal_velocity = toVector(env, goal_velocity);
    req.velocity_scale = velocity_scale;
    req.acceleration_scale = acceleration_scale;

    const PlanResult result = planner(handle).plan(req);
    const MatX& points = result.trajectory.controlPoints();

    // Build the Java result. A null return leaves the Java exception pending.
    jclass type = env->FindClass("io/github/jkleiber/swoop/Native$RawResult");
    if (!type) {
      return nullptr;
    }
    jmethodID init = env->GetMethodID(type, "<init>", "(I[B[DDDDII)V");
    if (!init) {
      return nullptr;
    }

    // Stop if either allocation runs out of memory: JNI forbids most calls while the resulting
    // OutOfMemoryError is pending.
    jbyteArray message = toBytes(env, result.message);
    if (!message) {
      return nullptr;
    }
    jdoubleArray control_points = toArray(env, points.data(), static_cast<size_t>(points.size()));
    if (!control_points) {
      return nullptr;
    }

    // The arguments follow the constructor signature above.
    return env->NewObject(
        type, init, static_cast<jint>(result.status), message, control_points,
        result.trajectory.segmentTime(), result.solve_time, result.validation.min_distance,
        static_cast<jint>(result.validation.closest_pair), static_cast<jint>(result.iterations));
  });
}

}  // extern "C"
