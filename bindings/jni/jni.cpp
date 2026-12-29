// Native side of io.github.jkleiber.trajopt.TrajectoryPlanner.
#include <jni.h>

#include <stdexcept>

#include "trajopt/config.hpp"

using namespace trajopt;

namespace {

std::string toString(JNIEnv* env, jbyteArray utf8) {
  std::string out(env->GetArrayLength(utf8), '\0');
  env->GetByteArrayRegion(utf8, 0, static_cast<jsize>(out.size()), reinterpret_cast<jbyte*>(out.data()));
  return out;
}

VecX toVector(JNIEnv* env, jdoubleArray a) {
  if (!a) {
    return {};
  }
  VecX v(env->GetArrayLength(a));
  env->GetDoubleArrayRegion(a, 0, static_cast<jsize>(v.size()), v.data());
  return v;
}

jdoubleArray toArray(JNIEnv* env, const double* data, size_t size) {
  jdoubleArray a = env->NewDoubleArray(static_cast<jsize>(size));
  if (a) {
    env->SetDoubleArrayRegion(a, 0, static_cast<jsize>(size), data);
  }
  return a;
}

// UTF-8 bytes, because JNI strings use a different "modified" encoding.
jbyteArray toBytes(JNIEnv* env, const std::string& s) {
  jbyteArray a = env->NewByteArray(static_cast<jsize>(s.size()));
  if (a) {
    env->SetByteArrayRegion(a, 0, static_cast<jsize>(s.size()), reinterpret_cast<const jbyte*>(s.data()));
  }
  return a;
}

// Runs `f`, turning C++ exceptions into Java ones.
template <class F>
auto guarded(JNIEnv* env, F&& f) -> decltype(f()) {
  const char* type = "java/lang/IllegalStateException";
  std::string message;
  try {
    return f();
  } catch (const std::invalid_argument& e) {
    type = "java/lang/IllegalArgumentException";
    message = e.what();
  } catch (const std::exception& e) {
    message = e.what();
  } catch (...) {
    message = "unknown native error";
  }
  if (!env->ExceptionCheck()) {
    env->ThrowNew(env->FindClass(type), message.c_str());
  }
  return {};
}

const Planner& planner(jlong handle) { return *reinterpret_cast<const Planner*>(handle); }

}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_io_github_jkleiber_trajopt_Native_create(JNIEnv* env, jclass, jbyteArray json) {
  return guarded(env, [&]() -> jlong {
    Config c = parseConfig(toString(env, json));
    return reinterpret_cast<jlong>(new Planner(std::move(c.model), c.options));
  });
}

JNIEXPORT void JNICALL Java_io_github_jkleiber_trajopt_Native_destroy(JNIEnv*, jclass, jlong handle) {
  delete reinterpret_cast<Planner*>(handle);
}

// Newline-separated names: joints, then a blank line, then collision pairs.
JNIEXPORT jbyteArray JNICALL Java_io_github_jkleiber_trajopt_Native_describe(JNIEnv* env, jclass, jlong handle) {
  return guarded(env, [&] {
    const RobotModel& m = planner(handle).model();
    std::string s;
    for (const Dof& d : m.dofs) {
      s += d.name + "\n";
    }
    s += "\n";
    for (size_t i = 0; i < m.pairs.size(); ++i) {
      s += m.pairName(static_cast<int>(i)) + "\n";
    }
    return toBytes(env, s);
  });
}

// Flat [pair index, distance, ...].
JNIEXPORT jdoubleArray JNICALL Java_io_github_jkleiber_trajopt_Native_contacts(JNIEnv* env, jclass, jlong handle,
                                                                               jdoubleArray position) {
  return guarded(env, [&] {
    const RobotModel& m = planner(handle).model();
    const VecX q = toVector(env, position);
    if (q.size() != m.numDofs() || !q.allFinite()) {
      throw std::invalid_argument("position needs " + std::to_string(m.numDofs()) + " finite values");
    }

    std::vector<double> out;
    for (const auto& c : m.contacts(q)) {
      out.insert(out.end(), {static_cast<double>(c.pair), c.distance});
    }
    return toArray(env, out.data(), out.size());
  });
}

JNIEXPORT jobject JNICALL Java_io_github_jkleiber_trajopt_Native_plan(
    JNIEnv* env, jclass, jlong handle, jdoubleArray q0, jdoubleArray v0, jdoubleArray a0, jdoubleArray q1,
    jdoubleArray v1, jdouble velocity_scale, jdouble acceleration_scale) {
  return guarded(env, [&]() -> jobject {
    // Convert the request. A null array becomes an empty vector, meaning "not given".
    PlanRequest req;
    req.start_position = toVector(env, q0);
    req.start_velocity = toVector(env, v0);
    req.start_acceleration = toVector(env, a0);
    req.goal_position = toVector(env, q1);
    req.goal_velocity = toVector(env, v1);
    req.velocity_scale = velocity_scale;
    req.acceleration_scale = acceleration_scale;

    const PlanResult r = planner(handle).plan(req);
    const MatX& c = r.trajectory.controlPoints();

    // Build the Java result. A null return leaves the Java exception pending.
    jclass type = env->FindClass("io/github/jkleiber/trajopt/Native$RawResult");
    if (!type) {
      return nullptr;
    }
    jmethodID init = env->GetMethodID(type, "<init>", "(I[B[DDDDII)V");
    if (!init) {
      return nullptr;
    }

    // The arguments follow the constructor signature above.
    return env->NewObject(type, init, static_cast<jint>(r.status), toBytes(env, r.message),
                          toArray(env, c.data(), static_cast<size_t>(c.size())), r.trajectory.dt(), r.solve_time,
                          r.validation.min_distance, static_cast<jint>(r.validation.closest_pair),
                          static_cast<jint>(r.iterations));
  });
}

}  // extern "C"
