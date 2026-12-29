# Defines the target swoop_jni_headers if it finds a JDK, for bindings/jni and cmake/ide.cmake.
# Only the headers are needed, so cross builds can use the host's JDK.
include_guard(GLOBAL)

set(SWOOP_JAVA_HOME "" CACHE PATH "JDK providing jni.h; searched for if empty")
if(SWOOP_JAVA_HOME)
  set(_jdks ${SWOOP_JAVA_HOME})
else()
  file(GLOB _wpilib_jdks $ENV{HOME}/wpilib/*/jdk)
  set(_jdks $ENV{JAVA_HOME} ${_wpilib_jdks} /usr/lib/jvm/default-java)
endif()

foreach(_jdk IN LISTS _jdks)
  if(EXISTS ${_jdk}/include/jni.h)
    # jni.h includes jni_md.h, which is in a folder named after the platform.
    file(GLOB _jni_md ${_jdk}/include/*/jni_md.h)
    get_filename_component(_jni_md_dir "${_jni_md}" DIRECTORY)

    add_library(swoop_jni_headers INTERFACE)
    target_include_directories(swoop_jni_headers SYSTEM INTERFACE ${_jdk}/include ${_jni_md_dir})
    break()
  endif()
endforeach()
