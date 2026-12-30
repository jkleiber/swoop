// The platform part of jni.h for 64-bit Linux, used when building for it on Windows.
#pragma once

#define JNIEXPORT __attribute__((visibility("default")))
#define JNIIMPORT __attribute__((visibility("default")))
#define JNICALL

typedef int jint;
typedef long jlong;
typedef signed char jbyte;
