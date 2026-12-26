// ORB-SLAM3 runs in a dedicated Android process, one System per process.
#include <jni.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "System.h"

namespace {
using ORB_SLAM3::System;
using ORB_SLAM3::Tracking;
using ORB_SLAM3::IMU::Point;

std::mutex gate;
System* engine = nullptr;
bool started = false;
bool inertial = false;
int width, height;
double previousTime = 0;

void fail(JNIEnv* env, const char* message) {
    if (env->ExceptionCheck()) return;
    jclass error = env->FindClass("java/lang/IllegalStateException");
    if (error) env->ThrowNew(error, message);
}

std::string pathOf(JNIEnv* env, jstring value) {
    if (!value || !env->GetStringLength(value))
        throw std::invalid_argument("Missing ORB-SLAM3 file path");
    const jsize length = env->GetStringUTFLength(value);
    std::string path(length, '\0');
    env->GetStringUTFRegion(value, 0, env->GetStringLength(value), &path[0]);
    if (env->ExceptionCheck()) throw std::runtime_error("Invalid ORB-SLAM3 file path");
    return path;
}

std::vector<Point> measurements(JNIEnv* env, jdoubleArray imu, double time) {
    const jsize count = imu ? env->GetArrayLength(imu) : 0;
    if (count % 7 || count > 7 * 2048 || (count != 0) != inertial)
        throw std::invalid_argument("Unexpected IMU data for this ORB-SLAM3 mode");
    if (!count) return {};
    std::vector<jdouble> rows(count);
    env->GetDoubleArrayRegion(imu, 0, count, rows.data());
    if (env->ExceptionCheck()) throw std::runtime_error("Could not copy IMU data");
    std::vector<Point> points;
    points.reserve(count / 7);
    double last = previousTime;
    for (jsize i = 0; i < count; i += 7) {
        const auto* p = rows.data() + i;
        if (!(p[0] > last && p[0] <= time) || (last && p[0] - last > 0.050001))
            throw std::invalid_argument("Discontinuous IMU timestamps");
        for (int k = 1; k < 7; ++k)
            if (!std::isfinite(p[k]) || std::abs(p[k]) > std::numeric_limits<float>::max())
                throw std::invalid_argument("Invalid IMU measurement");
        points.emplace_back(p[1], p[2], p[3], p[4], p[5], p[6], p[0]);
        last = p[0];
    }
    // OrbImu interpolates the final sample to the exact image exposure time.
    if (last != time) throw std::invalid_argument("IMU does not cover the current frame");
    return points;
}

struct MapState {
    ORB_SLAM3::Map* map;
    unsigned long id;
    int changes;
    unsigned long keyframes;
    bool initialized;
};

MapState mapState() {
    auto* map = engine->GetAtlas()->GetCurrentMap();
    if (!map) throw std::runtime_error("Missing ORB-SLAM3 map");
    std::lock_guard<std::mutex> lock(map->mMutexMapUpdate);
    return {map, map->GetId(), map->GetLastBigChangeIdx(), map->KeyFramesInMap(),
            inertial && map->isImuInitialized()};
}
}  // namespace

extern "C" JNIEXPORT void JNICALL
Java_com_robot999_dgps_OrbNative_start(JNIEnv* env, jclass, jstring vocabulary,
                                      jstring settings, jboolean useImu) {
    try {
        std::lock_guard<std::mutex> lock(gate);
        if (started) throw std::logic_error("ORB-SLAM3 requires a fresh service process");
        const auto voc = pathOf(env, vocabulary);
        const auto config = pathOf(env, settings);
        cv::FileStorage yaml(config, cv::FileStorage::READ);
        if (!yaml.isOpened() || yaml["File.version"].string() != "1.0" ||
            yaml["Camera.type"].string() != "PinHole")
            throw std::invalid_argument("Expected ORB-SLAM3 1.0 PinHole settings");
        width = static_cast<int>(yaml["Camera.width"]);
        height = static_cast<int>(yaml["Camera.height"]);
        if (width < 480 || width > 1440 || height < 320 || height > 1080)
            throw std::invalid_argument("Unsupported camera resolution");
        yaml.release();
        started = true;
        inertial = useImu == JNI_TRUE;
        engine = new System(voc, config, inertial ? System::IMU_MONOCULAR : System::MONOCULAR, false);
    } catch (const std::exception& ex) {
        fail(env, ex.what());
    } catch (...) {
        fail(env, "ORB-SLAM3 initialization failed");
    }
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_robot999_dgps_OrbNative_track(JNIEnv* env, jclass, jbyteArray gray, jint w, jint h,
                                      jlong ns, jdoubleArray imu) {
    try {
        std::lock_guard<std::mutex> lock(gate);
        if (!engine) throw std::logic_error("ORB-SLAM3 has not started");
        const double time = ns * 1e-9;
        if (!gray || w != width || h != height || env->GetArrayLength(gray) != w * h ||
            time <= previousTime)
            throw std::invalid_argument("Invalid image dimensions or timestamp");
        const auto samples = measurements(env, imu, time);
        // Copy before calling the optimizer so no Java heap array remains pinned.
        cv::Mat image(h, w, CV_8UC1);
        env->GetByteArrayRegion(gray, 0, w * h, reinterpret_cast<jbyte*>(image.data));
        if (env->ExceptionCheck()) return nullptr;

        const auto before = mapState();
        const auto tcw = engine->TrackMonocular(image, time, samples);
        previousTime = time;
        const auto after = mapState();
        const auto points = engine->GetTrackedMapPoints();
        const auto tracked = std::count_if(points.begin(), points.end(),
                                           [](const auto* p) { return p != nullptr; });
        int state = engine->GetTrackingState();
        // Reject the transition frame if mapping changed the reference system
        // while tracking. In particular, a monocular pose can predate IMU scale.
        if (state == Tracking::OK && (!tracked || !after.keyframes || before.map != after.map ||
                before.id != after.id || before.changes != after.changes ||
                before.initialized != after.initialized || !tcw.matrix().allFinite()))
            state = Tracking::RECENTLY_LOST;
        std::array<jdouble, 14> out{};
        out[0] = state;
        out[1] = after.initialized;
        out[2] = after.id;
        out[3] = after.changes;
        out[4] = after.keyframes;
        out[5] = tracked;
        out[6] = engine->GetTrackedKeyPointsUn().size();
        if (state == Tracking::OK) {
            const auto twc = tcw.inverse();
            const auto& t = twc.translation();
            const auto& q = twc.unit_quaternion();
            out[7] = t.x(); out[8] = t.y(); out[9] = t.z();
            out[10] = q.x(); out[11] = q.y(); out[12] = q.z(); out[13] = q.w();
        } else {
            std::fill(out.begin() + 7, out.end(), std::numeric_limits<jdouble>::quiet_NaN());
        }
        jdoubleArray result = env->NewDoubleArray(out.size());
        if (result) env->SetDoubleArrayRegion(result, 0, out.size(), out.data());
        return result;
    } catch (const std::exception& ex) {
        fail(env, ex.what());
    } catch (...) {
        fail(env, "ORB-SLAM3 tracking failed");
    }
    return nullptr;
}

extern "C" JNIEXPORT void JNICALL
Java_com_robot999_dgps_OrbNative_stop(JNIEnv* env, jclass) {
    try {
        std::lock_guard<std::mutex> lock(gate);
        System* running = engine;
        engine = nullptr;
        // Upstream Shutdown requests worker exit but does not join every
        // background task. The dedicated service process reclaims this System.
        if (running) running->Shutdown();
    } catch (const std::exception& ex) {
        fail(env, ex.what());
    } catch (...) {
        fail(env, "ORB-SLAM3 shutdown failed");
    }
}
