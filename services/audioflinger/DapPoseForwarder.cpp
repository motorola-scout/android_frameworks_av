/*
**
** Copyright 2014, The Android Open Source Project
**
** Licensed under the Apache License, Version 2.0 (the "License");
** you may not use this file except in compliance with the License.
** You may obtain a copy of the License at
**
**     http://www.apache.org/licenses/LICENSE-2.0
**
** Unless required by applicable law or agreed to in writing, software
** distributed under the License is distributed on an "AS IS" BASIS,
** WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
** See the License for the specific language governing permissions and
** limitations under the License.
*/

#define ATRACE_TAG ATRACE_TAG_AUDIO

#include "DapPoseForwarder.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <utility>

#include <android-base/stringprintf.h>
#include <cutils/properties.h>
#include <media/QuaternionUtil.h>
#include <media/SensorPoseProvider.h>
#include <sensor/SensorManager.h>
#include <utils/Trace.h>

namespace android {
namespace {

using namespace std::chrono_literals;
using media::SensorPoseProvider;

constexpr auto kDefaultSamplePeriod = 20ms;
constexpr auto kMinimumRotationInterval = 10ms;
constexpr auto kActivePollPeriod = 20ms;
constexpr auto kProbePeriod = 250ms;
constexpr char kSensorClient[] = "headtracker";

int32_t findHeadSensor(const std::string& address) {
    // Same Bluetooth UUID layout used by SpatializerHelper and the dynamic sensor HAL.
    std::array<uint8_t, 16> uuid{};
    uuid[8] = 'B';
    uuid[9] = 'T';
    if (address.size() != 17) return SensorPoseProvider::INVALID_HANDLE;
    for (size_t i = 0; i < 6; ++i) {
        const char* first = address.data() + 3 * i;
        unsigned int octet{};
        const auto [end, error] = std::from_chars(first, first + 2, octet, 16);
        if (error != std::errc{} || end != first + 2 || (i != 5 && first[2] != ':')) {
            return SensorPoseProvider::INVALID_HANDLE;
        }
        uuid[10 + i] = octet;
    }
    auto& manager = SensorManager::getInstanceForPackage(String16(kSensorClient));
    Vector<Sensor> sensors;
    if (manager.getDynamicSensorList(sensors) < 0) return SensorPoseProvider::INVALID_HANDLE;
    int32_t match = SensorPoseProvider::INVALID_HANDLE;
    for (const auto& sensor : sensors) {
        if (sensor.getType() == ASENSOR_TYPE_HEAD_TRACKER
                && std::equal(uuid.begin(), uuid.end(), sensor.getUuid().b)) {
            // Prefer the A2DP descriptor on a dual-mode headset.
            if ((sensor.getVersion() >> 24) == 1) return sensor.getHandle();
            match = sensor.getHandle();
        }
    }
    return match;
}

} // namespace

class DapPoseForwarder::Worker : private SensorPoseProvider::Listener {
public:
    explicit Worker(std::function<std::optional<Target>()> findTarget)
        : mFindTarget(std::move(findTarget)), mThread([this] { run(); }) {}

    ~Worker() {
        {
            std::lock_guard lock(mMutex);
            mQuit = true;
        }
        mWake.notify_one();
        mThread.join();
    }

    std::string dump() const {
        return base::StringPrintf(
                "DAP head tracking: output=%d sensor=%d start_0x200=%u stop_0x200=%u"
                " recenter_0x204=%u rotation_0x203=%u last_error=%d"
                " event_driven=%d requested_sensor_period_ms=%d\n",
                mOutput.load(), mSensor.load(), mStarts.load(), mStops.load(), mRecenters.load(),
                mRotations.load(), mLastError.load(), mEventDriven,
                static_cast<int>(mSensorPeriod.count()));
    }

private:
    void onPose(int64_t, int32_t handle, const media::Pose3f& pose,
                const std::optional<media::Twist3f>&, bool isNewReference) override {
        const auto rotation = media::quaternionToRotationVector(pose.rotation());
        if (!rotation.allFinite()) return;
        {
            std::lock_guard lock(mMutex);
            if (handle != mSensor.load()) return;
            ATRACE_NAME("DAP head pose received");
            // Keep the newest sample and carry a discontinuity across overwritten samples.
            mRotation = std::array{rotation.x(), rotation.y(), rotation.z()};
            mRecenter |= isNewReference;
        }
        if (mEventDriven) mWake.notify_one();
    }

    template <typename T>
    bool send(int32_t param, const T& value, std::atomic<unsigned>& counter) {
        const auto status = mTarget->effect->sendDapHeadTrackingParameter(
                mTarget->callback, param, &value, sizeof(value));
        if (status == OK) {
            ++counter;
        } else {
            mLastError = status;
        }
        return status == OK;
    }

    void stop() {
        if (!mTarget) return;
        // The provider joins its callback thread. Do not hold the mailbox mutex here.
        mProvider.reset();
        mSensor = SensorPoseProvider::INVALID_HANDLE;
        mOutput = AUDIO_IO_HANDLE_NONE;
        send(kEnable, int32_t{0}, mStops);
        mTarget.reset();
        std::lock_guard lock(mMutex);
        mRotation.reset();
        mRecenter = true;
    }

    void start(const Target& target, int32_t sensor) {
        mProvider = SensorPoseProvider::create(kSensorClient, this);
        if (!mProvider) {
            mLastError = NO_INIT;
            return;
        }
        mTarget = target;
        if (!send(kEnable, int32_t{1}, mStarts)) {
            mTarget.reset();
            mProvider.reset();
            return;
        }
        mSensor = sensor;
        if (!mProvider->startSensor(sensor, mSensorPeriod)
                && (mSensorPeriod == kDefaultSamplePeriod
                        || !mProvider->startSensor(sensor, kDefaultSamplePeriod))) {
            mLastError = INVALID_OPERATION;
            stop();
            return;
        }
        mOutput = target.output;
    }

    bool forwardSample(std::chrono::steady_clock::time_point& nextRotation) {
        std::optional<std::array<float, 3>> rotation;
        bool recenter;
        {
            std::lock_guard lock(mMutex);
            rotation = std::exchange(mRotation, std::nullopt);
            recenter = mRecenter;
            if (rotation) mRecenter = false;
        }
        if (!rotation) return true;
        // Bound command traffic when the sensor stack delivers several reports together.
        nextRotation = std::chrono::steady_clock::now() + kMinimumRotationInterval;
        if (recenter && !send(kRecenter, int32_t{1}, mRecenters)) return false;
        ATRACE_NAME("DAP head pose sent");
        return send(kRotation, *rotation, mRotations);
    }

    void run() {
        auto nextProbe = std::chrono::steady_clock::time_point::min();
        auto nextRotation = nextProbe;
        for (;;) {
            {
                std::unique_lock lock(mMutex);
                const bool wakeForPose = mEventDriven && mTarget.has_value();
                mWake.wait_for(lock, mTarget ? kActivePollPeriod : kProbePeriod,
                              [this, wakeForPose] {
                    return mQuit || (wakeForPose && mRotation.has_value());
                });
                if (wakeForPose && mRotation) {
                    mWake.wait_until(lock, nextRotation, [this] { return mQuit; });
                }
                if (mQuit) break;
            }

            const auto target = mFindTarget();
            if (mTarget != target) stop();
            if (!target) continue;

            // Recheck discovery at a lower rate than pose delivery. A disconnected dynamic
            // sensor can vanish without another pose callback.
            const auto now = std::chrono::steady_clock::now();
            if (now >= nextProbe) {
                nextProbe = now + kProbePeriod;
                const int32_t sensor = findHeadSensor(target->address);
                if (sensor != mSensor.load()) stop();
                if (sensor != SensorPoseProvider::INVALID_HANDLE && !mTarget
                        && mFindTarget() == target) {
                    start(*target, sensor);
                }
            }
            if (mTarget && !forwardSample(nextRotation)) stop();
        }
        stop();
    }

    const std::function<std::optional<Target>()> mFindTarget;
    const bool mEventDriven = property_get_bool("sys.audio.dap_pose_event_driven", false);
    const std::chrono::milliseconds mSensorPeriod =
            property_get_int32("sys.audio.dap_sensor_period_ms", kDefaultSamplePeriod.count())
                    == 10 ? 10ms : kDefaultSamplePeriod;
    std::optional<Target> mTarget;
    std::unique_ptr<SensorPoseProvider> mProvider;
    std::atomic<audio_io_handle_t> mOutput{AUDIO_IO_HANDLE_NONE};
    std::atomic<int32_t> mSensor{SensorPoseProvider::INVALID_HANDLE};
    std::atomic<unsigned> mStarts{0}, mStops{0}, mRecenters{0}, mRotations{0};
    std::atomic<status_t> mLastError{OK};
    std::mutex mMutex;
    std::condition_variable mWake;
    bool mQuit = false;
    bool mRecenter = true;
    std::optional<std::array<float, 3>> mRotation;
    std::thread mThread;
};

bool DapPoseForwarder::enabled() {
    static const bool enabled = property_get_bool("ro.vendor.audio.dolby_dap_headtracking", false);
    return enabled;
}

DapPoseForwarder::DapPoseForwarder(std::function<std::optional<Target>()> findTarget)
    : mWorker(std::make_unique<Worker>(std::move(findTarget))) {}

DapPoseForwarder::~DapPoseForwarder() = default;

std::string DapPoseForwarder::dump() const {
    return mWorker->dump();
}

} // namespace android
