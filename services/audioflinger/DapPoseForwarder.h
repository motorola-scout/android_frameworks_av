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

#pragma once

#include "IAfEffect.h"

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace android {

// Owns the sensor subscription and sends pose commands on a control worker.
class DapPoseForwarder {
public:
    static constexpr effect_uuid_t kDapUuid = {
            0x9d4921da, 0x8225, 0x4f29, 0xaefa, {0x39, 0x53, 0x7a, 0x04, 0xbc, 0xaa}};
    static constexpr int32_t kMode = 9; // DaxService user setting
    static constexpr int32_t kEnable = 0x200;
    static constexpr int32_t kRotation = 0x203;
    static constexpr int32_t kRecenter = 0x204;

    struct Target {
        audio_io_handle_t output;
        std::string address;
        sp<IAfEffectModule> effect;
        sp<EffectCallbackInterface> callback;
        bool operator==(const Target&) const = default;
    };

    static bool enabled();
    explicit DapPoseForwarder(std::function<std::optional<Target>()> findTarget);
    ~DapPoseForwarder();

    std::string dump() const;

private:
    class Worker;
    std::unique_ptr<Worker> mWorker;
};

} // namespace android
