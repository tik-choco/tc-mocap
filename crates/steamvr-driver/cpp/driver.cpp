#pragma warning(push, 0)
#include <openvr_driver.h>
#pragma warning(pop)

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr auto kTrackerCount = 3;
constexpr auto kDeviceCount = 3;
constexpr auto kInvalidId = vr::k_unTrackedDeviceIndexInvalid;

// These layouts and the slot ordering match the Rust side of the ABI.
struct TrackerSample {
    float position[3];
    float rotation[4];
    uint32_t valid;
    uint32_t connected;
};

struct RawPose {
    float matrix[3][4];
    uint32_t valid;
};

struct RawFrame {
    RawPose devices[kDeviceCount];
    RawPose echoes[kTrackerCount];
};

static_assert(sizeof(TrackerSample) == 36);
static_assert(sizeof(RawPose) == 52);
static_assert(sizeof(RawFrame) == 312);

extern "C" {
struct Callbacks {
    void* (*start)(int32_t driver_port, int32_t app_port);
    void (*stop)(void* runtime);
    void (*snapshot)(const void* runtime, TrackerSample (*output)[kTrackerCount]);
    void (*send)(void* runtime, const RawFrame* raw);
};
}

struct TrackerInfo {
    const char* serial;
    const char* model;
    const char* controller_type;
    const char* role;
};

constexpr TrackerInfo kHip{
    "tc_mocap_hip", "tc-mocap Hip", "vive_tracker_waist", "TrackerRole_Waist"};
constexpr TrackerInfo kLeftFoot{
    "tc_mocap_left_foot", "tc-mocap Left Foot", "vive_tracker_left_foot", "TrackerRole_LeftFoot"};
constexpr TrackerInfo kRightFoot{
    "tc_mocap_right_foot", "tc-mocap Right Foot", "vive_tracker_right_foot", "TrackerRole_RightFoot"};

vr::DriverPose_t DriverPose(const TrackerSample& sample) {
    vr::DriverPose_t pose{};
    pose.qWorldFromDriverRotation.w = 1;
    pose.qDriverFromHeadRotation.w = 1;
    pose.qRotation.w = 1;
    pose.deviceIsConnected = sample.connected != 0;
    pose.poseIsValid = sample.valid != 0;
    pose.result = vr::TrackingResult_Running_OutOfRange;
    if (pose.poseIsValid) {
        pose.result = vr::TrackingResult_Running_OK;
        for (size_t i = 0; i < 3; ++i) {
            pose.vecPosition[i] = sample.position[i];
        }
        const auto& q = sample.rotation;
        pose.qRotation = {q[3], q[0], q[1], q[2]};
    }
    return pose;
}

class Tracker final : public vr::ITrackedDeviceServerDriver {
public:
    explicit Tracker(const TrackerInfo& info) noexcept : info_(info) {}

    void Register(vr::IVRServerDriverHost& host) {
        char role_key[64];
        std::snprintf(role_key, sizeof(role_key), "/devices/tc_mocap/%s", info_.serial);
        auto error = vr::VRSettingsError_None;
        vr::VRSettings()->SetString(vr::k_pch_Trackers_Section, role_key, info_.role, &error);
        if (error != vr::VRSettingsError_None) {
            vr::VRDriverLog()->Log("tc-mocap: Could not set a tracker role.");
        }
        if (!host.TrackedDeviceAdded(info_.serial, vr::TrackedDeviceClass_GenericTracker, this)) {
            vr::VRDriverLog()->Log("tc-mocap: SteamVR rejected a virtual tracker.");
        }
    }

    vr::EVRInitError Activate(uint32_t id) override {
        auto* properties = vr::VRProperties();
        const auto container = properties->TrackedDeviceToPropertyContainer(id);
        if (container == vr::k_ulInvalidPropertyContainer) {
            return vr::VRInitError_Driver_Failed;
        }
        properties->SetStringProperty(container, vr::Prop_ControllerType_String, info_.controller_type);
        properties->SetStringProperty(container, vr::Prop_InputProfilePath_String,
            "{tc_mocap}/input/tc_mocap_tracker_profile.json");
        properties->SetStringProperty(container, vr::Prop_ModelNumber_String, info_.model);
        properties->SetStringProperty(container, vr::Prop_SerialNumber_String, info_.serial);
        properties->SetStringProperty(container, vr::Prop_ManufacturerName_String, "tc-mocap");
        properties->SetStringProperty(container, vr::Prop_TrackingSystemName_String, "tc_mocap");
        properties->SetInt32Property(container, vr::Prop_ControllerRoleHint_Int32,
            vr::TrackedControllerRole_OptOut);
        id_.store(id);
        return vr::VRInitError_None;
    }

    void Deactivate() override { id_.store(kInvalidId); }
    void EnterStandby() override {}
    void* GetComponent(const char*) override { return nullptr; }
    void DebugRequest(const char*, char* response, uint32_t size) override {
        if (response && size > 0) {
            response[0] = '\0';
        }
    }
    vr::DriverPose_t GetPose() override { return DriverPose({}); }

    uint32_t Id() const { return id_.load(); }

private:
    const TrackerInfo& info_;
    std::atomic<uint32_t> id_{kInvalidId};
};

int32_t ReadPort(const char* key) {
    auto error = vr::VRSettingsError_None;
    const auto port = vr::VRSettings()->GetInt32("driver_tc_mocap", key, &error);
    return error == vr::VRSettingsError_None ? port : 0;
}

using OpenVrPoses = std::array<vr::TrackedDevicePose_t, vr::k_unMaxTrackedDeviceCount>;

RawPose ReadPose(const OpenVrPoses& poses, uint32_t id) {
    RawPose raw{};
    if (id < poses.size()) {
        const auto& pose = poses[id];
        if (pose.bDeviceIsConnected && pose.bPoseIsValid && pose.eTrackingResult == vr::TrackingResult_Running_OK) {
            std::memcpy(raw.matrix, pose.mDeviceToAbsoluteTracking.m, sizeof(raw.matrix));
            raw.valid = 1;
        }
    }
    return raw;
}

class Provider final : public vr::IServerTrackedDeviceProvider {
public:
    explicit Provider(const Callbacks& callbacks) noexcept : callbacks_(callbacks) {}

    vr::EVRInitError Init(vr::IVRDriverContext* context) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(context);
        const auto driver_port = ReadPort("driver_port");
        const auto app_port = ReadPort("app_port");
        runtime_ = callbacks_.start(driver_port, app_port);
        if (!runtime_) {
            vr::VRDriverLog()->Log("tc-mocap: Could not start the loopback UDP runtime.");
        }
        for (auto& tracker : trackers_) {
            tracker.Register(*vr::VRServerDriverHost());
        }
        refresh_devices_ = true;
        return vr::VRInitError_None;
    }

    void Cleanup() override {
        callbacks_.stop(runtime_);
        runtime_ = nullptr;
        for (auto& tracker : trackers_) {
            tracker.Deactivate();
        }
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }

    const char* const* GetInterfaceVersions() override { return vr::k_InterfaceVersions; }
    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

    void RunFrame() override {
        auto& host = *vr::VRServerDriverHost();
        TrackerSample samples[kTrackerCount]{};
        callbacks_.snapshot(runtime_, &samples);
        std::array<uint32_t, kTrackerCount> own_ids{};
        for (size_t slot = 0; slot < own_ids.size(); ++slot) {
            const auto id = trackers_[slot].Id();
            own_ids[slot] = id;
            if (id != kInvalidId) {
                host.TrackedDevicePoseUpdated(id, DriverPose(samples[slot]), sizeof(vr::DriverPose_t));
            }
        }

        OpenVrPoses poses{};
        host.GetRawTrackedDevicePoses(0, poses.data(), vr::k_unMaxTrackedDeviceCount);
        vr::VREvent_t event{};
        while (host.PollNextEvent(&event, sizeof(event))) {
            switch (event.eventType) {
            case vr::VREvent_TrackedDeviceActivated:
            case vr::VREvent_TrackedDeviceDeactivated:
            case vr::VREvent_TrackedDeviceRoleChanged:
            case vr::VREvent_PropertyChanged:
                refresh_devices_ = true;
                break;
            default:
                break;
            }
        }
        const auto now = std::chrono::steady_clock::now();
        if (refresh_devices_ || now >= next_refresh_) {
            FindDevices(poses, own_ids);
            refresh_devices_ = false;
            next_refresh_ = now + std::chrono::seconds(1);
        }

        RawFrame raw{};
        for (size_t slot = 0; slot < device_ids_.size(); ++slot) {
            raw.devices[slot] = ReadPose(poses, device_ids_[slot]);
        }
        for (size_t slot = 0; slot < own_ids.size(); ++slot) {
            raw.echoes[slot] = ReadPose(poses, own_ids[slot]);
        }
        callbacks_.send(runtime_, &raw);
    }

private:
    void FindDevices(const OpenVrPoses& poses, const std::array<uint32_t, kTrackerCount>& own_ids) {
        auto* properties = vr::VRProperties();
        auto& [head, left, right] = device_ids_;
        device_ids_.fill(kInvalidId);
        for (uint32_t id = 0; id < poses.size(); ++id) {
            if (!poses[id].bDeviceIsConnected || id == own_ids[0] || id == own_ids[1] || id == own_ids[2]) {
                continue;
            }
            const auto container = properties->TrackedDeviceToPropertyContainer(id);
            if (container == vr::k_ulInvalidPropertyContainer) {
                continue;
            }
            auto error = vr::TrackedProp_Success;
            const auto device_class = properties->GetInt32Property(container, vr::Prop_DeviceClass_Int32, &error);
            if (error != vr::TrackedProp_Success) {
                continue;
            }
            if (device_class == vr::TrackedDeviceClass_HMD && head == kInvalidId) {
                head = id;
            } else if (device_class == vr::TrackedDeviceClass_Controller) {
                const auto role = properties->GetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, &error);
                if (error == vr::TrackedProp_Success) {
                    if (role == vr::TrackedControllerRole_LeftHand && left == kInvalidId) {
                        left = id;
                    } else if (role == vr::TrackedControllerRole_RightHand && right == kInvalidId) {
                        right = id;
                    }
                }
            }
            if (head != kInvalidId && left != kInvalidId && right != kInvalidId) {
                break;
            }
        }
    }

    const Callbacks& callbacks_;
    std::array<Tracker, kTrackerCount> trackers_{Tracker{kHip}, Tracker{kLeftFoot}, Tracker{kRightFoot}};
    void* runtime_ = nullptr;
    std::array<uint32_t, kDeviceCount> device_ids_{};
    bool refresh_devices_ = true;
    std::chrono::steady_clock::time_point next_refresh_{};
};

} // namespace

extern "C" void* tc_mocap_factory(const char* name, int32_t* return_code, const Callbacks* callbacks) noexcept {
    if (name && std::strcmp(name, vr::IServerTrackedDeviceProvider_Version) == 0) {
        static Provider provider{*callbacks};
        if (return_code) {
            *return_code = vr::VRInitError_None;
        }
        return static_cast<vr::IServerTrackedDeviceProvider*>(&provider);
    }
    if (return_code) {
        *return_code = vr::VRInitError_Init_InterfaceNotFound;
    }
    return nullptr;
}
