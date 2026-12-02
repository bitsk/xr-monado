// SPDX-License-Identifier: BSL-1.0
#include "xrt/xrt_device.h"
#include "qiyu_controller_ray.h"
#include "math/m_api.h"
#include "os/os_time.h"
#include "util/u_file.h"
#include "util/u_json.h"
#include "util/u_logging.h"
#include "qiyu_controller_receiver.hpp"
#include "qiyu_hmd_profile.h"
#include <atomic>
#include <xr/device/a081_haptic_client.hpp>
#include <cstring>
#include <new>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace {
enum Index { FACE0, FACE0_TOUCH, FACE1, FACE1_TOUCH, SYSTEM, SQUEEZE, TRIGGER, TRIGGER_TOUCH,
             STICK, STICK_CLICK, STICK_TOUCH, GRIP, AIM, COUNT };
struct Pair;
struct Hand {
    xrt_device base{};
    xrt_input inputs[COUNT]{};
    xrt_output motor{XRT_OUTPUT_NAME_TOUCH_HAPTIC};
    Pair *pair;
    unsigned side;
};

struct Pair {
    std::atomic_uint hands{2};
    qiyu::ControllerReceiver receiver;
    xrt_pose grip{}, aim{};
    Hand controllers[2]{};
    std::string haptic_endpoint;

};

bool load_vec(const cJSON *object, const char *key, xrt_vec3 &value)
{
    const cJSON *array = cJSON_GetObjectItemCaseSensitive(object, key);
    float v[3];
    if (cJSON_GetArraySize(array) != 3 || u_json_get_float_array(array, v, 3) != 3 ||
        !std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) return false;
    value = {v[0], v[1], v[2]};
    return true;
}

bool load_anchor(const cJSON *anchors, const char *name, xrt_pose &pose)
{
    const cJSON *object = cJSON_GetObjectItemCaseSensitive(anchors, name);
    xrt_vec3 e;
    if (!load_vec(object, "origin", pose.position) || !load_vec(object, "rotate_xyz", e)) return false;
    constexpr float radians = 0.01745329252f;
    e = {e.x * radians, e.y * radians, e.z * radians};
    math_quat_from_euler_angles(&e, &pose.orientation);
    return true;
}

bool load_anchors(Pair &pair, const qiyu_hmd_profile &profile)
{
    const char *dir = getenv("XR_CONTROLLER_MODEL_DIR");
    const std::string path = (dir ? std::string(dir) : "/usr/share/xr/devices/" + std::string(profile.device) +
                              "/controllers") + "/controller-anchors.json";
    size_t bytes;
    char *text = u_file_read_content_from_path(path.c_str(), &bytes);
    if (!text) return false;
    cJSON *root = cJSON_ParseWithLength(text, bytes);
    free(text);
    const char *device = cJSON_GetStringValue(cJSON_GetObjectItemCaseSensitive(root, "device"));
    const cJSON *anchors = cJSON_GetObjectItemCaseSensitive(root, "anchors");
    bool ok = device && !strcmp(device, profile.device) && load_anchor(anchors, "grip", pair.grip) &&
              load_anchor(anchors, "aim", pair.aim);
    cJSON_Delete(root);
    return ok;
}

xrt_result_t update(struct xrt_device *xdev)
{
    auto &h = *reinterpret_cast<Hand *>(xdev);
    qiyu::Sample s;
    xrt_result_t result = h.pair->receiver.read(h.side, s);
    if (result != XRT_SUCCESS) return result;
    const uint64_t now = os_monotonic_get_ns();
    const auto input = qiyu::inputs(s, now);
    const bool mode1 = (input.valid_fields & A081_CONTROLLER_CONTROLS_MODE1) == A081_CONTROLLER_CONTROLS_MODE1;
    const bool stick = input.valid_fields & A081_CONTROLLER_CONTROLS_JOYSTICK;
    for (unsigned i = 0; i < GRIP; ++i) {
        h.inputs[i].active = i == STICK ? stick : i == STICK_TOUCH ? stick || mode1 : mode1;
        h.inputs[i].timestamp = s.received_ns;
    }
    h.inputs[FACE0].value.boolean = input.face0_click;
    h.inputs[FACE0_TOUCH].value.boolean = input.face0_touch;
    h.inputs[FACE1].value.boolean = input.face1_click;
    h.inputs[FACE1_TOUCH].value.boolean = input.face1_touch;
    h.inputs[SYSTEM].value.boolean = input.system_click;
    h.inputs[SQUEEZE].value.vec1.x = input.grip_value;
    h.inputs[TRIGGER].value.vec1.x = input.trigger_value;
    h.inputs[TRIGGER_TOUCH].value.boolean = input.trigger_touch;
    h.inputs[STICK].value.vec2 = {input.joystick_x, input.joystick_y};
    h.inputs[STICK_CLICK].value.boolean = input.joystick_click;
    h.inputs[STICK_TOUCH].value.boolean = input.joystick_touch;
    bool tracked = qiyu::tracked_pose(s, now);
    for (Index index : {GRIP, AIM}) {
        h.inputs[index].active = tracked;
        h.inputs[index].timestamp = s.packet.sample_monotonic_ns;
    }
    return XRT_SUCCESS;
}

xrt_result_t pose(struct xrt_device *xdev, xrt_input_name name, int64_t at, xrt_space_relation *out)
{
    auto &h = *reinterpret_cast<Hand *>(xdev);
    if (name != XRT_INPUT_TOUCH_GRIP_POSE && name != XRT_INPUT_TOUCH_AIM_POSE) return XRT_ERROR_INPUT_UNSUPPORTED;
    qiyu::Sample s;
    xrt_result_t result = h.pair->receiver.read(h.side, s);
    if (result != XRT_SUCCESS) return result;
    *out = XRT_SPACE_RELATION_ZERO;
    // The SDK provides a measured orientation and position but no derivatives.
    if (!qiyu::tracked_pose(s, os_monotonic_get_ns())) return XRT_SUCCESS;
    out->pose = qiyu::anchored_pose(s.packet, name == XRT_INPUT_TOUCH_GRIP_POSE ? h.pair->grip : h.pair->aim);
    out->relation_flags = static_cast<xrt_space_relation_flags>(XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
        XRT_SPACE_RELATION_POSITION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
        XRT_SPACE_RELATION_POSITION_TRACKED_BIT);
    return XRT_SUCCESS;
}

xrt_result_t output(xrt_device *dev, xrt_output_name name, const xrt_output_value *value)
{
    auto &h = *reinterpret_cast<Hand *>(dev);
    if (name != XRT_OUTPUT_NAME_TOUCH_HAPTIC || !value || h.pair->haptic_endpoint.empty() ||
        value->type != XRT_OUTPUT_VALUE_TYPE_VIBRATION) return XRT_ERROR_OUTPUT_UNSUPPORTED;
    const auto &v = value->vibration;
    return xr_device::haptic_pulse(h.pair->haptic_endpoint, h.side, v.amplitude, v.duration_ns)
               ? XRT_SUCCESS : XRT_ERROR_IPC_FAILURE;
}

void destroy(struct xrt_device *xdev)
{
    auto *pair = reinterpret_cast<Hand *>(xdev)->pair;
    if (pair->hands.fetch_sub(1) == 1) delete pair;
}

void configure(Hand &h, Pair *pair, unsigned side, xrt_tracking_origin *origin, const qiyu_hmd_profile &profile)
{
    const xrt_input_name names[COUNT] = {
        side ? XRT_INPUT_TOUCH_A_CLICK : XRT_INPUT_TOUCH_X_CLICK, side ? XRT_INPUT_TOUCH_A_TOUCH : XRT_INPUT_TOUCH_X_TOUCH,
        side ? XRT_INPUT_TOUCH_B_CLICK : XRT_INPUT_TOUCH_Y_CLICK, side ? XRT_INPUT_TOUCH_B_TOUCH : XRT_INPUT_TOUCH_Y_TOUCH,
        side ? XRT_INPUT_TOUCH_SYSTEM_CLICK : XRT_INPUT_TOUCH_MENU_CLICK, XRT_INPUT_TOUCH_SQUEEZE_VALUE,
        XRT_INPUT_TOUCH_TRIGGER_VALUE, XRT_INPUT_TOUCH_TRIGGER_TOUCH, XRT_INPUT_TOUCH_THUMBSTICK,
        XRT_INPUT_TOUCH_THUMBSTICK_CLICK, XRT_INPUT_TOUCH_THUMBSTICK_TOUCH, XRT_INPUT_TOUCH_GRIP_POSE, XRT_INPUT_TOUCH_AIM_POSE};
    h.side = side;
    h.pair = pair;
    auto &dev = h.base;
    dev.name = XRT_DEVICE_TOUCH_CONTROLLER;
    dev.device_type = side ? XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER : XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER;
    dev.tracking_origin = origin;
    dev.supported.orientation_tracking = true;
    dev.supported.position_tracking = true;
    snprintf(dev.str, sizeof(dev.str), "%s %s controller", profile.model, side ? "right" : "left");
    snprintf(dev.serial, sizeof(dev.serial), "%s-%c", profile.device, side ? 'R' : 'L');
    if (!pair->haptic_endpoint.empty()) {
        dev.set_output = output;
        dev.output_count = 1;
        dev.outputs = &h.motor;
    }
    dev.update_inputs = update;
    dev.get_tracked_pose = pose;
    dev.destroy = destroy;
    for (unsigned i = 0; i < COUNT; ++i) h.inputs[i].name = names[i];
    dev.inputs = h.inputs;
    dev.input_count = COUNT;
}
} // namespace

extern "C" xrt_result_t
qiyu_controller_pair_create(const char *path, xrt_tracking_origin *origin, xrt_device **left, xrt_device **right)
{
    const auto *profile = qiyu_selected_profile();
    const char *coordinate_profile = getenv("A081_CONTROLLER_POSE_PROFILE");
    sockaddr_un addr{};
    if (!profile || !coordinate_profile || strcmp(coordinate_profile, "openvr-head-raw-v1") ||
        strncmp(path, "/run/", 5) || strlen(path) >= sizeof(addr.sun_path)) {
        U_LOG_E("Invalid Qiyu controller relay path or coordinate profile");
        return XRT_ERROR_DEVICE_CREATION_FAILED;
    }
    Pair *pair = new (std::nothrow) Pair;
    if (!pair) return XRT_ERROR_ALLOCATION;
    if (!load_anchors(*pair, *profile)) {
        U_LOG_E("Cannot load measured grip/aim anchors for %s", profile->device);
        delete pair;
        return XRT_ERROR_DEVICE_CREATION_FAILED;
    }
    addr.sun_family = AF_UNIX;
    strcpy(addr.sun_path, path);
    const int fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0 || connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
        U_LOG_E("Connecting controller relay: %s", strerror(errno));
        if (fd >= 0) close(fd);
        delete pair;
        return XRT_ERROR_IPC_FAILURE;
    }
    ucred peer{};
    socklen_t len = sizeof(peer);
    if (getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &peer, &len) < 0 || len != sizeof(peer) || peer.uid != 0) {
        U_LOG_E("Controller relay requires the session's root producer");
        close(fd);
        delete pair;
        return XRT_ERROR_IPC_FAILURE;
    }
    if (!pair->receiver.start(fd)) {
        delete pair;
        return XRT_ERROR_IPC_FAILURE;
    }
    if (!strcmp(profile->device, "a081")) {
        const std::string relay(path);
        pair->haptic_endpoint = relay.substr(0, relay.rfind('/') + 1) + "haptic.sock";
    }
    configure(pair->controllers[0], pair, 0, origin, *profile);
    configure(pair->controllers[1], pair, 1, origin, *profile);
    *left = &pair->controllers[0].base;
    *right = &pair->controllers[1].base;
    return XRT_SUCCESS;
}

static Hand *
read_physical_hand(xrt_device *dev, uint32_t side, qiyu::Sample &sample)
{
    // Identify our authenticated relay implementation, not a claimed interaction profile.
    if (!dev || dev->get_tracked_pose != pose) return nullptr;
    auto &hand = *reinterpret_cast<Hand *>(dev);
    if (hand.side != side || hand.pair->receiver.read(side, sample) != XRT_SUCCESS) return nullptr;
    return &hand;
}

extern "C" bool
qiyu_read_physical_home(xrt_device *dev, uint32_t side, uint64_t *observed_ns, uint32_t *pressed)
{
    qiyu::Sample sample;
    return read_physical_hand(dev, side, sample) && qiyu::home(sample, os_monotonic_get_ns(), *observed_ns, *pressed);
}

extern "C" bool
qiyu_read_physical_ray(xrt_device *dev, uint32_t side, qiyu_controller_ray *out)
{
    qiyu::Sample sample;
    auto *hand = read_physical_hand(dev, side, sample);
    if (!hand) return false;
    const uint64_t now = os_monotonic_get_ns();
    if (!qiyu::tracked_pose(sample, now)) return false;
    const auto buttons = qiyu::inputs(sample, now);
    const bool controls_valid = (buttons.valid_fields & A081_CONTROLLER_CONTROLS_MODE1) == A081_CONTROLLER_CONTROLS_MODE1;
    const auto aim = qiyu::anchored_pose(sample.packet, hand->pair->aim);
    const xrt_vec3 forward{0, 0, -1};
    xrt_vec3 direction;
    math_quat_rotate_vec3(&aim.orientation, &forward, &direction);
    *out = {sample.received_ns, sample.packet.sample_monotonic_ns + A081_CONTROLLER_POSE_MAX_AGE_NS, direction,
            buttons.trigger_value, qiyu::anchored_pose(sample.packet, hand->pair->grip), aim, controls_valid,
            buttons.face0_click, buttons.joystick_click, buttons.face1_click,
            (buttons.valid_fields & A081_CONTROLLER_CONTROLS_JOYSTICK) != 0,
            buttons.grip_value, {buttons.joystick_x, buttons.joystick_y}};
    return true;
}
