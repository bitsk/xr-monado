// SPDX-License-Identifier: BSL-1.0
#pragma once
#include <xr/controller/a081_controller_pose_wire.h>
#include <cmath>
#include "math/m_api.h"

namespace qiyu {
struct Sample {
    a081_controller_pose_packet packet{};
    uint64_t received_ns = 0;
    bool trackable = false;
};
struct Inputs {
    uint32_t valid_fields;
    bool face0_click, face0_touch, face1_click, face1_touch, system_click, joystick_click, joystick_touch;
    float joystick_x, joystick_y, trigger_value;
    bool trigger_touch;
    float grip_value;
    bool grip_touch;
};
// Vendor bits in a081_controller_pose_packet.controls, from right-hand
// presses; face0 is A/X, face1 B/Y. Full travel is index 9, middle 10.
static constexpr uint32_t button_face0 = 0x10, button_face1 = 0x20, button_system = 0x40, button_joystick = 0x80;
static constexpr uint32_t touch_joystick = 1, touch_trigger = 2, touch_face1 = 4, touch_face0 = 8;
static constexpr float trigger_full = 9, grip_full = 10;

// A null error means the record was consumed. An aged record still advances
// sequence ordering, but cannot activate an input or refresh the sample time.
inline const char *consume_packet(Sample (&samples)[2], uint64_t &session,
                                  const a081_controller_pose_packet &p, uint64_t now)
{
    if (p.magic != A081_CONTROLLER_POSE_MAGIC) return "magic";
    if (p.version != A081_CONTROLLER_POSE_VERSION) return "version";
    if (p.bytes != sizeof(p)) return "record size";
    if (p.hand > 1) return "hand";
    if (!p.session_id || (session && session != p.session_id)) return "session id";
    if (p.flags & ~A081_CONTROLLER_POSE_KNOWN_FLAGS) return "unknown flags";
    if ((p.controls & 0xe0f0000fu) || (p.joystick & 0xffff0000u)) return "reserved control bits";
    if (p.coordinate_profile > A081_CONTROLLER_PROFILE_OPENVR_HEAD_RAW) return "coordinate profile";
    if (!p.send_monotonic_ns || p.send_monotonic_ns > now) return "send clock";
    if (!std::isfinite(p.confidence)) return "confidence";
    for (float v : p.position) if (!std::isfinite(v)) return "position";
    for (float v : p.orientation_xyzw) if (!std::isfinite(v)) return "orientation";
    if ((p.flags & A081_CONTROLLER_CLOCK_VALID) &&
        (!p.sample_monotonic_ns || p.sample_monotonic_ns > p.send_monotonic_ns)) return "sample clock";
    Sample &s = samples[p.hand];
    if (p.sequence <= s.packet.sequence) return "sequence";
    const bool fresh = now - p.send_monotonic_ns < A081_CONTROLLER_POSE_MAX_AGE_NS;
    session = p.session_id;
    float norm_squared = 0;
    for (float value : p.orientation_xyzw) norm_squared += value * value;
    const bool trackable = fresh && (p.flags & A081_CONTROLLER_POSE_REQUIRED_FLAGS) == A081_CONTROLLER_POSE_REQUIRED_FLAGS &&
                  p.coordinate_profile == A081_CONTROLLER_PROFILE_OPENVR_HEAD_RAW && p.confidence >= .1f &&
                  std::fabs(norm_squared - 1.f) < .01f;
    // A newer radio packet may carry an older SDK measurement after a visual
    // update. Preserve the newest valid pose and its original expiry, while
    // applying button transitions in packet sequence order.
    if (trackable && s.trackable && p.sample_monotonic_ns < s.packet.sample_monotonic_ns) {
        s.packet.sequence = p.sequence;
        s.packet.send_monotonic_ns = p.send_monotonic_ns;
        s.packet.controls = p.controls;
        s.packet.joystick = p.joystick;
        s.packet.flags = (s.packet.flags & ~A081_CONTROLLER_CONTROLS_VALID) | (p.flags & A081_CONTROLLER_CONTROLS_VALID);
    } else {
        s.trackable = trackable;
        s.packet = p;
    }
    s.received_ns = fresh ? now : 0;
    return nullptr;
}

inline Inputs inputs(const Sample &sample, uint64_t now)
{
    Inputs v{};
    const auto &p = sample.packet;
    if (!sample.received_ns || now < sample.received_ns ||
        now - sample.received_ns >= A081_CONTROLLER_POSE_MAX_AGE_NS || !(p.flags & A081_CONTROLLER_CONTROLS_VALID))
        return v;
    const uint32_t mask = A081_CONTROLLER_CONTROLS_MASK(p.controls);
    v.valid_fields = mask;
    if ((mask & A081_CONTROLLER_CONTROLS_MODE1) == A081_CONTROLLER_CONTROLS_MODE1) {
        const uint32_t buttons = A081_CONTROLLER_CONTROLS_BUTTONS(p.controls);
        const uint32_t touch = A081_CONTROLLER_CONTROLS_TOUCH(p.controls);
        v.face0_click = buttons & button_face0;
        v.face1_click = buttons & button_face1;
        v.joystick_click = buttons & button_joystick;
        v.system_click = buttons & button_system;
        v.face0_touch = v.face0_click || (touch & touch_face0);
        v.face1_touch = v.face1_click || (touch & touch_face1);
        v.joystick_touch = v.joystick_click || (touch & touch_joystick);
        v.trigger_value = std::fmin(1.f, A081_CONTROLLER_CONTROLS_INDEX(p.controls) / trigger_full);
        v.trigger_touch = v.trigger_value > 0 || (touch & touch_trigger);
        v.grip_value = std::fmin(1.f, A081_CONTROLLER_CONTROLS_MIDDLE(p.controls) / grip_full);
        v.grip_touch = v.grip_value > 0;
    }
    if (mask & A081_CONTROLLER_CONTROLS_JOYSTICK) {
        const auto axis = [](uint32_t raw) {
            const float value = int8_t(uint8_t(raw)) / 127.f;
            return std::fabs(value) < .04f ? 0.f : std::fmax(-1.f, std::fmin(1.f, value));
        };
        v.joystick_x = axis(p.joystick >> 8);
        v.joystick_y = axis(p.joystick);
        v.joystick_touch = v.joystick_touch || v.joystick_x != 0 || v.joystick_y != 0;
    }
    return v;
}

inline bool tracked_pose(const Sample &sample, uint64_t now)
{
    return sample.trackable && now >= sample.packet.sample_monotonic_ns &&
           now - sample.packet.sample_monotonic_ns < A081_CONTROLLER_POSE_MAX_AGE_NS;
}

inline bool home(const Sample &sample, uint64_t now, uint64_t &observed_ns, uint32_t &pressed)
{
    const auto buttons = inputs(sample, now);
    if ((buttons.valid_fields & A081_CONTROLLER_CONTROLS_MODE1) != A081_CONTROLLER_CONTROLS_MODE1 ||
        now - sample.packet.send_monotonic_ns >= A081_CONTROLLER_POSE_MAX_AGE_NS) return false;
    observed_ns = sample.packet.send_monotonic_ns;
    pressed = buttons.system_click;
    return true;
}

inline xrt_pose anchored_pose(const a081_controller_pose_packet &p, const xrt_pose &anchor)
{
    xrt_pose body = {{p.orientation_xyzw[0], p.orientation_xyzw[1], p.orientation_xyzw[2], p.orientation_xyzw[3]},
                     {p.position[0], p.position[1], p.position[2]}};
    // Match the accepted OpenVR device frame. SDK forward +Z becomes controller forward -Z.
    const xrt_quat forward = {0, 1, 0, 0};
    xrt_quat orientation;
    math_quat_rotate(&body.orientation, &forward, &orientation);
    body.orientation = orientation;
    xrt_pose out;
    math_pose_transform(&body, &anchor, &out);
    return out;
}
} // namespace qiyu
