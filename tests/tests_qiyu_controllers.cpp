// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"
#include "qiyu_controller_receiver.hpp"

TEST_CASE("Home is physical Mode-1 button 0x40 on either hand regardless of optical tracking")
{
    constexpr uint64_t now = 1000000000;
    qiyu::Sample hands[2]{};
    uint64_t session = 0, observed_ns = 0;
    uint32_t pressed = 0;
    a081_controller_pose_packet p{};
    p.magic = A081_CONTROLLER_POSE_MAGIC;
    p.version = A081_CONTROLLER_POSE_VERSION;
    p.bytes = sizeof(p);
    p.session_id = 1;
    p.flags = A081_CONTROLLER_CONNECTED | A081_CONTROLLER_CONTROLS_VALID;
    p.send_monotonic_ns = now - 1000000;
    for (p.hand = 0; p.hand < 2; ++p.hand) {
        p.sequence = 1;
        p.controls = (A081_CONTROLLER_CONTROLS_MODE1 << 24) | 0x40;
        REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
        const auto &hand = hands[p.hand];
        REQUIRE(qiyu::home(hand, now, observed_ns, pressed));
        CHECK(pressed == 1);
        CHECK(observed_ns == p.send_monotonic_ns);
        CHECK_FALSE(qiyu::tracked_pose(hand, now));
        CHECK_FALSE(qiyu::inputs(hand, now).face1_click);
        CHECK_FALSE(qiyu::home(hand, observed_ns + A081_CONTROLLER_POSE_MAX_AGE_NS, observed_ns, pressed));
        ++p.sequence;
        p.controls = (A081_CONTROLLER_CONTROLS_MODE1 << 24) | 0x20;
        REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
        REQUIRE(qiyu::home(hand, now, observed_ns, pressed));
        CHECK(pressed == 0);
        CHECK(qiyu::inputs(hand, now).face1_click);
        ++p.sequence;
        p.controls = 0;
        REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
        CHECK_FALSE(qiyu::home(hand, now, observed_ns, pressed));
    }
}

TEST_CASE("Qiyu accepts separate hand sequences and ages Nordic controls independently of SDK tracking")
{
	const uint64_t now = 1000000000;
	qiyu::Sample hands[2]{};
	uint64_t session = 0;
	a081_controller_pose_packet p{};
	p.magic = A081_CONTROLLER_POSE_MAGIC;
	p.version = A081_CONTROLLER_POSE_VERSION;
	p.bytes = sizeof(p);
	p.sequence = 1;
	p.session_id = 2;
	p.flags = A081_CONTROLLER_CONNECTED | A081_CONTROLLER_CONTROLS_VALID;
	p.send_monotonic_ns = now;
	p.controls = (A081_CONTROLLER_CONTROLS_MODE1 << 24) | (9u << 12) | 0x10u;
	REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
	CHECK(qiyu::inputs(hands[0], now).trigger_value == 1);
	CHECK(qiyu::inputs(hands[0], now).face0_click);
	CHECK_FALSE(qiyu::tracked_pose(hands[0], now));
	CHECK(qiyu::consume_packet(hands, session, p, now) != nullptr);
	p.hand = 1;
	p.flags = A081_CONTROLLER_POSE_REQUIRED_FLAGS;
	p.coordinate_profile = A081_CONTROLLER_PROFILE_OPENVR_HEAD_RAW;
	p.sample_monotonic_ns = now;
	p.confidence = 1;
	p.orientation_xyzw[3] = 1;
	REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
	CHECK(qiyu::tracked_pose(hands[1], now));
	CHECK_FALSE(qiyu::inputs(hands[1], now).face0_click);
	CHECK_FALSE(qiyu::tracked_pose(hands[1], now + A081_CONTROLLER_POSE_MAX_AGE_NS));
	CHECK(qiyu::inputs(hands[0], now + A081_CONTROLLER_POSE_MAX_AGE_NS).trigger_value == 0);
}

TEST_CASE("Qiyu drains aged SDK measurements and accepts the next fresh controller frame")
{
    constexpr uint64_t now = 1000000000;
    qiyu::Sample hands[2]{};
    uint64_t session = 0;
    a081_controller_pose_packet p{};
    p.magic = A081_CONTROLLER_POSE_MAGIC;
    p.version = A081_CONTROLLER_POSE_VERSION;
    p.bytes = sizeof(p);
    p.session_id = 3;
    p.sequence = 11;
    p.flags = A081_CONTROLLER_POSE_REQUIRED_FLAGS | A081_CONTROLLER_CONTROLS_VALID;
    p.coordinate_profile = A081_CONTROLLER_PROFILE_OPENVR_HEAD_RAW;
    p.controls = (A081_CONTROLLER_CONTROLS_MODE1 << 24) | 0x10;
    p.confidence = 1;
    p.orientation_xyzw[3] = 1;
    p.send_monotonic_ns = p.sample_monotonic_ns = now - A081_CONTROLLER_POSE_MAX_AGE_NS;
    REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
    CHECK(hands[0].received_ns == 0);
    CHECK_FALSE(qiyu::tracked_pose(hands[0], now));
    CHECK_FALSE(qiyu::inputs(hands[0], now).face0_click);
    REQUIRE(qiyu::consume_packet(hands, session, p, now) != nullptr);
    ++p.sequence;
    p.flags |= 0x80;
    CHECK(qiyu::consume_packet(hands, session, p, now) != nullptr);
    p.flags &= ~0x80u;
    p.send_monotonic_ns = now + 1;
    CHECK(qiyu::consume_packet(hands, session, p, now) != nullptr);
    p.send_monotonic_ns = p.sample_monotonic_ns = now;
    REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
    CHECK(qiyu::tracked_pose(hands[0], now));
    CHECK(qiyu::inputs(hands[0], now).face0_click);
    // A delayed SDK measurement carries a new radio button release.
    ++p.sequence;
    p.sample_monotonic_ns -= 20000000;
    p.position[0] = 1;
    p.controls = A081_CONTROLLER_CONTROLS_MODE1 << 24;
    REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
    CHECK(hands[0].packet.position[0] == 0);
    CHECK(hands[0].packet.sample_monotonic_ns == now);
    CHECK_FALSE(qiyu::inputs(hands[0], now).face0_click);
    CHECK_FALSE(qiyu::tracked_pose(hands[0], now + A081_CONTROLLER_POSE_MAX_AGE_NS));
    CHECK(qiyu::consume_packet(hands, session, p, now) != nullptr);
    ++p.sequence;
    p.send_monotonic_ns = p.sample_monotonic_ns = now + 1;
    REQUIRE(qiyu::consume_packet(hands, session, p, now + 1) == nullptr);
    CHECK(hands[0].packet.position[0] == 1);
    CHECK(qiyu::tracked_pose(hands[0], now + 1));
    p.send_monotonic_ns = now;
    ++p.sequence;
    p.flags = 0;
    p.sample_monotonic_ns = 0;
    p.orientation_xyzw[3] = 0;
    REQUIRE(qiyu::consume_packet(hands, session, p, now) == nullptr);
    CHECK_FALSE(qiyu::tracked_pose(hands[0], now));
    CHECK_FALSE(qiyu::inputs(hands[0], now).face0_click);
}

TEST_CASE("Qiyu composes the accepted local ray origin after the SDK forward correction")
{
	a081_controller_pose_packet p{};
	p.orientation_xyzw[3] = 1;
	p.position[0] = 1;
	p.position[1] = 2;
	p.position[2] = 3;
	const xrt_pose grip = XRT_POSE_IDENTITY;
	const xrt_pose aim = {XRT_QUAT_IDENTITY, {0, -.033f, .022f}};
	const auto g = qiyu::anchored_pose(p, grip);
	const auto a = qiyu::anchored_pose(p, aim);
	CHECK(g.position.x == 1);
	CHECK(g.position.z == 3);
	CHECK(a.position.x == 1);
	CHECK(a.position.y == Catch::Approx(1.967));
	CHECK(a.position.z == Catch::Approx(2.978));
	CHECK(g.orientation.y == 1);
	CHECK(a.orientation.y == g.orientation.y);
}

TEST_CASE("The controller relay drains while the OpenXR client is idle and reports real disconnects")
{
    int peers[2];
    REQUIRE(socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, peers) == 0);
    constexpr int send_buffer = 4096;
    REQUIRE(setsockopt(peers[0], SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer)) == 0);
    const timeval timeout{2, 0};
    REQUIRE(setsockopt(peers[0], SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) == 0);
    qiyu::ControllerReceiver receiver;
    REQUIRE(receiver.start(peers[1]));
    a081_controller_pose_packet p{};
    p.magic = A081_CONTROLLER_POSE_MAGIC;
    p.version = A081_CONTROLLER_POSE_VERSION;
    p.bytes = sizeof(p);
    p.session_id = 1;
    p.send_monotonic_ns = os_monotonic_get_ns();
    for (uint64_t i = 1; i <= 700; ++i) {
        p.hand = i % 2;
        p.sequence = i;
        REQUIRE(send(peers[0], &p, sizeof(p), MSG_NOSIGNAL) == sizeof(p));
    }
    qiyu::Sample sample{};
    uint64_t deadline = os_monotonic_get_ns() + 1000000000;
    xrt_result_t result;
    do {
        result = receiver.read(0, sample);
        if (result != XRT_SUCCESS || sample.packet.sequence == 700) break;
        os_nanosleep(1000000);
    } while (uint64_t(os_monotonic_get_ns()) < deadline);
    REQUIRE(result == XRT_SUCCESS);
    REQUIRE(sample.packet.sequence == 700);
    REQUIRE(receiver.read(1, sample) == XRT_SUCCESS);
    REQUIRE(sample.packet.sequence == 699);
    REQUIRE_FALSE(sample.trackable);
    close(peers[0]);
    deadline = os_monotonic_get_ns() + 1000000000;
    do {
        result = receiver.read(0, sample);
        if (result == XRT_ERROR_IPC_FAILURE) break;
        os_nanosleep(1000000);
    } while (uint64_t(os_monotonic_get_ns()) < deadline);
    CHECK(result == XRT_ERROR_IPC_FAILURE);
}

TEST_CASE("Retiring an idle controller receiver unblocks its worker and closes the socket")
{
    int peers[2];
    REQUIRE(socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, peers) == 0);
    {
        qiyu::ControllerReceiver receiver;
        REQUIRE(receiver.start(peers[1]));
    }
    char byte;
    CHECK(recv(peers[0], &byte, 1, MSG_DONTWAIT) == 0);
    close(peers[0]);
}
