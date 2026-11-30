// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "qiyu_controller_sample.hpp"
#include "os/os_threading.h"
#include "os/os_time.h"
#include "util/u_logging.h"
#include "xrt/xrt_results.h"
#include <cerrno>
#include <cinttypes>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <sys/socket.h>
#include <unistd.h>

namespace qiyu {
// The relay drops a subscriber whose kernel queue fills. Drain while no XR
// application is polling actions, retaining just the latest sample per hand.
class ControllerReceiver {
    int fd = -1;
    os_thread thread{};
    bool started = false;
    bool stopping = false;
    bool failed = false;
    uint64_t session = 0;
    Sample samples[2]{};
    std::mutex mutex;

    void receive()
    {
        uint64_t received[2]{};
        const char *cause = "owner_stop";
        while (true) {
            a081_controller_pose_packet packet;
            const ssize_t bytes = recv(fd, &packet, sizeof(packet), MSG_TRUNC);
            if (bytes < 0 && errno == EINTR) continue;
            const int read_error = bytes < 0 ? errno : 0;
            std::lock_guard<std::mutex> guard(mutex);
            if (stopping) break;
            if (bytes != sizeof(packet)) {
                U_LOG_E("Controller relay transport: bytes=%zd errno=%d", bytes, read_error);
                failed = true;
                cause = "transport";
                break;
            }
            const uint64_t now = os_monotonic_get_ns();
            const bool first = session == 0;
            const char *error = qiyu::consume_packet(samples, session, packet, now);
            if (error) {
                U_LOG_E("Controller packet rejected: %s hand=%u seq=%" PRIu64 " flags=%#x send=%" PRIu64
                        " sample=%" PRIu64 " now=%" PRIu64, error, packet.hand, packet.sequence,
                        packet.flags, packet.send_monotonic_ns, packet.sample_monotonic_ns, now);
                failed = true;
                cause = "invalid_packet";
                break;
            }
            ++received[packet.hand];
            if (first) {
                U_LOG_IFL_I(U_LOGGING_INFO, "Controller first packet: hand=%u seq=%" PRIu64 " age_ns=%" PRIu64
                        " flags=%#x fresh=%d tracked=%d", packet.hand, packet.sequence,
                        now - packet.send_monotonic_ns, packet.flags, samples[packet.hand].received_ns != 0,
                        samples[packet.hand].trackable);
            }
        }
        U_LOG_IFL_I(U_LOGGING_INFO, "Controller receiver end: cause=%s left_packets=%" PRIu64
                    " right_packets=%" PRIu64, cause, received[0], received[1]);
    }

public:
    // Takes ownership of the authenticated connection, including on failure.
    bool start(int connected_fd)
    {
        fd = connected_fd;
        const int flags = fcntl(fd, F_GETFL);
        if (flags < 0 || fcntl(fd, F_SETFL, flags & ~O_NONBLOCK) < 0) {
            U_LOG_E("Controller relay socket flags: %s", strerror(errno));
            return false;
        }
        const int error = os_thread_start(&thread, [](void *self) -> void * {
            static_cast<ControllerReceiver *>(self)->receive();
            return nullptr;
        }, this);
        if (error) {
            U_LOG_E("Could not start controller receiver: %s", strerror(error));
            return false;
        }
        started = true;
        return true;
    }

    xrt_result_t read(unsigned side, Sample &out)
    {
        std::lock_guard<std::mutex> guard(mutex);
        if (failed) return XRT_ERROR_IPC_FAILURE;
        out = samples[side];
        return XRT_SUCCESS;
    }

    ~ControllerReceiver()
    {
        if (started) {
            {
                std::lock_guard<std::mutex> guard(mutex);
                stopping = true;
            }
            shutdown(fd, SHUT_RDWR);
            os_thread_join(&thread);
        }
        if (fd >= 0) close(fd);
    }
};
} // namespace qiyu
