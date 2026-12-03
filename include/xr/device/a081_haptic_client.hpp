// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "a081_controller_haptics.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

namespace xr_device {
/* Send to the radio broker owned by the active session. The radio authenticates
 * SCM_CREDENTIALS and independently enforces hand freshness and pulse limits. */
inline bool haptic_pulse(const std::string &endpoint, unsigned hand, float amplitude, int64_t duration_ns, uint64_t *submitted_ns = nullptr)
{
    sockaddr_un address{};
    struct stat info{};
    if (hand > 1 || !std::isfinite(amplitude) || endpoint.size() >= sizeof(address.sun_path) ||
        lstat(endpoint.c_str(), &info) || !S_ISSOCK(info.st_mode) || info.st_uid != 0 || (info.st_mode & 0007))
        return false;
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, endpoint.c_str(), endpoint.size() + 1);
    const int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) return false;
    const auto strength = amplitude > 0 ? std::max(1L, std::lround(std::min(amplitude, 1.f) * A081_HAPTIC_MAX_STRENGTH)) : 0;
    const auto duration = strength ? std::clamp<int64_t>(duration_ns / 1000000, A081_HAPTIC_MIN_MS, A081_HAPTIC_MAX_MS) : 0;
    timespec stamp{};
    const bool timed = clock_gettime(CLOCK_MONOTONIC, &stamp) == 0;
    const a081_haptic_request request{uint64_t(stamp.tv_sec) * 1000000000 + uint64_t(stamp.tv_nsec),
                                     A081_HAPTIC_MAGIC, uint16_t(duration), uint8_t(hand), uint8_t(strength)};
    const bool sent = timed && sendto(fd, &request, sizeof(request), MSG_DONTWAIT | MSG_NOSIGNAL,
                                     reinterpret_cast<sockaddr *>(&address), sizeof(address)) == sizeof(request);
    if (sent && submitted_ns) *submitted_ns = request.monotonic_ns;
    close(fd);
    return sent;
}
}
