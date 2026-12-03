// SPDX-License-Identifier: BSL-1.0
#include <xr/device/a081_haptic_client.hpp>
#include <glob.h>
#include <cstdio>

int main(int argc, char **argv)
{
    if (argc != 2 || (std::strcmp(argv[1], "left") && std::strcmp(argv[1], "right"))) {
        std::fputs("usage: xr-controller-haptic-check left|right\n", stderr);
        return 2;
    }
    glob_t paths{};
    const int found = glob("/run/a081-controller-pose-*/haptic.sock", GLOB_NOSORT, nullptr, &paths);
    uint64_t stamp = 0;
    const bool sent = found == 0 && paths.gl_pathc == 1 &&
                      xr_device::haptic_pulse(paths.gl_pathv[0], !std::strcmp(argv[1], "right"), .35f, 20000000, &stamp);
    globfree(&paths);
    std::printf("{\"hand\":\"%s\",\"duration_ms\":20,\"submitted\":%s,\"request_ns\":%llu}\n", argv[1], sent ? "true" : "false", static_cast<unsigned long long>(stamp));
    return sent ? 0 : 1;
}
