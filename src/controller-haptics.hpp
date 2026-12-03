// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include <xr/device/a081_controller_haptics.h>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sys/socket.h>
#include <time.h>

class Haptics
{
public:
    void receive(int fd, uid_t uid)
    {
        for (unsigned i = 0; i < 8; ++i) {
            a081_haptic_request request{};
            iovec data{&request, sizeof(request)};
            alignas(cmsghdr) char credentials[CMSG_SPACE(sizeof(ucred))]{};
            msghdr message{};
            message.msg_iov = &data;
            message.msg_iovlen = 1;
            message.msg_control = credentials;
            message.msg_controllen = sizeof(credentials);
            const auto received = recvmsg(fd, &message, MSG_DONTWAIT | MSG_TRUNC);
            if (received < 0) return;

            const auto *header = CMSG_FIRSTHDR(&message);
            ucred peer{};
            if (!header || header->cmsg_level != SOL_SOCKET || header->cmsg_type != SCM_CREDENTIALS ||
                header->cmsg_len != CMSG_LEN(sizeof(peer)) || (message.msg_flags & MSG_CTRUNC))
                continue;
            std::memcpy(&peer, CMSG_DATA(header), sizeof(peer));
            timespec time{};
            if (clock_gettime(CLOCK_MONOTONIC, &time)) continue;
            const auto stamp = std::uint64_t(time.tv_sec) * 1000000000ULL + time.tv_nsec;
            if (peer.uid != uid || received != sizeof(request) || request.magic != A081_HAPTIC_MAGIC ||
                request.hand > 1 || request.strength > A081_HAPTIC_MAX_STRENGTH || !fresh(request, stamp) ||
                (request.strength ? request.duration_ms < A081_HAPTIC_MIN_MS ||
                     request.duration_ms > A081_HAPTIC_MAX_MS : request.duration_ms != 0))
                continue;
            queue(request);
        }
    }

    void queue(const a081_haptic_request &request)
    {
        auto &queued = pending[request.hand];
        if (request.monotonic_ns >= queued.monotonic_ns) queued = request;
    }

    void saw_controller(unsigned hand, std::uint64_t stamp) { last_controller[hand] = stamp; }

    int pack(std::uint8_t *tx, std::uint64_t stamp, std::uint8_t right_destination = 0x62)
    {
        int selected = -1;
        for (unsigned hand = 0; hand < 2; ++hand) {
            auto &request = pending[hand];
            if (!fresh(request, stamp) || !last_controller[hand] ||
                stamp - last_controller[hand] >= A081_HAPTIC_MAX_AGE_NS) {
                request = {};
                continue;
            }
            if (selected < 0 || request.monotonic_ns < pending[selected].monotonic_ns)
                selected = int(hand);
        }
        if (selected < 0) return -1;

        const auto &request = pending[selected];
        // SPI dual-slot and UART mode 1 address the right motor differently.
        const std::uint8_t body[] = {0xa5, 9, std::uint8_t(selected ? right_destination : 0x61),
            std::uint8_t((request.strength << 4) | (request.duration_ms >> 8)),
            std::uint8_t(request.duration_ms), 0, 0, 0x0f};
        std::memcpy(tx, body, sizeof(body));
        std::uint8_t checksum = 0;
        for (unsigned i = 1; i < sizeof(body); ++i) checksum += body[i];
        tx[sizeof(body)] = checksum;
        return selected;
    }

    std::uint64_t sent(unsigned hand, std::uint64_t irq_sequence)
    {
        const auto &request = pending[hand];
        std::printf("{\"kind\":\"radio_haptic_tx\",\"hand\":%u,\"strength\":%u,"
                    "\"duration_ms\":%u,\"request_ns\":%llu,\"irq_sequence\":%llu}\n",
                    hand, unsigned(request.strength), unsigned(request.duration_ms),
                    static_cast<unsigned long long>(request.monotonic_ns),
                    static_cast<unsigned long long>(irq_sequence));
        const auto receipt = request.monotonic_ns;
        pending[hand] = {};
        return receipt;
    }

private:
    static bool fresh(const a081_haptic_request &request, std::uint64_t stamp)
    {
        return request.monotonic_ns && stamp >= request.monotonic_ns &&
            stamp - request.monotonic_ns < A081_HAPTIC_MAX_AGE_NS;
    }
    std::array<a081_haptic_request, 2> pending{};
    std::array<std::uint64_t, 2> last_controller{};
};
