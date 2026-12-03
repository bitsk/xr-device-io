// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once
#include <array>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string_view>
#include <sys/socket.h>
#include <sys/un.h>

// Only the active transport owner advances these states from receiver reports.
class ControllerManagement {
  public:
    enum class Receiver { nordic, uart };
    explicit ControllerManagement(Receiver kind = Receiver::nordic) : receiver(kind) {}
    const Receiver receiver;
    enum Command : uint8_t { idle = 0, discover = 5, forget = 10, cancel = 12 };
    static constexpr uint64_t second = 1000000000ULL, window = 45 * second;
    struct Hand {
        uint64_t pattern{}, sample{}, battery_report{}, deadline{}, queued_until{}, haptic_request{}, pulse_to_queue{};
        int bond = -1, battery = -1;
        bool started = false;
        Command pending = idle;
    };
    std::array<Hand, 2> hands{};

    void stop(unsigned side, uint64_t now) {
        auto &h = hands[side];
        h.deadline = 0;
        h.pending = h.started && receiver == Receiver::nordic ? cancel : idle;
        h.queued_until = now + 2 * second;
        h.started = false;
    }
    void tick(uint64_t now) {
        for (unsigned i = 0; i < 2; ++i) {
            auto &h = hands[i];
            if (h.deadline && now >= h.deadline)
                stop(i, now);
            if (h.pending == forget && now >= h.queued_until) {
                std::fprintf(stderr, "Controller management transmission expired hand=%u cmd=%u\n", i,
                             unsigned(h.pending));
                h.pending = idle;
            }
        }
    }
    void uart_observation(unsigned side, uint64_t now) {
        auto &h = hands[side];
        if ((!h.pattern || now - h.pattern > 12 * second) &&
            (!h.sample || now - h.sample > 3 * second)) {
            h.battery_report = 0;
            h.battery = -1;
            h.bond = -1;
        }
    }
    void pattern(unsigned side, uint8_t version, uint8_t state, uint64_t now) {
        auto &h = hands[side];
        if (receiver == Receiver::uart) uart_observation(side, now);
        h.pattern = now;
        // MIX PairState: 0 no info, 1 generating info, 2 checking, 3 has info, 4 failed.
        const auto pair = state >> 4;
        if (receiver == Receiver::uart)
            h.bond = (state == 3 || state == 4) ? 1 : -1;
        else if (version < 25 || pair > 4 || pair == 2)
            h.bond = -1;
        else
            h.bond = pair == 3;
        if (h.bond == 0 || (receiver == Receiver::uart && h.bond < 0)) {
            h.battery = -1;
            h.sample = 0;
        }
        if (h.deadline && h.bond == 1) {
            h.deadline = 0;
            h.started = false;
            h.pending = idle;
            if (hands[1 - side].deadline)
                stop(1 - side, now);
        }
    }
    void uart_battery(unsigned side, uint8_t raw, uint64_t now) {
        // PatternID and SyncWithIMU carry the OEM 0..255 battery callback.
        hands[side].battery = raw * 100 / 255;
        hands[side].battery_report = now;
    }
    void sample(unsigned side, uint8_t nibble, uint64_t now) {
        constexpr int percent[] = {5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
        hands[side].battery = nibble >= 2 && nibble <= 12 ? percent[nibble - 2] : -1;
        hands[side].sample = hands[side].battery_report = now;
    }
    int current_bond(const Hand &h, uint64_t now) const {
        const bool live_uart = receiver == Receiver::uart && h.sample && now - h.sample <= 3 * second;
        return h.pattern && (now - h.pattern <= 12 * second || live_uart) ? h.bond : -1;
    }
    int current_battery(const Hand &h, uint64_t now) const {
        if (!h.battery_report) return -1;
        if (receiver == Receiver::uart)
            return current_bond(h, now) == 1 ? h.battery : -1;
        return now - h.battery_report <= 3 * second ? h.battery : -1;
    }
    bool start(unsigned mask, Command op, uint64_t now) {
        if (receiver == Receiver::uart) {
            // Stock startPair addresses the shared receiver (hand 0, command 5).
            // Old firmware does not report an empty bond or implement CLEARPAIRING.
            if (mask != 3 || op != discover || hands[0].deadline || hands[1].deadline)
                return false;
            unsigned missing = 0;
            for (unsigned i = 0; i < hands.size(); ++i) {
                auto &h = hands[i];
                if (current_bond(h, now) != 1)
                    missing |= 1u << i;
            }
            if (!missing) return false;
            for (unsigned i = 0; i < hands.size(); ++i)
                if (missing & (1u << i)) hands[i].deadline = now + window;
            hands[0].pending = discover;
            return true;
        }
        if (!mask || mask > 3 || (op == forget && mask == 3))
            return false;
        for (unsigned i = 0; i < 2; ++i)
            if (mask & (1u << i)) {
                const auto &h = hands[i];
                if (!h.pattern || now - h.pattern > 12 * second || h.pending != idle || h.deadline ||
                    (op == forget && h.bond != 1) || (op == discover && h.bond != 0))
                    return false;
            }
        for (unsigned i = 0; i < 2; ++i)
            if (mask & (1u << i)) {
                auto &h = hands[i];
                h.pending = op;
                h.queued_until = now + 2 * second;
                if (op == discover)
                    h.deadline = now + window;
            }
        return true;
    }
    int pack(uint8_t *tx) const {
        for (unsigned i = 0; i < 2; ++i)
            if (hands[i].pending != idle) {
                const uint8_t dest = i == 0 ? 0x61 : 0xe2, op = hands[i].pending;
                const uint8_t frame[] = {0xa5, 9, dest, 0, 0, 0, 0, op, uint8_t(9 + dest + op)};
                std::memcpy(tx, frame, sizeof(frame));
                return int(i);
            }
        return -1;
    }
    void sent(unsigned i) {
        auto &h = hands[i];
        h.started = h.pending == discover;
        std::printf("{\"kind\":\"controller_management_tx\",\"hand\":%u,\"command\":%u}\n", i,
                    unsigned(h.pending));
        h.pending = idle;
    }
    void receive(int fd, uid_t allowed, uint64_t now) {
        sockaddr_un source{};
        char request[64]{};
        alignas(cmsghdr) char ancillary[CMSG_SPACE(sizeof(ucred))]{};
        iovec iov{request, sizeof(request)};
        msghdr msg{};
        msg.msg_name = &source;
        msg.msg_namelen = sizeof(source);
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = ancillary;
        msg.msg_controllen = sizeof(ancillary);
        auto n = recvmsg(fd, &msg, MSG_DONTWAIT | MSG_TRUNC);
        if (n <= 0 || size_t(n) > sizeof(request) || (msg.msg_flags & MSG_CTRUNC) ||
            msg.msg_namelen <= offsetof(sockaddr_un, sun_path))
            return;
        const auto *c = CMSG_FIRSTHDR(&msg);
        if (!c || c->cmsg_type != SCM_CREDENTIALS || c->cmsg_level != SOL_SOCKET ||
            c->cmsg_len != CMSG_LEN(sizeof(ucred)))
            return;
        ucred peer{};
        std::memcpy(&peer, CMSG_DATA(c), sizeof(peer));
        if (peer.uid != allowed)
            return;
        std::string_view word(request, size_t(n));
        const auto space = word.find(' ');
        if (space == word.npos)
            return;
        uint64_t stamp = 0;
        const auto parsed = std::from_chars(word.data(), word.data() + space, stamp);
        if (parsed.ec != std::errc{} || parsed.ptr != word.data() + space || stamp > now ||
            now - stamp >= second)
            return;
        word.remove_prefix(space + 1);
        bool ok = word == "status";
        if (word == "pair:left")
            ok = start(1, discover, now);
        if (word == "pair:right")
            ok = start(2, discover, now);
        if (word == "pair:both")
            ok = start(3, discover, now);
        if (word == "forget:left")
            ok = start(1, forget, now);
        if (word == "forget:right")
            ok = start(2, forget, now);
        if (word == "vibrate:left" || word == "vibrate:right") {
            auto &h = hands[word == "vibrate:right"];
            ok = h.sample && now - h.sample <= 3 * second;
            if (ok) h.pulse_to_queue = stamp;
        }
        char hand[2][200], reply[448];
        for (unsigned i = 0; i < 2; ++i) {
            const auto &h = hands[i];
            int bond = current_bond(h, now);
            int level = current_battery(h, now);
            bool fresh =
                (h.pattern && now - h.pattern <= 12 * second) || (h.sample && now - h.sample <= 3 * second);
            std::snprintf(hand[i], sizeof(hand[i]),
                          "{\"bond\":%d,\"percent\":%d,\"fresh\":%s,\"searching\":%s,\"shared_pair\":%s,\"haptic_ns\":%llu}",
                          bond, level, fresh ? "true" : "false", h.deadline ? "true" : "false",
                          receiver == Receiver::uart ? "true" : "false",
                          static_cast<unsigned long long>(h.haptic_request));
        }
        int bytes = std::snprintf(reply, sizeof(reply), "{\"ok\":%s,\"hands\":[%s,%s]}",
                                  ok ? "true" : "false", hand[0], hand[1]);
        if (sendto(fd, reply, bytes, MSG_DONTWAIT | MSG_NOSIGNAL, reinterpret_cast<sockaddr *>(&source),
                   msg.msg_namelen) < 0 &&
            errno != ECONNREFUSED)
            std::perror("controller management reply");
    }
};
