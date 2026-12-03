// SPDX-License-Identifier: GPL-2.0-or-later
#include "../src/controller-management.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <unistd.h>

static void credentials_and_age() {
    const int server = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    const int client = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    const int enable = 1;
    assert(server >= 0 && client >= 0);
    assert(setsockopt(server, SOL_SOCKET, SO_PASSCRED, &enable, sizeof(enable)) == 0);
    sockaddr_un name{};
    name.sun_family = AF_UNIX;
    assert(bind(server, reinterpret_cast<sockaddr *>(&name), sizeof(sa_family_t)) == 0);
    assert(bind(client, reinterpret_cast<sockaddr *>(&name), sizeof(sa_family_t)) == 0);
    socklen_t len = sizeof(name);
    assert(getsockname(server, reinterpret_cast<sockaddr *>(&name), &len) == 0);
    assert(connect(client, reinterpret_cast<sockaddr *>(&name), len) == 0);
    ControllerManagement radio;
    radio.pattern(0, 32, 0x11, radio.second);
    auto exchange = [&](const char *request, uid_t uid) {
        assert(send(client, request, strlen(request), 0) == ssize_t(strlen(request)));
        radio.receive(server, uid, radio.second);
        char reply[512]{};
        auto n = recv(client, reply, sizeof(reply) - 1, 0);
        if (n < 0) {
            assert(errno == EAGAIN);
            return -1;
        }
        return std::strstr(reply, "\"ok\":true") ? 1 : 0;
    };
    assert(exchange("1000000000 pair:left", getuid() + 1) == -1);
    assert(exchange("0 pair:left", getuid()) == -1);
    assert(exchange("1000000001 pair:left", getuid()) == -1);
    assert(exchange("1000000000 unknown", getuid()) == 0);
    assert(exchange("1000000000 status", getuid()) == 1);
    assert(radio.hands[0].pending == ControllerManagement::idle);
    assert(exchange("1000000000 pair:left", getuid()) == 1);
    assert(radio.hands[0].pending == ControllerManagement::discover);
    close(client);
    close(server);
}

int main() {
    credentials_and_age();
    // The receiver may report a bond before the second hand gets its SPI slot.
    {
        ControllerManagement early;
        for (unsigned side : {0u, 1u}) early.pattern(side, 32, 0x11, early.second);
        assert(early.start(3, early.discover, early.second));
        early.sent(0);
        early.pattern(1, 32, 0x33, early.second + 1);
        assert(early.hands[0].pending == early.cancel && early.hands[1].pending == early.idle);
        assert(!early.hands[0].deadline && !early.hands[1].deadline);
    }
    ControllerManagement radio;
    constexpr auto now = radio.second;
    using M = ControllerManagement;
    uint8_t tx[72]{};
    assert(!radio.start(3, M::discover, now));
    for (unsigned side : {0u, 1u})
        radio.pattern(side, 32, 0x11, now);
    assert(radio.start(3, M::discover, now));
    assert(!radio.start(1, M::forget, now));
    assert(radio.pack(tx) == 0 && tx[2] == 0x61 && tx[7] == 5 && tx[8] == 0x6f);
    radio.sent(0);
    assert(radio.pack(tx) == 1 && tx[2] == 0xe2 && tx[8] == 0xf0);
    radio.sent(1);
    // A queued start does not establish a bond. Require a receiver report.
    assert(radio.hands[0].bond == 0);
    radio.pattern(1, 32, 0x33, now + 1);
    assert(radio.pack(tx) == 0 && tx[7] == 12 && tx[8] == 0x76);
    radio.sent(0);
    assert(!radio.hands[0].deadline && !radio.hands[1].deadline);
    assert(!radio.start(3, M::forget, now + 2));
    assert(radio.start(2, M::forget, now + 2));
    assert(radio.pack(tx) == 1 && tx[7] == 10);
    radio.sent(1);
    assert(radio.hands[1].bond == 1);
    radio.pattern(1, 32, 0x11, now + 3);
    assert(radio.hands[1].bond == 0);
    assert(radio.start(1, M::discover, now + 4));
    radio.sent(0);
    radio.tick(now + 4 + radio.window);
    assert(radio.pack(tx) == 0 && tx[7] == 12);
    radio.tick(now + 14 + radio.window);
    radio.sent(0);
    assert(radio.pack(tx) == -1);
    radio.sample(0, 2, now);
    assert(radio.hands[0].battery == 5);
    radio.sample(0, 12, now);
    assert(radio.hands[0].battery == 100);
    radio.sample(0, 15, now);
    assert(radio.hands[0].battery == -1);
}
