// SPDX-License-Identifier: GPL-2.0-or-later
// Single real Nordic transport owner: forward raw packets to the SDK helper,
// optionally return timestamps of actual camera frames. Only named controller management commands may share the transport.
#include <xr/device/a081_controller_haptics.h>
#include <xr/device/a081_controller_input_wire.h>
#include <xr/device/a081_radio_clock_reference.h>
#define _Static_assert static_assert
#include <xr/device/a081_controller_wire.h>
#undef _Static_assert
#include <xr/device/a081_camera_timing.hpp>
#include <linux/a081-nordic.h>
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sched.h>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "controller-management.hpp"

namespace {
volatile sig_atomic_t stopped;
void stop(int) { stopped = 1; }
struct Fd { int fd{-1}; ~Fd() { if (fd >= 0) close(fd); } };
std::uint64_t now(clockid_t id)
{
    timespec t{}; if (clock_gettime(id, &t)) throw std::runtime_error("clock_gettime");
    return std::uint64_t(t.tv_sec) * 1000000000ULL + t.tv_nsec;
}
std::string read_file(const char *path)
{
    FILE *f = fopen(path, "r"); if (!f) throw std::runtime_error(path);
    char b[128]{}; const auto n = fread(b, 1, sizeof(b)-1, f); fclose(f);
    return std::string(b, n);
}
struct ClockObservation {
    std::uint64_t boot_before, monotonic, boot_after;
};
void log_exchange(const a081_nordic_dual_transfer &transfer, const ClockObservation &clock)
{
    std::printf(",\"irq_sequence\":%llu,\"irq_ns\":%llu,\"completion_ns\":%llu,\"boot_before_ns\":%llu,\"monotonic_ns\":%llu,\"boot_after_ns\":%llu,\"tx\":\"",
        static_cast<unsigned long long>(transfer.irq_sequence),
        static_cast<unsigned long long>(transfer.irq_timestamp_ns),
        static_cast<unsigned long long>(transfer.completion_timestamp_ns),
        static_cast<unsigned long long>(clock.boot_before),
        static_cast<unsigned long long>(clock.monotonic),
        static_cast<unsigned long long>(clock.boot_after));
    for (auto byte : transfer.tx) std::printf("%02x", byte);
    std::printf("\",\"rx\":\"");
    for (auto byte : transfer.rx) std::printf("%02x", byte);
    std::puts("\",\"spi_bytes\":72}");
}
struct TimestampFollowup {
    unsigned hand{}, remaining{};
    std::uint64_t attempt{}, request_sequence{}, irq_sequence{};
};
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
            const auto stamp = now(CLOCK_MONOTONIC);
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

    int pack(std::uint8_t *tx, std::uint64_t stamp)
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
        // Motor frame on the current dual-slot firmware. Destination IDs are 1/2.
        // The right destination matches the previously wearer-verified 0x62 frame.
        const std::uint8_t body[] = {0xa5, 9, std::uint8_t(0x61 + selected),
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

void set_radio_scheduling()
{
    // Stock SerialPortLoop requests nice -11 and FIFO44 through the JNI
    // scheduling callback. Android's foreground cpuset restricts it to4-7;
    // its earlier CPU3 affinity request cannot escape that cpuset. Linux
    // has no corresponding Android policy service or foreground cpuset.
    cpu_set_t cpus;
    CPU_ZERO(&cpus);
    for (int cpu = 4; cpu <= 7; ++cpu) CPU_SET(cpu, &cpus);
    sched_param requested{};
    requested.sched_priority = 44;
    if (setpriority(PRIO_PROCESS, 0, -11) ||
        sched_setaffinity(0, sizeof(cpus), &cpus) ||
        sched_setscheduler(0, SCHED_FIFO, &requested))
        throw std::runtime_error(std::string("Cannot apply stock radio scheduling: ") + std::strerror(errno));
    sched_param actual{};
    if (sched_getaffinity(0, sizeof(cpus), &cpus) || sched_getparam(0, &actual) ||
        sched_getscheduler(0) != SCHED_FIFO || actual.sched_priority != 44)
        throw std::runtime_error("Stock radio scheduling readback failed");
    unsigned mask = 0;
    for (int cpu = 0; cpu < 8; ++cpu)
        if (CPU_ISSET(cpu, &cpus)) mask |= 1U << cpu;
    std::printf("{\"kind\":\"radio_scheduling\",\"pid\":%ld,\"policy\":\"SCHED_FIFO\",\"priority\":44,\"cpu_mask\":%u}\n",
                static_cast<long>(getpid()), mask);
}
}
int main(int argc, char **argv) try {
    if (argc == 2 && std::string(argv[1]) == "--print-abi") {
        std::puts(A081_CONTROLLER_INPUT_ABI_DESCRIPTOR); return 0;
    }
    std::string socket_path; unsigned seconds = 30; bool camera_time = false;
    int haptic_fd = -1, management_fd = -1;
    uid_t haptic_uid = static_cast<uid_t>(-1);
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--socket" && i+1 < argc) socket_path = argv[++i];
        else if (arg == "--seconds" && i+1 < argc) {
            char *end = nullptr; errno = 0; auto n = std::strtoul(argv[++i], &end, 10);
            if (errno || !*argv[i] || *end || n > 3600) throw std::runtime_error("seconds must be0(continuous)..3600");
            seconds = n;
        } else if ((arg == "--haptic-fd" || arg == "--haptic-uid" || arg == "--management-fd") && i+1 < argc) {
            char *end = nullptr;
            errno = 0;
            const char *value = argv[++i];
            const auto n = std::strtoul(value, &end, 10);
            if (errno || !*value || *end || n > INT32_MAX)
                throw std::runtime_error("Invalid inherited haptic endpoint argument");
            if (arg == "--haptic-fd") haptic_fd = int(n);
            else if (arg == "--management-fd") management_fd = int(n);
            else haptic_uid = uid_t(n);
        } else if (arg == "--camera-time") camera_time = true;
        else throw std::runtime_error("Usage: controller-radio --socket PATH [--seconds0..3600] [--camera-time]");
    }
    if (geteuid() != 0 || read_file("/proc/device-tree/model").find("A081") == std::string::npos ||
        socket_path.empty() || socket_path.front() != '/' || socket_path.size() >= sizeof(sockaddr_un::sun_path))
        throw std::runtime_error("Expected root A081 and absolute socket");
    const auto root = read_file("/etc/a081-rootfs-id");
    if (root != "a081-steamos-arm64\n" && root != "a081-debian-trixie-arm64\n" && root != "a081-openkylin-3.0-arm64\n") throw std::runtime_error("Unexpected rootfs");
    Fd lock; lock.fd = open("/run/mix-xr-stock-controller.lock", O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock.fd < 0 || flock(lock.fd, LOCK_EX | LOCK_NB)) throw std::runtime_error("Controller lock busy");
    struct stat st{};
    if (lstat(socket_path.c_str(), &st) || !S_ISSOCK(st.st_mode) || st.st_uid != 0 || (st.st_mode & 0077))
        throw std::runtime_error("Input socket must be root-owned mode0600");
    Fd sock; sock.fd = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    sockaddr_un addr{}; addr.sun_family = AF_UNIX; std::strcpy(addr.sun_path, socket_path.c_str());
    ucred cred{}; socklen_t cred_size = sizeof(cred);
    if (sock.fd < 0 || connect(sock.fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) ||
        getsockopt(sock.fd, SOL_SOCKET, SO_PEERCRED, &cred, &cred_size) || cred_size != sizeof(cred) || cred.uid != 0)
        throw std::runtime_error("Cannot connect to root SDK helper");
    Fd dev; dev.fd = open("/dev/a081-nordic", O_RDWR | O_NONBLOCK | O_CLOEXEC | O_NOFOLLOW);
    if (dev.fd < 0) throw std::runtime_error("Cannot open Nordic");
    static_assert(sizeof(a081_nordic_dual_transfer) == 168);
    Fd haptic_socket;
    if (haptic_fd >= 0) {
        int type = 0, passcred = 0;
        socklen_t length = sizeof(type);
        if (haptic_uid == static_cast<uid_t>(-1) ||
            getsockopt(haptic_fd, SOL_SOCKET, SO_TYPE, &type, &length) || type != SOCK_DGRAM ||
            getsockopt(haptic_fd, SOL_SOCKET, SO_PASSCRED, &passcred, &length) || !passcred)
            throw std::runtime_error("Expected inherited haptic datagram socket with credentials");
        haptic_socket.fd = haptic_fd;
    }
    ControllerManagement management;
    if(management_fd>=0) {
        int passcred=0; socklen_t len=sizeof(passcred);
        if(haptic_uid==static_cast<uid_t>(-1) || getsockopt(management_fd,SOL_SOCKET,SO_PASSCRED,&passcred,&len) || !passcred)
            throw std::runtime_error("Controller management requires authenticated datagrams");
    }
    Haptics haptics;
    setvbuf(stdout, nullptr, _IOLBF, 0); signal(SIGINT, stop); signal(SIGTERM, stop);
    set_radio_scheduling();
    std::uint64_t sequence=0, requests=0, transmitted=0, discarded=0, version_time[2]{}, last_sof[2]{}, type7[2]{}, fresh[2]{};
    std::uint64_t packet_types[2][8]{}, invalid_headers=0, invalid_checksums=0, unmatched_types=0;
    std::uint8_t version[2]{};
    std::array<a081_controller_timestamp_request, 2> pending{};
    std::array<bool, 2> have{};
    std::uint64_t next_log=0, next_management_attempt=0;
    std::uint64_t tx_attempts[2]{}, next_tx_log[2]{};
    // Separate slots retain each first-eight TX across later transmissions.
    std::array<TimestampFollowup, 16> followups{};
    const auto deadline = now(CLOCK_MONOTONIC) + std::uint64_t(seconds) * 1000000000ULL;
    std::puts(camera_time ? "{\"kind\":\"radio_scope\",\"timestamp_tx\":true,\"tail_policy\":\"EE_padding_adapter_choice_not_stock_stack_copy\",\"firmware_written\":false}" : "{\"kind\":\"radio_scope\",\"timestamp_tx\":false}");
    while (!stopped && (!seconds || now(CLOCK_MONOTONIC) < deadline)) {
        management.tick(now(CLOCK_MONOTONIC));
        pollfd p[4]{{dev.fd,POLLIN,0},{sock.fd,POLLIN,0},{haptic_socket.fd,POLLIN,0},{management_fd,POLLIN,0}};
        int r = poll(p,4,50); if (r < 0 && errno == EINTR) continue;
        if (r < 0) throw std::runtime_error("poll");
        for (const auto &x : p) if (x.revents & (POLLERR|POLLHUP|POLLNVAL)) throw std::runtime_error("Radio/helper disconnected");
        if (p[1].revents & POLLIN) {
            for (unsigned n=0;n<8;++n) {
                a081_controller_timestamp_request request{};
                const auto received = recv(sock.fd,&request,sizeof(request),MSG_DONTWAIT|MSG_TRUNC);
                if (received<0 && (errno==EAGAIN || errno==EWOULDBLOCK)) break;
                if (received<=0) throw std::runtime_error("SDK helper closed");
                ++requests;
                const auto mono=now(CLOCK_MONOTONIC), boot=now(CLOCK_BOOTTIME);
                const auto &h=request.header;
                a081::stock::camera::StockY8Time stock_time{};
                const bool exposure_valid=request.ctrl_exposure_ns<=1000000000ULL &&
                    a081::stock::camera::stock_a081_y8_time(request.ctrl_sof_boottime_ns,request.ctrl_exposure_ns,stock_time) &&
                    stock_time.exposure_start_boottime_ns==request.ctrl_exposure_start_boottime_ns;
                if (!camera_time || !exposure_valid || received!=sizeof(request) || h.magic!=A081_CONTROLLER_INPUT_MAGIC ||
                    h.version!=A081_CONTROLLER_INPUT_VERSION || h.bytes!=sizeof(request) || h.type!=A081_CONTROLLER_OUTPUT_TIMESTAMP_REQUEST ||
                    request.hand>1 || request.exposure_phase>1 || request.reserved || !request.phase_anchor_sof_qtimer ||
                    a081_radio_hand_for_exposure_phase(request.exposure_phase)!=int(request.hand) ||
                    !h.sent_monotonic_ns || h.sent_monotonic_ns>mono || mono-h.sent_monotonic_ns>=100000000ULL ||
                    !request.ctrl_exposure_start_boottime_ns || request.ctrl_exposure_start_boottime_ns>=boot || boot-request.ctrl_exposure_start_boottime_ns>=100000000ULL ||
                    request.ctrl_sof_boottime_ns<=last_sof[request.hand]) {++discarded;continue;}
                if(have[request.hand]) ++discarded;
                pending[request.hand]=request;have[request.hand]=true;
            }
        }
        if (p[3].revents & POLLIN) {
            management.receive(management_fd, haptic_uid, now(CLOCK_MONOTONIC));
            for (uint8_t hand = 0; hand < management.hands.size(); ++hand) {
                auto &stamp = management.hands[hand].pulse_to_queue;
                if (stamp) {
                    haptics.queue({stamp, A081_HAPTIC_MAGIC, 20, hand, 5});
                    stamp = 0;
                }
            }
        }
        if (p[2].revents&POLLIN) haptics.receive(haptic_socket.fd, haptic_uid);
        if (!(p[0].revents&POLLIN)) continue;
        a081_nordic_dual_transfer transfer{};std::memset(transfer.tx,0xee,sizeof(transfer.tx));
        const auto exchange_time=now(CLOCK_MONOTONIC);
        const int command=exchange_time>=next_management_attempt ? management.pack(transfer.tx) : -1;
        int selected=-1;
        for(unsigned h=0;h<2;++h) if(command<0 && have[h] && (selected<0 || pending[h].ctrl_sof_boottime_ns<pending[selected].ctrl_sof_boottime_ns)) selected=h;
        if(selected>=0) {
            const auto boot=now(CLOCK_BOOTTIME);
            a081_camera_time_body body{};const auto &q=pending[selected];
            // Android keeps PatternID/version until replaced or the source restarts.
            // Type2 is sparse; only this actual camera SOF must be fresh.
            if(!version_time[selected] || boot<=q.ctrl_exposure_start_boottime_ns || boot-q.ctrl_exposure_start_boottime_ns>=100000000ULL ||
               !a081_radio_pack_camera_time_body(q.exposure_phase,q.ctrl_exposure_start_boottime_ns,static_cast<a081_controller_hand>(selected),version[selected],&body)) {have[selected]=false;selected=-1;++discarded;}
            else std::memcpy(transfer.tx,body.bytes,sizeof(body.bytes));
        }
        // Leave timestamp selection and framing untouched. Motor commands use
        // a free SPI exchange with the same FIFO retention rule as stock.
        const int motor = selected < 0 && command < 0 ? haptics.pack(transfer.tx, now(CLOCK_MONOTONIC)) : -1;
        const int result=ioctl(dev.fd,A081_NORDIC_IOC_DUAL_TRANSFER,&transfer);
        if(result<0) {
            if(errno==EAGAIN||errno==EINTR)continue;
            if(errno==ENOTTY)throw std::runtime_error("Kernel lacks required atomic72-byte dual-controller ioctl; install the matching Nordic module");
            throw std::runtime_error("Nordic72 transfer");
        }
        const ClockObservation clock{now(CLOCK_BOOTTIME), now(CLOCK_MONOTONIC), now(CLOCK_BOOTTIME)};
        if (command >= 0) next_management_attempt=exchange_time+10000000ULL;
        if (command >= 0 && (transfer.rx[0]!=0xff || transfer.rx[1]!=0xff)) management.sent(unsigned(command));
        if (motor >= 0 && (transfer.rx[0] != 0xff || transfer.rx[1] != 0xff))
            management.hands[motor].haptic_request = haptics.sent(unsigned(motor), transfer.irq_sequence);
        for (auto &watch : followups) if (watch.remaining) {
            std::printf("{\"kind\":\"radio_timestamp_followup\",\"first_rx_sequence\":%llu,\"origin_hand\":%u,\"origin_attempt\":%llu,\"origin_request_sequence\":%llu,\"origin_irq_sequence\":%llu,\"successor_exchange\":%u,\"timestamp_tx_hand\":%d",
                static_cast<unsigned long long>(sequence+1), watch.hand,
                static_cast<unsigned long long>(watch.attempt),
                static_cast<unsigned long long>(watch.request_sequence),
                static_cast<unsigned long long>(watch.irq_sequence), 9-watch.remaining, selected);
            log_exchange(transfer, clock);
            --watch.remaining;
        }
        // Stock spiRecv retains its queued command when the first RX word is
        // FFFF. Retry on the next IRQ, subject to the exposure-start freshness gate.
        if(selected>=0 && (transfer.rx[0]!=0xff || transfer.rx[1]!=0xff)) {
            last_sof[selected]=pending[selected].ctrl_sof_boottime_ns;
            have[selected]=false;
            ++transmitted;
        }
        // RX's independent 1Hz sample can miss every timestamp command.
        // Bounded trials retain all actual TX and eight exchanges after each
        // hand's first eight attempts. Continuous runs keep sparse TX only.
        if(selected>=0) {
            const auto log_time=now(CLOCK_MONOTONIC);
            ++tx_attempts[selected];
            if(seconds || tx_attempts[selected]<=4 || log_time>=next_tx_log[selected]) {
                next_tx_log[selected]=log_time+1000000000ULL;
                const auto &q=pending[selected];
                std::printf("{\"kind\":\"radio_timestamp_tx\",\"first_rx_sequence\":%llu,\"hand\":%d,\"attempt\":%llu,\"version\":%u,\"request_sequence\":%llu,\"request_sent_monotonic_ns\":%llu,\"ctrl_frame_id\":%u,\"exposure_phase\":%u,\"phase_anchor_sof_qtimer\":%llu,\"ctrl_sof_boottime_ns\":%llu,\"ctrl_exposure_start_boottime_ns\":%llu,\"ctrl_exposure_ns\":%llu,\"retry_pending\":%s",
                    static_cast<unsigned long long>(sequence+1),selected,static_cast<unsigned long long>(tx_attempts[selected]),unsigned(version[selected]),
                    static_cast<unsigned long long>(q.header.sequence),static_cast<unsigned long long>(q.header.sent_monotonic_ns),q.ctrl_frame_id,q.exposure_phase,
                    static_cast<unsigned long long>(q.phase_anchor_sof_qtimer),static_cast<unsigned long long>(q.ctrl_sof_boottime_ns),
                    static_cast<unsigned long long>(q.ctrl_exposure_start_boottime_ns),static_cast<unsigned long long>(q.ctrl_exposure_ns),have[selected]?"true":"false");
                log_exchange(transfer, clock);
            }
            if (seconds && tx_attempts[selected]<=8) {
                auto &watch=followups[unsigned(selected)*8+tx_attempts[selected]-1];
                watch={unsigned(selected),8,tx_attempts[selected],pending[selected].header.sequence,transfer.irq_sequence};
            }
        }
        for (unsigned offset=0;offset<72u;offset+=36) {
        const auto *raw=transfer.rx+offset;
        a081_controller_wire_packet decoded{};
        const auto decode_result=a081_controller_decode_wire(raw,&decoded);
        if(decode_result==A081_WIRE_OK) {
            const auto *data=decoded.payload;unsigned hand=decoded.hand,type=decoded.type;
            ++packet_types[hand][type];
            if((type==4 || type==5) && packet_types[hand][type]==1) {
                std::printf("{\"kind\":\"radio_first_sync_packet\",\"sequence\":%llu,\"hand\":%u,\"wire_type\":%u,\"rx_offset\":%u,\"timestamp_tx_hand\":%d,\"checksum_policy\":\"%s\"",
                    static_cast<unsigned long long>(sequence+1),hand,type,offset,selected,
                    type==4?"none_stock_type4":"p29_sum_p0_28");
                log_exchange(transfer,clock);
            }
            if(type==2){
                management.pattern(hand,data[22],data[25],clock.monotonic);
                if(!version_time[hand] || version[hand]!=data[22]) {
                    std::printf("{\"kind\":\"radio_pattern_version\",\"sequence\":%llu,\"hand\":%u,\"version\":%u,\"previous_version\":%u,\"first_version\":%s,\"rx_offset\":%u",
                        static_cast<unsigned long long>(sequence+1),hand,unsigned(data[22]),unsigned(version[hand]),version_time[hand]?"false":"true",offset);
                    log_exchange(transfer,clock);
                }
                version[hand]=data[22];version_time[hand]=now(CLOCK_MONOTONIC);
            }
            if(type==7){
                management.sample(hand,data[1]>>4,clock.monotonic);
                haptics.saw_controller(hand, clock.monotonic);
                ++type7[hand];std::uint64_t clock=0;for(unsigned i=0;i<4;++i)clock|=std::uint64_t(data[3+i])<<(8*i);clock|=std::uint64_t(data[29])<<32|std::uint64_t(data[30])<<40;std::uint64_t ns=0;
                if(version_time[hand] && a081_radio_scale_type7_time(clock,version[hand],&ns) && a081_radio_stock_time_window(ns,now(CLOCK_BOOTTIME),nullptr))++fresh[hand];}
        }
        else if(decode_result==A081_WIRE_HEADER) ++invalid_headers;
        else if(decode_result==A081_WIRE_CHECKSUM) ++invalid_checksums;
        else ++unmatched_types;
        a081_controller_radio_input packet{};
        packet.header={A081_CONTROLLER_INPUT_MAGIC,A081_CONTROLLER_INPUT_VERSION,sizeof(packet),A081_CONTROLLER_INPUT_RADIO,++sequence,now(CLOCK_MONOTONIC)};
        packet.irq_monotonic_ns=transfer.irq_timestamp_ns;packet.completion_monotonic_ns=transfer.completion_timestamp_ns;
        std::memcpy(packet.raw,raw,sizeof(packet.raw));
        if(send(sock.fd,&packet,sizeof(packet),MSG_DONTWAIT|MSG_NOSIGNAL)!=static_cast<ssize_t>(sizeof(packet)))throw std::runtime_error("SDK helper backpressure; refusing stale radio backlog");
        const auto log_time=now(CLOCK_MONOTONIC);
        if (log_time>=next_log) {
            next_log=log_time+1000000000ULL;
            std::printf("{\"kind\":\"nordic_rx\",\"sequence\":%llu,\"irq_ns\":%llu,\"completion_ns\":%llu,\"timestamp_tx_hand\":%d,\"tx\":\"",static_cast<unsigned long long>(sequence),static_cast<unsigned long long>(transfer.irq_timestamp_ns),static_cast<unsigned long long>(transfer.completion_timestamp_ns),selected);
            for(unsigned i=0;i<72u;++i) std::printf("%02x",transfer.tx[i]);
            std::printf("\",\"rx\":\"");
            for(unsigned i=0;i<36;++i) std::printf("%02x",raw[i]);
            std::printf("\",\"spi_bytes\":%u,\"rx_offset\":%u}\n",72u,offset);
        }
        }
    }
    std::printf("{\"kind\":\"radio_packet_counts\",\"invalid_headers\":%llu,\"invalid_checksums\":%llu,\"unmatched_types\":%llu,\"accepted_wire_types\":[",
        static_cast<unsigned long long>(invalid_headers),static_cast<unsigned long long>(invalid_checksums),static_cast<unsigned long long>(unmatched_types));
    for(unsigned hand=0;hand<2;++hand) {
        std::printf("%s[",hand?",":"");
        for(unsigned type=0;type<8;++type)
            std::printf("%s%llu",type?",":"",static_cast<unsigned long long>(packet_types[hand][type]));
        std::printf("]");
    }
    std::puts("]}");
    std::printf("{\"kind\":\"radio_summary\",\"packets\":%llu,\"timestamp_requests\":%llu,\"timestamp_transmitted\":%llu,\"timestamp_discarded\":%llu,\"left_type7\":%llu,\"right_type7\":%llu,\"left_clock_window\":%llu,\"right_clock_window\":%llu,\"position_tracking\":false}\n",static_cast<unsigned long long>(sequence),static_cast<unsigned long long>(requests),static_cast<unsigned long long>(transmitted),static_cast<unsigned long long>(discarded),static_cast<unsigned long long>(type7[0]),static_cast<unsigned long long>(type7[1]),static_cast<unsigned long long>(fresh[0]),static_cast<unsigned long long>(fresh[1]));
    return 0;
} catch(const std::exception &e){std::fprintf(stderr,"ERROR: %s (%s)\n",e.what(),std::strerror(errno));return 1;}
