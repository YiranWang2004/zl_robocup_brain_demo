#include "sim/connection.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <thread>

#include <cstdio>

namespace sim {

Connection::~Connection() { close(); }

bool Connection::connect(const std::string& host, int port,
                         const volatile std::sig_atomic_t* stopping) {
    for (int attempt = 0; attempt < 600 && !(stopping && *stopping); ++attempt) {
        fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd_ < 0) return false;

        int one = 1;
        ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        if (::inet_pton(AF_INET, host.c_str(), &addr.sin_addr) <= 0) {
            ::close(fd_);
            fd_ = -1;
            return false;
        }

        if (::connect(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0) {
            return true;
        }
        ::close(fd_);
        fd_ = -1;
        std::fprintf(stderr, "[sim] connection refused at %s:%d, retrying...\n", host.c_str(), port);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return false;
}

void Connection::close() {
    if (fd_ >= 0) {
        ::shutdown(fd_, SHUT_RDWR);
        ::close(fd_);
        fd_ = -1;
    }
}

bool Connection::send_message(const std::string& msg) {
    if (fd_ < 0) return false;
    const uint32_t len = static_cast<uint32_t>(msg.size());
    uint8_t prefix[4] = {
        static_cast<uint8_t>((len >> 24) & 0xff),
        static_cast<uint8_t>((len >> 16) & 0xff),
        static_cast<uint8_t>((len >> 8) & 0xff),
        static_cast<uint8_t>(len & 0xff),
    };
    // Send prefix then payload; handle partial writes.
    auto send_all = [this](const void* data, size_t n) -> bool {
        const uint8_t* p = static_cast<const uint8_t*>(data);
        size_t sent = 0;
        while (sent < n) {
            ssize_t r = ::send(fd_, p + sent, n - sent, MSG_NOSIGNAL);
            if (r <= 0) return false;
            sent += static_cast<size_t>(r);
        }
        return true;
    };
    if (!send_all(prefix, 4)) return false;
    if (!msg.empty() && !send_all(msg.data(), msg.size())) return false;
    return true;
}

bool Connection::recv_all(void* buf, size_t n) {
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t got = 0;
    while (got < n) {
        ssize_t r = ::recv(fd_, p + got, n - got, 0);
        if (r <= 0) return false;  // 0 = peer closed, <0 = error
        got += static_cast<size_t>(r);
    }
    return true;
}

bool Connection::receive_message(std::string& out) {
    if (fd_ < 0) return false;
    uint8_t prefix[4];
    if (!recv_all(prefix, 4)) return false;
    const uint32_t len = (static_cast<uint32_t>(prefix[0]) << 24) |
                         (static_cast<uint32_t>(prefix[1]) << 16) |
                         (static_cast<uint32_t>(prefix[2]) << 8) |
                         static_cast<uint32_t>(prefix[3]);
    if (len > 64u * 1024u * 1024u) return false;
    if (rcv_buffer_.size() < len) rcv_buffer_.resize(len);
    if (len > 0 && !recv_all(rcv_buffer_.data(), len)) return false;
    out.assign(reinterpret_cast<char*>(rcv_buffer_.data()), len);
    return true;
}

}  // namespace sim
