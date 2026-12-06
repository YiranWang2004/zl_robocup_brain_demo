#pragma once
// TCP length-prefixed-message connection to the rcssservermj server.
// Wire format: 4-byte big-endian length prefix + UTF-8 S-expression payload
// (matches rcssservermj server/communication/tcp_lpm_connection.py).
#include <cstdint>
#include <csignal>
#include <string>
#include <vector>

namespace sim {

class Connection {
public:
    Connection() = default;
    ~Connection();

    // Connect to host:port, retrying until success or fatal error. Returns true on success.
    bool connect(const std::string& host, int port,
                 const volatile std::sig_atomic_t* stopping = nullptr);
    void close();
    bool is_active() const { return fd_ >= 0; }

    // Send a message (prepends the 4-byte length). Returns false on broken pipe.
    bool send_message(const std::string& msg);

    // Receive the next message payload (blocking). Returns false on disconnect.
    bool receive_message(std::string& out);

private:
    int fd_ = -1;
    std::vector<uint8_t> rcv_buffer_;
    bool recv_all(void* buf, size_t n);
};

}  // namespace sim
