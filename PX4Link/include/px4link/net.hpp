// Minimal blocking/non-blocking sockets for Linux and Windows. No dependency besides the OS.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace px4link {

class TcpServer {
public:
    TcpServer();
    ~TcpServer();
    TcpServer(const TcpServer&) = delete;
    TcpServer& operator=(const TcpServer&) = delete;

    bool listen(uint16_t port);
    // Waits for one client (PX4). Returns false on timeout.
    bool accept(int timeout_ms);
    bool connected() const { return client_ >= 0; }
    bool sendAll(const uint8_t* data, size_t len);
    // Reads available bytes, waiting at most timeout_ms. Returns bytes read, 0 on timeout, -1 on error/close.
    int receive(uint8_t* buf, size_t cap, int timeout_ms);
    void closeClient();

private:
    long long listen_ = -1;
    long long client_ = -1;
};

class UdpSender {
public:
    UdpSender();
    ~UdpSender();
    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;
    bool open(const std::string& host, uint16_t port);
    bool send(const void* data, size_t len);

private:
    long long sock_ = -1;
    unsigned char addr_[32] = {};
    int addr_len_ = 0;
};

class UdpReceiver {
public:
    UdpReceiver();
    ~UdpReceiver();
    UdpReceiver(const UdpReceiver&) = delete;
    UdpReceiver& operator=(const UdpReceiver&) = delete;
    bool bind(uint16_t port);
    int receive(uint8_t* buf, size_t cap);  // non-blocking: 0 when nothing is pending

private:
    long long sock_ = -1;
};

}  // namespace px4link
