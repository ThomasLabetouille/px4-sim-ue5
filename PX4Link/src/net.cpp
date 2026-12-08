#include "px4link/net.hpp"

#include <cstring>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
using socklen_t = int;
namespace {
using sock_t = SOCKET;
struct WsaInit {
    WsaInit() { WSADATA d; WSAStartup(MAKEWORD(2, 2), &d); }
    ~WsaInit() { WSACleanup(); }
} g_wsa;
void closeSock(long long s) { closesocket(static_cast<SOCKET>(s)); }
void setNonBlocking(long long s) { u_long m = 1; ioctlsocket(static_cast<SOCKET>(s), FIONBIO, &m); }
}  // namespace
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
namespace {
using sock_t = int;
void closeSock(long long s) { ::close(static_cast<int>(s)); }
void setNonBlocking(long long s) { fcntl(static_cast<int>(s), F_SETFL, fcntl(static_cast<int>(s), F_GETFL, 0) | O_NONBLOCK); }
}  // namespace
#endif

namespace px4link {

namespace {
sock_t S(long long v) { return static_cast<sock_t>(v); }

bool waitReadable(long long s, int timeout_ms) {
#ifdef _WIN32
    WSAPOLLFD p{static_cast<SOCKET>(s), POLLRDNORM, 0};
    return WSAPoll(&p, 1, timeout_ms) > 0;
#else
    pollfd p{static_cast<int>(s), POLLIN, 0};
    return ::poll(&p, 1, timeout_ms) > 0;
#endif
}
}  // namespace

TcpServer::TcpServer() = default;
TcpServer::~TcpServer() {
    closeClient();
    if (listen_ >= 0) closeSock(listen_);
}

bool TcpServer::listen(uint16_t port) {
    listen_ = static_cast<long long>(::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP));
    if (listen_ < 0) return false;
    int yes = 1;
    setsockopt(S(listen_), SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof(yes));
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(port);
    if (::bind(S(listen_), reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) return false;
    return ::listen(S(listen_), 1) == 0;
}

bool TcpServer::accept(int timeout_ms) {
    if (!waitReadable(listen_, timeout_ms)) return false;
    const auto c = ::accept(S(listen_), nullptr, nullptr);
    if (static_cast<long long>(c) < 0) return false;
    client_ = static_cast<long long>(c);
    int yes = 1;
    setsockopt(S(client_), IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&yes), sizeof(yes));
    setNonBlocking(client_);
    return true;
}

bool TcpServer::sendAll(const uint8_t* data, size_t len) {
    size_t off = 0;
    while (off < len) {
        const auto n = ::send(S(client_), reinterpret_cast<const char*>(data + off),
                              static_cast<int>(len - off), 0);
        if (n > 0) { off += static_cast<size_t>(n); continue; }
#ifdef _WIN32
        if (WSAGetLastError() == WSAEWOULDBLOCK) continue;
#else
        if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
#endif
        return false;
    }
    return true;
}

int TcpServer::receive(uint8_t* buf, size_t cap, int timeout_ms) {
    if (client_ < 0) return -1;
    if (!waitReadable(client_, timeout_ms)) return 0;
    const auto n = ::recv(S(client_), reinterpret_cast<char*>(buf), static_cast<int>(cap), 0);
    if (n > 0) return static_cast<int>(n);
    if (n == 0) return -1;  // closed by peer
#ifdef _WIN32
    return WSAGetLastError() == WSAEWOULDBLOCK ? 0 : -1;
#else
    return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1;
#endif
}

void TcpServer::closeClient() {
    if (client_ >= 0) closeSock(client_);
    client_ = -1;
}

UdpSender::UdpSender() = default;
UdpSender::~UdpSender() {
    if (sock_ >= 0) closeSock(sock_);
}

bool UdpSender::open(const std::string& host, uint16_t port) {
    sock_ = static_cast<long long>(::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP));
    if (sock_ < 0) return false;
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    if (inet_pton(AF_INET, host.c_str(), &a.sin_addr) != 1) return false;
    std::memcpy(addr_, &a, sizeof(a));
    addr_len_ = static_cast<int>(sizeof(a));
    return true;
}

bool UdpSender::send(const void* data, size_t len) {
    if (sock_ < 0) return false;
    const auto n = ::sendto(S(sock_), reinterpret_cast<const char*>(data), static_cast<int>(len), 0,
                            reinterpret_cast<const sockaddr*>(addr_), static_cast<socklen_t>(addr_len_));
    return static_cast<long long>(n) == static_cast<long long>(len);
}

UdpReceiver::UdpReceiver() = default;
UdpReceiver::~UdpReceiver() {
    if (sock_ >= 0) closeSock(sock_);
}

bool UdpReceiver::bind(uint16_t port) {
    sock_ = static_cast<long long>(::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP));
    if (sock_ < 0) return false;
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(port);
    if (::bind(S(sock_), reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) return false;
    setNonBlocking(sock_);
    return true;
}

int UdpReceiver::receive(uint8_t* buf, size_t cap) {
    const auto n = ::recv(S(sock_), reinterpret_cast<char*>(buf), static_cast<int>(cap), 0);
    return n > 0 ? static_cast<int>(n) : 0;
}

}  // namespace px4link
