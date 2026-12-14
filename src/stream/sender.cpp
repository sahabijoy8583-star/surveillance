#include <Drishti/stream/sender.hpp>
#include <arpa/inet.h>
#include <unistd.h>
#include <cstring>
#include <iostream>

using namespace mavsdk;

bool udp_open(UdpSocket& sock, const std::string& remote_ip, uint16_t remote_port) {
    udp_close(sock);
    sock.fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock.fd < 0) {
        std::cerr << "[UDP] Failed to create socket\n";
        return false;
    }

    int broadcast = 1;
    setsockopt(sock.fd, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));

    std::memset(&sock.dest_addr, 0, sizeof(sock.dest_addr));
    sock.dest_addr.sin_family = AF_INET;
    sock.dest_addr.sin_port = htons(remote_port);

    if (inet_pton(AF_INET, remote_ip.c_str(), &sock.dest_addr.sin_addr) <= 0) {
        std::cerr << "[UDP] Invalid remote IP: " << remote_ip << "\n";
        udp_close(sock);
        return false;
    }
    return true;
}

void udp_close(UdpSocket& sock) {
    if (sock.fd >= 0) {
        ::close(sock.fd);
        sock.fd = -1;
    }
}

bool udp_send(const UdpSocket& sock, const void* data, size_t size) {
    if (sock.fd < 0 || !data || size == 0) return false;
    ssize_t sent = sendto(sock.fd, data, size, 0,
                          reinterpret_cast<const sockaddr*>(&sock.dest_addr),
                          sizeof(sock.dest_addr));
    return sent == static_cast<ssize_t>(size);
}
