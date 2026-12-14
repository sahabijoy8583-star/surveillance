#pragma once

#include <string>
#include <cstdint>
#include <cstddef>
#include <netinet/in.h>
#include <mavsdk.hpp>

using namespace mavsdk;

struct UdpSocket {
    int fd{-1};
    sockaddr_in dest_addr{};
};

bool udp_open(UdpSocket& sock, const std::string& remote_ip, uint16_t remote_port);
void udp_close(UdpSocket& sock);
bool udp_send(const UdpSocket& sock, const void* data, size_t size);
inline bool udp_is_open(const UdpSocket& sock) { return sock.fd >= 0; }
