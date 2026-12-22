#include "DriveLink.h"

#include <arpa/inet.h>
#include <netdb.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>

#include <CanId.h>
#include <CanMessageBuffer.h>

#include "CanCapture.h"

namespace
{
int gSocket = -1;
std::recursive_mutex gLinkMutex;
std::string gReceived;
std::string gReply;

void Fail(const char* what) noexcept
{
    std::cerr << "Drive link " << what << " failed: " << std::strerror(errno) << '\n';
    if (gSocket >= 0) close(gSocket);
    gSocket = -1;
}

bool Write(const std::string& line) noexcept
{
    size_t done = 0;
    while (done < line.size())
    {
        const ssize_t n = send(gSocket, line.data() + done, line.size() - done, MSG_NOSIGNAL);
        if (n <= 0) { if (n < 0 && errno == EINTR) continue; Fail("write"); return false; }
        done += static_cast<size_t>(n);
    }
    return true;
}

bool ReadLine(std::string& line) noexcept
{
    for (;;)
    {
        if (const size_t end = gReceived.find('\n'); end != std::string::npos)
        {
            line = gReceived.substr(0, end);
            gReceived.erase(0, end + 1);
            return true;
        }
        char buf[256];
        const ssize_t n = recv(gSocket, buf, sizeof(buf), 0);
        if (n <= 0) { if (n < 0 && errno == EINTR) continue; Fail("read"); return false; }
        gReceived.append(buf, static_cast<size_t>(n));
    }
}
}  // namespace

bool HostDriveLink::Connect(const std::string& address) noexcept
{
    const size_t colon = address.rfind(':');
    if (address.find('/') != std::string::npos || colon == std::string::npos)
    {
        sockaddr_un where{};
        if (address.size() >= sizeof(where.sun_path)) { errno = ENAMETOOLONG; Fail("connect"); return false; }
        where.sun_family = AF_UNIX;
        std::memcpy(where.sun_path, address.c_str(), address.size() + 1);
        gSocket = socket(AF_UNIX, SOCK_STREAM, 0);
        if (gSocket < 0 || connect(gSocket, reinterpret_cast<sockaddr*>(&where), sizeof(where)) != 0) { Fail("connect"); return false; }
        return true;
    }
    addrinfo hints{};
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* found = nullptr;
    if (getaddrinfo(address.substr(0, colon).c_str(), address.substr(colon + 1).c_str(), &hints, &found) != 0 || found == nullptr)
    {
        errno = EHOSTUNREACH;
        Fail("connect");
        return false;
    }
    gSocket = socket(found->ai_family, found->ai_socktype, found->ai_protocol);
    const bool ok = gSocket >= 0 && connect(gSocket, found->ai_addr, found->ai_addrlen) == 0;
    freeaddrinfo(found);
    if (!ok) Fail("connect");
    return ok;
}

bool HostDriveLink::Connected() noexcept { return gSocket >= 0; }

void HostDriveLink::SendRow(const std::string& row) noexcept
{
    std::lock_guard<std::recursive_mutex> lock(gLinkMutex);
    if (Connected()) Write("C " + row + "\n");
}

void HostDriveLink::Send(const CanMessageBuffer& frame) noexcept
{
    std::lock_guard<std::recursive_mutex> lock(gLinkMutex);
    if (!Connected()) return;
    char text[96];
    int len = std::snprintf(text, sizeof(text), "%c %llu %x ", frame.remote ? 'R' : 'F',
                            static_cast<unsigned long long>(HostCanCapture::Now()), static_cast<unsigned int>(frame.id.GetWholeId()));
    for (size_t i = 0; !frame.remote && i < frame.dataLength && i < 8; ++i)
    {
        len += std::snprintf(text + len, sizeof(text) - static_cast<size_t>(len), "%02x", frame.msg.raw[i]);
    }
    text[len++] = '\n';
    gReply.clear();
    if (!Write(std::string(text, static_cast<size_t>(len))) || !ReadLine(gReply)) gReply.clear();
}

bool HostDriveLink::Receive(CanMessageBuffer& frame, uint32_t id) noexcept
{
    std::lock_guard<std::recursive_mutex> lock(gLinkMutex);
    if (!Connected() || gReply.empty() || gReply == "-") return false;
    size_t length = 0;
    for (; length < 8 && 2 * length + 1 < gReply.size(); ++length)
    {
        unsigned int byte = 0;
        if (std::sscanf(gReply.c_str() + 2 * length, "%2x", &byte) != 1) return false;
        frame.msg.raw[length] = static_cast<uint8_t>(byte);
    }
    frame.id.SetReceivedId(id);
    frame.dataLength = length;
    frame.remote = false;
    gReply.clear();
    return true;
}
