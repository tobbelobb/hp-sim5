#include "DriveLink.h"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <deque>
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
std::deque<CanMessageBuffer> gReplies;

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

bool HostDriveLink::Connect(const std::string& path) noexcept
{
    sockaddr_un where{};
    if (path.size() >= sizeof(where.sun_path)) { errno = ENAMETOOLONG; Fail("connect"); return false; }
    where.sun_family = AF_UNIX;
    std::memcpy(where.sun_path, path.c_str(), path.size() + 1);
    gSocket = socket(AF_UNIX, SOCK_STREAM, 0);
    if (gSocket < 0 || connect(gSocket, reinterpret_cast<sockaddr*>(&where), sizeof(where)) != 0) { Fail("connect"); return false; }
    return true;
}

bool HostDriveLink::Connected() noexcept { return gSocket >= 0; }

void HostDriveLink::SendRow(const std::string& row) noexcept
{
    std::lock_guard<std::recursive_mutex> lock(gLinkMutex);
    if (Connected()) Write("C " + row + "\n");
}

bool HostDriveLink::RequestBedMap() noexcept
{
    std::lock_guard<std::recursive_mutex> lock(gLinkMutex);
    std::string answer;
    return Connected() && Write("B " + std::to_string(HostCanCapture::Now()) + "\n")
        && ReadLine(answer) && answer == "ready";
}

HostDriveLink::Event HostDriveLink::Send(const CanMessageBuffer& frame) noexcept
{
    std::lock_guard<std::recursive_mutex> lock(gLinkMutex);
    if (!Connected()) return Event::none;
    char text[96];
    int len = std::snprintf(text, sizeof(text), "%c %llu %x ", frame.remote ? 'R' : 'F',
                            static_cast<unsigned long long>(HostCanCapture::Now()), static_cast<unsigned int>(frame.id.GetWholeId()));
    for (size_t i = 0; !frame.remote && i < frame.dataLength && i < 8; ++i)
    {
        len += std::snprintf(text + len, sizeof(text) - static_cast<size_t>(len), "%02x", frame.msg.raw[i]);
    }
    text[len++] = '\n';
    std::string answer;
    if (!Write(std::string(text, static_cast<size_t>(len))) || !ReadLine(answer)) return Event::none;
    if (answer == "undelivered") return Event::undelivered;
    if (answer == "emergency stop") return Event::emergencyStop;
    if (!frame.remote || answer == "-") return Event::none;

    CanMessageBuffer reply;
    reply.id = frame.id;
    reply.remote = false;
    reply.dataLength = 0;
    unsigned int byte = 0;
    while (reply.dataLength < 8 && std::sscanf(answer.c_str() + 2 * reply.dataLength, "%2x", &byte) == 1)
    {
        reply.msg.raw[reply.dataLength++] = static_cast<uint8_t>(byte);
    }
    gReplies.push_back(reply);
    return Event::none;
}

bool HostDriveLink::Receive(CanMessageBuffer* frame) noexcept
{
    std::lock_guard<std::recursive_mutex> lock(gLinkMutex);
    if (gReplies.empty()) return false;
    if (frame != nullptr)
    {
        const CanMessageBuffer& reply = gReplies.front();
        frame->id = reply.id;
        frame->remote = false;
        frame->dataLength = reply.dataLength;
        std::memcpy(frame->msg.raw, reply.msg.raw, reply.dataLength);
    }
    gReplies.pop_front();
    return true;
}
