#pragma once

#include "CoreIO.h"
#include "Stream.h"

class SerialCDC : public Stream
{
public:
    bool IsConnected() const noexcept { return true; }
    size_t canWrite() noexcept override { return 1024; }
    using Stream::write;
    size_t write(uint8_t) noexcept override { return 1; }
    size_t write(const uint8_t*, size_t len) noexcept override { return len; }
};
