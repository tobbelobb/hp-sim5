#pragma once

#include "CoreIO.h"
#include "Stream.h"

class AsyncSerial : public Stream
{
public:
    int available() noexcept override { return 0; }
    int read() noexcept override { return -1; }
    void flush() noexcept override {}
    size_t write(uint8_t) noexcept override { return 1; }
    size_t write(const uint8_t*, size_t len) noexcept override { return len; }
    size_t canWrite() noexcept override { return 0; }
};
