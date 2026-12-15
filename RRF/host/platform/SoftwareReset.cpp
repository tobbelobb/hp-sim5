#include <Hardware/SoftwareReset.h>
#include <cstdio>
#include <cstdlib>

[[noreturn]] void SoftwareReset(SoftwareResetReason reason, const uint32_t*) noexcept
{
    std::fprintf(stderr, "Software reset requested: %u\n", static_cast<unsigned>(reason));
    std::abort();
}
