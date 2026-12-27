#include <Platform/Tasks.h>
#include <new>
#include <cstdlib>

[[noreturn]] void OutOfMemoryHandler() noexcept { std::abort(); }

void* MessageBufferAlloc(size_t sz, std::align_val_t align) noexcept
{
    try { return ::operator new(sz, align); }
    catch (...) { return nullptr; }
}

namespace Tasks
{
void Diagnostics(const StringRef& reply) noexcept
{
    reply.copy("Tasks diagnostics unavailable on host build");
}
ptrdiff_t GetNeverUsedRam() noexcept { return 0; }
extern "C" void* TryMalloc(size_t sz, size_t) noexcept { return std::malloc(sz); }
void* TryAllocPermanent(size_t sz, std::align_val_t align) noexcept
{
    return MessageBufferAlloc(sz, align);
}
void* AllocPermanent(size_t sz, std::align_val_t align) noexcept
{
    return MessageBufferAlloc(sz, align);
}
}  // namespace Tasks
