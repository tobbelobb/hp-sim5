#include <Platform/Tasks.h>
#include <new>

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
void* AllocPermanent(size_t sz, std::align_val_t align) noexcept
{
    return MessageBufferAlloc(sz, align);
}
}  // namespace Tasks
