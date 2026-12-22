#include <Platform/Heap.h>

#include <new>

void* CoreAllocPermanent(size_t sz, std::align_val_t align) noexcept
{
    return ::operator new(sz, align, std::nothrow);
}

namespace Heap
{
ReadWriteLock heapLock;
}

// Use individually allocated, stable storage instead of the board's compacting heap.
Heap::IndexSlot* Heap::AllocateHandle() noexcept
{
    auto* slot = new IndexSlot;
    slot->refCount = 1;
    return slot;
}

Heap::StorageSpace* Heap::AllocateSpace(size_t length) noexcept
{
    length = min<size_t>((length + 3u) & ~size_t(3), HeapBlockSize);
    auto* space = new (::operator new(length)) StorageSpace;
    space->length = length;
    return space;
}

void Heap::DeleteSlot(IndexSlot* slot) noexcept
{
    if (--slot->refCount == 0)
    {
        ::operator delete(slot->storage);
        delete slot;
    }
}
