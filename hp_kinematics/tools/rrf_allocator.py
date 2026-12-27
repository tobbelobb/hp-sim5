"""Run the board allocator on a small synthetic Cortex-M heap, without an RTOS."""

import struct
import subprocess

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UcError
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_SP,
                              UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK)

PERMANENT = "_ZN5Tasks17TryAllocPermanentEjSt11align_val_t"
RESET = "_Z18OutOfMemoryHandlerv"

# Keep the real _sbrk, heap boundaries and both allocators. Stub mutexes for
# single-thread execution and turn reset/assert into distinguishable traps.
STUBS = """
.syntax unified
.thumb
.global __wrap_GetMallocMutex, __wrap_ReleaseMallocMutex, _Z18OutOfMemoryHandlerv, vAssertCalled
.thumb_func
__wrap_GetMallocMutex:
 bx lr
.thumb_func
__wrap_ReleaseMallocMutex:
 bx lr
.thumb_func
_Z18OutOfMemoryHandlerv:
 bkpt #1
.thumb_func
vAssertCalled:
 bkpt #2
"""

LINK = """
ENTRY(TryMalloc)
_end = 0x20010000;
_sstack = 0x20018000;
_estack = 0x20020000;
SECTIONS {
 .text 0x10000 : { *(.text*) *(.rodata*) }
 .data 0x20000000 : { *(.data*) }
 .bss : { *(.bss*) }
 /DISCARD/ : { *(.init_array*) *(.ARM.exidx*) *(.ARM.extab*) }
}
"""


def check_allocator(directory, prefix, layout):
    (directory / "alloc.ld").write_text(LINK)
    subprocess.run([prefix + "as", "-mcpu=cortex-m4", "-mthumb", "-o", "stubs.o"],
                   input=STUBS, text=True, cwd=directory, check=True)
    subprocess.run([prefix + "ld.bfd", "-T", "alloc.ld", "--gc-sections", "--wrap=GetMallocMutex",
                    "--wrap=ReleaseMallocMutex", "-u", PERMANENT, "-u", "malloc", "-u", "free",
                    "-o", "alloc.elf", "src/libc/nano-mallocr.o", "src/Platform/Tasks.o", "stubs.o"],
                   cwd=directory, check=True)

    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    cpu.mem_map(0x10000, 0x10000)
    cpu.mem_map(0x20000000, 0x20000)
    with (directory / "alloc.elf").open("rb") as f:
        elf = ELFFile(f)
        symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        for name in (".text", ".data"):
            section = elf.get_section_by_name(name)
            cpu.mem_write(section["sh_addr"], section.data())

    def read(name):
        return struct.unpack("<I", cpu.mem_read(symbols[name], 4))[0]

    def write(name, value):
        cpu.mem_write(symbols[name], struct.pack("<I", value))

    def call(name, a, b=0):
        cpu.reg_write(UC_ARM_REG_R0, a)
        cpu.reg_write(UC_ARM_REG_R1, b)
        cpu.reg_write(UC_ARM_REG_SP, 0x2001fff0)
        cpu.reg_write(UC_ARM_REG_LR, 0x1f001)
        cpu.emu_start(symbols[name] | 1, 0x1f000, count=10000)
        assert cpu.reg_read(UC_ARM_REG_PC) == 0x1f000 and cpu.reg_read(UC_ARM_REG_PRIMASK) == 0
        return cpu.reg_read(UC_ARM_REG_R0)

    # Test the byte on either side of the reserve for every initial alignment.
    cases = 0
    history = layout["slots"] // layout["rings"] * layout["transition"]
    for skew in range(8):
        for size in (layout["dda"], layout["cartesian"], layout["kinematics"], history, history + layout["transition"]):
            for slack in (-1, 0, 1):
                for reserve in (0, layout["dda"]):
                    base = 0x20010000 + skew
                    end = ((base + 3) & ~3) + size + 8
                    limit = end + reserve + 1024 + slack
                    write("heapTop", base)
                    write("heapLimit", limit)
                    ptr = call("TryMalloc", size, reserve)
                    assert bool(ptr) == (slack >= 0) and ptr % 8 == 0
                    assert read("heapTop") == (end if ptr else base) and read("heapLimit") == limit
                    if ptr:
                        assert ptr >= base and ptr + size <= end
                        call("free", ptr)
                        assert call("TryMalloc", size) == ptr and read("heapTop") == end
                    cases += 1
                limit = 0x20018000 + skew
                end = (limit - size) & ~3
                base = end - 1024 - slack
                write("heapTop", base)
                write("heapLimit", limit)
                ptr = call(PERMANENT, size, 4)
                assert ptr == (end if slack >= 0 else 0)
                assert read("heapLimit") == (end if ptr else limit) and read("heapTop") == base
                cases += 1

    assert not call(PERMANENT, 0xffffffff, 4)
    assert not call("TryMalloc", 0xffffffff)
    assert not call("TryMalloc", layout["transition"], 0xffffffff)
    # Positive control. A normal allocation on this heap must reach the reset trap.
    try:
        call("malloc", layout["kinematics"])
    except UcError:
        assert cpu.reg_read(UC_ARM_REG_PC) == (symbols[RESET] & ~1)
    else:
        raise RuntimeError("Ordinary malloc missed the reset trap")
    return dict(boundary_cases=cases, reset_control=True)
