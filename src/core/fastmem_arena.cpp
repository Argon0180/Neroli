// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv3 or any later version
// Refer to the LICENSE.txt file included.

#include <algorithm>
#include "common/logging/log.h"
#include "core/fastmem_arena.h"

namespace Memory {

namespace {
constexpr u64 GUEST_PAGE_SIZE = 0x1000;
}

FastmemArena::FastmemArena(const Common::SharedHostMemory& ram_, std::size_t piece_size_)
    : ram(ram_) {
    const std::size_t granularity = Common::HostMappingGranularity();
    piece_size = piece_size_ != 0 ? piece_size_ : granularity;
    if (!ram.Valid() || piece_size % granularity != 0 || piece_size % GUEST_PAGE_SIZE != 0 ||
        GUEST_SPACE % piece_size != 0 ||
        ram.Size() % piece_size != 0) {
        return;
    }
    pages_per_piece = static_cast<u32>(piece_size / GUEST_PAGE_SIZE);
    piece_count = static_cast<u32>(GUEST_SPACE / piece_size);
    if (!arena.Reserve(static_cast<std::size_t>(GUEST_SPACE + GUARD))) {
        LOG_WARNING(HW_Memory, "Fastmem: could not reserve 4 GiB of addresses, it stays off");
        return;
    }
    mapped.assign(piece_count, 0);
    dirty_bits.assign((piece_count + 63) / 64, 0);
    dirty.reserve(4096);
    valid = true;
}

FastmemArena::~FastmemArena() = default;

void FastmemArena::MarkAllDirty() {
    if (!valid) {
        return;
    }
    dirty.clear();
    std::fill(dirty_bits.begin(), dirty_bits.end(), ~0ULL);
    for (u32 piece = 0; piece < piece_count; ++piece) {
        dirty.push_back(piece);
    }
}

void FastmemArena::Sync(u8* const* raw) {
    if (!valid || dirty.empty()) {
        return;
    }
    std::sort(dirty.begin(), dirty.end());
    u8* const ram_begin = ram.Base();
    u8* const ram_end = ram_begin + ram.Size();

    // What each dirty piece should show: the piece of the RAM all of its pages point into in
    // order, or nothing.
    const auto wanted = [&](u32 piece) -> u32 {
        const std::size_t first = static_cast<std::size_t>(piece) * pages_per_piece;
        u8* const start = raw[first];
        if (start == nullptr || start < ram_begin || start >= ram_end) {
            return 0;
        }
        const std::size_t offset = static_cast<std::size_t>(start - ram_begin);
        if (offset % piece_size != 0) {
            return 0;
        }
        for (u32 i = 1; i < pages_per_piece; ++i) {
            if (raw[first + i] != start + i * GUEST_PAGE_SIZE) {
                return 0;
            }
        }
        return static_cast<u32>(offset / piece_size) + 1;
    };

    // Runs of neighboring pieces that change to neighboring pieces of the RAM (or all to
    // nothing) take one mapping call.
    std::size_t i = 0;
    while (i < dirty.size()) {
        const u32 first = dirty[i];
        const u32 target = wanted(first);
        dirty_bits[first / 64] &= ~(1ULL << (first % 64));
        if (target == mapped[first]) {
            ++i;
            continue;
        }
        u32 count = 1;
        while (i + count < dirty.size() && dirty[i + count] == first + count) {
            const u32 next = first + count;
            const u32 next_target = wanted(next);
            if (next_target == mapped[next] ||
                (target == 0 ? next_target != 0 : next_target != target + count)) {
                break;
            }
            dirty_bits[next / 64] &= ~(1ULL << (next % 64));
            ++count;
        }
        u8* const address = arena.Base() + static_cast<std::size_t>(first) * piece_size;
        const std::size_t length = static_cast<std::size_t>(count) * piece_size;
        const auto set_range = [&](u32 to) {
            for (u32 k = 0; k < count; ++k) {
                const u32 piece = first + k;
                mapped_count += (to != 0 ? 1 : 0) - (mapped[piece] != 0 ? 1 : 0);
                mapped[piece] = to != 0 ? to + k : 0;
            }
        };
        if (target != 0 &&
            ram.MapView(address, static_cast<std::size_t>(target - 1) * piece_size, length)) {
            set_range(target);
        } else if (arena.Unmap(address, length)) {
            // Unmapped as asked, or after a mapping that failed (perhaps part way): the range
            // shows nothing and stays on the slow path.
            if (target != 0 && failures++ < 8) {
                LOG_WARNING(HW_Memory, "Fastmem: could not map {:#x} bytes at guest {:#010x}",
                            length, static_cast<u64>(first) * piece_size);
            }
            set_range(0);
        } else {
            // A piece that can not be unmapped could show stale memory: the whole arena is given
            // up (the JIT then faults on everything and takes the page table path).
            LOG_CRITICAL(HW_Memory, "Fastmem: could not unmap {:#x} bytes at guest {:#010x}",
                         length, static_cast<u64>(first) * piece_size);
            arena.Unmap(arena.Base(), static_cast<std::size_t>(GUEST_SPACE));
            std::fill(mapped.begin(), mapped.end(), 0);
            mapped_count = 0;
        }
        i += count;
    }
    dirty.clear();
}

} // namespace Memory
