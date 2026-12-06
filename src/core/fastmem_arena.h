// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv3 or any later version
// Refer to the LICENSE.txt file included.

#pragma once

#include <cstddef>
#include <vector>
#include "common/common_types.h"
#include "common/shared_host_memory.h"

namespace Memory {

/**
 * Fastmem: the 32-bit address space of one emulated process as host memory, 4 GiB of reserved
 * addresses with the console's RAM mapped in at the guest's own addresses. The CPU JIT reads and
 * writes guest memory there with a single host instruction instead of looking each access up in
 * the page table. Anything else (memory the GPU's cache owns, I/O, unmapped addresses, pages
 * that can not be mapped here) has no access: the access faults, and dynarmic compiles that block
 * again with the page table path, which handles it as before.
 *
 * It mirrors the page table's raw pointers: a guest page is reachable when the page table has a
 * pointer for it (only plain memory has one) into the shared RAM. The host maps memory in pieces
 * of HostMappingGranularity() (16 KiB on iOS, four 3DS pages), so a piece is mapped only when
 * all of its 3DS pages are reachable and lie in order in the RAM, starting on a piece; the others
 * stay on the slow path.
 *
 * Page table changes mark their pieces dirty (FastmemMarkDirty); Sync applies them. It runs at the
 * end of every change of mappings and before the JIT runs, on the emulation thread.
 */
class FastmemArena {
public:
    static constexpr u64 GUEST_SPACE = 1ULL << 32;
    /// Room after the 4 GiB for accesses that start just before its end.
    static constexpr u64 GUARD = 1ULL << 20;

    /// `ram`: the shared memory holding all of the console's RAM. Check Valid() afterwards.
    /// `piece_size`: 0 for the host's granularity (another multiple of it for tests).
    explicit FastmemArena(const Common::SharedHostMemory& ram, std::size_t piece_size = 0);
    ~FastmemArena();

    bool Valid() const {
        return valid;
    }
    u8* Base() const {
        return arena.Base();
    }

    void MarkDirty(u32 guest_page) {
        const u32 piece = guest_page / pages_per_piece;
        u64& word = dirty_bits[piece / 64];
        const u64 bit = 1ULL << (piece % 64);
        if ((word & bit) == 0) {
            word |= bit;
            dirty.push_back(piece);
        }
    }
    void MarkAllDirty();

    /// Maps and unmaps the dirty pieces to match the page table's pointers (`raw`, one per 3DS
    /// page of the 4 GiB).
    void Sync(u8* const* raw);

    /// Pieces mapped now, for the log.
    u32 MappedPieces() const {
        return mapped_count;
    }
    std::size_t PieceSize() const {
        return piece_size;
    }

private:
    const Common::SharedHostMemory& ram;
    Common::AddressReservation arena;
    bool valid = false;
    std::size_t piece_size = 0;
    u32 pages_per_piece = 1;
    u32 piece_count = 0;
    /// Per piece: 0 not mapped, else 1 + the piece of the RAM mapped there.
    std::vector<u32> mapped;
    std::vector<u64> dirty_bits;
    std::vector<u32> dirty;
    u32 mapped_count = 0;
    u32 failures = 0;
};

} // namespace Memory
