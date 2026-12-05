// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv2 or any later version
// Refer to the misc/licenses/gplv2.txt file included.

#pragma once

#include <algorithm>
#include <array>
#include <cstring>
#include "core/arm/fastinterp/fastinterp_types.h"

namespace Core::FastInterp {

// ============================================================================
// TLB-Style Block Cache
// ============================================================================
// Fixed-size, 4-way set-associative block cache (chosen over unordered_map for
// O(1) lookups with no per-entry allocation), with LRU replacement.

/// Number of sets in the cache (power of 2)
/// 4096 sets * 4 ways * ~660 bytes per block = ~10MB cache
constexpr size_t CACHE_SETS = 4096;

/// Number of ways per set (associativity)
constexpr size_t CACHE_WAYS = 4;

/// Total number of cache entries
constexpr size_t CACHE_SIZE = CACHE_SETS * CACHE_WAYS;

/// Invalid tag marker (a guest PC of 0xFFFFFFFF can never be a real block start)
constexpr u32 INVALID_TAG = 0xFFFFFFFF;

/// Set-associative block cache with LRU replacement
class BlockCache {
public:
    BlockCache() {
        tags_.fill(INVALID_TAG);
        std::memset(lru_state_.data(), 0, lru_state_.size());
        decoded_pages_.fill(0);
    }

    /// Clear all cache entries. Only blocks that are in use are touched (a scan of the 64 KiB of
    /// tags finds them): the blocks are about 10 MiB together, and a block that is not in use is
    /// reset when it is allocated, and nothing points to it.
    void Clear() {
        for (size_t i = 0; i < CACHE_SIZE; ++i) {
            if (tags_[i] != INVALID_TAG) {
                tags_[i] = INVALID_TAG;
                blocks_[i].inst_count = 0;
                blocks_[i].chain_target = nullptr; // Prevent dangling pointers
            }
        }
        std::memset(lru_state_.data(), 0, lru_state_.size());
        decoded_pages_.fill(0);
    }

    /// Blocks dropped because their set was full, since the last call.
    u64 TakeEvictions() {
        const u64 n = evictions_;
        evictions_ = 0;
        return n;
    }

    /// Notes the guest pages a block was decoded from, so InvalidateRange can tell at once when a
    /// range holds no decoded code (the loader invalidates once per patched word).
    void NoteDecoded(const BasicBlock* block) {
        const u32 first = block->start_pc >> PAGE_BITS;
        const u32 last = (std::max(block->end_pc, block->start_pc + 1) - 1) >> PAGE_BITS;
        for (u32 page = first; page <= last; ++page) {
            decoded_pages_[page >> 6] |= u64{1} << (page & 63);
        }
    }

    /// Invalidate cache entries whose decoded range intersects [start_addr, start_addr+length)
    /// Returns true when blocks may have been dropped (a scan was needed).
    bool InvalidateRange(u32 start_addr, u32 length) {
        if (length == 0) {
            return false;
        }
        // No page of the range was ever decoded from: nothing to find.
        {
            const u64 last_byte = static_cast<u64>(start_addr) + length - 1;
            const u32 first = start_addr >> PAGE_BITS;
            const u32 last = static_cast<u32>(std::min<u64>(last_byte, 0xFFFFFFFFull) >> PAGE_BITS);
            bool any = false;
            for (u32 page = first; page <= last && !any; ++page) {
                any = (decoded_pages_[page >> 6] >> (page & 63)) & 1;
            }
            if (!any) {
                return false;
            }
        }
        // Set indices are hashed, so an address range does not map to a set
        // range: walk every entry and match on the block's own address range.
        // inst_count is zeroed so surviving pointers to the entry (chain
        // targets) fizzle instead of executing the stale decode.
        const u64 end_addr = static_cast<u64>(start_addr) + length;
        for (size_t i = 0; i < CACHE_SIZE; ++i) {
            if (tags_[i] == INVALID_TAG) {
                continue;
            }
            if (blocks_[i].start_pc < end_addr && blocks_[i].end_pc > start_addr) {
                tags_[i] = INVALID_TAG;
                blocks_[i].inst_count = 0;
                blocks_[i].chain_target = nullptr;
            }
        }
        return true;
    }

    /// Look up a block by PC (returns nullptr if not found)
    BasicBlock* Lookup(u32 pc) {
        u32 set_idx = GetSetIndex(pc);
        u32 base = set_idx * CACHE_WAYS;

        for (u32 way = 0; way < CACHE_WAYS; ++way) {
            if (tags_[base + way] == pc) {
                UpdateLRU(set_idx, way);
                return &blocks_[base + way];
            }
        }
        return nullptr;
    }

    /// Look up a block, allocating an LRU victim on miss; sets was_hit
    BasicBlock* LookupOrAllocate(u32 pc, bool& was_hit) {
        u32 set_idx = GetSetIndex(pc);
        u32 base = set_idx * CACHE_WAYS;

        for (u32 way = 0; way < CACHE_WAYS; ++way) {
            if (tags_[base + way] == pc) {
                UpdateLRU(set_idx, way);
                was_hit = true;
                return &blocks_[base + way];
            }
        }

        was_hit = false;
        u32 victim_way = GetLRUVictim(set_idx);
        BasicBlock& block = blocks_[base + victim_way];
        if (tags_[base + victim_way] != INVALID_TAG) {
            ++evictions_; // a decoded block makes room (the set was full)
        }

        tags_[base + victim_way] = pc;
        block.start_pc = pc;
        block.end_pc = pc;
        block.inst_count = 0;
        block.exec_count = 0;
        block.flags = 0;
        block.chain_target = nullptr;

        UpdateLRU(set_idx, victim_way);
        return &block;
    }

private:
    /// Hash a PC to a set index. Multiply-xor-shift spreads the aligned,
    /// clustered PCs of real code across sets better than bit extraction.
    static u32 GetSetIndex(u32 pc) {
        constexpr u32 HASH_MULT = 0x9E3779B9; // 2^32 / golden ratio
        u32 hash = pc * HASH_MULT;
        hash ^= (hash >> 16);
        return (hash >> 4) & (CACHE_SETS - 1);
    }

    /// Update LRU state when way is accessed
    void UpdateLRU(u32 set_idx, u32 accessed_way) {
        // Simple pseudo-LRU using a 4-bit field per set
        // Bit i is set if way i was recently used
        u8& lru = lru_state_[set_idx];
        lru |= (1 << accessed_way);
        if (lru == 0x0F) {
            // All ways recently used, clear except accessed
            lru = (1 << accessed_way);
        }
    }

    /// Get LRU victim for eviction
    u32 GetLRUVictim(u32 set_idx) {
        u8 lru = lru_state_[set_idx];
        // Find first way that wasn't recently used
        for (u32 way = 0; way < CACHE_WAYS; ++way) {
            if (!(lru & (1 << way))) {
                return way;
            }
        }
        // All recently used, pick way 0
        return 0;
    }

    // Tags hold the full PC, so a match needs no start_pc re-check. Split from
    // the blocks (structure-of-arrays): a 4-way set probe touches one cache
    // line of tags instead of 4 far-apart block headers.
    std::array<u32, CACHE_SIZE> tags_;
    std::array<BasicBlock, CACHE_SIZE> blocks_;
    std::array<u8, CACHE_SETS> lru_state_;

    u64 evictions_ = 0;
    static constexpr u32 PAGE_BITS = 12;
    /// One bit per 4 KiB guest page: set when a block was decoded from it (and not cleared when
    /// the block is evicted or invalidated, which only costs a scan that finds nothing).
    std::array<u64, (u64{1} << (32 - PAGE_BITS)) / 64> decoded_pages_;
};

} // namespace Core::FastInterp
