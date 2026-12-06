// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv2 or any later version
// Refer to the misc/licenses/gplv2.txt file included.

#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <memory>
#include <new>
#include "core/arm/fastinterp/fastinterp_types.h"

namespace Core::FastInterp {

// ============================================================================
// Block Cache
// ============================================================================
// A 4-way set-associative table (O(1) lookups, no per-entry allocation) of pointers to decoded
// blocks, with LRU replacement. The blocks themselves are packed one after the other in an arena:
// a block takes only the room of its own instructions (the average block has about 7 of the 32
// slots a BasicBlock can hold), so the same memory holds about four times as many blocks as when
// every entry had a full-size block of its own.
//
// The arena is used as a ring. Blocks are written one after the other; when the end is reached,
// writing starts over at the front, and the memory ahead of it is taken back a segment at a time:
// the blocks still in that segment (the oldest) are dropped, and pointers into it (chain targets)
// cleared. So the memory of blocks evicted from a full set or invalidated is used again, and a
// full arena costs a sixteenth of the blocks instead of all of them.

/// Number of sets in the cache (power of 2). Twice the sets rather than twice the ways: the same
/// capacity, and a lookup still compares 4 tags in one cache line.
constexpr size_t CACHE_SETS = 32768;

/// Number of ways per set (associativity)
constexpr size_t CACHE_WAYS = 4;

/// Total number of cache entries
constexpr size_t CACHE_SIZE = CACHE_SETS * CACHE_WAYS;

/// Bytes of the arena the blocks are packed into (reserved, not touched until used). An average
/// block takes about 180 bytes, so this holds about as many blocks as the table has entries.
constexpr size_t CACHE_ARENA_BYTES = 24 * 1024 * 1024;

/// The arena is taken back in pieces of this size when it is used again from the front.
constexpr size_t CACHE_ARENA_SEGMENT = CACHE_ARENA_BYTES / 16;

/// Invalid tag marker (a guest PC of 0xFFFFFFFF can never be a real block start)
constexpr u32 INVALID_TAG = 0xFFFFFFFF;

/// Set-associative block cache with LRU replacement
class BlockCache {
public:
    BlockCache() : arena_(static_cast<u8*>(::operator new(CACHE_ARENA_BYTES, std::align_val_t{64}))) {
        tags_.fill(INVALID_TAG);
        std::memset(lru_state_.data(), 0, lru_state_.size());
        decoded_pages_.fill(0);
    }

    BlockCache(const BlockCache&) = delete;
    BlockCache& operator=(const BlockCache&) = delete;

    ~BlockCache() {
        ::operator delete(arena_, std::align_val_t{64});
    }

    /// Clear all cache entries. Only blocks that are in use are touched (a scan of the tags finds
    /// them). The arena is reused from its start at the next Insert, not now: a block that is
    /// running may be the one that asked (a kernel call changes the address space), and its memory
    /// stays as it is until it is done.
    void Clear() {
        for (size_t i = 0; i < CACHE_SIZE; ++i) {
            if (tags_[i] != INVALID_TAG) {
                tags_[i] = INVALID_TAG;
                Poison(blocks_[i]);
            }
        }
        std::memset(lru_state_.data(), 0, lru_state_.size());
        decoded_pages_.fill(0);
        arena_reset_ = true;
    }

    /// Invalidate cache entries whose decoded range intersects [start_addr, start_addr+length).
    /// inst_count is zeroed so surviving pointers to the block (chain targets) fizzle instead of
    /// executing the stale decode. Returns true when a scan was needed (a decoded page is in the
    /// range).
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
        // Set indices are hashed, so an address range does not map to a set range: walk every
        // entry and match on the block's own address range.
        const u64 end_addr = static_cast<u64>(start_addr) + length;
        for (size_t i = 0; i < CACHE_SIZE; ++i) {
            if (tags_[i] == INVALID_TAG) {
                continue;
            }
            if (blocks_[i]->start_pc < end_addr && blocks_[i]->end_pc > start_addr) {
                tags_[i] = INVALID_TAG;
                Poison(blocks_[i]);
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
                return blocks_[base + way];
            }
        }
        return nullptr;
    }

    /// Puts a decoded block into the cache: a copy of `src` (its header and its inst_count + 1
    /// instructions, the last being the EndBlock terminator) packed into the arena, in place of
    /// the block of the same PC if there is one, else of the least recently used way of its set.
    /// The block it replaces is poisoned, so chains to it fizzle (they must not run code that
    /// InvalidateRange can no longer find). Returns the new block. Must not be called while a
    /// block runs: the arena memory it takes back may be that block's.
    BasicBlock* Insert(const BasicBlock& src) {
        // Room in the arena first: taking memory back drops blocks, which may free a way.
        const size_t bytes = BlockBytes(src.inst_count);
        if (arena_reset_) {
            arena_used_ = 0;
            free_end_ = CACHE_ARENA_BYTES;
            wrapped_ = false;
            arena_reset_ = false;
        }
        if (arena_used_ + bytes > CACHE_ARENA_BYTES) {
            // The end: start over at the front (everything behind the write position up to the
            // end was taken back already, since a block is smaller than a segment)
            arena_used_ = 0;
            free_end_ = 0;
            wrapped_ = true;
            ++arena_wraps_;
        }
        while (arena_used_ + bytes > free_end_) {
            Reclaim(free_end_, std::min(free_end_ + CACHE_ARENA_SEGMENT, CACHE_ARENA_BYTES));
            free_end_ = std::min(free_end_ + CACHE_ARENA_SEGMENT, CACHE_ARENA_BYTES);
        }

        const u32 pc = src.start_pc;
        const u32 set_idx = GetSetIndex(pc);
        const u32 base = set_idx * CACHE_WAYS;

        u32 way = CACHE_WAYS;
        for (u32 w = 0; w < CACHE_WAYS; ++w) {
            if (tags_[base + w] == pc) {
                way = w; // decoded again (the other mode)
                break;
            }
        }
        if (way == CACHE_WAYS) {
            for (u32 w = 0; w < CACHE_WAYS; ++w) {
                if (tags_[base + w] == INVALID_TAG) {
                    way = w;
                    break;
                }
            }
        }
        if (way == CACHE_WAYS) {
            way = GetLRUVictim(set_idx);
            ++evictions_; // a decoded block makes room (the set was full)
        }
        if (tags_[base + way] != INVALID_TAG) {
            Poison(blocks_[base + way]);
        }

        auto* block = reinterpret_cast<BasicBlock*>(arena_ + arena_used_);
        arena_used_ += bytes;
        std::memcpy(static_cast<void*>(block), &src, CopyBytes(src.inst_count));

        tags_[base + way] = pc;
        blocks_[base + way] = block;
        UpdateLRU(set_idx, way);
        NoteDecoded(block);
        return block;
    }

    /// Bytes of the arena never used since the cache started (or was cleared). Decoding ahead of
    /// time stops while less than some is left, so it does not push out code the game runs.
    size_t FreshBytes() const {
        if (arena_reset_) {
            return CACHE_ARENA_BYTES;
        }
        return wrapped_ ? 0 : CACHE_ARENA_BYTES - arena_used_;
    }

    /// Blocks dropped because their set was full, since the last call.
    u64 TakeEvictions() {
        const u64 n = evictions_;
        evictions_ = 0;
        return n;
    }

    /// Blocks dropped to take their arena memory back (the oldest), since the last call.
    u64 TakeReclaimed() {
        const u64 n = reclaimed_;
        reclaimed_ = 0;
        return n;
    }

    /// Times writing blocks started over at the front of the arena, since the last call.
    u64 TakeArenaWraps() {
        const u64 n = arena_wraps_;
        arena_wraps_ = 0;
        return n;
    }

    /// Bytes of the arena in use.
    size_t ArenaUsed() const {
        return arena_reset_ ? 0 : arena_used_;
    }

private:
    /// What a block with this many instructions takes of the arena: its header, the
    /// instructions and the terminator, to 16 bytes.
    static size_t BlockBytes(u32 inst_count) {
        return (CopyBytes(inst_count) + 15) & ~size_t{15};
    }
    static size_t CopyBytes(u32 inst_count) {
        return offsetof(BasicBlock, instructions) + (inst_count + 1) * sizeof(DecodedInst);
    }

    /// Notes the guest pages a block was decoded from, so InvalidateRange can tell at once when a
    /// range holds no decoded code (the loader invalidates once per patched word). The bits are
    /// not cleared when the block is evicted or invalidated, which only costs a scan that finds
    /// nothing.
    void NoteDecoded(const BasicBlock* block) {
        const u32 first = block->start_pc >> PAGE_BITS;
        const u32 last = (std::max(block->end_pc, block->start_pc + 1) - 1) >> PAGE_BITS;
        for (u32 page = first; page <= last; ++page) {
            decoded_pages_[page >> 6] |= u64{1} << (page & 63);
        }
    }

    /// Takes back the arena bytes [lo, hi): the blocks that start there leave the table, and
    /// chain targets that point there are cleared (to blocks of the table, or to blocks evicted or
    /// invalidated before; those still fizzle, but their memory is about to hold other blocks).
    /// Pointers to blocks that left the table are only ever held by chain targets: a block is not
    /// running, and the blocks left out of the table were poisoned (their own chain is cleared).
    void Reclaim(size_t lo, size_t hi) {
        const u8* const begin = arena_ + lo;
        const u8* const end = arena_ + hi;
        const auto inside = [begin, end](const void* p) {
            const auto* b = static_cast<const u8*>(p);
            return b >= begin && b < end;
        };
        for (size_t i = 0; i < CACHE_SIZE; ++i) {
            if (tags_[i] == INVALID_TAG) {
                continue;
            }
            BasicBlock* const block = blocks_[i];
            if (inside(block)) {
                tags_[i] = INVALID_TAG;
                ++reclaimed_;
            } else if (block->chain_target != nullptr && inside(block->chain_target)) {
                block->chain_target = nullptr;
            }
        }
    }

    /// A block that must not run any more: surviving pointers to it (chain targets) fizzle.
    static void Poison(BasicBlock* block) {
        block->inst_count = 0;
        block->chain_target = nullptr;
    }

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
    std::array<BasicBlock*, CACHE_SIZE> blocks_{};
    std::array<u8, CACHE_SETS> lru_state_;

    u8* arena_;
    size_t arena_used_ = 0;
    size_t free_end_ = CACHE_ARENA_BYTES; ///< [arena_used_, free_end_) holds no block in use
    bool wrapped_ = false;     ///< writing has started over at the front at least once
    bool arena_reset_ = false; ///< the arena is used from its start again at the next Insert
    u64 evictions_ = 0;
    u64 reclaimed_ = 0;
    u64 arena_wraps_ = 0;

    static constexpr u32 PAGE_BITS = 12;
    /// One bit per 4 KiB guest page: set when a block was decoded from it.
    std::array<u64, (u64{1} << (32 - PAGE_BITS)) / 64> decoded_pages_;
};

} // namespace Core::FastInterp
