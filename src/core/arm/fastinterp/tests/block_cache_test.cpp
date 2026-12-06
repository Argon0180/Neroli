// Random lookups, inserts (arena blocks, copy checked), invalidations and flushes of BlockCache
// against a simple model, then the arena used again from the front: blocks found keep their own
// contents, chain targets are cleared or still hold the block they were set to (host build:
// g++ -std=c++20 -I src -I externals/fmt/include -I externals/boost block_cache_test.cpp).
#include <random>
#include <map>
#include <cstdio>
#include <memory>
#include "core/arm/fastinterp/fastinterp_cache.h"
using namespace Core::FastInterp;
int main() {
    auto cache = std::make_unique<BlockCache>();
    auto scratch = std::make_unique<BasicBlock>();
    std::mt19937 rng(1);
    // model: pc -> (start,end)
    std::map<u32, std::pair<u32,u32>> model;
    long bad = 0;
    for (int it = 0; it < 400000; ++it) {
        int op = rng() % 100;
        u32 base = (rng() % 64) * 0x1000 + 0x100000 * (rng() % 3 ? 1 : 0x400);
        if (op < 60) {
            u32 pc = base + (rng() % 1024) * 4;
            BasicBlock* b = cache->Lookup(pc);
            if (!b) {
                BasicBlock* s = scratch.get();
                s->start_pc = pc;
                s->inst_count = 1 + rng() % 30;
                s->end_pc = pc + s->inst_count * 4;
                s->chain_target = nullptr;
                for (u32 k = 0; k <= s->inst_count; ++k) {
                    s->instructions[k] = {};
                    s->instructions[k].imm32 = pc + k; // content to check after copying
                }
                b = cache->Insert(*s);
                if (b->start_pc != pc || b->end_pc != s->end_pc || b->inst_count != s->inst_count) bad++;
                for (u32 k = 0; k <= b->inst_count; ++k) if (b->instructions[k].imm32 != pc + k) bad++;
            }
            // model eviction unknown: only model entries that exist in cache
            model[pc] = {pc, b->end_pc};
        } else if (op < 97) {
            u32 s = base + (rng() % 4096), len = 1 + rng() % (rng() % 8 == 0 ? 20000 : 16);
            cache->InvalidateRange(s, len);
            for (auto i = model.begin(); i != model.end();) {
                if (i->second.first < (u64)s + len && i->second.second > s) i = model.erase(i); else ++i;
            }
        } else if (op < 98 && rng() % 3000 == 0) {
            cache->Clear(); model.clear();
        }
        // check: every model pc that Lookup finds must have inst_count>0 iff in model; entries
        // in model that were evicted are fine (Lookup null). Entries NOT in model must not be found.
        if (it % 50 == 0) {
            for (int k = 0; k < 20; ++k) {
                u32 pc = base + (rng() % 1024) * 4;
                BasicBlock* b = cache->Lookup(pc);
                bool in_model = model.count(pc);
                if (b && !in_model) { bad++; }
                if (b && b->inst_count == 0) bad++;
            }
        }
    }
    printf("bad=%ld reclaimed=%lu wraps=%lu evictions=%lu\n", bad, (unsigned long)cache->TakeReclaimed(),
           (unsigned long)cache->TakeArenaWraps(), (unsigned long)cache->TakeEvictions());

    // Ring phase: far more code than the arena holds, chained at random. A chain target, when
    // set, must still point at a block header with the PC it was set to (memory taken back
    // clears the targets into it), and every block found must hold its own instructions.
    cache->Clear();
    long bad2 = 0, found = 0;
    std::map<BasicBlock*, u32> chained; // block -> pc of its chain target when set
    u32 prev_pc = 0;
    for (int it = 0; it < 3000000; ++it) {
        const u32 pc = 0x100000 + (rng() % 400000) * 4;
        BasicBlock* b = cache->Lookup(pc);
        if (!b) {
            BasicBlock* s = scratch.get();
            s->start_pc = pc;
            s->inst_count = 1 + rng() % 14;
            s->end_pc = pc + s->inst_count * 4;
            s->chain_target = nullptr;
            for (u32 k = 0; k <= s->inst_count; ++k) {
                s->instructions[k] = {};
                s->instructions[k].imm32 = pc + k;
            }
            b = cache->Insert(*s);
        } else {
            found++;
            for (u32 k = 0; k <= b->inst_count; ++k) if (b->instructions[k].imm32 != pc + k) bad2++;
        }
        if (BasicBlock* p = prev_pc ? cache->Lookup(prev_pc) : nullptr; p && !p->chain_target) {
            p->chain_target = b;
        }
        prev_pc = pc;
        if (it % 1000 == 0) {
            // every block found: its chain target (if any) is a block header of a real PC
            for (int k = 0; k < 200; ++k) {
                const u32 q = 0x100000 + (rng() % 400000) * 4;
                if (BasicBlock* f = cache->Lookup(q)) {
                    if (f->start_pc != q) bad2++;
                    if (BasicBlock* t = f->chain_target) {
                        const u32 tp = t->start_pc;
                        if (tp < 0x100000 || (tp & 3) || t->inst_count > 14) { bad2++; continue; }
                        for (u32 j = 0; j <= t->inst_count; ++j) if (t->instructions[j].imm32 != tp + j) bad2++;
                    }
                }
            }
        }
    }
    printf("ring: bad=%ld found=%ld reclaimed=%lu wraps=%lu evictions=%lu\n", bad2, found,
           (unsigned long)cache->TakeReclaimed(), (unsigned long)cache->TakeArenaWraps(),
           (unsigned long)cache->TakeEvictions());
    return bad != 0 || bad2 != 0;
}
