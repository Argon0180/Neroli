// Random lookups, inserts (arena blocks, copy checked), invalidations and flushes of BlockCache against a simple model (host build:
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
    printf("bad=%ld arena_flushes=%lu evictions=%lu\n", bad, (unsigned long)cache->TakeArenaFlushes(), (unsigned long)cache->TakeEvictions());
    return bad != 0;
}
