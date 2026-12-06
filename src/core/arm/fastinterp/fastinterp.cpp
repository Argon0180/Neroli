// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv2 or any later version
// Refer to the misc/licenses/gplv2.txt file included.

#include <bit>
#include <chrono>
#include <cmath>
#include <cstring>

#include "common/atomic_ops.h"
#include "common/logging/log.h"
#include "core/arm/dynarmic/arm_tick_counts.h"
#include "core/arm/fastinterp/fastinterp.h"
#include "core/core.h"
#include "core/core_timing.h"
#include "core/hle/kernel/svc.h"
#include "core/memory.h"

namespace Core::FastInterp {

// Never-null page table. When no page table is set, page_pointers points at
// this zero-initialized array (8MB of BSS nullptrs, zero-fill-on-demand, touched
// only if the guest runs without a page table), so the MEM_* fast paths and the
// unmapped-PC check never need a null test on the array itself.
static u8* empty_page_table[1 << (32 - FASTINTERP_PAGE_BITS)];

// Included inside the namespace: the macros reference LazyFlags and CondPassed.
#ifdef __aarch64__
#include "core/arm/fastinterp/fastinterp_arm64.inc"
#endif

ARM_FastInterp::ARM_FastInterp(Core::System& system, Memory::MemorySystem& memory, u32 id,
                               std::shared_ptr<Core::Timing::Timer> timer)
    : ARM_Interface(id, timer), memory_(memory),
      svc_context_(std::make_unique<Kernel::SVCContext>(system)) {
#ifdef FASTINTERP_MUSTTAIL
    LOG_INFO(Core_ARM11, "FastInterp ARM interpreter created for core {} (tail-call dispatch)", id);
#else
    LOG_INFO(Core_ARM11, "FastInterp ARM interpreter created for core {} (computed-goto dispatch)",
             id);
#endif
    state_.regs.fill(0);
    state_.vfp_regs.fill(0);
    state_.cpsr_other = 0x10; // User mode
    state_.fpscr = 0;
    state_.fpexc = 0;
    state_.thumb_mode = false;
    state_.page_pointers = empty_page_table; // Never null
}

ARM_FastInterp::~ARM_FastInterp() = default;

// Log each unique unhandled encoding once: a bad decode in a loop would
// otherwise flood the log on every block entry.
void ARM_FastInterp::LogUnhandledInstruction(u32 pc) {
    static std::array<u32, 64> seen{};
    static u32 seen_count = 0;
    const u32 raw = state_.thumb_mode ? ReadMemory16(pc) : ReadMemory32(pc);
    const u32 key = (raw & 0x0FF000F0) | (state_.thumb_mode ? 0x80000000u : 0);
    for (u32 i = 0; i < seen_count; i++) {
        if (seen[i] == key) {
            return;
        }
    }
    if (seen_count >= seen.size()) {
        return;
    }
    seen[seen_count++] = key;
    LOG_ERROR(Core_ARM11, "Unhandled instruction at PC {:08X}: raw={:08X}, thumb={}, cpsr={:08X}",
              pc, raw, state_.thumb_mode, GetCPSR());
}

static u64 NowNs() {
    return static_cast<u64>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now().time_since_epoch())
                                .count());
}

void ARM_FastInterp::ReportCodeStats(u64 now_ns) {
    constexpr u64 WindowNs = 5'000'000'000ull;
    CodeStats& st = code_stats_;
    if (st.window_start_ns == 0) {
        st.window_start_ns = now_ns;
        return;
    }
    if (now_ns - st.window_start_ns < WindowNs) {
        return;
    }
    // How fast the interpreter runs, whatever the scene: host time per guest cycle. A real
    // console's ARM11 runs 268 million cycles a second, so the interpreter keeps up when it needs
    // less than 3.7 ns per cycle (and the game runs at full speed only with time to spare).
    if (st.run_ticks >= 1'000'000) {
        const double win_s = static_cast<double>(now_ns - st.window_start_ns) / 1e9;
        const double run_s = static_cast<double>(st.run_ns) / 1e9;
        LOG_INFO(Core_ARM11,
                 "FastInterp core {}: {:.1f} s window: {:.1f} million guest cycles in {:.0f} ms of "
                 "interpreter time ({:.2f} ns per cycle, {:.0f} million cycles per second of "
                 "it; a console runs 268), {:.0f}% of the window",
                 GetID(), win_s, static_cast<double>(st.run_ticks) / 1e6, run_s * 1e3,
                 run_s * 1e9 / static_cast<double>(st.run_ticks),
                 static_cast<double>(st.run_ticks) / run_s / 1e6, run_s / win_s * 100.0);
    }
    // Quiet windows (steady play) say nothing: only report when code cost at least 2 ms.
    const u64 total_ns = st.decode_ns + st.invalidate_ns + st.clear_ns;
    if (total_ns >= 2'000'000ull) {
        LOG_INFO(Core_ARM11,
                 "FastInterp core {}: new code in the last {:.1f} s: {} blocks decoded ({} "
                 "instructions) in {:.1f} ms (slowest {} us); {} invalidations ({} needed a scan) "
                 "in {:.1f} ms; {} cache flushes in {:.1f} ms; {} decoded blocks evicted from a full set, "
                 "{} of the oldest dropped to use their memory again ({} times from the front), {} "
                 "decoded again for the other mode; {} decoded ahead of time",
                 GetID(), static_cast<double>(now_ns - st.window_start_ns) / 1e9, st.decodes,
                 st.decoded_insts, static_cast<double>(st.decode_ns) / 1e6, st.decode_max_ns / 1000,
                 st.invalidates, st.invalidate_scans, static_cast<double>(st.invalidate_ns) / 1e6,
                 st.clears, static_cast<double>(st.clear_ns) / 1e6, st.evictions, st.reclaimed, st.arena_wraps, st.mode_redecodes, st.ahead);
    }
    st = CodeStats{};
    st.window_start_ns = now_ns;
}

int ARM_FastInterp::Precompile(u64 descriptor, std::size_t keep_free) {
    if (running_) {
        return 2;
    }
    if (cache_.FreshBytes() < keep_free) {
        return 1;
    }
    const u32 pc = static_cast<u32>(descriptor);
    const bool thumb = (descriptor >> 32) & 1;
    if (!state_.page_pointers[pc >> 12]) {
        return 0;
    }
    if (const BasicBlock* block = cache_.Lookup(pc); block && block->IsThumb() == thumb) {
        return 0; // there already
    }
    // The decoder reads the mode from the state: lend it the block's own
    const bool thumb_mode = state_.thumb_mode;
    state_.thumb_mode = thumb;
    const u64 t0 = NowNs();
    scratch_.start_pc = pc;
    scratch_.end_pc = pc;
    scratch_.exec_count = 0;
    scratch_.flags = 0;
    DecodeBlockInto(&scratch_, pc);
    cache_.Insert(scratch_);
    const u64 t1 = NowNs();
    state_.thumb_mode = thumb_mode;
    code_stats_.ahead++;
    code_stats_.evictions += cache_.TakeEvictions();
    code_stats_.reclaimed += cache_.TakeReclaimed();
    code_stats_.arena_wraps += cache_.TakeArenaWraps();
    if (g_block_decode_hook != nullptr) {
        g_block_decode_hook(descriptor, t1 - t0);
    }
    return 0;
}

void ARM_FastInterp::Run() {
    halted_ = false;
    running_ = true;
    const u64 run_t0 = NowNs();
    const s64 run_downcount0 = timer->GetDowncount();

    // Run until the timer slice is exhausted, flushing ticks to the timer per block so the
    // downcount stays live. This mirrors Dynarmic (which flushes incrementally via its
    // AddTicks callback and stops on the live GetTicksRemaining) rather than DynCom's batched
    // "capture the budget once, flush at the end" model. The live downcount lets events that
    // are force-scheduled mid-slice (ForceExceptionCheck) stop execution promptly instead of
    // being overshot, keeping multi-threaded scheduling aligned with Dynarmic.
    while (!halted_ && timer->GetDowncount() > 0) {
        u32 pc = state_.PC();

        // PC in unmapped memory: consume the slice so other threads still run
        if (!state_.page_pointers[pc >> 12]) {
            static u32 unmapped_pc_count = 0;
            if (unmapped_pc_count++ < 5) {
                LOG_ERROR(Core_ARM11, "PC {:08X} in unmapped memory (thumb={}, lr={:08X})", pc,
                          state_.thumb_mode, state_.regs[14]);
            }
            timer->AddTicks(static_cast<u64>(std::max<s64>(timer->GetDowncount(), 0)));
            break;
        }

        BasicBlock* block = cache_.Lookup(pc);
        if (block && block->IsThumb() != state_.thumb_mode) {
            block = nullptr; // Cached block is for wrong mode, decode again
            code_stats_.mode_redecodes++;
        }
        if (!block) {
            const u64 t0 = NowNs();
            scratch_.start_pc = pc;
            scratch_.end_pc = pc;
            scratch_.exec_count = 0;
            scratch_.flags = 0;
            DecodeBlockInto(&scratch_, pc);
            block = cache_.Insert(scratch_);
            const u64 t1 = NowNs();
            code_stats_.decodes++;
            code_stats_.decoded_insts += block->inst_count;
            code_stats_.decode_ns += t1 - t0;
            code_stats_.decode_max_ns = std::max(code_stats_.decode_max_ns, t1 - t0);
            code_stats_.evictions += cache_.TakeEvictions();
            code_stats_.reclaimed += cache_.TakeReclaimed();
            code_stats_.arena_wraps += cache_.TakeArenaWraps();
            if (g_block_decode_hook != nullptr) {
                g_block_decode_hook(Descriptor(pc, state_.thumb_mode), t1 - t0);
            }
        }

        u64 executed = ExecuteBlock(block);

        if (executed == 0 && !halted_ && state_.PC() == pc &&
            block->instructions[0].opcode == Opcode::Invalid) {
            // The block truly failed to execute: it decoded to an invalid
            // instruction, which exits without adding ticks.
            // Every other executed==0 return is the SVC handlers' deliberate
            // tick flush - and an SVC may context-switch to a thread whose PC
            // equals this block's start (threads sharing an IPC wrapper), so
            // the PC check alone is not sufficient: without the opcode guard
            // the recovery below would skip the new thread's first instruction.
            LogUnhandledInstruction(pc);
            // Advance PC past the invalid instruction to avoid infinite loop
            state_.SetPC(state_.PC() + block->instructions[0].inst_size);
            executed = 1;
        }

        // Flush this block's ticks to the timer immediately (Dynarmic-style incremental
        // accounting), keeping the downcount live for the loop condition above. SVC blocks
        // flush inside their handler and return executed==0, so they are not double-counted.
        if (executed > 0) {
            timer->AddTicks(executed);
        }
    }

    running_ = false;
    const u64 run_t1 = NowNs();
    const s64 run_downcount1 = timer->GetDowncount();
    code_stats_.run_ns += run_t1 - run_t0;
    if (run_downcount0 > run_downcount1) {
        code_stats_.run_ticks += static_cast<u64>(run_downcount0 - run_downcount1);
    }
    ReportCodeStats(run_t1);
}

void ARM_FastInterp::Step() {
    u32 pc = state_.PC();

    // Decode single instruction block
    BasicBlock* block = cache_.Lookup(pc);
    if (!block || block->inst_count > 1) {
        // Create a single-instruction block for stepping (in the scratch block, then the cache)
        BasicBlock* const tmp = &scratch_;
        tmp->start_pc = pc;
        tmp->end_pc = pc + 4;
        tmp->exec_count = 0;
        tmp->flags = 0;
        tmp->chain_target = nullptr;
        tmp->inst_count = 0;

        u32 inst = ReadMemory32(pc);
        DecodeARM(inst, pc, tmp->instructions[0]);
        u16 slot = 0;
        // Resolve PC-source reads (fold to constants or PcSetup prefix),
        // matching DecodeBlockInto. Step() always decodes ARM, so pc+8.
        if (ReadsPcAsSource(tmp->instructions[0])) {
            FoldPcSources(tmp->instructions[0], pc + 8);
            if (ReadsPcAsSource(tmp->instructions[0])) {
                tmp->instructions[1] = tmp->instructions[0];
                DecodedInst& pfx = tmp->instructions[0];
                std::memset(&pfx, 0, sizeof(pfx));
                pfx.opcode = Opcode::PcSetup;
                pfx.cond = 0xE;
                pfx.imm32 = pc + 8;
                slot = 1;
            }
        }
        tmp->instructions[slot].ticks = static_cast<u8>(Core::TicksForInstruction(false, inst));
        // Append the EndBlock terminator: DISPATCH has no bounds check, so a
        // non-block-ending instruction must run into the terminator.
        DecodedInst& term = tmp->instructions[slot + 1];
        std::memset(&term, 0, sizeof(term));
        term.opcode = Opcode::EndBlock;
        term.cond = 0xE;
        tmp->inst_count = slot + 1;
        tmp->end_pc = pc + 4;
        block = cache_.Insert(*tmp);
    }

    u64 executed = ExecuteBlock(block);
    timer->AddTicks(executed > 0 ? executed : 1);
}

// ============================================================================
// Tail-Call Dispatch Loop (FASTINTERP_MUSTTAIL)
// ============================================================================
// Every handler is a function; each ends by tail-calling the next one through the table
// ([[clang::musttail]], so the compiler must make it a jump or fail to build). The hot state
// travels in the argument registers (the interpreter, the instruction, the PC, the ticks), and
// the compiler allocates registers per handler instead of once for one very large function.
//
// The handler bodies are the same files as the computed-goto loop below uses: HANDLE_BEGIN
// starts a function, GOTO_CHAIN / GOTO_DONE are tail calls, and the macros of the handler
// environment (CHECK_COND, DISPATCH, MEM_*, MemRead*, GetOp2, ...) are defined for this form.
#ifdef FASTINTERP_MUSTTAIL

#if !defined(__clang__) || !__has_cpp_attribute(clang::musttail)
#error "FASTINTERP_MUSTTAIL needs a compiler with [[clang::musttail]] (Clang 13 or newer)"
#endif

#define MT_PARAMS ARM_FastInterp *self, const DecodedInst *inst, u32 local_pc, u64 executed
#define MT_TAIL(call)                                                                              \
    do {                                                                                           \
        [[clang::musttail]] return call;                                                           \
    } while (0)
// What the handler bodies name; the references cost nothing once inlined
#define MT_PROLOGUE                                                                                \
    [[maybe_unused]] auto& state_ = self->state_;                                                  \
    [[maybe_unused]] auto& memory_ = self->memory_;                                                \
    [[maybe_unused]] auto& exclusive_ = self->exclusive_;                                          \
    [[maybe_unused]] auto& svc_context_ = self->svc_context_;                                      \
    [[maybe_unused]] auto& timer = self->timer;                                                    \
    [[maybe_unused]] u8** const local_page_ptrs = state_.page_pointers;

// Every handler is a template on kSlow, but only a few ever use the true form (the others are
// never instantiated): the handlers that access memory at one address start again as the kSlow
// form when that page has no direct pointer. The fast form then has no call to make, so it needs
// no stack frame; the slow form may call anything.
#define HANDLE_BEGIN(name) } template <bool kSlow> static u64 mt_##name(MT_PARAMS) { MT_PROLOGUE
// A handler that reads the old flags starts with the flags evaluated (when they are still lazy it
// starts again after they were): the evaluation is out of line and the handler needs no frame
#define FLAGS_READY()                                                                              \
    do {                                                                                           \
        if (__builtin_expect(state_.lazy_flags.op != FlagOp::None, 0)) {                           \
            MT_TAIL(Mt::materialize_and_retry(self, inst, local_pc, executed));                    \
        }                                                                                          \
    } while (0)
#define MT_RETRY_SLOW_IF(name, cond)                                                               \
    do {                                                                                           \
        if constexpr (!kSlow) {                                                                    \
            if (__builtin_expect(!!(cond), 0)) {                                                   \
                MT_TAIL(mt_##name<true>(self, inst, local_pc, executed));                          \
            }                                                                                      \
        }                                                                                          \
    } while (0)
#define MT_PAGE_CHECK(name, addr)                                                                  \
    MT_RETRY_SLOW_IF(name, local_page_ptrs[static_cast<u32>(addr) >> FASTINTERP_PAGE_BITS] == nullptr)
#define MemRead8P(addr) Mt::Rd8T<kSlow>(local_page_ptrs, memory_, (addr))
#define MemRead16P(addr) Mt::Rd16T<kSlow>(local_page_ptrs, memory_, (addr))
#define MemRead32P(addr) Mt::Rd32T<kSlow>(local_page_ptrs, memory_, (addr))
#define MemWrite8P(addr, value) Mt::Wr8T<kSlow>(local_page_ptrs, memory_, (addr), (value))
#define MemWrite16P(addr, value) Mt::Wr16T<kSlow>(local_page_ptrs, memory_, (addr), (value))
#define MemWrite32P(addr, value) Mt::Wr32T<kSlow>(local_page_ptrs, memory_, (addr), (value))
#define GOTO_CHAIN() MT_TAIL(Mt::chain(self, inst, local_pc, executed))
#define GOTO_DONE() MT_TAIL(Mt::done(self, inst, local_pc, executed))

#define GET_PC() local_pc
#define SET_PC(val) (local_pc = (val))
#define SYNC_PC() (state_.regs[15] = local_pc)

// No bounds check: every block ends with an EndBlock terminator.
#define DISPATCH()                                                                                 \
    do {                                                                                           \
        ++inst;                                                                                    \
        MT_TAIL(Mt::table[static_cast<size_t>(inst->opcode)](self, inst, local_pc, executed));    \
    } while (0)

#define CheckCondition(cond) CondPassed((cond), state_.lazy_flags.nzcv) /* after FLAGS_READY() */

// A condition needs the flags in their evaluated form. When they are still lazy, the handler is
// started again after they were evaluated (out of line, so the common handler needs no frame).
#define CHECK_COND()                                                                               \
    do {                                                                                           \
        if (inst->cond != 0xE) {                                                                   \
            if (__builtin_expect(state_.lazy_flags.op != FlagOp::None, 0)) {                       \
                MT_TAIL(Mt::materialize_and_retry(self, inst, local_pc, executed));                \
            }                                                                                      \
            if (!CondPassed(inst->cond, state_.lazy_flags.nzcv)) {                                 \
                executed += inst->ticks;                                                           \
                SET_PC(GET_PC() + inst->inst_size);                                                \
                DISPATCH();                                                                        \
            }                                                                                      \
        }                                                                                          \
    } while (0)

#define ADVANCE_AND_DISPATCH()                                                                     \
    do {                                                                                           \
        executed += inst->ticks;                                                                   \
        SET_PC(GET_PC() + inst->inst_size);                                                        \
        DISPATCH();                                                                                \
    } while (0)

#define GetOp2(carry) Mt::Op2(*self, inst, (carry))
#define GetOp2Fast() Mt::Op2Fast(*self, inst)
#define MemRead8(addr) Mt::Rd8(local_page_ptrs, memory_, (addr))
#define MemRead16(addr) Mt::Rd16(local_page_ptrs, memory_, (addr))
#define MemRead32(addr) Mt::Rd32(local_page_ptrs, memory_, (addr))
#define MemWrite8(addr, value) Mt::Wr8(local_page_ptrs, memory_, (addr), (value))
#define MemWrite16(addr, value) Mt::Wr16(local_page_ptrs, memory_, (addr), (value))
#define MemWrite32(addr, value) Mt::Wr32(local_page_ptrs, memory_, (addr), (value))

#define MEM_READ8(addr, result)                                                                    \
    do {                                                                                           \
        (result) = MemRead8(addr);                                                                 \
    } while (0)
#define MEM_READ16(addr, result)                                                                   \
    do {                                                                                           \
        (result) = MemRead16(addr);                                                                \
    } while (0)
#define MEM_READ32(addr, result)                                                                   \
    do {                                                                                           \
        (result) = MemRead32(addr);                                                                \
    } while (0)
#define MEM_WRITE8(addr, value)                                                                    \
    do {                                                                                           \
        MemWrite8((addr), (value));                                                                \
    } while (0)
#define MEM_WRITE16(addr, value)                                                                   \
    do {                                                                                           \
        MemWrite16((addr), (value));                                                               \
    } while (0)
#define MEM_WRITE32(addr, value)                                                                   \
    do {                                                                                           \
        MemWrite32((addr), (value));                                                               \
    } while (0)

struct ARM_FastInterp::Mt {
    using Fn = u64 (*)(ARM_FastInterp*, const DecodedInst*, u32, u64);
    static const Fn table[static_cast<size_t>(Opcode::OpcodeCount)];
    static constexpr u32 MAX_CHAINS = 16;

    // ---- The helpers of the handler environment -------------------------------------------

    // Operand 2 with the carry of the barrel shifter (flag-setting forms)
    [[gnu::always_inline]] static u32 Op2(ARM_FastInterp& self, const DecodedInst* inst, bool& carry) {
        if (inst->dp.rm == 0xFF) {
            // Immediate: flags bit 0 = carry-out is imm bit 31,
            // bit 1 = complemented (ORN stores the inverted immediate)
            if (inst->dp.flags & 1) {
                carry = ((inst->dp.imm >> 31) ^ (inst->dp.flags >> 1)) & 1;
            }
            return inst->dp.imm;
        }
        u32 rm_val = self.state_.regs[inst->dp.rm];
        if (inst->dp.rs != 0xFF) {
            u8 shift_amt = self.state_.regs[inst->dp.rs] & 0xFF;
            return self.ShiftReg(rm_val, inst->dp.shift_type, shift_amt, carry);
        }
        return self.ShiftImm(rm_val, inst->dp.shift_type, inst->dp.shift_imm, carry);
    }

    // Operand 2 for the non-flag-setting forms (skips the carry)
    [[gnu::always_inline]] static u32 Op2Fast(ARM_FastInterp& self, const DecodedInst* inst) {
        if (inst->dp.rm == 0xFF) {
            return inst->dp.imm;
        }
        u32 rm_val = self.state_.regs[inst->dp.rm];
        if (inst->dp.rs == 0xFF && inst->dp.shift_imm == 0 &&
            inst->dp.shift_type == ShiftType::LSL) {
            return rm_val;
        }
        if (inst->dp.rs != 0xFF) {
            u8 shift_amt = self.state_.regs[inst->dp.rs] & 0xFF;
            if (shift_amt == 0)
                return rm_val;
            return self.ShiftNoCarry(rm_val, inst->dp.shift_type, shift_amt);
        }
        return self.ShiftNoCarry(rm_val, inst->dp.shift_type, inst->dp.shift_imm);
    }

    // The forms for a handler that checked the page of its address before (MT_PAGE_CHECK): the fast
    // form uses the page without looking, the slow form is the ordinary access
    template <bool kSlow>
    [[gnu::always_inline]] static u8 Rd8T(u8** pages, Memory::MemorySystem& m, u32 addr) {
        if constexpr (kSlow) {
            return Rd8(pages, m, addr);
        } else {
            return pages[addr >> FASTINTERP_PAGE_BITS][addr & FASTINTERP_PAGE_MASK];
        }
    }
    template <bool kSlow>
    [[gnu::always_inline]] static u16 Rd16T(u8** pages, Memory::MemorySystem& m, u32 addr) {
        if constexpr (kSlow) {
            return Rd16(pages, m, addr);
        } else {
            u16 value;
            std::memcpy(&value, &pages[addr >> FASTINTERP_PAGE_BITS][addr & FASTINTERP_PAGE_MASK], 2);
            return value;
        }
    }
    template <bool kSlow>
    [[gnu::always_inline]] static u32 Rd32T(u8** pages, Memory::MemorySystem& m, u32 addr) {
        if constexpr (kSlow) {
            return Rd32(pages, m, addr);
        } else {
            u32 value;
            std::memcpy(&value, &pages[addr >> FASTINTERP_PAGE_BITS][addr & FASTINTERP_PAGE_MASK], 4);
            return value;
        }
    }
    template <bool kSlow>
    [[gnu::always_inline]] static void Wr8T(u8** pages, Memory::MemorySystem& m, u32 addr, u8 value) {
        if constexpr (kSlow) {
            Wr8(pages, m, addr, value);
        } else {
            pages[addr >> FASTINTERP_PAGE_BITS][addr & FASTINTERP_PAGE_MASK] = value;
        }
    }
    template <bool kSlow>
    [[gnu::always_inline]] static void Wr16T(u8** pages, Memory::MemorySystem& m, u32 addr, u16 value) {
        if constexpr (kSlow) {
            Wr16(pages, m, addr, value);
        } else {
            std::memcpy(&pages[addr >> FASTINTERP_PAGE_BITS][addr & FASTINTERP_PAGE_MASK], &value, 2);
        }
    }
    template <bool kSlow>
    [[gnu::always_inline]] static void Wr32T(u8** pages, Memory::MemorySystem& m, u32 addr, u32 value) {
        if constexpr (kSlow) {
            Wr32(pages, m, addr, value);
        } else {
            std::memcpy(&pages[addr >> FASTINTERP_PAGE_BITS][addr & FASTINTERP_PAGE_MASK], &value, 4);
        }
    }

    // ShiftNoCarry (the barrel shifter without the carry), inline in the fast form. The one case
    // that needs the carry (RRX) is excluded there by MT_RETRY_SLOW_IF.
    template <bool kSlow>
    [[gnu::always_inline]] static u32 ShiftNC(ARM_FastInterp* self, u32 value, ShiftType type,
                                              u8 amount) {
        if constexpr (kSlow) {
            return self->ShiftNoCarry(value, type, amount);
        } else {
            switch (type) {
            case ShiftType::LSL:
                return amount == 0 ? value : amount >= 32 ? 0 : value << amount;
            case ShiftType::LSR:
                return amount == 0 || amount >= 32 ? 0 : value >> amount;
            case ShiftType::ASR:
                return static_cast<u32>(static_cast<s32>(value) >>
                                        (amount == 0 || amount >= 32 ? 31 : amount));
            case ShiftType::ROR:
                amount &= 31;
                return amount == 0 ? value : (value >> amount) | (value << (32 - amount));
            default:
                return value;
            }
        }
    }

    // The slow paths (a page without a direct pointer) stay out of line, so the handlers that
    // use them do not need a frame on the fast path
    [[gnu::noinline, gnu::cold]] static u8 SlowRd8(Memory::MemorySystem& m, u32 a) { return m.Read8(a); }
    [[gnu::noinline, gnu::cold]] static u16 SlowRd16(Memory::MemorySystem& m, u32 a) { return m.Read16(a); }
    [[gnu::noinline, gnu::cold]] static u32 SlowRd32(Memory::MemorySystem& m, u32 a) { return m.Read32(a); }
    [[gnu::noinline, gnu::cold]] static void SlowWr8(Memory::MemorySystem& m, u32 a, u8 v) { m.Write8(a, v); }
    [[gnu::noinline, gnu::cold]] static void SlowWr16(Memory::MemorySystem& m, u32 a, u16 v) { m.Write16(a, v); }
    [[gnu::noinline, gnu::cold]] static void SlowWr32(Memory::MemorySystem& m, u32 a, u32 v) { m.Write32(a, v); }

    [[gnu::always_inline]] static u8 Rd8(u8** pages, Memory::MemorySystem& m, u32 addr) {
        const u8* page = pages[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            return page[addr & FASTINTERP_PAGE_MASK];
        }
        return SlowRd8(m, addr);
    }
    [[gnu::always_inline]] static u16 Rd16(u8** pages, Memory::MemorySystem& m, u32 addr) {
        const u8* page = pages[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            u16 value;
            std::memcpy(&value, &page[addr & FASTINTERP_PAGE_MASK], 2);
            return value;
        }
        return SlowRd16(m, addr);
    }
    [[gnu::always_inline]] static u32 Rd32(u8** pages, Memory::MemorySystem& m, u32 addr) {
        const u8* page = pages[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            u32 value;
            std::memcpy(&value, &page[addr & FASTINTERP_PAGE_MASK], 4);
            return value;
        }
        return SlowRd32(m, addr);
    }
    [[gnu::always_inline]] static void Wr8(u8** pages, Memory::MemorySystem& m, u32 addr, u8 value) {
        u8* page = pages[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            page[addr & FASTINTERP_PAGE_MASK] = value;
            return;
        }
        SlowWr8(m, addr, value);
    }
    [[gnu::always_inline]] static void Wr16(u8** pages, Memory::MemorySystem& m, u32 addr, u16 value) {
        u8* page = pages[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            std::memcpy(&page[addr & FASTINTERP_PAGE_MASK], &value, 2);
            return;
        }
        SlowWr16(m, addr, value);
    }
    [[gnu::always_inline]] static void Wr32(u8** pages, Memory::MemorySystem& m, u32 addr, u32 value) {
        u8* page = pages[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            std::memcpy(&page[addr & FASTINTERP_PAGE_MASK], &value, 4);
            return;
        }
        SlowWr32(m, addr, value);
    }

#define ShiftNoCarry(...) Mt::ShiftNC<kSlow>(self, __VA_ARGS__)
#define ShiftImm(...) self->ShiftImm(__VA_ARGS__)
#define ShiftReg(...) self->ShiftReg(__VA_ARGS__)

    // ---- The exits of a block --------------------------------------------------------------

    // Chain to the next block instead of returning to Run(), as the computed-goto loop does
    static u64 chain(MT_PARAMS) {
        auto& state_ = self->state_;
        state_.regs[15] = local_pc;
        BasicBlock* block = self->mt_block_;

        if (self->mt_chain_count_ < MAX_CHAINS) {
            const u32 next_pc = local_pc;

            // Self-loop fast path: branch back to the same block (tight loops)
            if (next_pc == block->start_pc) {
                self->mt_chain_count_++;
                block->exec_count++;
                inst = block->instructions.data();
                if (block->inst_count != 0) {
                    MT_TAIL(table[static_cast<size_t>(inst->opcode)](self, inst, local_pc, executed));
                }
            }

            // Fast path: use cached chain target if it matches
            BasicBlock* next = block->chain_target;
            if (next && next->start_pc == next_pc && next->IsThumb() == state_.thumb_mode) {
                self->mt_chain_count_++;
                block->exec_count++;
                self->mt_block_ = block = next;
                inst = block->instructions.data();
                if (block->inst_count != 0) {
                    MT_TAIL(table[static_cast<size_t>(inst->opcode)](self, inst, local_pc, executed));
                }
            }

            // Slow path: look up next block. Only cache it if there is no chain_target yet
            // (don't thrash on alternating branches)
            next = self->cache_.Lookup(next_pc);
            if (next && next->IsThumb() == state_.thumb_mode) {
                if (!block->chain_target) {
                    block->chain_target = next;
                }
                self->mt_chain_count_++;
                block->exec_count++;
                self->mt_block_ = block = next;
                inst = block->instructions.data();
                if (block->inst_count != 0) {
                    MT_TAIL(table[static_cast<size_t>(inst->opcode)](self, inst, local_pc, executed));
                }
            }
        }
        MT_TAIL(done(self, inst, local_pc, executed));
    }

    [[gnu::noinline]] static u64 materialize_and_retry(MT_PARAMS) {
        self->state_.lazy_flags.Materialize();
        MT_TAIL(table[static_cast<size_t>(inst->opcode)](self, inst, local_pc, executed));
    }

    static u64 done(MT_PARAMS) {
        auto& state_ = self->state_;
        state_.regs[15] = local_pc;
        BasicBlock* block = self->mt_block_;
        block->exec_count++;
        // Track and reoptimize hot block when threshold is first reached. The chain
        // paths increment exec_count without this check, so a self-chaining block
        // strides past the exact threshold - compare with >= (IsHot() prevents
        // repeat triggers).
        if (block->exec_count >= HOT_BLOCK_THRESHOLD && !block->IsHot()) {
            block->SetHot();
            self->fusion_stats_.hot_blocks_detected++;
            if (!self->disable_reoptimization_) {
                self->ReoptimizeHotBlock(block);
            }
        }
        return executed;
    }

    // ---- The handlers (handlers/*.inc): HANDLE_BEGIN closes the previous function ---------

    static u64 mt_first(MT_PARAMS) {
        return executed;
#include "handlers/special.inc"
#include "handlers/arm_alu.inc"
#include "handlers/arm_alu_s.inc"
#include "handlers/arm_multiply.inc"
#include "handlers/arm_loadstore.inc"
#include "handlers/arm_branch.inc"
#include "handlers/arm_misc.inc"
#include "handlers/arm_vfp.inc"
#include "handlers/thumb16.inc"
#include "handlers/thumb32.inc"
#include "handlers/fused.inc"
    }
};

#undef HANDLER
#define HANDLER(name) &ARM_FastInterp::Mt::mt_##name<false>
const ARM_FastInterp::Mt::Fn ARM_FastInterp::Mt::table[static_cast<size_t>(Opcode::OpcodeCount)] = {
#include "fastinterp_optable.inc"
};
#undef HANDLER

#undef CheckCondition
#undef ShiftNoCarry
#undef ShiftImm
#undef ShiftReg
#undef MT_PARAMS
#undef MT_TAIL
#undef MT_PROLOGUE
#undef HANDLE_BEGIN
#undef GOTO_CHAIN
#undef GOTO_DONE
#undef FLAGS_READY
#undef MT_RETRY_SLOW_IF
#undef MT_PAGE_CHECK
#undef MemRead8P
#undef MemRead16P
#undef MemRead32P
#undef MemWrite8P
#undef MemWrite16P
#undef MemWrite32P
#undef GET_PC
#undef SET_PC
#undef SYNC_PC
#undef DISPATCH
#undef CHECK_COND
#undef ADVANCE_AND_DISPATCH
#undef GetOp2
#undef GetOp2Fast
#undef MemRead8
#undef MemRead16
#undef MemRead32
#undef MemWrite8
#undef MemWrite16
#undef MemWrite32
#undef MEM_READ8
#undef MEM_READ16
#undef MEM_READ32
#undef MEM_WRITE8
#undef MEM_WRITE16
#undef MEM_WRITE32

u64 ARM_FastInterp::ExecuteBlock(BasicBlock* block) {
    mt_block_ = block;
    mt_chain_count_ = 0;
    const DecodedInst* inst = block->instructions.data();
    const u32 pc = state_.regs[15];
    // Entry guard: poisoned blocks (inst_count = 0 from InvalidateRange/Clear)
    // must not execute their stale instructions.
    if (block->inst_count == 0) {
        return Mt::done(this, inst, pc, 0);
    }
    return Mt::table[static_cast<size_t>(inst->opcode)](this, inst, pc, 0);
}

#else // FASTINTERP_MUSTTAIL

// ============================================================================
// Computed-Goto Dispatch Loop
// ============================================================================
// Direct threading via GCC/Clang computed goto: each indirect jump gets its
// own branch predictor entry, unlike a switch's single dispatch point.
//
// Everything below (macros, lambdas, and the #included handlers) must live in
// this one function: computed-goto labels have function scope. Its codegen is
// fragile - an out-of-line call in a hot handler forces a frame that costs
// more than the call itself (measured more than once) - so keep slow paths in
// noinline helpers and benchmark any structural change here.

u64 ARM_FastInterp::ExecuteBlock(BasicBlock* block) {
// Must match Opcode order (the static_assert below checks the count)
#define HANDLER(name) &&handle_##name
    static const void* dispatch_table[] = {
#include "fastinterp_optable.inc"
    };
#undef HANDLER

    static_assert(sizeof(dispatch_table) / sizeof(dispatch_table[0]) ==
                      static_cast<size_t>(Opcode::OpcodeCount),
                  "Dispatch table size mismatch");

    const DecodedInst* inst = block->instructions.data();
    const DecodedInst* end = inst + block->inst_count;
    u64 executed = 0;

    // Block chaining: limit chains to ensure timers/interrupts are checked
    constexpr u32 MAX_CHAINS = 16;
    u32 chain_count = 0;

    // PC lives in this local (register-allocated); state_.regs[15] is not kept
    // current inside a block. That's safe because decode guarantees no handler
    // reads regs[15] as a source operand (such reads are folded to constants at
    // decode time, or preceded by a PcSetup that writes regs[15] first).
    // local_pc syncs back to regs[15] at chain/done (SYNC_PC) and before SVC.
    u32 local_pc = state_.regs[15];

// Macros for PC access through local variable (synced at chain/done)
#define GET_PC() local_pc
#define SET_PC(val) (local_pc = (val))
#define SYNC_PC() (state_.regs[15] = local_pc)

// No bounds check: every block ends with an EndBlock terminator.
#define DISPATCH()                                                                                 \
    do {                                                                                           \
        ++inst;                                                                                    \
        goto* dispatch_table[static_cast<size_t>(inst->opcode)];                                   \
    } while (0)

#define CHECK_COND()                                                                               \
    do {                                                                                           \
        if (inst->cond != 0xE && !CheckCondition(inst->cond)) {                                    \
            executed += inst->ticks;                                                               \
            SET_PC(GET_PC() + inst->inst_size);                                                    \
            DISPATCH();                                                                            \
        }                                                                                          \
    } while (0)

#define ADVANCE_AND_DISPATCH()                                                                     \
    do {                                                                                           \
        executed += inst->ticks;                                                                   \
        SET_PC(GET_PC() + inst->inst_size);                                                        \
        DISPATCH();                                                                                \
    } while (0)

    // Helper to compute shifted operand 2 (with carry computation for flag-setting ops)
    auto GetOp2 = [this, &inst](bool& carry) -> u32 {
        if (inst->dp.rm == 0xFF) {
            // Immediate: flags bit 0 = carry-out is imm bit 31,
            // bit 1 = complemented (ORN stores the inverted immediate)
            if (inst->dp.flags & 1) {
                carry = ((inst->dp.imm >> 31) ^ (inst->dp.flags >> 1)) & 1;
            }
            return inst->dp.imm;
        }
        u32 rm_val = state_.regs[inst->dp.rm];
        if (inst->dp.rs != 0xFF) {
            // Register-specified shift amount
            u8 shift_amt = state_.regs[inst->dp.rs] & 0xFF;
            return ShiftReg(rm_val, inst->dp.shift_type, shift_amt, carry);
        } else {
            // Immediate shift amount
            return ShiftImm(rm_val, inst->dp.shift_type, inst->dp.shift_imm, carry);
        }
    };

    // Fast helper for non-flag-setting operations (skips carry computation)
    auto GetOp2Fast = [this, &inst]() -> u32 {
        if (inst->dp.rm == 0xFF) {
            return inst->dp.imm;
        }
        u32 rm_val = state_.regs[inst->dp.rm];
        // Fast path: no shift (LSL #0)
        if (inst->dp.rs == 0xFF && inst->dp.shift_imm == 0 &&
            inst->dp.shift_type == ShiftType::LSL) {
            return rm_val;
        }
        if (inst->dp.rs != 0xFF) {
            u8 shift_amt = state_.regs[inst->dp.rs] & 0xFF;
            if (shift_amt == 0)
                return rm_val;
            return ShiftNoCarry(rm_val, inst->dp.shift_type, shift_amt);
        } else {
            return ShiftNoCarry(rm_val, inst->dp.shift_type, inst->dp.shift_imm);
        }
    };

    // ========================================================================
    // Memory Access Macros
    // ========================================================================
    // Macros rather than lambdas: capturing 'this' costs a closure in tight
    // loops like LDM/STM.

    u8** const local_page_ptrs = state_.page_pointers;

// Fast-path read macros with direct page table access
#define MEM_READ8(addr, result)                                                                    \
    do {                                                                                           \
        const u32 _addr = (addr);                                                                  \
        const u8* _page = local_page_ptrs[_addr >> FASTINTERP_PAGE_BITS];                          \
        if (__builtin_expect(_page != nullptr, 1)) {                                               \
            (result) = _page[_addr & FASTINTERP_PAGE_MASK];                                        \
        } else {                                                                                   \
            (result) = memory_.Read8(_addr);                                                       \
        }                                                                                          \
    } while (0)

#define MEM_READ16(addr, result)                                                                   \
    do {                                                                                           \
        const u32 _addr = (addr);                                                                  \
        const u8* _page = local_page_ptrs[_addr >> FASTINTERP_PAGE_BITS];                          \
        if (__builtin_expect(_page != nullptr, 1)) {                                               \
            std::memcpy(&(result), &_page[_addr & FASTINTERP_PAGE_MASK], 2);                       \
        } else {                                                                                   \
            (result) = memory_.Read16(_addr);                                                      \
        }                                                                                          \
    } while (0)

#define MEM_READ32(addr, result)                                                                   \
    do {                                                                                           \
        const u32 _addr = (addr);                                                                  \
        const u8* _page = local_page_ptrs[_addr >> FASTINTERP_PAGE_BITS];                          \
        if (__builtin_expect(_page != nullptr, 1)) {                                               \
            std::memcpy(&(result), &_page[_addr & FASTINTERP_PAGE_MASK], 4);                       \
        } else {                                                                                   \
            (result) = memory_.Read32(_addr);                                                      \
        }                                                                                          \
    } while (0)

// Fast-path write macros with direct page table access
#define MEM_WRITE8(addr, value)                                                                    \
    do {                                                                                           \
        const u32 _addr = (addr);                                                                  \
        const u8 _val = (value);                                                                   \
        u8* _page = local_page_ptrs[_addr >> FASTINTERP_PAGE_BITS];                                \
        if (__builtin_expect(_page != nullptr, 1)) {                                               \
            _page[_addr & FASTINTERP_PAGE_MASK] = _val;                                            \
        } else {                                                                                   \
            memory_.Write8(_addr, _val);                                                           \
        }                                                                                          \
    } while (0)

#define MEM_WRITE16(addr, value)                                                                   \
    do {                                                                                           \
        const u32 _addr = (addr);                                                                  \
        const u16 _val = (value);                                                                  \
        u8* _page = local_page_ptrs[_addr >> FASTINTERP_PAGE_BITS];                                \
        if (__builtin_expect(_page != nullptr, 1)) {                                               \
            std::memcpy(&_page[_addr & FASTINTERP_PAGE_MASK], &_val, 2);                           \
        } else {                                                                                   \
            memory_.Write16(_addr, _val);                                                          \
        }                                                                                          \
    } while (0)

#define MEM_WRITE32(addr, value)                                                                   \
    do {                                                                                           \
        const u32 _addr = (addr);                                                                  \
        const u32 _val = (value);                                                                  \
        u8* _page = local_page_ptrs[_addr >> FASTINTERP_PAGE_BITS];                                \
        if (__builtin_expect(_page != nullptr, 1)) {                                               \
            std::memcpy(&_page[_addr & FASTINTERP_PAGE_MASK], &_val, 4);                           \
        } else {                                                                                   \
            memory_.Write32(_addr, _val);                                                          \
        }                                                                                          \
    } while (0)

    // Expression-form counterparts of the statement-form MEM_* macros, used
    // inline by the load/store, VFP, and Thumb handlers.
    auto MemRead8 = [this, local_page_ptrs](u32 addr) -> u8 {
        const u8* page = local_page_ptrs[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            return page[addr & FASTINTERP_PAGE_MASK];
        }
        return memory_.Read8(addr);
    };

    auto MemRead16 = [this, local_page_ptrs](u32 addr) -> u16 {
        const u8* page = local_page_ptrs[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            u16 value;
            std::memcpy(&value, &page[addr & FASTINTERP_PAGE_MASK], 2);
            return value;
        }
        return memory_.Read16(addr);
    };

    auto MemRead32 = [this, local_page_ptrs](u32 addr) -> u32 {
        const u8* page = local_page_ptrs[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            u32 value;
            std::memcpy(&value, &page[addr & FASTINTERP_PAGE_MASK], 4);
            return value;
        }
        return memory_.Read32(addr);
    };

    auto MemWrite8 = [this, local_page_ptrs](u32 addr, u8 value) {
        u8* page = local_page_ptrs[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            page[addr & FASTINTERP_PAGE_MASK] = value;
            return;
        }
        memory_.Write8(addr, value);
    };

    auto MemWrite16 = [this, local_page_ptrs](u32 addr, u16 value) {
        u8* page = local_page_ptrs[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            std::memcpy(&page[addr & FASTINTERP_PAGE_MASK], &value, 2);
            return;
        }
        memory_.Write16(addr, value);
    };

    auto MemWrite32 = [this, local_page_ptrs](u32 addr, u32 value) {
        u8* page = local_page_ptrs[addr >> FASTINTERP_PAGE_BITS];
        if (__builtin_expect(page != nullptr, 1)) {
            std::memcpy(&page[addr & FASTINTERP_PAGE_MASK], &value, 4);
            return;
        }
        memory_.Write32(addr, value);
    };

    // Entry guard: poisoned blocks (inst_count = 0 from InvalidateRange/Clear)
    // must not execute their stale instructions.
    if (inst >= end)
        goto done;
    goto* dispatch_table[static_cast<size_t>(inst->opcode)];

    // ========================================================================
    // Instruction Handlers
    // ========================================================================
    // Each handlers/*.inc is #included here and becomes part of ExecuteBlock().
    // The handler environment: `inst`, `executed`, GET_PC()/SET_PC(), the MEM_*
    // macros and MemRead*/MemWrite* lambdas, GetOp2/GetOp2Fast, and the `chain`/
    // `done` exit labels. Every handler adds its ticks to `executed` and leaves
    // via a DISPATCH macro or `goto chain`/`goto done`; no handler may read
    // regs[15] as a source (see PC-source elimination, fastinterp_decode.cpp).

    // clang-format off: arm_alu.inc defines ALU_DISPATCH for arm_alu_s.inc,
    // so these are not sortable
#define HANDLE_BEGIN(name) handle_##name:
#define FLAGS_READY() ((void)0)
#define MT_RETRY_SLOW_IF(name, cond) ((void)0)
#define MT_PAGE_CHECK(name, addr) ((void)0)
#define MemRead8P(addr) MemRead8(addr)
#define MemRead16P(addr) MemRead16(addr)
#define MemRead32P(addr) MemRead32(addr)
#define MemWrite8P(addr, value) MemWrite8((addr), (value))
#define MemWrite16P(addr, value) MemWrite16((addr), (value))
#define MemWrite32P(addr, value) MemWrite32((addr), (value))
#define GOTO_CHAIN() goto chain
#define GOTO_DONE() goto done
#include "handlers/special.inc"
#include "handlers/arm_alu.inc"
#include "handlers/arm_alu_s.inc"
#include "handlers/arm_multiply.inc"
#include "handlers/arm_loadstore.inc"
#include "handlers/arm_branch.inc"
#include "handlers/arm_misc.inc"
#include "handlers/arm_vfp.inc"
#include "handlers/thumb16.inc"
#include "handlers/thumb32.inc"
#include "handlers/fused.inc"
#undef FLAGS_READY
#undef MT_RETRY_SLOW_IF
#undef MT_PAGE_CHECK
#undef MemRead8P
#undef MemRead16P
#undef MemRead32P
#undef MemWrite8P
#undef MemWrite16P
#undef MemWrite32P
#undef HANDLE_BEGIN
#undef GOTO_CHAIN
#undef GOTO_DONE
    // clang-format on

chain:
    SYNC_PC();

    // Try to chain to the next block instead of returning to Run()
    if (chain_count < MAX_CHAINS) {
        u32 next_pc = local_pc;

        // Self-loop fast path: branch back to the same block (tight loops)
        if (next_pc == block->start_pc) {
            chain_count++;
            block->exec_count++;
            inst = block->instructions.data();
            end = inst + block->inst_count;
            if (inst < end) {
                goto* dispatch_table[static_cast<size_t>(inst->opcode)];
            }
        }

        // Fast path: use cached chain target if it matches
        BasicBlock* next = block->chain_target;
        if (next && next->start_pc == next_pc && next->IsThumb() == state_.thumb_mode) {
            chain_count++;
            block->exec_count++;
            block = next;
            inst = block->instructions.data();
            end = inst + block->inst_count;
            if (inst < end) {
                goto* dispatch_table[static_cast<size_t>(inst->opcode)];
            }
        }

        // Slow path: look up next block
        // Only cache if we don't already have a chain_target (don't thrash on alternating branches)
        next = cache_.Lookup(next_pc);
        if (next && next->IsThumb() == state_.thumb_mode) {
            if (!block->chain_target) {
                block->chain_target = next; // Cache for next time
            }
            chain_count++;
            block->exec_count++;
            block = next;
            inst = block->instructions.data();
            end = inst + block->inst_count;
            if (inst < end) {
                goto* dispatch_table[static_cast<size_t>(inst->opcode)];
            }
        }
    }

done:
    SYNC_PC();
    block->exec_count++;
    // Track and reoptimize hot block when threshold is first reached. The chain
    // paths increment exec_count without this check, so a self-chaining block
    // strides past the exact threshold - compare with >= (IsHot() prevents
    // repeat triggers).
    if (block->exec_count >= HOT_BLOCK_THRESHOLD && !block->IsHot()) {
        block->SetHot();
        fusion_stats_.hot_blocks_detected++;
        if (!disable_reoptimization_) {
            ReoptimizeHotBlock(block);
        }
    }

#undef GET_PC
#undef SET_PC
#undef SYNC_PC
#undef DISPATCH
#undef CHECK_COND
#undef ADVANCE_AND_DISPATCH
#undef MEM_READ8
#undef MEM_READ16
#undef MEM_READ32
#undef MEM_WRITE8
#undef MEM_WRITE16
#undef MEM_WRITE32

    return executed;
}

#endif // FASTINTERP_MUSTTAIL

// ============================================================================
// Condition Check
// ============================================================================

bool ARM_FastInterp::CheckCondition(u8 cond) {
    state_.lazy_flags.Materialize();
    return CondPassed(cond, state_.lazy_flags.nzcv);
}

// ============================================================================
// Barrel Shifter
// ============================================================================

// For immediate shifts, amount==0 has special meanings:
// LSL #0 = no shift (carry unchanged), LSR/ASR #0 = #32, ROR #0 = RRX
u32 ARM_FastInterp::ShiftImm(u32 value, ShiftType type, u8 amount, bool& carry_out) {
    switch (type) {
    case ShiftType::LSL:
        if (amount == 0) {
            carry_out = state_.lazy_flags.GetC();
            return value;
        }
        if (amount >= 32) {
            carry_out = (amount == 32) ? (value & 1) : false;
            return 0;
        }
        carry_out = (value >> (32 - amount)) & 1;
        return value << amount;

    case ShiftType::LSR:
        // LSR #0 encodes LSR #32
        if (amount == 0) {
            amount = 32;
        }
        if (amount >= 32) {
            carry_out = (amount == 32) ? ((value >> 31) & 1) : false;
            return 0;
        }
        carry_out = (value >> (amount - 1)) & 1;
        return value >> amount;

    case ShiftType::ASR:
        // ASR #0 encodes ASR #32
        if (amount == 0) {
            amount = 32;
        }
        if (amount >= 32) {
            carry_out = (value >> 31) & 1;
            return static_cast<u32>(static_cast<s32>(value) >> 31);
        }
        carry_out = (value >> (amount - 1)) & 1;
        return static_cast<u32>(static_cast<s32>(value) >> amount);

    case ShiftType::ROR:
        if (amount == 0) {
            // RRX: rotate right extended (through carry)
            carry_out = value & 1;
            return (state_.lazy_flags.GetC() ? 0x80000000 : 0) | (value >> 1);
        }
        amount &= 31;
        if (amount == 0) {
            carry_out = (value >> 31) & 1;
            return value;
        }
        carry_out = (value >> (amount - 1)) & 1;
        return (value >> amount) | (value << (32 - amount));

    default:
        carry_out = false;
        return value;
    }
}

u32 ARM_FastInterp::ShiftReg(u32 value, ShiftType type, u8 amount, bool& carry_out) {
    // Register-specified shift amount (bottom byte only; amount is already u8)
    if (amount == 0) {
        carry_out = state_.lazy_flags.GetC();
        return value;
    }
    return ShiftImm(value, type, amount, carry_out);
}

// Fast shift without carry computation (for non-flag-setting operations)
u32 ARM_FastInterp::ShiftNoCarry(u32 value, ShiftType type, u8 amount) {
    switch (type) {
    case ShiftType::LSL:
        if (amount == 0)
            return value;
        if (amount >= 32)
            return 0;
        return value << amount;

    case ShiftType::LSR:
        if (amount == 0)
            amount = 32; // LSR #0 encodes LSR #32
        if (amount >= 32)
            return 0;
        return value >> amount;

    case ShiftType::ASR:
        if (amount == 0)
            amount = 32; // ASR #0 encodes ASR #32
        if (amount >= 32)
            return static_cast<u32>(static_cast<s32>(value) >> 31);
        return static_cast<u32>(static_cast<s32>(value) >> amount);

    case ShiftType::ROR:
        if (amount == 0) {
            // RRX - need carry for this, fall back to slow path
            bool carry;
            return ShiftImm(value, type, amount, carry);
        }
        amount &= 31;
        if (amount == 0)
            return value;
        return (value >> amount) | (value << (32 - amount));

    default:
        return value;
    }
}

// ============================================================================
// Memory Access
// ============================================================================
// Plain forwards to the memory system, for decode-time access (ExecuteBlock
// uses the MEM_* fast paths instead).

// Decode reads code a word at a time from mapped pages: take the page directly (what
// MemorySystem::Read does first), and leave unmapped pages, MMIO and the like to it.
u16 ARM_FastInterp::ReadMemory16(u32 addr) {
    if (const u8* page = state_.page_pointers[addr >> FASTINTERP_PAGE_BITS]) {
        u16 value;
        std::memcpy(&value, page + (addr & FASTINTERP_PAGE_MASK), sizeof(value));
        return value;
    }
    return memory_.Read16(addr);
}

u32 ARM_FastInterp::ReadMemory32(u32 addr) {
    // An access over the end of a page is left to the memory system
    if ((addr & FASTINTERP_PAGE_MASK) <= FASTINTERP_PAGE_MASK - 3) {
        if (const u8* page = state_.page_pointers[addr >> FASTINTERP_PAGE_BITS]) {
            u32 value;
            std::memcpy(&value, page + (addr & FASTINTERP_PAGE_MASK), sizeof(value));
            return value;
        }
    }
    return memory_.Read32(addr);
}

// ============================================================================
// Cache, Page Table & Register Accessors
// ============================================================================

void ARM_FastInterp::ClearInstructionCache() {
    const u64 t0 = NowNs();
    cache_.Clear();
    code_stats_.clears++;
    code_stats_.clear_ns += NowNs() - t0;
}

void ARM_FastInterp::InvalidateCacheRange(u32 start_address, std::size_t length) {
    const u64 t0 = NowNs();
    const bool scanned = cache_.InvalidateRange(start_address, static_cast<u32>(length));
    code_stats_.invalidates++;
    code_stats_.invalidate_scans += scanned ? 1 : 0;
    code_stats_.invalidate_ns += NowNs() - t0;
}

void ARM_FastInterp::ClearExclusiveState() {
    exclusive_.valid = false;
}

void ARM_FastInterp::SetPageTable(const std::shared_ptr<Memory::PageTable>& page_table) {
    // The kernel calls this on every context switch, almost always with the
    // same page table. Only reset when the address space actually changes;
    // flushing the block cache every switch would re-decode all hot code.
    if (page_table_ == page_table) {
        return;
    }
    page_table_ = page_table;
    if (page_table) {
        state_.page_pointers = page_table->GetPointerArray().data();
    } else {
        state_.page_pointers = empty_page_table; // Never null
    }
    ClearInstructionCache();
}

std::shared_ptr<Memory::PageTable> ARM_FastInterp::GetPageTable() const {
    return page_table_;
}

void ARM_FastInterp::SetPC(u32 addr) {
    state_.thumb_mode = (addr & 1) != 0;
    state_.SetPC(addr & ~1u);
}

u32 ARM_FastInterp::GetPC() const {
    return state_.PC();
}

u32 ARM_FastInterp::GetReg(int index) const {
    return state_.regs[index];
}

void ARM_FastInterp::SetReg(int index, u32 value) {
    state_.regs[index] = value;
}

u32 ARM_FastInterp::GetVFPReg(int index) const {
    return state_.vfp_regs[index];
}

void ARM_FastInterp::SetVFPReg(int index, u32 value) {
    state_.vfp_regs[index] = value;
}

u32 ARM_FastInterp::GetVFPSystemReg(VFPSystemRegister reg) const {
    switch (reg) {
    case VFP_FPSCR:
        return state_.fpscr;
    case VFP_FPEXC:
        return state_.fpexc;
    default:
        return 0;
    }
}

void ARM_FastInterp::SetVFPSystemReg(VFPSystemRegister reg, u32 value) {
    switch (reg) {
    case VFP_FPSCR:
        state_.fpscr = value;
        break;
    case VFP_FPEXC:
        state_.fpexc = value;
        break;
    default:
        break;
    }
}

u32 ARM_FastInterp::GetCPSR() const {
    // Need to materialize lazy flags for const access
    LazyFlags& flags = const_cast<LazyFlags&>(state_.lazy_flags);
    u32 cpsr = flags.GetPacked() | (state_.cpsr_other & 0x0FFFFFFF);
    // Merge T from thumb_mode, as in InterpreterState::GetCPSR
    cpsr = (cpsr & ~(1u << 5)) | (static_cast<u32>(state_.thumb_mode) << 5);
    return cpsr;
}

void ARM_FastInterp::SetCPSR(u32 cpsr) {
    state_.SetCPSR(cpsr);
    state_.thumb_mode = (cpsr >> 5) & 1;
}

u32 ARM_FastInterp::GetCP15Register(CP15Register reg) const {
    switch (reg) {
    case CP15_THREAD_UPRW:
        return state_.cp15_thread_uprw;
    case CP15_THREAD_URO:
        return state_.cp15_thread_uro;
    default:
        return 0;
    }
}

void ARM_FastInterp::SetCP15Register(CP15Register reg, u32 value) {
    switch (reg) {
    case CP15_THREAD_UPRW:
        state_.cp15_thread_uprw = value;
        break;
    case CP15_THREAD_URO:
        state_.cp15_thread_uro = value;
        break;
    default:
        break;
    }
}

void ARM_FastInterp::SaveContext(ThreadContext& ctx) {
    for (int i = 0; i < 16; i++) {
        ctx.cpu_registers[i] = state_.regs[i];
    }
    ctx.cpsr = GetCPSR();
    for (int i = 0; i < 64; i++) {
        ctx.fpu_registers[i] = state_.vfp_regs[i];
    }
    ctx.fpscr = state_.fpscr;
    ctx.fpexc = state_.fpexc;
}

void ARM_FastInterp::LoadContext(const ThreadContext& ctx) {
    for (int i = 0; i < 16; i++) {
        state_.regs[i] = ctx.cpu_registers[i];
    }
    SetCPSR(ctx.cpsr);
    for (int i = 0; i < 64; i++) {
        state_.vfp_regs[i] = ctx.fpu_registers[i];
    }
    state_.fpscr = ctx.fpscr;
    state_.fpexc = ctx.fpexc;
}

void ARM_FastInterp::PrepareReschedule() {
    halted_ = true;
}

} // namespace Core::FastInterp
