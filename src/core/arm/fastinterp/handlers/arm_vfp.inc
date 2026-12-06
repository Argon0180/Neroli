// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv2 or any later version
// Refer to the misc/licenses/gplv2.txt file included.

// VFP (Floating Point) handlers: Register transfers (VmovArmToS, etc.),
//     Single precision (VaddS, VsubS, etc.), Double precision (VaddD, etc.),
//     Comparison (VcmpS, VcmpD, etc.), Conversion (VcvtSToInt, etc.),
//     Load/Store (VldrS, VstrS, VldrD, VstrD)

// Helper macros for VFP register access (bit_cast/memcpy: no aliasing UB).
// #undef'd at the bottom of this file.
#define VFP_S_READ(idx) (std::bit_cast<float>(state_.vfp_regs[(idx)]))
#define VFP_S_WRITE(idx, val) \
    (state_.vfp_regs[(idx)] = std::bit_cast<u32>(static_cast<float>(val)))
#define VFP_S_READ_U32(idx) (state_.vfp_regs[(idx)])
#define VFP_S_WRITE_U32(idx, val) (state_.vfp_regs[(idx)] = (val))

// D-registers are stored as two consecutive u32 halves in vfp_regs
#define VFP_D_READ(idx) ({ \
    double vfp_d_read_tmp_; \
    std::memcpy(&vfp_d_read_tmp_, &state_.vfp_regs[(idx) * 2], sizeof(vfp_d_read_tmp_)); \
    vfp_d_read_tmp_; \
})
#define VFP_D_WRITE(idx, val) do { \
    double vfp_d_tmp_ = (val); \
    std::memcpy(&state_.vfp_regs[(idx) * 2], &vfp_d_tmp_, sizeof(vfp_d_tmp_)); \
} while(0)

// VFP Register Transfer: VMOV ARM to single VFP
HANDLE_BEGIN(VmovArmToS)
    CHECK_COND();
    VFP_S_WRITE_U32(inst->vfp.sd, state_.regs[inst->vfp.rt]);
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmovSToArm)
    CHECK_COND();
    state_.regs[inst->vfp.rt] = VFP_S_READ_U32(inst->vfp.sd);
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmovArmToD)
    CHECK_COND();
    state_.vfp_regs[inst->vfp.sd * 2] = state_.regs[inst->vfp.rt];
    state_.vfp_regs[inst->vfp.sd * 2 + 1] = state_.regs[inst->vfp.rt2];
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmovDToArm)
    CHECK_COND();
    state_.regs[inst->vfp.rt] = state_.vfp_regs[inst->vfp.sd * 2];
    state_.regs[inst->vfp.rt2] = state_.vfp_regs[inst->vfp.sd * 2 + 1];
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(Vmrs)
    CHECK_COND();
    if (inst->vfp.rt == 15) {
        // Move FPSCR flags to CPSR (APSR_nzcv); SetPacked masks to bits 31-28
        state_.lazy_flags.SetPacked(state_.fpscr);
    } else {
        state_.regs[inst->vfp.rt] = state_.fpscr;
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(Vmsr)
    CHECK_COND();
    state_.fpscr = state_.regs[inst->vfp.rt];
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VaddS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, VFP_S_READ(inst->vfp.sn) + VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VsubS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, VFP_S_READ(inst->vfp.sn) - VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmulS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, VFP_S_READ(inst->vfp.sn) * VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VdivS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, VFP_S_READ(inst->vfp.sn) / VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmlaS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, VFP_S_READ(inst->vfp.sd) + VFP_S_READ(inst->vfp.sn) * VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmlsS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, VFP_S_READ(inst->vfp.sd) - VFP_S_READ(inst->vfp.sn) * VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnmlaS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, -VFP_S_READ(inst->vfp.sd) - VFP_S_READ(inst->vfp.sn) * VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnmlsS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, -VFP_S_READ(inst->vfp.sd) + VFP_S_READ(inst->vfp.sn) * VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnmulS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, -(VFP_S_READ(inst->vfp.sn) * VFP_S_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VabsS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, std::fabs(VFP_S_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnegS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, -VFP_S_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VsqrtS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, std::sqrt(VFP_S_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmovS)
    CHECK_COND();
    VFP_S_WRITE_U32(inst->vfp.sd, VFP_S_READ_U32(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

// Expanded constant precomputed at decode into vimm.lo
HANDLE_BEGIN(VmovImmS)
    CHECK_COND();
    VFP_S_WRITE_U32(inst->vimm.sd, inst->vimm.lo);
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VaddD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, VFP_D_READ(inst->vfp.sn) + VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VsubD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, VFP_D_READ(inst->vfp.sn) - VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmulD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, VFP_D_READ(inst->vfp.sn) * VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VdivD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, VFP_D_READ(inst->vfp.sn) / VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmlaD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, VFP_D_READ(inst->vfp.sd) + VFP_D_READ(inst->vfp.sn) * VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmlsD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, VFP_D_READ(inst->vfp.sd) - VFP_D_READ(inst->vfp.sn) * VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnmlaD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, -VFP_D_READ(inst->vfp.sd) - VFP_D_READ(inst->vfp.sn) * VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnmlsD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, -VFP_D_READ(inst->vfp.sd) + VFP_D_READ(inst->vfp.sn) * VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnmulD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, -(VFP_D_READ(inst->vfp.sn) * VFP_D_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VabsD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, std::fabs(VFP_D_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VnegD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, -VFP_D_READ(inst->vfp.sm));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VsqrtD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, std::sqrt(VFP_D_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VmovD)
    CHECK_COND();
    state_.vfp_regs[inst->vfp.sd * 2] = state_.vfp_regs[inst->vfp.sm * 2];
    state_.vfp_regs[inst->vfp.sd * 2 + 1] = state_.vfp_regs[inst->vfp.sm * 2 + 1];
    ADVANCE_AND_DISPATCH();

// Expanded constant precomputed at decode into vimm.lo/hi
HANDLE_BEGIN(VmovImmD)
    CHECK_COND();
    state_.vfp_regs[inst->vimm.sd * 2] = inst->vimm.lo;
    state_.vfp_regs[inst->vimm.sd * 2 + 1] = inst->vimm.hi;
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcmpS)
    CHECK_COND();
    {
        float a = VFP_S_READ(inst->vfp.sd);
        float b = VFP_S_READ(inst->vfp.sm);
        u32 flags = 0;
        if (std::isnan(a) || std::isnan(b)) {
            flags = 0x30000000;  // C=1, V=1 (unordered)
        } else if (a == b) {
            flags = 0x60000000;  // Z=1, C=1
        } else if (a < b) {
            flags = 0x80000000;  // N=1
        } else {
            flags = 0x20000000;  // C=1
        }
        state_.fpscr = (state_.fpscr & 0x0FFFFFFF) | flags;
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcmpD)
    CHECK_COND();
    {
        double a = VFP_D_READ(inst->vfp.sd);
        double b = VFP_D_READ(inst->vfp.sm);
        u32 flags = 0;
        if (std::isnan(a) || std::isnan(b)) {
            flags = 0x30000000;  // C=1, V=1 (unordered)
        } else if (a == b) {
            flags = 0x60000000;  // Z=1, C=1
        } else if (a < b) {
            flags = 0x80000000;  // N=1
        } else {
            flags = 0x20000000;  // C=1
        }
        state_.fpscr = (state_.fpscr & 0x0FFFFFFF) | flags;
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcmpzS)
    CHECK_COND();
    {
        float a = VFP_S_READ(inst->vfp.sd);
        u32 flags = 0;
        if (std::isnan(a)) {
            flags = 0x30000000;  // C=1, V=1 (unordered)
        } else if (a == 0.0f) {
            flags = 0x60000000;  // Z=1, C=1
        } else if (a < 0.0f) {
            flags = 0x80000000;  // N=1
        } else {
            flags = 0x20000000;  // C=1
        }
        state_.fpscr = (state_.fpscr & 0x0FFFFFFF) | flags;
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcmpzD)
    CHECK_COND();
    {
        double a = VFP_D_READ(inst->vfp.sd);
        u32 flags = 0;
        if (std::isnan(a)) {
            flags = 0x30000000;  // C=1, V=1 (unordered)
        } else if (a == 0.0) {
            flags = 0x60000000;  // Z=1, C=1
        } else if (a < 0.0) {
            flags = 0x80000000;  // N=1
        } else {
            flags = 0x20000000;  // C=1
        }
        state_.fpscr = (state_.fpscr & 0x0FFFFFFF) | flags;
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcvtSToInt)
    CHECK_COND();
    {
        float val = VFP_S_READ(inst->vfp.sm);
        // VCVT truncates towards zero; the cast does that directly. Out-of-range/NaN
        // values rely on ARM64 fcvtzs/fcvtzu saturation, matching VFP semantics.
        s32 result;
        if (inst->vfp.flags & 1) {
            // Unsigned
            result = static_cast<s32>(static_cast<u32>(val));
        } else {
            // Signed
            result = static_cast<s32>(val);
        }
        VFP_S_WRITE_U32(inst->vfp.sd, static_cast<u32>(result));
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcvtIntToS)
    CHECK_COND();
    {
        u32 bits = VFP_S_READ_U32(inst->vfp.sm);
        float result;
        if (inst->vfp.flags & 1) {
            // Unsigned
            result = static_cast<float>(bits);
        } else {
            // Signed
            result = static_cast<float>(static_cast<s32>(bits));
        }
        VFP_S_WRITE(inst->vfp.sd, result);
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcvtDToS)
    CHECK_COND();
    VFP_S_WRITE(inst->vfp.sd, static_cast<float>(VFP_D_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcvtSToD)
    CHECK_COND();
    VFP_D_WRITE(inst->vfp.sd, static_cast<double>(VFP_S_READ(inst->vfp.sm)));
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcvtDToInt)
    CHECK_COND();
    {
        double val = VFP_D_READ(inst->vfp.sm);
        // VCVT truncates towards zero; the cast does that directly. Out-of-range/NaN
        // values rely on ARM64 fcvtzs/fcvtzu saturation, matching VFP semantics.
        s32 result;
        if (inst->vfp.flags & 1) {
            // Unsigned
            result = static_cast<s32>(static_cast<u32>(val));
        } else {
            // Signed
            result = static_cast<s32>(val);
        }
        VFP_S_WRITE_U32(inst->vfp.sd, static_cast<u32>(result));
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VcvtIntToD)
    CHECK_COND();
    {
        u32 bits = VFP_S_READ_U32(inst->vfp.sm);
        double result;
        if (inst->vfp.flags & 1) {
            // Unsigned
            result = static_cast<double>(bits);
        } else {
            // Signed
            result = static_cast<double>(static_cast<s32>(bits));
        }
        VFP_D_WRITE(inst->vfp.sd, result);
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VldrS)
    CHECK_COND();
    {
        u32 addr = state_.regs[inst->vfp.rn] + inst->vfp.offset;
        VFP_S_WRITE_U32(inst->vfp.sd, MemRead32(addr));
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VstrS)
    CHECK_COND();
    {
        u32 addr = state_.regs[inst->vfp.rn] + inst->vfp.offset;
        MemWrite32(addr, VFP_S_READ_U32(inst->vfp.sd));
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VldrD)
    CHECK_COND();
    {
        u32 addr = state_.regs[inst->vfp.rn] + inst->vfp.offset;
        MT_PAGE_CHECK(VldrD, addr);
        MT_PAGE_CHECK(VldrD, addr + 4);
        state_.vfp_regs[inst->vfp.sd * 2] = MemRead32P(addr);
        state_.vfp_regs[inst->vfp.sd * 2 + 1] = MemRead32P(addr + 4);
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VstrD)
    CHECK_COND();
    {
        u32 addr = state_.regs[inst->vfp.rn] + inst->vfp.offset;
        MT_PAGE_CHECK(VstrD, addr);
        MT_PAGE_CHECK(VstrD, addr + 4);
        MemWrite32P(addr, state_.vfp_regs[inst->vfp.sd * 2]);
        MemWrite32P(addr + 4, state_.vfp_regs[inst->vfp.sd * 2 + 1]);
    }
    ADVANCE_AND_DISPATCH();

// vfp.sd = first Sd register, vfp.sn = count, vfp.rn = base register
// vfp.flags: bit 0 = writeback, bit 1 = DB mode
HANDLE_BEGIN(VldmS)
    CHECK_COND();
    {
        u32 count = inst->vfp.sn;
        u32 first_reg = inst->vfp.sd;
        bool writeback = inst->vfp.flags & 1;
        bool decrement = inst->vfp.flags & 2;
        u32 base = state_.regs[inst->vfp.rn];
        u32 addr = decrement ? (base - count * 4) : base;

        for (u32 i = 0; i < count; i++) {
            VFP_S_WRITE_U32(first_reg + i, MemRead32(addr));
            addr += 4;
        }

        if (writeback) {
            state_.regs[inst->vfp.rn] = decrement ? (base - count * 4) : (base + count * 4);
        }
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VstmS)
    CHECK_COND();
    {
        u32 count = inst->vfp.sn;
        u32 first_reg = inst->vfp.sd;
        bool writeback = inst->vfp.flags & 1;
        bool decrement = inst->vfp.flags & 2;
        u32 base = state_.regs[inst->vfp.rn];
        u32 addr = decrement ? (base - count * 4) : base;

        for (u32 i = 0; i < count; i++) {
            MemWrite32(addr, VFP_S_READ_U32(first_reg + i));
            addr += 4;
        }

        if (writeback) {
            state_.regs[inst->vfp.rn] = decrement ? (base - count * 4) : (base + count * 4);
        }
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VldmD)
    CHECK_COND();
    {
        u32 count = inst->vfp.sn;
        u32 first_reg = inst->vfp.sd;
        bool writeback = inst->vfp.flags & 1;
        bool decrement = inst->vfp.flags & 2;
        u32 base = state_.regs[inst->vfp.rn];
        u32 addr = decrement ? (base - count * 8) : base;

        for (u32 i = 0; i < count; i++) {
            state_.vfp_regs[(first_reg + i) * 2] = MemRead32(addr);
            state_.vfp_regs[(first_reg + i) * 2 + 1] = MemRead32(addr + 4);
            addr += 8;
        }

        if (writeback) {
            state_.regs[inst->vfp.rn] = decrement ? (base - count * 8) : (base + count * 8);
        }
    }
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(VstmD)
    CHECK_COND();
    {
        u32 count = inst->vfp.sn;
        u32 first_reg = inst->vfp.sd;
        bool writeback = inst->vfp.flags & 1;
        bool decrement = inst->vfp.flags & 2;
        u32 base = state_.regs[inst->vfp.rn];
        u32 addr = decrement ? (base - count * 8) : base;

        for (u32 i = 0; i < count; i++) {
            MemWrite32(addr, state_.vfp_regs[(first_reg + i) * 2]);
            MemWrite32(addr + 4, state_.vfp_regs[(first_reg + i) * 2 + 1]);
            addr += 8;
        }

        if (writeback) {
            state_.regs[inst->vfp.rn] = decrement ? (base - count * 8) : (base + count * 8);
        }
    }
    ADVANCE_AND_DISPATCH();

#undef VFP_S_READ
#undef VFP_S_WRITE
#undef VFP_S_READ_U32
#undef VFP_S_WRITE_U32
#undef VFP_D_READ
#undef VFP_D_WRITE
