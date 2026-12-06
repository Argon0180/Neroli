// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv2 or any later version
// Refer to the misc/licenses/gplv2.txt file included.

// ARM ALU handlers, non-S-variant: And, Eor, Sub, Rsb, Add, Adc, Sbc, Rsc, Orr,
//     Mov, Bic, Mvn (no flag updates), plus the Tst, Teq, Cmp, Cmn compares
//     (which have no non-S form and always update flags)

// When an ALU instruction writes to PC (R15), treat as a branch
#define ALU_DISPATCH() do { \
    if (__builtin_expect(inst->rd == 15, 0)) { \
        u32 new_pc = state_.regs[15]; \
        state_.thumb_mode = new_pc & 1; \
        SET_PC(new_pc & ~1u); \
        executed += inst->ticks; \
        GOTO_CHAIN(); \
    } \
    ADVANCE_AND_DISPATCH(); \
} while(0)

HANDLE_BEGIN(And) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] & op2;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Eor) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] ^ op2;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Sub) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] - op2;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Rsb) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = op2 - state_.regs[inst->dp.rn];
    ALU_DISPATCH();
}

HANDLE_BEGIN(Add) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] + op2;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Adc) {
    FLAGS_READY();
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    u32 c = state_.lazy_flags.GetC() ? 1 : 0;
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] + op2 + c;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Sbc) {
    FLAGS_READY();
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    u32 c = state_.lazy_flags.GetC() ? 1 : 0;
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] - op2 - (1 - c);
    ALU_DISPATCH();
}

HANDLE_BEGIN(Rsc) {
    FLAGS_READY();
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    u32 c = state_.lazy_flags.GetC() ? 1 : 0;
    state_.regs[inst->rd] = op2 - state_.regs[inst->dp.rn] - (1 - c);
    ALU_DISPATCH();
}

HANDLE_BEGIN(Tst) {
    FLAGS_READY();
    CHECK_COND();
    const u32 old_nzcv = state_.lazy_flags.GetPacked();
    bool carry = (old_nzcv >> 29) & 1;
    u32 op2 = GetOp2(carry);
    u32 op1 = state_.regs[inst->dp.rn];
#ifdef __aarch64__
    u32 nzcv;
    ARM64_TST(op1, op2, nzcv, ARM64_CV_SHIFTER(carry, old_nzcv));
    state_.lazy_flags.SetPacked(nzcv);
#else
    u32 result = op1 & op2;
    state_.lazy_flags.op = FlagOp::And;
    state_.lazy_flags.result = result;
    state_.lazy_flags.shifter_carry = carry ? 1 : 0;
#endif
    ADVANCE_AND_DISPATCH();
}

HANDLE_BEGIN(Teq) {
    FLAGS_READY();
    CHECK_COND();
    const u32 old_nzcv = state_.lazy_flags.GetPacked();
    bool carry = (old_nzcv >> 29) & 1;
    u32 op2 = GetOp2(carry);
    u32 op1 = state_.regs[inst->dp.rn];
#ifdef __aarch64__
    u32 nzcv;
    ARM64_TEQ(op1, op2, nzcv, ARM64_CV_SHIFTER(carry, old_nzcv));
    state_.lazy_flags.SetPacked(nzcv);
#else
    u32 result = op1 ^ op2;
    state_.lazy_flags.op = FlagOp::Eor;
    state_.lazy_flags.result = result;
    state_.lazy_flags.shifter_carry = carry ? 1 : 0;
#endif
    ADVANCE_AND_DISPATCH();
}

HANDLE_BEGIN(Cmp) {
    CHECK_COND();
    u32 op1 = state_.regs[inst->dp.rn];
    u32 op2 = GetOp2Fast();
#ifdef __aarch64__
    u32 nzcv;
    ARM64_CMP(op1, op2, nzcv);
    state_.lazy_flags.SetPacked(nzcv);
#else
    u32 result = op1 - op2;
    state_.lazy_flags.op = FlagOp::Cmp;
    state_.lazy_flags.result = result;
    state_.lazy_flags.operand1 = op1;
    state_.lazy_flags.operand2 = op2;
#endif
    ADVANCE_AND_DISPATCH();
}

HANDLE_BEGIN(Cmn) {
    CHECK_COND();
    u32 op1 = state_.regs[inst->dp.rn];
    u32 op2 = GetOp2Fast();
#ifdef __aarch64__
    u32 nzcv;
    ARM64_CMN(op1, op2, nzcv);
    state_.lazy_flags.SetPacked(nzcv);
#else
    u32 result = op1 + op2;
    state_.lazy_flags.op = FlagOp::Cmn;
    state_.lazy_flags.result = result;
    state_.lazy_flags.operand1 = op1;
    state_.lazy_flags.operand2 = op2;
#endif
    ADVANCE_AND_DISPATCH();
}

HANDLE_BEGIN(Orr) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] | op2;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Mov) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = op2;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Bic) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = state_.regs[inst->dp.rn] & ~op2;
    ALU_DISPATCH();
}

HANDLE_BEGIN(Mvn) {
    CHECK_COND();
    u32 op2 = GetOp2Fast();
    state_.regs[inst->rd] = ~op2;
    ALU_DISPATCH();
}
