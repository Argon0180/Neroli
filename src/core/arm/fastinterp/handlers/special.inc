// Copyright 2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv2 or any later version
// Refer to the misc/licenses/gplv2.txt file included.

// Special handlers: Invalid, Nop, EndBlock, PcSetup

HANDLE_BEGIN(Invalid)
    // Invalid instruction - stop execution
    GOTO_DONE();

HANDLE_BEGIN(Nop)
    ADVANCE_AND_DISPATCH();

HANDLE_BEGIN(EndBlock)
    // Synthetic block terminator (zero ticks): chain straight to the next block
    // instead of returning to Run().
    GOTO_CHAIN();

HANDLE_BEGIN(PcSetup)
    // Materialize the precomputed PC into regs[15] for the next instruction, which
    // reads R15 as a source and couldn't be folded at decode. Zero ticks; no PC advance.
    state_.regs[15] = inst->imm32;
    DISPATCH();
