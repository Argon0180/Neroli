# FastInterp: tail-call dispatch (FASTINTERP_MUSTTAIL)

Clang only (`[[clang::musttail]]`). CMake option `FASTINTERP_MUSTTAIL` (default ON with Clang);
OFF gives the original computed-goto loop. The startup log says which one is running
("tail-call dispatch" / "computed-goto dispatch").

* One function per opcode (`ARM_FastInterp::Mt::mt_<Name>`), each ending in a tail call to the next
  handler through `Mt::table`. The interpreter, the instruction, the PC and the ticks travel in the
  argument registers; the block being run and the chain count are members (`mt_block_`,
  `mt_chain_count_`).
* The handler bodies are the *same files* (`handlers/*.inc`) for both loops. `HANDLE_BEGIN(name)`
  is a label in the goto loop and the start of a function here; `GOTO_CHAIN()` / `GOTO_DONE()` are a
  `goto` or a tail call; `FLAGS_READY()` is nothing in the goto loop.
* `FLAGS_READY()` (start of a handler that reads the old flags) and `CHECK_COND()` evaluate lazy
  flags out of line and start the handler again, so the common handler needs no stack frame.
  Out-of-line calls on a handler's main path force a frame (a dozen loads and stores per
  instruction), so keep slow paths out of line and cold. Handlers that still start with a frame:
  the loads and stores whose slow page path rejoins the main path (Thumb loads, register-offset
  Ldr/Str, VLDR/VSTR D, LDRD/STRD). Check with `objdump` after changes (`stp x29, x30` as the first
  instruction).
* Test: `tests/run_integration_test.sh [iterations] [seed]` builds the interpreter both ways with
  clang (cross-compiling under qemu on x86_64) and compares everything the blocks leave behind.
