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
  instruction), so keep slow paths out of line and cold, or tail-call them.
* Handlers that access memory at one address (`ThumbLdr*`/`ThumbStr*`, `Ldr`/`LdrB`/`Str`/`StrB`)
  use `MT_PAGE_CHECK(name, addr)` before any side effect: when the page has no direct pointer the
  handler starts again as its `<true>` instantiation (every handler is `template <bool kSlow>`, but
  only these ever use the `true` form, so nothing else is instantiated twice). The `<false>` form
  uses the page without a check (`MemRead32P` ...) and has no call, hence no frame. The register
  shift of `Ldr`/`Str` is inline there too; RRX (the one shift that needs the carry) starts the
  slow form. Do the check *before* the base register is written back.
* Handlers still starting with a frame (`stp x29, x30`): Invalid, ThumbSwi, Ldrd, Strd, Strexd,
  VldrD, VstrD (several accesses or cold). Check with `objdump` after changes.
* Test: `tests/run_integration_test.sh [iterations] [seed]` builds the interpreter both ways with
  clang (cross-compiling under qemu on x86_64) and compares everything the blocks leave behind.

## Todo

* Opcode profiles (`-DFASTINTERP_PROFILE=ON`, which logs the hottest opcodes and pairs): on hold.
  A profile is game specific, and Mario Kart 7 is not one of the hardest games to emulate. Use it
  later on the games that are hardest to run, then fuse the opcode pairs or speed up the opcodes
  that show up there. (The option exists on the `full-assembly-rewrite` branch, not here yet.)
* Compare builds with the frame limit raised until the thread is busy, not by "CPU ms per frame":
  at a light load iOS lowers the clock and that figure goes up (see the 400% runs of the compact
  block cache against the old one: 70% busy against 77%).
