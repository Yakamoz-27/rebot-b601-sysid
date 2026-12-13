# CLAUDE.md

Read [AGENTS.md](AGENTS.md) first (Chinese: [AGENTS_zh.md](AGENTS_zh.md)): it is the guide for reproducing this repository with an agent (what to run, the
expected results, the real-arm rules and how to report).

The short version:
- Run `python repro/check.py` first. It covers levels 0-2, needs no hardware and must pass all checks.
- The real arm moves only after the person in the conversation says yes to that specific run, with someone at the
  arm, and with no other program on the CAN bus.
- Set `--payload` to the real end effector.
- Never change parameters or expected values after seeing results. Report every run.
