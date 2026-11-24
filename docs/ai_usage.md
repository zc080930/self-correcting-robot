# AI usage

Record honestly how AI tools contributed to this project.

Suggested structure:

- **Tools used** — assistant/IDE, version or model name, date range.
- **Where it helped** — scaffolding, documentation, debugging hints, code review.
- **What was generated then modified** — list files and what changed afterwards.
- **What was written unaided** — the parts you designed and implemented yourself.
- **Verification** — how every AI-assisted change was checked: tests, experiments,
  numbers you can point at.

## Session log

### 2026-11-24 — S1-07 reset and the recovery-ablation design

- **Tools:** DeepSeek Harness assistant (deepseek-flash) inside VS Code + WSL2, 2026-11-24.
- **AI-drafted (not yet personally rewritten):** `control/reset.py`, `tests/test_reset.py`,
  `pytest.ini`, `evaluation/stats.py`, `tests/test_stats.py`, `docs/CLAIM.md`,
  `configs/exp_c_recovery.yaml`.
- **Verified before committing:** `pytest -q` -> 17 passed; mutation check (set `ctrl` to zero
  after reset) drifts 1.49 rad versus 6.6e-3 rad normally, so the reset test can actually fail.
- **Written unaided:** TODO — list here the parts typed and understood without a draft.
