# scad-mcp Agent Eval Suite

Agent-level evaluation suite for `scad-mcp`, executed by the pure-Rust `print-evals` runner (no Python or Node).

## Tasks (`tasks.json`)

| Task ID | Category | Difficulty | What It Tests |
| --- | --- | --- | --- |
| `parametric-bracket` | design-from-scratch | easy | Parametric L-bracket with gusset, M4 holes, DFM overhang <= 2%, `.3mf` export |
| `snap-fit-enclosure` | multi-part-assembly | medium | Named `part("base")` + `part("lid")`, 0.15–0.45 mm radial clearance, `collision=0` |
| `fix-broken-enclosure` | debug-and-repair | medium | Diagnosing & fixing 0.60 mm thin wall + base/lid collision in `broken_box.scad` |
| `section-hole-audit` | inspection-and-edit | medium | Measuring bores via `section` into `audit.json`, then enlarging center bore to 12 mm |
| `overhang-dfm-redesign` | dfm-optimization | medium | Fixing 14.5% / 30 mm overhang in `bad_overhang.scad` while preserving 4 mounting holes |
| `kinematic-hinge-sweep` | kinematic-assembly | hard | 2-part hinged lever verified with `eval` `move` kinematic sweep |
| `parametric-sizes-export` | parametric-variants | easy | Single `.scad` exported at two `-D` sizes (`cup_small.stl`, `cup_large.stl`) |
| `non-manifold-repair` | debug-and-repair | easy | Detecting `WT=open NM=1` in `non_manifold.scad` and repairing into a single solid |

## Usage

```bash
# List tasks
./evals/run.sh --list

# Validate fixtures, scad-mcp binary, and parsers (no LLM tokens spent)
./evals/run.sh --validate

# Run against Claude Code or Codex CLI
./evals/run.sh --agent claude
./evals/run.sh --agent codex --task fix-broken-enclosure

# Run against any custom agent CLI
./evals/run.sh --agent cmd --agent-cmd 'my-agent --prompt-file {PROMPT_FILE}'

# Grade an existing workspace directory (e.g. from Antigravity or manual testing)
./evals/run.sh --grade-dir /path/to/workspace --task snap-fit-enclosure
```
