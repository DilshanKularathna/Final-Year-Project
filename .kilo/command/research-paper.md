---
description: Research & thesis workflow with accuracy gate, zero source edits
agent: code
model: google/gemini-4-hydrogen
skills:
  - academic-research-rigor
  - adversarial-verification-gate
---

# /research-paper — Research & Thesis Workflow

Read-only research and documentation workflow. **Zero source code edits** in `smorphi_sim/`, `multi_robot_platformio/`, or `hamap/`. Delegates only to `@explore` and `@sim-specialist` for analysis, then `@robotics-review` (Kilo Auto Free) for accuracy, with Google as fallback and OpenRouter only if its free quota is available.

## Step 1: Explore (read-only analysis)
Spawn `@explore` to map relevant domain:
```
> task tool: explore -- "Map all modules, parameters, equations, and experimental results in [target: hamap/ | smorphi_sim/ | docs/]. Return file paths, key constants, math notation used, and any existing benchmark numbers."
```

## Step 2: Formal Math & Architecture Design (direct, read-only)
- Define formal mathematical notation for all algorithms (LaTeX-compatible)
- Specify baseline comparisons: standard Nav2/ORCA vs HAMAP human-aware adaptation
- Define explicit evaluation metrics:
  - Minimum human clearance distance
  - Collision rate
  - Task completion time
  - Path smoothness
  - Compute latency
- Design ablation study structure (with/without keepout, with/without budget, etc.)
- Document assumptions and limitations per equation

## Step 3: Experiment Design (read-only)
- Define seeded scenarios with deterministic RNG seeds
- Specify identical world, seeds, and task stream for all baselines
- Mark all unrun experiments clearly as `[PENDING EXPERIMENT]`
- Do NOT fabricate any benchmark numbers or results

## Step 4: Accuracy Gate (MANDATORY)
Run `@robotics-review` (model: `kilo-auto/free`, read-only) on all documentation:
```
> task tool: robotics-review -- "Audit research documentation for: mathematical correctness, baseline comparison validity, metric definitions, ablation completeness, no fabricated results, all unrun experiments marked [PENDING EXPERIMENT]. Report findings with severity."
```
Fix any CRITICAL/MAJOR issues before finishing.

## Usage
```
/research-paper "Draft human-aware risk map section for thesis chapter 3"
/research-paper "Design ablation study for keepout vs no-keepout comparison"
/research-paper "Document HAMAP risk equation and baseline comparisons"
```
