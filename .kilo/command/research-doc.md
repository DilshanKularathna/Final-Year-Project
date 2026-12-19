---
description: Read-only documentation tasks using only @explore
agent: code
model: kilo-auto/free
---

# Research Documentation Pipeline

Execute documentation-only tasks using `@explore` for codebase mapping. This command writes markdown documentation without modifying any source code.

## Constraints (read-only)
- **Do NOT modify** any source code in `smorphi_sim/`, `multi_robot_platformio/`, or `hamap/`
- **Delegate only** to `@explore` — do not spawn `@sim-specialist`, `@firmware-specialist`, or `@robotics-review`
- **Write only** markdown documentation files (`.md`)

## Workflow

### Step 1: Explore
Spawn `@explore` to map the relevant subsystem:
```
> task tool: explore -- "Map all source files, configuration, and documentation in [target directory]. Return file paths, line counts, and brief descriptions of each module's purpose."
```

### Step 2: Document
Write a markdown documentation file summarizing:
- Module inventory and responsibilities
- Key parameters and constants
- File-to-file dependencies
- Configuration options
- Known limitations

### Step 3: Review (self-check)
Verify the documentation is accurate against the source without modifying anything.

## Usage
```
/research-doc "Document the smorphi_sim/ planner and scheduler modules"
/research-doc "Document the multi_robot_platformio/ PlatformIO build configuration"
/research-doc "Document the hamap/ core and sim modules"
```

## Example Output Location
Write documentation to `docs/` or `smorphi_sim/docs/` as appropriate for the subsystem being documented.
