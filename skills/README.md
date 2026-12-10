# Skills

Task guides for coding agents and for contributors. A skill is a folder with
a `SKILL.md` (what the task is, the steps, and for each step the command
whose output shows it is done) and the scripts those steps run. The scripts
print one line of JSON, so that an agent can read the result without
parsing a log.

| Skill | Task | Robot type |
|---|---|---|
| [room-worlds](room-worlds/SKILL.md) | Generate furnished houses for the simulator, check them, and measure frontier exploration over many seeds | `legged` (Lite3, T1) |
| [planner-lab](planner-lab/SKILL.md) | Find out why planning goes wrong in some runs and show that a change makes it better: measure the margin in every run, see what the planner did, compare variants on the same worlds. Each round ends by improving the skill ([what the rounds showed](planner-lab/FINDINGS.md); [journal](planner-lab/JOURNAL.md); [how, and what would make it automatic](planner-lab/RSI.md)) | `legged` (Lite3, T1) |

The format is the one agent tools load (`name` and `description` in the
front matter of `SKILL.md`); `.claude/skills` links here. Read as plain
documents they need no tool.

A new skill: a folder here, a row above, and scripts that pass `bash -n` or
run with `python3`. Keep to the rules of [AGENTS.md](../AGENTS.md); a skill
measures and reports, it does not loosen a check.
