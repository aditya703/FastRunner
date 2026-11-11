---
name: session-start
description: Start a FastRunner work session. Loads progress and decisions, works out where we are in the 2-week plan, and states today's goal. Use at the beginning of every session.
argument-hint: [optional focus for today]
disable-model-invocation: true
allowed-tools: Read Bash(git status) Bash(git log *) Bash(gz sim --versions)
---

Start today's session on the FastRunner Gazebo project.

1. Read the **last entry** of `docs/PROGRESS.md` and all of `docs/DECISIONS.md`.
2. Run `git status` and `git log --oneline -5`. If the folder isn't a git repo yet, note that `git init` is the first step.
3. Work out today's day number in the plan (D1 = Thu 12 Nov 2026 … D14 = Wed 25 Nov 2026). Compare the milestone we *should* be on (spec §8) with the one PROGRESS says we're on.
4. Reply in **at most 8 lines**:
   - where we are and whether we're ahead or behind;
   - today's single goal and its exit check;
   - the first concrete step (a command or file);
   - if behind, which item to cut next, following the cut order in spec §8.

Bansal's focus for today, if any: $ARGUMENTS
