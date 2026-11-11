---
name: session-wrap
description: End a FastRunner work session. Appends a PROGRESS entry, logs any new decisions, and proposes a commit. Use at the end of every session.
disable-model-invocation: true
allowed-tools: Read Edit Bash(git status) Bash(git diff *) Bash(git add *)
---

Wrap up this session.

1. Append a new entry to the **bottom** of `docs/PROGRESS.md` with:
   - date and milestone;
   - what changed (files and features, briefly);
   - **results with numbers** (only what logs or plots actually show; give the log file name);
   - open problems;
   - the next concrete step.
2. If any design decision was made or changed this session, add a row to `docs/DECISIONS.md`. Supersede old entries; never delete them.
3. If spec §10 "Open items" changed, update it.
4. Run `git status`, stage the relevant files (never `logs/` or `build/`), and propose a one-line commit message. **Ask Bansal before committing.**
5. Finish with one short question that is worth sitting with before next session. Base it on the physics or a design choice from today.
