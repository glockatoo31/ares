---
description: Build a crash course on a topic with exercises in this project. Usage: /learn <topic> [--level beginner|intermediate|advanced] [--hours N]
---

Arguments: $ARGUMENTS

Parse the arguments above: the topic is everything except the flags; `--level` defaults to beginner; `--hours` (total study time) defaults to 4. If there is no topic, print the usage line and stop.

Build me a CRASH COURSE on the topic so I can pass a technical interview on it as fast as possible. Do all of it now in a single pass; do not stop to ask me questions.

Principles: ruthlessly prioritise the 20% of the topic that answers 80% of interview questions. Skip history and trivia. Every block gets a time budget, and blocks sum to about the stated hours. Favour doing over reading.

STEP 0: Study the project first. Read CLAUDE.md, the README/docs and directory layout, and grep for where the topic (or related concepts) already appears. Note real file paths, module names, interfaces, data formats and the test setup. Every exercise must be grounded in this actual code. If the topic isn't present, pick the closest place it would plug in and say so.

STEP 1: Write the course to docs/learn/<topic-slug>.md (create the dir), in this order:
1. Must-know map: the 10-15 most likely interview questions and the concepts that answer them, ranked.
2. Crash schedule: timed blocks (e.g. "0:00-0:30 core idea"), each with what to learn or do and a "done when" check. Alternate short learning with immediate practice.
3. Core concepts in dependency order: intuition, precise definition/equations, one worked example, the classic misconception. Dense.
4. Project exercises (rules below).
5. Mock interview bank: 15 questions with model answers and follow-ups, plus 2 design/whiteboard prompts.
6. Debugging drills: 3-5 realistic failure symptoms; root causes in a collapsed "answers" block at the end.
7. One-page cheat sheet.
8. Last-hour checklist.

PROJECT EXERCISES (key requirement): 4-8, easy to hard, each doable in its time block and implementable directly in this repo. Each has:
- Target: exact file/module path for my solution, plus signature and inputs/outputs, matching existing conventions.
- Time box in minutes.
- Spec: behaviour, edge cases, units/frames.
- Acceptance tests: create real test files (or add cases to the existing suite) that fail until I implement it, using the project's test command. Run them once to confirm they fail for the right reason (not import errors).
- Harness/data: fixtures, sim data, plots, metrics scripts needed. Write these yourself.
- Hint ladder: 3 hints in a collapsed block (name the concept; point at the likely mistake; pseudo-code). No full solution anywhere.
- Interview tie-in: which question this lets me answer from hands-on experience.

HARD RULES
- Follow CLAUDE.md. Where it says I write certain code myself (estimator, controller math), you write only specs, tests, harnesses, fixtures, plots and scaffolding, never the solution logic in those files. Never weaken an existing test.
- Don't invent files, APIs, sources or results you haven't verified.
- New files limited to the course doc, test files and small helper scripts. Don't modify my existing source.

Finish with: the course file path, exercise list with target files and time boxes, the test command, and the order to do things in.
