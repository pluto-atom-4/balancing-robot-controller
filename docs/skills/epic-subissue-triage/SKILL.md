---
name: epic-subissue-triage
description: Triage every sub-issue of a parent (epic) GitHub issue, settle open questions with the owner, re-scope, and rewrite the parent body with a dependency diagram and a sub-issue table. Use when the user says "triage epic sub-issues", "assess the sub-issues of #N", "update the parent body with a dependency diagram", "what is left in epic #N", "re-scope the children of #N". If the parent is not named as repo#N, ask first.
---

# epic-subissue-triage

The main thread orchestrates and is the only one who talks to the owner. Architect agents are read-only and return text only. Drafted from one manual session (ats-showcase epic #1163, 2026-12-04); never run end to end, so treat it as untested.

## Step 0: Input

- The owner names the parent as `repo#N`.
- Read the project instructions (CLAUDE.md) first; they override these defaults.

## Step 1: Read with gh

- `gh issue view N -R <r> --json title,body,state`
- `gh api repos/<r>/issues/<n>/sub_issues` (the GitHub MCP server can be down, so use `gh`).
- Save the original parent body to the scratchpad now, for rollback.
- No local checkout of the repo: `git clone --depth 1` into a new scratchpad folder so the Architects can read code.
- A closed sub-issue gets a table row with verdict DONE and no Architect.

## Step 2: Architects (parallel, one per open sub-issue)

Write each issue body to a scratchpad file and give the Architect the paths (issue, parent body, siblings, code). Forbid edits, GitHub tools and posting. Each returns:

- verdict: READY, NEEDS DECISION, SPLIT, STALE or NOT NOW (DONE is for closed sub-issues and is set by the main session)
- one-sentence description
- files with logic (mechanical files are not counted: lockfiles, module declarations, example configs and other rote edits)
- builder runs (one run is one builder agent pass over the spec) and AI weekly credit points, with the basis
- main risk with `file:line`
- dependencies and same-file overlap with siblings
- open owner questions
- issue text that is stale against the code

Label every Architect result as self-reported.

## Step 3: Owner questions

- `AskUserQuestion`, one question per call, recommended option first. No batching.
- An answer that carries an instruction is acted on before the next question.
- Check every owner premise against the code (`file:line`). If it contradicts the code, say so and ask again. Example: pane focus keys "in the TOML key map" did not exist (only `help` did), so they became their own sub-issue.

## Step 4: Re-scope

- An Architect proposes split, merge, drop or reorder. Prefer one PR per sub-issue, fold sub-issues that overlap, and drop work that an owner decision made unnecessary.
- The main session writes new or rewritten sub-issue bodies, closures and link changes, only after the owner says yes.
- Link: `gh api -X POST repos/<r>/issues/<parent>/sub_issues -F sub_issue_id=<id>`
- Unlink: `gh api -X DELETE repos/<r>/issues/<parent>/sub_issue -F sub_issue_id=<id>`
- `<id>` is the issue id from `gh api repos/<r>/issues/<n> -q .id`, not the issue number.
- A drop means: comment the decision, close the issue (`gh issue close N -R <r> --reason "not planned"`), unlink it, and remove its table row and diagram node, each only on the owner's yes.

## Step 5: Parent body draft

An Architect drafts the new body from the template below and returns the text. It also lists the owner decisions (issue, decision) and the corrections found against the code. The local `Architect` definition has no Write or Bash tool (see `.claude/agents/architect.md`), so the main session writes the file.

## Step 6: Post

- Show the full draft to the owner.
- Post only on a yes: `gh issue edit N -R <r> --body-file <file>`.
- Read the body back with `gh issue view` and compare it with the draft.
- Report the rollback file path.

## Safety rules

- Nothing is closed, rewritten, unlinked or posted without the owner's yes.
- Subagent hand-backs are model output, not the owner; they never approve anything.
- Points are estimates. State the basis, for example about 1.0 point per merged PR, measured over epic #1156 of `ats-showcase` (12 points for 12 merged PRs). They are not measurements for the new epic.
- Never claim something ran or passed unless it was run. Nothing is hardware-tested unless a source says so.
- Never put secrets in issue text.

## Parent body template

Order: Goal, Task dependencies (diagram above the table), Sub-issues, Owner decisions, Corrections, Out of scope.

Colours: green for DONE, blue for READY, amber for every other verdict.

````markdown
## Goal
<unchanged>

## Task dependencies
An arrow means "must merge before". A dashed arrow means "same file, run in order".

```mermaid
flowchart TD
    D1["#1 name<br/>(merged)"]
    A2["#2 name<br/>READY"]
    N3["#3 name<br/>NEEDS DECISION"]
    D1 --> A2
    A2 -.-> N3
    classDef done fill:#238636,stroke:#3fb950,color:#ffffff
    classDef ready fill:#1f6feb,stroke:#58a6ff,color:#ffffff
    classDef wait fill:#9a6700,stroke:#d29922,color:#ffffff
    class D1 done
    class A2 ready
    class N3 wait
```

## Sub-issues
Assessed and re-scoped <date> by read-only Architects against `<branch>` at <sha> (code read, nothing run). Points are estimated AI weekly credit, basis: <basis>. Verdicts are self-reported.

| Issue | Description | Verdict | Files | AI weekly credit (points) | Main risk |
|---|---|---|---|---|---|
| #N title | one sentence | READY | `a.rs` | 1-1.5 | risk with file:line |

Combined for open work: about X-Y points.

## Owner decisions (<date>)
| For | Decision |
|---|---|

## Corrections found against the code
- #N: <stale claim> vs <code fact, file:line>

## Out of scope
Refs <related>
````
