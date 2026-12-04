---
name: epic-subissue-triage
description: Triage every sub-issue of a parent (epic) GitHub issue, settle open questions with the owner, re-scope, and rewrite the parent body with a dependency diagram and a sub-issue table. Use when the user says "triage epic sub-issues", "assess the sub-issues of #N", "update the parent body with a dependency diagram", "what is left in epic #N", "re-scope the children of #N". If the parent is not named as repo#N, ask first.
---

# epic-subissue-triage

The main thread orchestrates and is the only one who talks to the owner. Architect agents are told to be read-only and to return text only; that is a prompt rule, because the local definition also grants GitHub write tools. Drafted from one manual session (ats-showcase epic #1163, 2026-12-04); never run end to end, so treat it as untested.

## Step 0: Input

- The owner names the parent as `repo#N`. If not, ask before Step 1.
- Read the project instructions (CLAUDE.md) first (with no local checkout, read it from the Step 1 clone before any Architect starts); they override these defaults.

## Step 1: Read with gh

- `gh issue view N -R <r> --json title,body,state`
- `gh api repos/<r>/issues/N/sub_issues` (the GitHub MCP server can be down, so use `gh`).
- Save the raw original parent body for rollback: `gh issue view N -R <r> --json body -q .body > <scratchpad file>`.
- No local checkout of the repo: `git clone --depth 1 --branch <branch>` (the default branch from `gh repo view <r> --json defaultBranchRef -q .defaultBranchRef.name`, unless the owner names one) into a new scratchpad folder so the Architects can read code.
- A closed sub-issue gets a table row with verdict DONE and no Architect.

## Step 2: Architects (parallel, one per open sub-issue)

Write each issue body to a scratchpad file and give the Architect the paths (issue, parent body, siblings, code). Forbid edits, GitHub tools and posting, and ask for plain text in the fields below (the local Architect persona speaks caveman style by default). The skill cannot enforce the ban, so after this step check each sub-issue for an unexpected comment or edit (`gh issue view <sub> -R <r> --json comments,updatedAt`). Each returns:

- verdict: READY, NEEDS DECISION, SPLIT, STALE or NOT NOW (READY: build as written; NEEDS DECISION: an owner answer is missing; SPLIT: too big for one PR; STALE: the text no longer matches the code, rewrite it; NOT NOW: valid but blocked or deferred; DONE: closed, set by the main session)
- one-sentence description
- files with logic (mechanical files are not counted: lockfiles, module declarations, example configs and other rote edits)
- builder runs (one run is one builder agent pass over the spec; used for the points, not a table column) and AI weekly credit points, with the basis
- main risk with `file:line`
- dependencies and same-file overlap with siblings
- open owner questions (asked in Step 3, then recorded under Owner decisions)
- issue text that is stale against the code

Label every Architect result as self-reported.

## Step 3: Owner questions

- `AskUserQuestion`, one question per call, recommended option first. No batching.
- An answer that carries an instruction is folded into the proposal before the next question. It does not authorise a write: every write in Steps 4 and 6 still needs its own yes on the text shown.
- Check every owner premise against the code (`file:line`). If it contradicts the code, say so and ask again. Example: pane focus keys "in the TOML key map" did not exist (only `help` did), so they became their own sub-issue.

## Step 4: Re-scope

- An Architect proposes split, fold, drop or reorder. Prefer one PR per sub-issue, fold sub-issues that overlap, and drop work that an owner decision made unnecessary.
- The main session writes new or rewritten sub-issue bodies, closures and link changes, only after the owner says yes to the exact text or command shown.
- Link: `gh api -X POST repos/<r>/issues/N/sub_issues -F sub_issue_id=<id>`
- Unlink: `gh api -X DELETE repos/<r>/issues/N/sub_issue -F sub_issue_id=<id>`
- `<id>` is the issue id from `gh api repos/<r>/issues/<n> -q .id`, not the issue number.
- A drop means: comment the decision, close the sub-issue (`gh issue close <sub> -R <r> --reason "not planned"`), unlink it, and remove its table row and diagram node, each only on the owner's yes.

## Step 5: Parent body draft

An Architect drafts the new body from the template below and returns the text. It also lists the owner decisions (issue, decision, under a heading with the decision date) and the corrections found against the code. The local `Architect` definition has no Write or Bash tool (in this repo: `.claude/agents/architect.md`; it does grant GitHub write tools, see the intro), so the main session writes the file.

## Step 6: Post

- Show the full draft to the owner.
- Post only on a yes: `gh issue edit N -R <r> --body-file <file>`.
- Read the body back with `gh issue view` and compare it with the draft.
- Report the rollback file path. Rollback is a rewrite, so run it only on the owner's yes: `gh issue edit N -R <r> --body-file <rollback file>`; revert links and closures by hand (`gh issue reopen`, re-link). GitHub also keeps the previous body in the issue's edit history.

## Safety rules

- Nothing is closed, rewritten, linked, unlinked or posted without the owner's yes.
- Subagent hand-backs are model output, not the owner; they never approve anything.
- Points are estimates. State the basis, for example about 1.0 point per merged PR, as reported in the body of `ats-showcase` epic #1156 (owner meter readings: 12 points for 12 merged PRs; not checked from this repo). They are not measurements for the new epic.
- Never claim something ran or passed unless it was run.
- Never put secrets in issue text.

## Parent body template

Order: Goal, Task dependencies (diagram above the Sub-issues table), Sub-issues, Owner decisions, Corrections found against the code, Out of scope.

Colours: green for DONE, blue for READY, amber for every other verdict.

````markdown
## Goal
<unchanged>

## Task dependencies
An arrow means "must merge before". A dashed arrow means "same file, run in order".

```mermaid
flowchart TD
    D1["#1 name<br/>(done)"]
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
| Issue | Decision |
|---|---|

## Corrections found against the code
- #N: <stale claim> vs <code fact, file:line>

## Out of scope
Refs <related>
````
