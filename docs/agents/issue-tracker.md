# Issue tracker: Local Markdown

Issues and PRDs for this repo live as markdown files in `issues/` at the repo root. This is the layout the local Markdown backend actually writes.

## Conventions

- The **map** is the root-level `map.md`. The backend identifies a map **by path**: whatever `resolveMapFile()` finds becomes key `00` with `type: map` (see **Notes for this repo**). It carries `Type: map` and the label `wayfinder:map`, and holds the five wayfinder blocks (Destination / Notes / Decisions so far / Not yet specified / Out of scope).
- Tickets live at `issues/<NN>-<slug>.md`, numbered from `01` upward. `issues/01-untitled.md` is retained as a long-form chronicle/decision archive and is **not** the map.
- A child records its parent in a comment on line 2: `<!-- parentKey: 00 -->` (`00` = the map). A ticket that must stay parentless writes `<!-- parentKey: none -->`; **omitting the comment does not mean parentless** — the backend falls back to `00`, so the ticket silently becomes a child of the map.
- Each ticket carries exactly one `wayfinder:<type>` label, one of `research`, `prototype`, `grilling`, `task`.
- Blocking is recorded both as a `Blocked by:` field line and as an inline reference to the blocking ticket in the body.
- `Status:` records the triage state (see `triage-labels.md` for the role strings); `Type:` is `map`, `task` or `bug`.
- Ticket sections are `## Question` / `## 进度` / `## Comments` / `## Answer`. The resolution goes under `## Answer`, discussion appends under `## Comments`.
- `<!-- DSH-IDEMPOTENCY-KEY: ... -->` on line 1 makes re-running a create call reuse the same ticket instead of duplicating it.

## When a skill says "publish to the issue tracker"

Create a ticket file under `issues/` (creating the directory if needed), or use the deck tools, which write this layout for you.

## When a skill says "fetch the relevant ticket"

Read the file at the referenced path. The user will normally pass the path or the ticket number directly.

## Notes for this repo

- There is no git remote, so there is no PR surface: external pull requests are not triaged here.
- Ticket state lives in the ticket file itself rather than in tracker labels, so the triage role strings in `triage-labels.md` are written as `Status:` values.
- The backend locates the map **by path**, not by content: `resolveMapFile()` accepts only `.scratch/map.md`, `.scratch/<effort>/map.md`, `issues/../map.md` or `<repo>/map.md`. A `Type: map` line inside a ticket file does **not** make the panel treat it as a map — the normalized `type` comes from that path role alone.
- So the map must be the **root `map.md`** (that is the `issues/../map.md` candidate), and it is **the single map container**: it holds the five blocks, and every child points at it with `parentKey: 00`. Do **not** move it under `.scratch/`: the backend would then enumerate children from `.scratch/issues/`, which does not exist here, so every ticket would vanish from listings.
- Map identity and child membership must land on the **same** object. Key `00` is the map by construction, and children are matched by `parentKey` (`childrenOf()` filters rows whose `parentKey` equals the map key; parentage holds only within one work unit). A ticket file can never be both map and parent — which is why the body lives in `map.md`, not in a ticket.
- `issues/01-untitled.md` is a **long-form chronicle / decision archive** (this repo keeps decisions in `issues/` and builds no ADR). It is parentless via an explicit `<!-- parentKey: none -->` marker; do not wire tickets to it.
- Verified state (2026-10-16): preflight green, exactly one map (`00`) with 14 children, blocking `09 → 07` and `11 → 07` intact.
