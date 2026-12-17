# Design docs

A design doc describes something before it's built: what problem it solves,
the approach, the alternatives, and the open questions. It is reviewed, then
built, then kept as the record of why the code looks the way it does.

## Status

Each design starts with a status line:

| Status | Meaning |
| --- | --- |
| **Draft** | Being written; not ready for review. |
| **Proposed** | Ready for review. Comments and changes expected. |
| **Accepted** | Agreed; work can start. Open questions may remain, marked as such. |
| **Built** | Implemented. The doc is updated to match what was built, and links to the code. |
| **Superseded** | Replaced by another design (linked). |

When a design settles a lasting choice, it's also added to
[decisions.md](../decisions.md).

## Template

```markdown
# <Title>

Status: Draft · Author: <name> · Updated: <YYYY-MM-DD>

## Summary
Two or three sentences: what and why.

## Goals / Non-goals

## Background
What exists today that this builds on (link to pipeline pages and headers).

## Design
The approach, with data structures and API sketches.

## Accuracy
How results carry uncertainty, and what is reported with them.

## Alternatives considered

## Rollout
Phases, each useful on its own.

## Open questions
```

## Index

| Design | Status |
| --- | --- |
| [Garden model](garden-model.md) | Proposed |
| [Plant knowledge data (vg_data)](plant-data.md) | Proposed |
| [Guided mapping: a layered site model](guided-mapping.md) | Proposed; stages 1-2 (boundary and ground) built |
| [Guided capture in vg_android (stage 2, part 1)](guided-capture.md) | Built (in vg_android, since retired; vg_flutter records the same) |
| [Relocalization: placing a new run in the site (stage 5)](relocalization.md) | Accepted |
| [Landmarks: finding the site in seconds (relocalization, part 2)](landmarks.md) | Accepted; built through the phone (L2-L4), not yet tried in the yard |
| [The phone app, organized around the site](phone-app.md) | Built, but for Jacob's graphics (2.5f) and the 3D model over the camera (stretch) |
| [Structures: facades and footprints (stage 3)](structures.md) | Accepted; 3.1-3.4 built; part 2 (wall walk, walls from vertical surfaces, carving) Accepted, S1-S4 built |
| [Sun over the whole site (stage 4)](sun.md) | Draft |
| [Day zero: a site from public data, and where every value comes from](day-zero.md) | Accepted; D1 (seeding from files) built |
