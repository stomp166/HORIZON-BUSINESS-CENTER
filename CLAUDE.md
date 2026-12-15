# HORIZON BUSINESS CENTER

## Goal
Create a professional 40-second BIM/MEP demonstration animation for X in Blender, inspired by a CAD/Revit/Navisworks presentation. This is a conceptual visualization, not construction documentation or a certified engineering design.

## VISUAL QUALITY FIRST (applies to every stage; keep stage scope small)
The project exists only for a beautiful, professional 40-second BIM/MEP animation for X. Maximum visible quality for minimum time, tokens and compute.
- Do only work that improves the visible result or is needed to generate the model and animation correctly.
- Detail only what is visible along the camera path; keep high detail only where the camera passes close.
- Use repeated floor modules, shared mesh data / linked instances, existing functions, simplified equipment and the minimum necessary code.
- Do not model equipment internals, small bolts, gaskets, individual wires or hidden components.
- No detailed engineering calculations beyond what a demonstration model needs; no micro-clearance checks.
- Do not rerun tests that passed; no extra revisions without a substantial visual reason.
- Do not delete, rebuild or redo geometry already created. Keep systems plausible and statistics actual; document known limitations.
- Never claim engineering certification. Keep reports short. No rendering through Claude.

## Working rules
- Visual quality first: believable geometry, clean color-coded systems, useful detail at camera distance, smooth animation.
- Reuse existing Python algorithms and geometry. Work incrementally from the latest accepted .blend; never rebuild previous stages or overwrite their files.
- Read only the files and data relevant to the current task. Do not load entire large JSON reports unless necessary; extract only needed fields with scripts.
- One task per stage. Avoid speculative refactoring, unnecessary dependencies, excessive intermediate reports and redundant agent work.
- Check new/changed geometry against relevant nearby systems; run focused tests once after changes. Repeat only failed or affected tests when necessary. Do not rerun previous successful stages without a concrete reason.
- Fix visible clashes and blocking errors. Record other known issues accurately; do not invent clearance criteria or chase invisible micro-details. Never report unresolved clashes as resolved.
- No rendering in Claude/cloud. Render locally in Blender. Do not claim a test or render succeeded unless actually run.
- Keep stable IDs, actual quantities and real before/after correction data for animation. Do not fabricate statistics.
- Save a new stage .blend, Python script, updated relevant JSON and concise report. Keep large .blend files, ZIPs and renders outside Git. For each task, summarize deliverables, checks actually run and open issues. Stop at the requested stage.

## CONTINUOUS CINEMATIC MOTION (permanent; Stage 09.3 through final delivery)
The whole animation (60 fps; planned 40 s / 2400 frames, approved final cut ends at 33.5 s / 2010 frames to match the reference ending; soundtrack A approved; released as v1.0.0) must read as ONE continuous cinematic shot:
2D drawing generation → coordination review → 2D-to-3D transformation → approach MEP networks → descend beneath them → interior flythrough → exit between the H wings → reveal all six floors → final building presentation.
- No visible cuts, abrupt or visible camera switches, sudden jumps in camera position/rotation, focal length or zoom, sudden acceleration/braking, artificial pauses between stages, or duplicated/interpolated frames.
- Carry camera position, orientation, velocity, acceleration and apparent scale across every stage boundary; use interpolation with continuous first and second derivatives where practical. A camera change (e.g. ortho → perspective) is allowed only as a pixel-matched handover (long-lens perspective matched to the ortho view) that the viewer cannot see.
- Annotations, labels, counters, issue markers, architectural layers and MEP systems appear/disappear progressively (fades, progressive reveals, continuous geometric transitions); no instantaneous visibility changes, popping, flicker, or sudden lighting/background changes. Keep 2D/3D spatial alignment throughout the transformation.
- QC for every stage: render overlap previews covering ≥1 s before and after each boundary, inspect them at normal and 0.25x speed, and check frame-to-frame camera displacement, rotation, zoom, acceleration and visibility/pixel changes. Fix visible discontinuities before delivery.

## Current baseline
Stage 03.3 is accepted for visualization only. Use HORIZON_BC_STAGE_03_3.blend as input; its actual path must be provided or located locally. Do not run Stage 03.4. Preserve open items: 24 intersecting pairs of hydraulic trapeze supports, 28 proposed structural openings awaiting approval, and 96 anchor details awaiting confirmation. Stage 03.3 was not independently rerun. Do not imply construction readiness.

## Roadmap
04 plumbing/drainage; 05 fire protection; 06 electrical/cable trays; 07 focused multidisciplinary visual coordination and review of open issues; 08 measured quantities; 09 2D plans and 3D animation.
