# HORIZON BUSINESS CENTER

## Goal
Create a professional 40-second BIM/MEP demonstration animation for X in Blender, inspired by a CAD/Revit/Navisworks presentation. This is a conceptual visualization, not construction documentation or a certified engineering design.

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

## Current baseline
Stage 03.3 is accepted for visualization only. Use HORIZON_BC_STAGE_03_3.blend as input; its actual path must be provided or located locally. Do not run Stage 03.4. Preserve open items: 24 intersecting pairs of hydraulic trapeze supports, 28 proposed structural openings awaiting approval, and 96 anchor details awaiting confirmation. Stage 03.3 was not independently rerun. Do not imply construction readiness.

## Roadmap
04 plumbing/drainage; 05 fire protection; 06 electrical/cable trays; 07 focused multidisciplinary visual coordination and review of open issues; 08 measured quantities; 09 2D plans and 3D animation.
