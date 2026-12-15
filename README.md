# HORIZON BUSINESS CENTER

**AI-assisted BIM/MEP engineering visualization: a six-storey H-shaped office building with five coordinated engineering disciplines, generated in Python and Blender, and presented as one continuous 33.5-second cinematic shot.**

![HORIZON BUSINESS CENTER: final building presentation with exposed MEP networks](docs/images/hero_final_building.jpg)

> [!IMPORTANT]
> **Concept-level visualization, not for construction.** This is a demonstration model built for a presentation animation. It is not construction documentation, has not been checked by a licensed engineer, and carries no engineering certification. Coordination items remain open (see [Known limitations](#known-limitations)).

---

## At a glance

| | |
|---|---|
| **Floors** | 6 (L01-L06, above ground, occupied) + roof |
| **Engineering disciplines** | 5: HVAC, heating & cooling, plumbing & drainage, fire protection, electrical |
| **MEP elements** | 30,605 unique active engineering elements |
| **Engineering networks** | 20.17 km combined centreline length |
| **Physical clashes resolved** | 388 of 524 documented clash pairs |
| **Animation** | 33.5 s, 2,010 frames, native 60 fps, 1920 x 1080, one continuous camera move |
| **Soundtrack** | Original, synthesized in Python ("Premium Cinematic Techno", 120 BPM, -14 LUFS) |

Every figure comes from the model. [`horizon_bc_stage8_statistics.py`](horizon_bc_stage8_statistics.py) extracts the statistics in one read-only pass over the final engineering model into [`HBC_Stage8_Statistics.json`](HBC_Stage8_Reports/HBC_Stage8_Statistics.json). Before this release the extraction was re-run on the model; apart from its timestamp, the output matched the committed file.

## The animation

The film is one uninterrupted camera move: no cuts, no visible camera switches. It runs 2D drawing generation → coordination review → 2D-to-3D transformation → dive beneath the MEP networks → interior flythrough → exit between the H wings → six-floor reveal → final presentation with statistics.

| Time | Sequence |
|---|---|
| 0-9 s | Technical L03 drawing; five disciplines drawn in parallel along their actual routes |
| 9-11.5 s | Coordination review with documented clash cases (red → green only where genuinely resolved) |
| 11.5-14 s | Pixel-matched hand-over from the orthographic plan to the perspective 3D model |
| 14-17 s | Approach and descent beneath the exposed networks into level L03 |
| 17-22 s | Interior flythrough between columns, beneath ducts, pipes and cable trays |
| 20.5-28 s | Courtyard exit, rise between the wings and progressive reveal of all six floors |
| 27-33.5 s | Final three-quarter presentation and animated statistics card |

## Gallery

### Technical drawings

| | |
|---|---|
| ![Coordinated MEP plan of level L03](docs/images/drawing_l03_full.jpg) | ![Detail of a dense engineering area](docs/images/drawing_l03_detail.jpg) |
| Coordinated MEP plan, level L03 | Detail of a dense engineering zone |
| ![Parallel drawing generation](docs/images/drawing_generation.jpg) | ![Coordination review](docs/images/coordination_review.jpg) |
| Parallel generation of the five disciplines | Coordination review with documented issues |

### From plan to 3D

| | |
|---|---|
| ![2D-to-3D transformation](docs/images/transition_2d_3d.jpg) | ![Camera descent](docs/images/camera_dive.jpg) |
| 2D-to-3D transformation | Approach toward the exposed networks |

### Interior and reveal

| | |
|---|---|
| ![Interior flythrough beneath the ductwork](docs/images/interior_flythrough_1.jpg) | ![Interior flythrough between columns](docs/images/interior_flythrough_2.jpg) |
| Flythrough beneath supply ductwork and sprinkler mains | Between structural columns, level L03 |
| ![Rise through the courtyard](docs/images/courtyard_reveal.jpg) | ![Final frame with statistics](docs/images/final_statistics.jpg) |
| Rise between the wings: networks repeated across floors | Final frame with the statistics card |

## Technical specification

| Category | Value | Source / note |
|---|---|---|
| Building | H-shaped plan, 58.8 x 67.2 m grid, regular 8.4 x 8.4 m RC frame | Stage 01 |
| Floors | 6 occupied storeys + roof | Stage 08 |
| Gross floor area | 16,938 m² | Stage 08 (net slab area 15,308 m²) |
| HVAC ductwork | 3.3 km straight duct, 2 AHUs, 336 VAV units, 804 air terminals | Stage 02, 08 |
| Heating & chilled water | approx. 10.0 km pipework, 216 fan coil units, 36 hydronic plant items | Stage 03, 08 |
| Plumbing & drainage | 788 m pipework, 126 sanitary fixtures, 8 plant items | Stage 04, 08 |
| Fire protection | 5,133 m pipework, 1,632 sprinkler heads, 7-item pump set | Stage 05, 08 |
| Electrical | 912 m cable tray, 47 m vertical ladders, 25 m busbar, 1,260 LED luminaires, 12 boards | Stage 06, 08 |
| Combined MEP networks | 20.17 km | Stage 08 (20,170.71 m) |
| Elements by system | HVAC 3,370 · hydronic 17,858 · plumbing 2,926 · fire 4,580 · electrical 1,871 | total 30,605 |
| Clash coordination | 524 physical clash pairs documented, 388 resolved, 112 pairs pending approval of proposed openings, 24 support pairs open | Stage 03-08 |

The heating and chilled-water length is published in km only: the element records and the model differ by 1.1 m (0.01 %).

## Software architecture

The project is a chain of deterministic Blender Python scripts. Each stage opens the accepted `.blend` of the previous stage, adds its own collections, and writes a new stage file. Earlier geometry is never rebuilt or overwritten. Each stage also records quantities, issues and validation results as JSON, which the next stages and the tests read.

```mermaid
flowchart LR
    S1[Stage 01<br/>architecture + structure] --> S2[Stage 02<br/>HVAC]
    S2 --> S3[Stage 03-03.3<br/>heating & cooling<br/>+ support coordination]
    S3 --> S4[Stage 04<br/>plumbing & drainage]
    S4 --> S5[Stage 05<br/>fire protection]
    S5 --> S6[Stage 06<br/>electrical]
    S6 --> S7[Stage 07<br/>visual coordination<br/>visibility controls]
    S7 --> S8[Stage 08<br/>verified statistics]
    S7 --> S91[Stage 09.1<br/>2D drawing]
    S8 --> S92
    S91 --> S92[09.2 drawing animation] --> S93[09.3 review + 2D-to-3D] --> S94[09.4 flythrough] --> S95[09.5 reveal] --> S96[09.6 final + statistics]
    S96 --> V[(MP4 + soundtrack)]
```

- **Model generation** ([`horizon_bc_stage1.py`](horizon_bc_stage1.py) to [`horizon_bc_stage6_electrical.py`](horizon_bc_stage6_electrical.py)):
  - Routes run in reserved service zones.
  - Repeated floor modules share mesh data, and every element carries a stable `BIM_ID`.
  - Each stage checks its own geometry against earlier systems for clashes.
- **Coordination and data** ([`horizon_bc_stage7_visual_coordination.py`](horizon_bc_stage7_visual_coordination.py), [`horizon_bc_stage8_statistics.py`](horizon_bc_stage8_statistics.py)):
  - Reversible visibility controls for every floor, system and architectural layer.
  - Review cameras and camera routes.
  - A single read-only statistics pass that deduplicates records.
- **Animation** ([`horizon_bc_stage9_1_technical_drawing.py`](horizon_bc_stage9_1_technical_drawing.py) to [`horizon_bc_stage9_6_final.py`](horizon_bc_stage9_6_final.py)):
  - The drawing reveal is driven by Geometry Nodes, using per-element reveal times derived from the real network topology (mains → branches → terminals).
  - Camera paths are integrated with continuous velocity and acceleration across every stage boundary.
  - The ortho → perspective switch is a pixel-matched hand-over, invisible to the viewer.
  - The statistics card is a separate overlay scene composited over the rendered frames.
- **Sound** ([`horizon_bc_music_rev2.py`](horizon_bc_music_rev2.py)):
  - Synthesis: polyBLEP oscillators, TPT state-variable filters, Karplus-Strong strings, additive piano, synthetic drums, convolution reverb and kick sidechain.
  - Mastering: a peak limiter, then one linear gain to -14 LUFS.
  - Muxing: the audio is added to the rendered video with `-c:v copy`, so the picture is never re-encoded.
- **Tests** ([`tests/`](tests)): plain-Python pytest checks of every stage's reports. They cover:
  - quantities and open items;
  - camera continuity and acceleration limits;
  - frame-difference spikes;
  - statistics against Stage 08;
  - exported video frame counts;
  - audio loudness.

## Technologies

| Area | Tools |
|---|---|
| 3D modelling, animation, rendering | Blender 5.3 (`bpy`, `bmesh`, Geometry Nodes, EEVEE) |
| Language | Python 3.11+ (Blender's bundled Python for the model; numpy) |
| Video and audio | FFmpeg / FFprobe (encoding, compositing, EBU R128 loudness, muxing) |
| Sound synthesis | numpy, scipy, numba, pedalboard ([`requirements-music.txt`](requirements-music.txt)) |
| Quality | Ruff, Pytest |
| AI assistance | Scripts, checks and documentation written with [Claude Code](https://claude.com/claude-code), reviewed and approved stage by stage |

## Development stages

| Stage | Result |
|---|---|
| 01 | Architectural and structural model, H-shaped plan, six storeys, reserved MEP zones |
| 02 | HVAC: supply and return air, VAV system, air handling units |
| 03-03.3 | Heating and chilled water, clash corrections, support coordination |
| 04 | Plumbing and drainage: cold / hot water, recirculation, drainage, rainwater, fixtures |
| 05 | Fire protection: sprinkler mains, branches, risers, 1,632 heads, pump set |
| 06 | Electrical: cable trays, risers, busbar, distribution boards, LED luminaires |
| 07 | Visual coordination, visibility controls, review cameras, camera routes |
| 08 | Verified statistics for the animation (one read-only extraction pass) |
| 09.1 | Technical 2D drawing of level L03 with title block, legend and grid |
| 09.2 | Animated parallel drawing generation, 60 fps |
| 09.3 | Coordination review, 2D-to-3D hand-over, descent into L03 |
| 09.4 | Interior MEP flythrough |
| 09.5 | Courtyard exit and full-building reveal |
| 09.6 | Final presentation, statistics card, original soundtrack |

Every stage was reviewed visually before the next began. The per-stage JSON reports are in the `HBC_Stage*_Reports` folders.

## Getting started

**Requirements:**
- Blender 5.3.
- Python 3.11 or newer.
- FFmpeg on `PATH`.
- The accepted Stage 03.3 model `HORIZON_BC_STAGE_03_3.blend`. Large `.blend` files and renders are kept outside Git.

```powershell
# checks (plain Python)
python -m pip install ruff pytest
python -m ruff check .
python -m pytest tests -q

# build a stage from the previous stage file (example: Stage 04)
& "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" -b HORIZON_BC_STAGE_03_3.blend `
  -P horizon_bc_stage4_plumbing.py -- --out D:\HBC\HORIZON_BC_STAGE_04.blend

# render the final sequence (Stage 09.6), resumable
& "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" -b HORIZON_BC_STAGE_09_6.blend `
  -P horizon_bc_stage9_6_final.py -- --render D:\HBC\previews

# soundtrack (separate virtual environment), mastered and muxed onto the silent video
py -3.12 -m venv .venv
.venv\Scripts\python -m pip install -r requirements-music.txt
.venv\Scripts\python horizon_bc_music_rev2.py D:\HBC\music D:\HBC\previews\HBC_S96_preview_1920x1080_60fps.mp4 A
```

Each script documents its arguments in its header. Set `HBC_STAGE_03_3_BLEND` to the Stage 03.3 file to enable the optional `.blend` header test.

## Known limitations

- **Not construction-ready.** Pipe and duct sizes are nominal. There are no hydraulic, load or cable calculations and no engineering certification.
- **Open coordination items remain:**
  - 24 intersecting pairs of hydronic trapeze supports;
  - 112 clash pairs awaiting structural approval of proposed openings (67 proposed openings across Stages 03.3-06);
  - 96 anchor details awaiting confirmation.

  The model is not clash-free.
- **Simplified scope:** partitions, doors, ceilings, facades and equipment internals are not modelled. 96 sprinkler heads and 72 luminaires could not be placed because of obstructions. Underground mains end in caps.
- **Presentation devices:** slab translucency, a presentation copy of the building sign, and simulated ground shading are visual aids. They are not model changes.
- **Duration:** the film ends at 33.5 s (planned 40 s), matching the pacing of the reference ending.
- **Verification:** video and audio quality were checked with frame, frame-difference, spectral and loudness analysis, plus the owner's visual review.

## Release

`v1.0.0`: final approved animation (Stages 09.5-09.6) with soundtrack A. Final deliverables (MP4, `.blend`, 4K still, WAV) are distributed outside the repository.
