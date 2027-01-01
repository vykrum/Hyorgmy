# H Y O R G M Y
### **Hy**grid **Or**iga**my**
*Computational origami, box-pleated tessellations, and 3D crystal folding built on [Hywe.Core](https://github.com/vykrum/Hywe).*

[![Language: F#](https://img.shields.io/badge/Language-F%23-30B0C7.svg)](https://fsharp.org/) [![Engine: Hywe.Core](https://img.shields.io/nuget/v/Hywe.Core.svg?label=Hywe.Core)](https://www.nuget.org/packages/Hywe.Core) [![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

**[Documentation Hub](https://vykrum.github.io/Hyorgmy/)** · **[12×8 Massing](https://vykrum.github.io/Hyorgmy/simulators/dodecahedron.html)** · **[Fold Simulator](https://vykrum.github.io/Hyorgmy/simulators/fold.html)** · **[Hygrid 3D Explorer](https://vykrum.github.io/Hyorgmy/simulators/hygrid3d.html)** · **[Vertex Proof](https://vykrum.github.io/Hyorgmy/notes/vertex-proof.html)** · **[3D Crystal Studies](https://vykrum.github.io/Hyorgmy/notes/3d-crystals.html)**

**[Documentation Hub](https://vykrum.github.io/Hyorgmy/)** · **[12×8 Massing](https://vykrum.github.io/Hyorgmy/simulators/dodecahedron.html)** · **[Fold Simulator](https://vykrum.github.io/Hyorgmy/simulators/fold.html)** · **[Hygrid 3D Explorer](https://vykrum.github.io/Hyorgmy/simulators/hygrid3d.html)** · **[Vertex Proof](https://vykrum.github.io/Hyorgmy/notes/vertex-proof.html)** · **[3D Crystal Studies](https://vykrum.github.io/Hyorgmy/notes/3d-crystals.html)**

---

## Why Hyorgmy?

**Hygrid**'s canonical irregular hexagon `(0,1) (1,2) (2,2) (3,1) (2,0) (1,0)` lives entirely on an integer square grid with edges strictly at **`0°`, `90°`, and `±45°`**—the exact angle system of **box-pleated origami**.

At every vertex where three Hygrid hexagons meet, the sector angles are:
- **`135°`, `90°`, `135°`** (sum = `360°`, degree 3)

Adding a single axis-aligned bisector crease through the **`90°`** corner turns every vertex into a **flat-foldable degree-4 vertex**:
- **`135° — 45° — 45° — 135°`**
- **Kawasaki's theorem:** $135^\circ + 45^\circ = 180^\circ$ and $45^\circ + 135^\circ = 180^\circ$
- **Maekawa's theorem:** $|M - V| = 2$ (e.g., `3M + 1V`)

`Hyorgmy` explores these fold patterns, 3D rigid-origami kinematics, and volumetric crystal extensions (such as `FCC` and `packXYZ` substrates) directly on top of `Hywe.Core`—so proven patterns can graduate back into `Hywe.Core`.

---

## Structure

```text
Hyorgmy/
├── src/
│   └── Hyorgmy.Core/
│       ├── Crease.fs        # Integer 0°/45°/90° crease graph (M/V/U/B) extracted from Hywe.Core Coxels
│       ├── Kawasaki.fs      # Exact Kawasaki, Maekawa, and 90° bisection checks
│       ├── Tessellation.fs  # Bisected Hygrid crease-pattern generator & M/V assignment
│       └── Fold.fs          # Closed-form 1-DOF rigid-origami vertex kinematics
├── docs/
│   ├── index.html           # GitHub Pages documentation hub
│   ├── simulators/
│   │   └── fold.html        # Live 3D rigid-origami fold simulator
│   └── notes/
│       ├── vertex-proof.html
│       └── 3d-crystals.html
└── tests/
    └── Hyorgmy.Core.Tests/
        └── CreaseTests.fs   # Angle-sum, Kawasaki, Maekawa, rigid-fold, and Hywe.Core tests
```

## Quick Start

```bash
dotnet test
```

## License

MIT — see [LICENSE](LICENSE).
