# H Y O R G M Y
### **Hy**grid **Or**iga**my**
*Computational origami and 3D massing built on the dyadic **3×2** Elongated Dodecahedron grid ([Hywe.Core](https://github.com/vykrum/Hywe)).*

[![Language: F#](https://img.shields.io/badge/Language-F%23-30B0C7.svg)](https://fsharp.org/) [![Engine: Hywe.Core](https://img.shields.io/nuget/v/Hywe.Core.svg?label=Hywe.Core)](https://www.nuget.org/packages/Hywe.Core) [![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

**[Documentation](https://vykrum.github.io/Hyorgmy/)** · **[3×2 Origami Simulator](https://vykrum.github.io/Hyorgmy/simulators/fold3x2.html)** · **[3×2 Elongated Dodecahedron Explorer](https://vykrum.github.io/Hyorgmy/simulators/dodecahedron.html)**

---

## Core Grid: Dyadic `3×2` (`Asxel.Dodeca3x2`)

Every `Horizontal` cell uses exact IEEE-754 dyadic coordinates with untouched integer logical `Hexel` centers (`pitch = 9/8 = 1.125`):

- **Vertices (centered):** `(-1.5, 0) (-0.75, 1) (0.75, 1) (1.5, 0) (0.75, -1) (-0.75, -1)`
- **Vertices (shifted):** `(0, 1) (0.75, 2) (2.25, 2) (3, 1) (2.25, 0) (0.75, 0)`
- **Edges:** `1.5` flat, `1.25` slanted (`3–4–5` Pythagorean ratio, `53.13°`)
- **Area:** `4.5`
- **3D Packing:** Single-shape, zero-filler, 100% space-filling 12-face convex elongated dodecahedron with exact planar caps (`v₁ + v₃ = v₂`)

Origami folding explorations on this `3×2` grid will build directly on `Dodecahedron.fs`.

---

## Structure

```text
Hyorgmy/
├── src/
│   └── Hyorgmy.Core/
│       └── Dodecahedron.fs      # Dyadic 3×2 Elongated Dodecahedron massing from Hywe.Core Coxel/Zaxel
├── docs/
│   ├── index.html               # GitHub Pages landing page
│   └── simulators/
│       └── dodecahedron.html    # Live 3×2 Dodeca 3D explorer with .hyw syntax input
└── tests/
    └── Hyorgmy.Core.Tests/
        └── DodecahedronTests.fs # Dimensions, pitch, planarity, and multi-level Hywe tests
```

## Quick Start

```bash
dotnet test
```

## License

MIT — see [LICENSE](LICENSE).
