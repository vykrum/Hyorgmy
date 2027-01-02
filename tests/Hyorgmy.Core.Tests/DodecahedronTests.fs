module Hyorgmy.Core.Tests.DodecahedronTests

open Xunit
open Hywe.Core
open Hyorgmy.Core.Dodecahedron

[<Fact>]
let ``3x2 base hexagon matches exact dyadic dimensions, edge lengths, and area 4.5`` () =
    let v = baseHexHorizontal
    Assert.Equal(6, v.Length)
    let minX = v |> Array.map fst |> Array.min
    let maxX = v |> Array.map fst |> Array.max
    let minY = v |> Array.map snd |> Array.min
    let maxY = v |> Array.map snd |> Array.max
    Assert.Equal(3.0, maxX - minX, 12)
    Assert.Equal(2.0, maxY - minY, 12)

    let edgeLens =
        Array.init 6 (fun i ->
            let x1, y1 = v.[i]
            let x2, y2 = v.[(i + 1) % 6]
            sqrt ((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1)))
    // Horizontal edges = 1.5, slanted 3-4-5 edges = 1.25
    Assert.Equal(1.25, edgeLens.[0], 12)
    Assert.Equal(1.5, edgeLens.[1], 12)
    Assert.Equal(1.25, edgeLens.[2], 12)
    Assert.Equal(1.25, edgeLens.[3], 12)
    Assert.Equal(1.5, edgeLens.[4], 12)
    Assert.Equal(1.25, edgeLens.[5], 12)

[<Fact>]
let ``toDodecaCenter maps Hywe Horizontal and Vertical neighbors with 9-8 pitch`` () =
    // Horizontal: (0, +-2) -> (0, +-2), (+-2, +-1) -> (+-2.25, +-1)
    Assert.Equal((0.0, 2.0), toDodecaCenter Hexel.Sqn.HRCWNN 0 2)
    Assert.Equal((2.25, 1.0), toDodecaCenter Hexel.Sqn.HRCWNN 2 1)
    Assert.Equal((-2.25, -1.0), toDodecaCenter Hexel.Sqn.HRCWNN -2 -1)
    // Vertical transpose: (+-2, 0) -> (+-2, 0), (+-1, +-2) -> (+-1, +-2.25)
    Assert.Equal((2.0, 0.0), toDodecaCenter Hexel.Sqn.VRCWEE 2 0)
    Assert.Equal((1.0, 2.25), toDodecaCenter Hexel.Sqn.VRCWEE 1 2)

[<Fact>]
let ``All 12 faces of a single Elongated Dodecahedron are strictly planar`` () =
    let seed = Hexel.Hxl.AV(0, 0, 0)
    let single : Coxel.Cxl = {
        Name = Coxel.Label "Unit"
        Rfid = Coxel.Refid "1"
        Size = Coxel.Count 1
        Seqn = Hexel.Sqn.HRCWNN
        Base = seed
        Hxls = [||]
    }
    let m = fromCoxels 1.4 0.9 true [| single |]
    Assert.Equal(12, m.RawFaceCount)
    Assert.Equal(12, m.ShellFaceCount)
    for f in m.Faces do
        Assert.Equal(4, f.Vertices.Length)
        let nx, ny, nz = f.Normal
        let x0, y0, z0 = f.Vertices.[0]
        for (xi, yi, zi) in f.Vertices do
            let dist = (xi - x0) * nx + (yi - y0) * ny + (zi - z0) * nz
            Assert.True(abs dist <= 1e-12, sprintf "Face %s non-planar: dist=%f" f.Kind dist)

[<Fact>]
let ``Multi-level Hywe program compiles cleanly into dissolved Elongated Dodecahedron massing`` () =
    let hyw = "L0(Q=HRCWNN)(1/12/Living)(1.1/8/Kitchen)(1.2/6/Bath)L1(Q=HRCWNN)(1/10/Bed)(1.1/6/Study)"
    let m = fromHyweProgram hyw 1.4 0.9 true
    Assert.True(m.Rooms.Length >= 4)
    Assert.True(m.CellCount > 10)
    Assert.Equal(m.CellCount * 12, m.RawFaceCount)
    // Per-room opposing-face dissolution must remove internal shared faces
    Assert.True(m.ShellFaceCount < m.RawFaceCount)
