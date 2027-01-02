module Hyorgmy.Core.Tests.Origami3x2Tests

open System
open Xunit
open Hyorgmy.Core.Origami3x2

let private dot (x1, y1, z1) (x2, y2, z2) = x1 * x2 + y1 * y2 + z1 * z2
let private dist (x1, y1, z1) (x2, y2, z2) =
    sqrt ((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1) + (z2 - z1) * (z2 - z1))

[<Fact>]
let ``3x2 degree-4 vertex preserves all four sector angles across full 1-DOF range`` () =
    let ca = cos Alpha
    for psiDeg in [ 0.0; 15.0; 30.0; 45.0; 60.0; 75.0; 90.0 ] do
        let v = solveDegree4Vertex (psiDeg * Math.PI / 180.0)
        Assert.InRange(abs (dot v.E0 v.E1 - ca), 0.0, 1e-12)
        Assert.InRange(abs (dot v.E0 v.E2 - ca), 0.0, 1e-12)
        Assert.InRange(abs (dot v.E1 v.E3 + ca), 0.0, 1e-12)
        Assert.InRange(abs (dot v.E2 v.E3 + ca), 0.0, 1e-12)

[<Fact>]
let ``3x2 degree-4 vertex hits exact 7-24-25 Pythagorean triple at full flat-fold`` () =
    let v = solveDegree4Vertex (Math.PI * 0.5)
    let x, y, z = v.E3
    Assert.Equal(-7.0 / 25.0, x, 12)
    Assert.Equal(0.0, y, 12)
    Assert.Equal(-24.0 / 25.0, z, 12)

[<Fact>]
let ``3x2 Miura-ori sheet preserves all edge lengths rigidly`` () =
    for psiDeg in [ 0.0; 20.0; 45.0; 70.0; 89.0 ] do
        let quads = foldMiura3x2Sheet (psiDeg * Math.PI / 180.0) 4 4
        Assert.Equal(16, quads.Length)
        for q in quads do
            let e0 = dist q.[0] q.[1]
            let e1 = dist q.[1] q.[2]
            let e2 = dist q.[2] q.[3]
            let e3 = dist q.[3] q.[0]
            Assert.InRange(abs (e0 - SlantLen), 0.0, 1e-12)
            Assert.InRange(abs (e1 - FlatLen),  0.0, 1e-12)
            Assert.InRange(abs (e2 - SlantLen), 0.0, 1e-12)
            Assert.InRange(abs (e3 - FlatLen),  0.0, 1e-12)

[<Fact>]
let ``Hywe level folded rigidly preserves every trapezoid edge length and planarity`` () =
    let hyw = "L0(Q=HRCWNN)(1/10/Living)(1.1/6/Kitchen)(1.2/4/Bath)L1(Q=HRCWNN)(1/8/Bed)"
    for psiDeg in [ 0.0; 25.0; 45.0; 70.0; 90.0 ] do
        let res = foldHyweLevel hyw 0 (psiDeg * Math.PI / 180.0)
        Assert.True(res.CellCount >= 5)
        Assert.Equal(res.CellCount * 2, res.PanelCount)
        Assert.InRange(res.MaxEdgeError, 0.0, 1e-12)
        Assert.InRange(res.MaxPlanarityError, 0.0, 1e-12)

[<Fact>]
let ``Dodecahedron top profile on Hywe level has 3 strictly planar faces per cell`` () =
    let hyw = "L0(Q=HRCWNN)(1/10/Living)(1.1/6/Kitchen)(1.2/4/Bath)"
    for capH in [ 0.0; 0.6; 1.2; 1.8 ] do
        let res = dodecaTopProfileHyweLevel hyw 0 capH
        Assert.True(res.CellCount >= 5)
        Assert.Equal(res.CellCount * 3, res.PanelCount)
        Assert.InRange(res.MaxPlanarityError, 0.0, 1e-12)

[<Fact>]
let ``1-cut dodecahedron top cap folds rigidly from flat net to closed 3D cap`` () =
    let hyw = "L0(Q=HRCWNN)(1/10/Living)(1.1/6/Kitchen)"
    for t in [ 0.0; 0.25; 0.5; 0.75; 1.0 ] do
        let res = dodecaTopCutFoldHyweLevel hyw 0 1.4 t
        Assert.True(res.CellCount >= 4)
        Assert.Equal(res.CellCount * 3, res.PanelCount)
        Assert.InRange(res.MaxEdgeError, 0.0, 1e-12)
        Assert.InRange(res.MaxPlanarityError, 0.0, 1e-12)
