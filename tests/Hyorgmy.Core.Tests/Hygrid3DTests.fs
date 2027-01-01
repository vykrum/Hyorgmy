module Hyorgmy.Core.Tests.Hygrid3DTests

open System.Collections.Generic
open Xunit
open Hywe.Core
open Hyorgmy.Core.Hygrid3D

[<Theory>]
[<InlineData(0, 0, 0)>]
[<InlineData(2, 1, 3)>]
[<InlineData(-12345, 67890, -54321)>]
[<InlineData(-1048575, 1048575, -1)>]
let ``packXYZ round-trips exact signed 21-bit Hygrid coordinates`` (x: int) (y: int) (z: int) =
    let k = packXYZ x y z
    Assert.Equal(x, unpackX k)
    Assert.Equal(y, unpackY k)
    Assert.Equal(z, unpackZ k)

[<Fact>]
let ``neighborOffsets preserves all 6 exact Hexel planar neighbors plus Z+-1`` () =
    let sqn = Hexel.Sqn.HRCWNN
    let offsets = neighborOffsets sqn PlanarFirst
    Assert.Equal(8, offsets.Length)
    let planar = Hexel.neighborOffsets sqn |> Array.map (fun (dx, dy) -> (dx, dy, 0)) |> Set.ofArray
    let all = offsets |> Set.ofArray
    for p in planar do
        Assert.Contains(p, all)
    Assert.Contains((0, 0, 1), all)
    Assert.Contains((0, 0, -1), all)

[<Fact>]
let ``growCluster keeps exact Hexel parity on every Z slice and is deterministic`` () =
    let sqn = Hexel.Sqn.HRCWNN
    let seed = Hexel.Hxl.AV(0, 0, 0) |> Hexel.hxlVld sqn
    let c1 = growCluster sqn Balanced seed 24 0 3 (HashSet<int64>())
    let c2 = growCluster sqn Balanced seed 24 0 3 (HashSet<int64>())
    Assert.Equal(24, c1.Length)
    Assert.Equal<Hexel.Hxl[]>(c1, c2)

    // Every single cell must already satisfy Hexel.hxlVld with zero drift
    for h in c1 do
        Assert.Equal(h, Hexel.hxlVld sqn h)

    let keys = HashSet<int64>(c1 |> Array.map packHxl3D)
    Assert.True(isConnected sqn keys)

[<Fact>]
let ``extractShell cancels shared walls and shared floor-ceiling caps identically`` () =
    let sqn = Hexel.Sqn.HRCWNN
    // Two vertically stacked cells share 1 top/bottom pair => 2*8 - 2 = 14 faces
    let stacked = [| Hexel.Hxl.AV(0, 0, 0); Hexel.Hxl.AV(0, 0, 1) |]
    let sVert = extractShell sqn 1.0 stacked
    Assert.Equal(16, sVert.RawFaceCount)
    Assert.Equal(14, sVert.ShellFaceCount)

    // Two adjacent Horizontal planar cells share 1 wall pair => 2*8 - 2 = 14 faces
    let sideBySide = [| Hexel.Hxl.AV(0, 0, 0); Hexel.Hxl.AV(2, 1, 0) |]
    let sHoriz = extractShell sqn 1.0 sideBySide
    Assert.Equal(16, sHoriz.RawFaceCount)
    Assert.Equal(14, sHoriz.ShellFaceCount)

[<Fact>]
let ``Composite 3-part Hygrid honeycomb fills 100 percent of cap slab volume exactly`` () =
    let hCap = 1.0
    let (vPrimary, vVertex, vEdge, total) = compositeCapVolumes hCap
    let exactSlab = 4.0 * hCap
    Assert.InRange(abs (vPrimary - exactSlab / 3.0), 0.0, 1e-12)
    Assert.InRange(abs (vVertex - exactSlab / 3.0), 0.0, 1e-12)
    Assert.InRange(abs (vEdge - exactSlab / 3.0), 0.0, 1e-12)
    Assert.InRange(abs (total - exactSlab), 0.0, 1e-12)

    let facets = buildCompositeHoneycomb 1.2 0.7 [| Hexel.Hxl.AV(0, 0, 0) |]
    Assert.Contains(facets, fun f -> f.Part = PrimaryCrystal)
    Assert.Contains(facets, fun f -> f.Part = VertexBipyramid)
    Assert.Contains(facets, fun f -> f.Part = EdgeTetrahedron)

[<Theory>]
[<InlineData("horizontal")>]
[<InlineData("vertical")>]
let ``hex12x8Polygon emits exact 3-4-5 corner-matching cells and cancels shell walls`` (orientation: string) =
    let sqn = if orientation = "horizontal" then Hexel.Sqn.HRCWNN else Hexel.Sqn.VRCWEE
    let v0 = hex12x8Polygon sqn (Hexel.Hxl.AV(0, 0, 0))
    if orientation = "horizontal" then
        Assert.Equal<(int * int)>([| (-6, 0); (-3, 4); (3, 4); (6, 0); (3, -4); (-3, -4) |], v0)
    else
        Assert.Equal<(int * int)>([| (0, -6); (4, -3); (4, 3); (0, 6); (-4, 3); (-4, -3) |], v0)

    let s0 = Set.ofArray v0
    for (dx, dy) in Hexel.neighborOffsets sqn do
        let shared = Set.intersect s0 (Set.ofArray (hex12x8Polygon sqn (Hexel.Hxl.AV(dx, dy, 0))))
        Assert.Equal(2, shared.Count)

    let pair =
        if orientation = "horizontal" then [| Hexel.Hxl.AV(0, 0, 0); Hexel.Hxl.AV(2, 1, 0) |]
        else [| Hexel.Hxl.AV(0, 0, 0); Hexel.Hxl.AV(1, 2, 0) |]
    let shell = extractShell12x8 sqn 1.0 pair
    Assert.Equal(16, shell.RawFaceCount)
    Assert.Equal(14, shell.ShellFaceCount)

[<Fact>]
let ``Composite 3-part 12x8 Hygrid honeycomb fills 100 percent of cap slab volume (72 * hCap)`` () =
    let hCap = 1.0
    let (vPrimary, vVertex, vEdge, total) = compositeCapVolumes12x8 hCap
    let exactSlab = 72.0 * hCap
    Assert.InRange(abs (vPrimary - exactSlab / 3.0), 0.0, 1e-12)
    Assert.InRange(abs (vVertex - exactSlab / 3.0), 0.0, 1e-12)
    Assert.InRange(abs (vEdge - exactSlab / 3.0), 0.0, 1e-12)
    Assert.InRange(abs (total - exactSlab), 0.0, 1e-12)

    let facets = buildCompositeHoneycomb12x8 1.2 0.7 [| Hexel.Hxl.AV(0, 0, 0) |]
    Assert.Contains(facets, fun f -> f.Part = PrimaryCrystal)
    Assert.Contains(facets, fun f -> f.Part = VertexBipyramid)
    Assert.Contains(facets, fun f -> f.Part = EdgeTetrahedron)
