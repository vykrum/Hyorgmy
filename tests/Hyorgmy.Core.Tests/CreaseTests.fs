module Hyorgmy.Core.Tests.CreaseTests

open Xunit
open Hywe.Core
open Hyorgmy.Core
open Hyorgmy.Core.Crease
open Hyorgmy.Core.Kawasaki
open Hyorgmy.Core.Tessellation

[<Fact>]
let ``Three meeting Horizontal Hygrid hexagons produce exact 135-90-135 vertex`` () =
    let sqn = Hexel.Sqn.HRCWNN
    let hxls = [|
        Hexel.Hxl.AV(0, 0, 0)
        Hexel.Hxl.AV(2, 1, 0)
        Hexel.Hxl.AV(2, -1, 0)
    |]
    let g = fromHexels sqn hxls
    // Shared vertex in 2x space is at (3, 0)
    let p = { X = 3; Y = 0 }
    let analysis = analyzeVertex p g

    Assert.Equal(3, analysis.Degree)
    Assert.Equal<int[]>([| 90; 135; 135 |], analysis.DegreeSectors |> Array.sort)
    Assert.False(analysis.SatisfiesKawasaki)
    Assert.Equal(Some (-1, 0), tryBisect90Direction p g)

[<Fact>]
let ``Bisecting 90 degree corners satisfies Kawasaki and Maekawa at shared vertex`` () =
    let sqn = Hexel.Sqn.HRCWNN
    let hxls = [|
        Hexel.Hxl.AV(0, 0, 0)
        Hexel.Hxl.AV(2, 1, 0)
        Hexel.Hxl.AV(2, -1, 0)
    |]
    let g = bisectHexels sqn hxls |> assignCanonicalMV
    let p = { X = 3; Y = 0 }
    let analysis = analyzeVertex p g

    Assert.Equal(4, analysis.Degree)
    Assert.Equal<int[]>([| 45; 45; 135; 135 |], analysis.DegreeSectors |> Array.sort)
    Assert.True(analysis.SatisfiesKawasaki)
    Assert.True(analysis.SatisfiesMaekawa)
    Assert.Equal(3, analysis.MountainCount)
    Assert.Equal(1, analysis.ValleyCount)

[<Fact>]
let ``Hywe Coxel compiles to valid flat-foldable crease graph`` () =
    let sqn = Hexel.Sqn.HRCWNN
    let seed = Hexel.Hxl.AV(0, 0, 0) |> Hexel.hxlVld sqn
    let rooms = Coxel.coxel sqn 0 [| (seed, Coxel.Refid "1.0", Coxel.Count 12, Coxel.Label "Canopy") |] [||]
    let g = fromCoxelFlatFoldable rooms.[0]

    let interior =
        vertices g
        |> Array.map (fun v -> analyzeVertex v g)
        |> Array.filter (fun a -> not a.IsBoundary)

    Assert.NotEmpty(interior)
    Assert.All(interior, fun a ->
        Assert.True(a.SatisfiesKawasaki, sprintf "Vertex (%d,%d) failed Kawasaki" a.Vertex.X a.Vertex.Y)
        Assert.True(a.SatisfiesMaekawa, sprintf "Vertex (%d,%d) failed Maekawa" a.Vertex.X a.Vertex.Y))
