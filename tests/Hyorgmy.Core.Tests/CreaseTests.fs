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

[<Theory>]
[<InlineData(0.0)>]
[<InlineData(0.25)>]
[<InlineData(0.5)>]
[<InlineData(0.75)>]
[<InlineData(1.0)>]
let ``Degree-4 bisected Hygrid vertex folds rigidly across full motion`` (t: float) =
    let psi = t * (System.Math.PI / 2.0)
    let st = Fold.solveDegree4Vertex psi
    let sectors = Fold.sectorAnglesDeg st
    let expected = [| 135.0; 45.0; 45.0; 135.0 |]

    for i = 0 to 3 do
        Assert.InRange(abs (sectors.[i] - expected.[i]), 0.0, 1e-9)

    Assert.InRange(abs (Fold.norm st.E1 - 1.0), 0.0, 1e-9)
    Assert.InRange(abs (Fold.norm st.E2 - 1.0), 0.0, 1e-9)
    Assert.InRange(abs (Fold.norm st.E3 - 1.0), 0.0, 1e-9)
    Assert.InRange(abs (Fold.norm st.E4 - 1.0), 0.0, 1e-9)

[<Fact>]
let ``Degree-4 vertex endpoints match flat sheet and fully folded state`` () =
    let flat = Fold.solveDegree4Vertex 0.0
    Assert.InRange(abs flat.Fold1Deg, 0.0, 1e-9)
    Assert.InRange(abs flat.Fold3Deg, 0.0, 1e-9)

    let folded = Fold.solveDegree4Vertex (System.Math.PI / 2.0)
    Assert.InRange(abs (folded.Fold1Deg - 180.0), 0.0, 1e-9)
    Assert.InRange(abs (folded.E3.Z + 1.0), 0.0, 1e-9)

[<Theory>]
[<InlineData(0.0)>]
[<InlineData(0.25)>]
[<InlineData(0.5)>]
[<InlineData(0.85)>]
let ``Multi-row multi-column rigid Hygrid sheet preserves all edge lengths and angles`` (t: float) =
    let th = t * (System.Math.PI / 2.0)
    let sheet = Fold.solveRigidSheet 4 6 th
    let sub (a: Fold.Vec3) (b: Fold.Vec3) : Fold.Vec3 =
        { X = a.X - b.X; Y = a.Y - b.Y; Z = a.Z - b.Z }

    Assert.Equal(24, sheet.Panels.Length)
    let sqrt2 = System.Math.Sqrt(2.0)

    for p in sheet.Panels do
        let u = sub p.P1 p.P0
        let v = sub p.P3 p.P0
        // Every straight edge stays length 1.0, every diagonal stays length sqrt(2)
        Assert.InRange(abs (Fold.norm u - 1.0), 0.0, 1e-9)
        Assert.InRange(abs (Fold.norm v - sqrt2), 0.0, 1e-9)
        Assert.InRange(abs (Fold.norm (sub p.P2 p.P3) - 1.0), 0.0, 1e-9)
        Assert.InRange(abs (Fold.norm (sub p.P2 p.P1) - sqrt2), 0.0, 1e-9)
        // Panel interior angle is strictly 45° or 135°
        let ang = Fold.angleDeg u v
        let err = min (abs (ang - 45.0)) (abs (ang - 135.0))
        Assert.InRange(err, 0.0, 1e-9)

[<Fact>]
let ``All rigid Tessellation strategies produce deterministic 0-45-90 crease graphs from Coxel`` () =
    let sqn = Hexel.Sqn.HRCWNN
    let seed = Hexel.Hxl.AV(0, 0, 0) |> Hexel.hxlVld sqn
    let rooms = Coxel.coxel sqn 0 [| (seed, Coxel.Refid "1.0", Coxel.Count 7, Coxel.Label "Pavilion") |] [||]
    let cxl = rooms.[0]

    Assert.Equal(2, strategies.Length)
    for strat in strategies do
        let g1 = fromCoxelWithStrategy strat cxl
        let g2 = fromCoxelWithStrategy strat cxl
        Assert.Equal<int>(g1.Edges.Count, g2.Edges.Count)
        Assert.True(g1.Edges.Count > 0)
        // Every non-boundary crease must be assigned M or V
        let unassigned = g1.Edges |> Map.toSeq |> Seq.filter (fun (_, k) -> k = Unassigned) |> Seq.length
        Assert.Equal(0, unassigned)
        // Every retained rigid strategy uses strictly 0°/45°/90° integer box-pleat edges
        for KeyValue(e, _) in g1.Edges do
            Assert.True((tryOctant e.A e.B).IsSome, sprintf "Strategy %s emitted non-octant edge (%d,%d)->(%d,%d)" strat.Id e.A.X e.A.Y e.B.X e.B.Y)

[<Theory>]
[<InlineData(0.0)>]
[<InlineData(0.35)>]
[<InlineData(0.65)>]
[<InlineData(0.9)>]
let ``Stacked 3D Miura cellular block stays rigid and shares exact inter-layer ridges`` (t: float) =
    let th = t * (System.Math.PI / 2.0)
    let block = Fold.solveStackedMiura 3 4 5 th
    let sub (a: Fold.Vec3) (b: Fold.Vec3) : Fold.Vec3 =
        { X = a.X - b.X; Y = a.Y - b.Y; Z = a.Z - b.Z }
    let sqrt2 = System.Math.Sqrt(2.0)

    Assert.Equal(3 * 4 * 5, block.Panels.Length)

    // Every single panel across all layers keeps exact edge lengths and 45°/135° angles
    for (_, p) in block.Panels do
        let u = sub p.P1 p.P0
        let v = sub p.P3 p.P0
        Assert.InRange(abs (Fold.norm u - 1.0), 0.0, 1e-9)
        Assert.InRange(abs (Fold.norm v - sqrt2), 0.0, 1e-9)
        let ang = Fold.angleDeg u v
        Assert.InRange(min (abs (ang - 45.0)) (abs (ang - 135.0)), 0.0, 1e-9)

    // Adjacent layers meet with 0.000000 gap along every shared ridge line
    for l = 0 to block.Layers - 2 do
        for r = 0 to block.Rows do
            for c = 0 to block.Cols do
                let isShared = (l + c) % 2 = 1
                if isShared then
                    let pA = block.Vertices.[l].[r].[c]
                    let pB = block.Vertices.[l + 1].[r].[c]
                    Assert.InRange(Fold.norm (sub pA pB), 0.0, 1e-9)
