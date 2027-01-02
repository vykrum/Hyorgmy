module Hyorgmy.Core.Tests.Origami3x2Tests

open Xunit
open Hyorgmy.Core.Origami3x2

[<Fact>]
let ``1-cut dodecahedron top cap folds rigidly from flat net to closed 3D cap`` () =
    let hyw = "L0(Q=HRCWNN)(1/10/Living)(1.1/6/Kitchen)"
    for t in [ 0.0; 0.25; 0.5; 0.75; 1.0 ] do
        let res = dodecaTopCutFoldHyweLevel hyw 0 1.4 t
        Assert.True(res.CellCount >= 4)
        Assert.Equal(res.CellCount * 3, res.PanelCount)
        Assert.InRange(res.MaxEdgeError, 0.0, 1e-12)
        Assert.InRange(res.MaxPlanarityError, 0.0, 1e-12)
