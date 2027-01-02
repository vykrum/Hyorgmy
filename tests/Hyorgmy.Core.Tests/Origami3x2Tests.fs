module Hyorgmy.Core.Tests.Origami3x2Tests

open Xunit
open Hyorgmy.Core.Origami3x2

[<Fact>]
let ``Zero-cut 6-triangle dodecahedron top cap collapses rigidly to a flat packet`` () =
    let hyw = "L0(Q=HRCWNN)(1/10/Living)(1.1/6/Kitchen)"
    for t in [ 0.0; 0.25; 0.5; 0.75; 1.0 ] do
        let res = dodecaTopFlatFoldHyweLevel hyw 0 1.4 t
        Assert.True(res.CellCount >= 4)
        Assert.Equal(res.CellCount * 6, res.PanelCount)
        Assert.InRange(res.MaxEdgeError, 0.0, 1e-12)
        if t = 1.0 then
            Assert.InRange(res.MaxOutOfPlaneAtFlat, 0.0, 1e-12)
