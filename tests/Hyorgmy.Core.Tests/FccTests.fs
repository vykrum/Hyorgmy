module Hyorgmy.Core.Tests.FccTests

open System.Collections.Generic
open Xunit
open Hywe.Core
open Hyorgmy.Core
open Hyorgmy.Core.Fcc

[<Theory>]
[<InlineData(0, 0, 0)>]
[<InlineData(1, 1, 0)>]
[<InlineData(-12345, 67890, -54321)>]
[<InlineData(-1048575, 1048575, -1)>]
let ``packXYZ round-trips signed 21-bit coordinates exactly`` (x: int) (y: int) (z: int) =
    let k = packXYZ x y z
    Assert.Equal((x, y, z), unpackXYZ k)

[<Fact>]
let ``Q24_3D has exactly 24 proper octahedral rotations preserving 12 FCC neighbors`` () =
    Assert.Equal(24, q24Matrices.Length)
    let canonSet = canonicalOffsets |> Set.ofArray
    for i = 0 to 23 do
        let m = q24Matrices.[i]
        let det =
            m.[0,0] * (m.[1,1]*m.[2,2] - m.[1,2]*m.[2,1])
            - m.[0,1] * (m.[1,0]*m.[2,2] - m.[1,2]*m.[2,0])
            + m.[0,2] * (m.[1,0]*m.[2,1] - m.[1,1]*m.[2,0])
        Assert.Equal(1, det)
        let rotSet = neighborOffsets i |> Set.ofArray
        Assert.Equal<Set<int * int * int>>(canonSet, rotSet)

[<Fact>]
let ``Hywe Hexel converts cleanly to valid FCC coordinates and grows deterministically`` () =
    let h = Hexel.Hxl.AV(2, 1, 0)
    let seed = ofHxl h
    let sx, sy, sz = seed
    Assert.True(isValid sx sy sz)

    let c1 = growCluster 0 seed 24 (HashSet<int64>())
    let c2 = growCluster 0 seed 24 (HashSet<int64>())
    Assert.Equal(24, c1.Length)
    Assert.Equal<(int * int * int)[]>(c1, c2)

    let keys = HashSet<int64>(c1 |> Array.map (fun (x, y, z) -> packXYZ x y z))
    Assert.True(isConnected keys)

[<Fact>]
let ``FCC shell dissolution cancels internal shared rhombic faces exactly`` () =
    let cells = [| (0, 0, 0); (1, 1, 0) |]
    let shell = extractShell cells
    // 2 cells * 12 faces = 24 raw; 1 shared internal face cancelled from both sides => 22 shell faces
    Assert.Equal(24, shell.RawFaceCount)
    Assert.Equal(22, shell.ShellFaceCount)
    Assert.All(shell.Faces, fun f -> Assert.Equal(4, f.Vertices.Length))

    // Larger compact cluster dissolves majority of internal faces
    let big = growCluster 7 (0, 0, 0) 32 (HashSet<int64>())
    let bigShell = extractShell big
    Assert.Equal(32 * 12, bigShell.RawFaceCount)
    Assert.True(bigShell.ShellFaceCount < bigShell.RawFaceCount / 2)
