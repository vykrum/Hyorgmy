namespace Hyorgmy.Core

open System.Collections.Generic
open Hywe.Core

/// <summary>
/// 3D Face-Centered Cubic (FCC) integer lattice substrate designed to mirror
/// <see cref="Hywe.Core.Hexel"/>, <see cref="Hywe.Core.Coxel"/>, and <see cref="Hywe.Core.Asxel"/>
/// for eventual graduation into <c>Hywe.Core</c>.
/// </summary>
/// <remarks>
/// Parity rule: <c>(x + y + z) % 2 = 0</c> (pure integer coordinates, zero irrational numbers).
/// Every cell has 12 equidistant neighbors and a rhombic dodecahedron Voronoi dual that
/// tiles 3D space with zero gaps and exact 1:1 opposing-face cancellation.
/// </remarks>
module Fcc =

    /// <summary>Signed 21-bit mask covering [-1,048,576 .. 1,048,575] per axis inside one int64.</summary>
    [<Literal>]
    let private AxisMask = 0x1FFFFFL

    [<Literal>]
    let private AxisSignBit = 0x100000L

    [<Literal>]
    let private AxisSignExtend = -0x200000L

    /// <summary>Packs a 3D integer lattice coordinate (x, y, z) into a single int64 key (21/21/21 bits).</summary>
    let inline packXYZ (x: int) (y: int) (z: int) : int64 =
        ((int64 x &&& AxisMask) <<< 42)
        ||| ((int64 y &&& AxisMask) <<< 21)
        ||| (int64 z &&& AxisMask)

    let inline private signExtend21 (v: int64) : int =
        let masked = v &&& AxisMask
        if (masked &&& AxisSignBit) <> 0L then int (masked ||| AxisSignExtend)
        else int masked

    /// <summary>Unpacks the signed 21-bit X coordinate from a packed FCC key.</summary>
    let inline unpackX (k: int64) : int = signExtend21 (k >>> 42)

    /// <summary>Unpacks the signed 21-bit Y coordinate from a packed FCC key.</summary>
    let inline unpackY (k: int64) : int = signExtend21 (k >>> 21)

    /// <summary>Unpacks the signed 21-bit Z coordinate from a packed FCC key.</summary>
    let inline unpackZ (k: int64) : int = signExtend21 k

    /// <summary>Unpacks a packed int64 key into an (x, y, z) triple.</summary>
    let inline unpackXYZ (k: int64) : int * int * int =
        unpackX k, unpackY k, unpackZ k

    /// <summary>Returns true if (x, y, z) satisfies FCC parity: x + y + z ≡ 0 (mod 2).</summary>
    let inline isValid (x: int) (y: int) (z: int) : bool =
        (abs (x + y + z) % 2) = 0

    /// <summary>Snaps an arbitrary integer coordinate to the nearest valid FCC lattice cell.</summary>
    let snap (x: int) (y: int) (z: int) : int * int * int =
        if isValid x y z then (x, y, z)
        else (x + 1, y, z)

    /// <summary>Converts a <see cref="Hywe.Core.Hexel.Hxl"/> into its snapped FCC coordinate triple.</summary>
    let ofHxl (h: Hexel.Hxl) : int * int * int =
        let x, y, z = Hexel.hxlCrd h
        snap x y z

    /// <summary>Wraps an FCC coordinate triple as an available <see cref="Hywe.Core.Hexel.Hxl.AV"/>.</summary>
    let toHxlAV (x: int, y: int, z: int) : Hexel.Hxl =
        Hexel.AV(x, y, z)

    /// <summary>Canonical 12 equidistant FCC neighbor offsets (distance sqrt(2)).</summary>
    let canonicalOffsets : (int * int * int)[] = [|
        ( 1,  1,  0); ( 1, -1,  0); (-1,  1,  0); (-1, -1,  0)
        ( 1,  0,  1); ( 1,  0, -1); (-1,  0,  1); (-1,  0, -1)
        ( 0,  1,  1); ( 0,  1, -1); ( 0, -1,  1); ( 0, -1, -1)
    |]

    /// <summary>
    /// All 24 proper 3D rotation matrices of the chiral octahedral group O (det = +1).
    /// Direct 3D counterpart of <see cref="Hywe.Core.Hexel.Sqn"/> (Q24).
    /// </summary>
    let q24Matrices : int[,][] =
        let perms = [|
            (0, 1, 2,  1)
            (1, 2, 0,  1)
            (2, 0, 1,  1)
            (0, 2, 1, -1)
            (2, 1, 0, -1)
            (1, 0, 2, -1)
        |]
        let signs = [| -1; 1 |]
        [|
            for (p0, p1, p2, pSign) in perms do
                for sx in signs do
                    for sy in signs do
                        for sz in signs do
                            if pSign * sx * sy * sz = 1 then
                                let m = Array2D.zeroCreate<int> 3 3
                                m.[0, p0] <- sx
                                m.[1, p1] <- sy
                                m.[2, p2] <- sz
                                yield m
        |]

    let private applyMat (m: int[,]) (x: int, y: int, z: int) : int * int * int =
        let rx = m.[0, 0] * x + m.[0, 1] * y + m.[0, 2] * z
        let ry = m.[1, 0] * x + m.[1, 1] * y + m.[1, 2] * z
        let rz = m.[2, 0] * x + m.[2, 1] * y + m.[2, 2] * z
        (rx, ry, rz)

    /// <summary>Returns the 12 FCC neighbor offsets ordered by the specified Q24_3D operator index (0..23).</summary>
    let neighborOffsets (opIndex: int) : (int * int * int)[] =
        let idx = ((opIndex % 24) + 24) % 24
        let m = q24Matrices.[idx]
        canonicalOffsets |> Array.map (applyMat m)

    /// <summary>Checks whether all packed FCC cells form a single connected component under 12-neighbor adjacency.</summary>
    let isConnected (keys: HashSet<int64>) : bool =
        if keys.Count <= 1 then true
        else
            let start = keys |> Seq.head
            let visited = HashSet<int64>()
            let q = Queue<int64>()
            visited.Add(start) |> ignore
            q.Enqueue(start)
            while q.Count > 0 do
                let k = q.Dequeue()
                let x, y, z = unpackXYZ k
                for (dx, dy, dz) in canonicalOffsets do
                    let nk = packXYZ (x + dx) (y + dy) (z + dz)
                    if keys.Contains(nk) && visited.Add(nk) then
                        q.Enqueue(nk)
            visited.Count = keys.Count

    /// <summary>
    /// Deterministically grows a compact, connected 3D FCC cluster from <paramref name="seed"/>
    /// up to <paramref name="targetCount"/> cells using Q24_3D operator <paramref name="opIndex"/>.
    /// Prefers candidate positions with the highest count of own-cluster neighbors.
    /// </summary>
    let growCluster (opIndex: int) (seed: int * int * int) (targetCount: int) (obstacles: HashSet<int64>) : (int * int * int)[] =
        if targetCount <= 0 then [||]
        else
            let offsets = neighborOffsets opIndex
            let sx, sy, sz = snap (let x, y, z = seed in x) (let _, y, _ = seed in y) (let _, _, z = seed in z)
            let sKey = packXYZ sx sy sz
            let owned = HashSet<int64>()
            let ordered = ResizeArray<int * int * int>(targetCount)
            if not (obstacles.Contains(sKey)) then
                owned.Add(sKey) |> ignore
                ordered.Add((sx, sy, sz))

            let mutable keepGoing = ordered.Count > 0
            while keepGoing && ordered.Count < targetCount do
                let mutable bestKey = 0L
                let mutable bestScore = -1
                let mutable bestPt = (0, 0, 0)
                let mutable found = false

                for i = 0 to ordered.Count - 1 do
                    let cx, cy, cz = ordered.[i]
                    for d = 0 to offsets.Length - 1 do
                        let dx, dy, dz = offsets.[d]
                        let nx, ny, nz = cx + dx, cy + dy, cz + dz
                        let nk = packXYZ nx ny nz
                        if not (owned.Contains(nk)) && not (obstacles.Contains(nk)) then
                            let mutable ownNbrs = 0
                            for d2 = 0 to offsets.Length - 1 do
                                let dx2, dy2, dz2 = offsets.[d2]
                                if owned.Contains(packXYZ (nx + dx2) (ny + dy2) (nz + dz2)) then
                                    ownNbrs <- ownNbrs + 1
                            if not found || ownNbrs > bestScore then
                                found <- true
                                bestScore <- ownNbrs
                                bestKey <- nk
                                bestPt <- (nx, ny, nz)

                if found then
                    owned.Add(bestKey) |> ignore
                    ordered.Add(bestPt)
                else
                    keepGoing <- false

            ordered.ToArray()

    /// <summary>An oriented rhombic shell face emitted by exact opposing-face cancellation.</summary>
    type ShellFace = {
        Cell: int * int * int
        Direction: int * int * int
        Vertices: (float * float * float)[]
    }

    /// <summary>Result of Asxel-style 3D opposing-face dissolution over an FCC cluster.</summary>
    type ShellResult = {
        CellCount: int
        RawFaceCount: int
        ShellFaceCount: int
        Faces: ShellFace[]
    }

    let private rhombicVerts = [|
        ( 1.0,  0.0,  0.0); (-1.0,  0.0,  0.0)
        ( 0.0,  1.0,  0.0); ( 0.0, -1.0,  0.0)
        ( 0.0,  0.0,  1.0); ( 0.0,  0.0, -1.0)
        ( 0.5,  0.5,  0.5); ( 0.5,  0.5, -0.5)
        ( 0.5, -0.5,  0.5); ( 0.5, -0.5, -0.5)
        (-0.5,  0.5,  0.5); (-0.5,  0.5, -0.5)
        (-0.5, -0.5,  0.5); (-0.5, -0.5, -0.5)
    |]

    let private faceTemplateForDir (dx: int, dy: int, dz: int) : (float * float * float)[] =
        let fdx, fdy, fdz = float dx, float dy, float dz
        rhombicVerts
        |> Array.filter (fun (vx, vy, vz) -> abs (vx * fdx + vy * fdy + vz * fdz - 1.0) < 1e-6)

    let private dirTemplates : ((int * int * int) * (float * float * float)[])[] =
        canonicalOffsets |> Array.map (fun d -> d, faceTemplateForDir d)

    /// <summary>
    /// Dissolves all internal shared faces between adjacent FCC cells in the same cluster
    /// (exact 3D mirror of <c>Hywe.Core.Asxel.Refinements.cancelEdge</c>).
    /// </summary>
    let extractShell (cells: (int * int * int)[]) : ShellResult =
        let occ = HashSet<int64>()
        for (x, y, z) in cells do
            occ.Add(packXYZ x y z) |> ignore

        let shellFaces = ResizeArray<ShellFace>()
        let mutable rawCount = 0

        for (x, y, z) in cells do
            let fx, fy, fz = float x, float y, float z
            for ((dx, dy, dz), tpl) in dirTemplates do
                rawCount <- rawCount + 1
                if not (occ.Contains(packXYZ (x + dx) (y + dy) (z + dz))) then
                    let verts = tpl |> Array.map (fun (vx, vy, vz) -> fx + vx, fy + vy, fz + vz)
                    shellFaces.Add({ Cell = (x, y, z); Direction = (dx, dy, dz); Vertices = verts })

        {
            CellCount = cells.Length
            RawFaceCount = rawCount
            ShellFaceCount = shellFaces.Count
            Faces = shellFaces.ToArray()
        }
