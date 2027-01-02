namespace Hyorgmy.Core

open System.Collections.Generic
open Hywe.Core

/// <summary>
/// Dyadic 3×2 (w=0.75, h=1.0, pitch=9/8=1.125) Elongated Dodecahedron massing engine
/// matching <c>Hywe.Core.Asxel.Dodeca3x2</c>, driven directly by <see cref="Hywe.Core"/>
/// <c>Coxel</c> and <c>Zaxel</c> multi-level definitions.
/// </summary>
/// <remarks>
/// Every Horizontal cell has exact dyadic vertices (-1.5,0)(-0.75,1)(0.75,1)(1.5,0)(0.75,-1)(-0.75,-1)
/// (shifted: (0,1)(0.75,2)(2.25,2)(3,1)(2.25,0)(0.75,0)) with edge lengths 1.5 (flat) and 1.25 (slanted),
/// area 4.5, aspect ratio 3:2, and flat-edge ratio 1/2 — yielding a single-shape, zero-filler,
/// 100% space-filling 12-face convex crystal with untouched integer logical Hexel centers.
/// </remarks>
module Dodecahedron =

    /// <summary>Canonical half-flat-edge width w = 0.75 (total width = 4w = 3.0).</summary>
    [<Literal>]
    let W = 0.75

    /// <summary>Canonical half-height h = 1.0 (total height = 2h = 2.0).</summary>
    [<Literal>]
    let H = 1.0

    /// <summary>Exact dyadic pitch factor (9/8 = 1.125) mapping logical Hexel centers to 3×2 space.</summary>
    [<Literal>]
    let PitchScale = 1.125

    /// <summary>Physical unit area of one 3×2 dodecahedron cell.</summary>
    [<Literal>]
    let CellArea = 4.5

    [<Literal>]
    let private AxisMask = 0x1FFFFFL

    /// <summary>Packs a 3D integer Hygrid coordinate (x, y, z) into a single int64 key (21/21/21 bits).</summary>
    let inline packXYZ (x: int) (y: int) (z: int) : int64 =
        ((int64 x &&& AxisMask) <<< 42)
        ||| ((int64 y &&& AxisMask) <<< 21)
        ||| (int64 z &&& AxisMask)

    /// <summary>Base 3×2 Horizontal hexagon vertices centered at (0, 0).</summary>
    let baseHexHorizontal : (float * float)[] = [|
        (-2.0 * W,  0.0); (-W,  H); ( W,  H)
        ( 2.0 * W,  0.0); ( W, -H); (-W, -H)
    |]

    /// <summary>Base 2×3 Vertical hexagon vertices centered at (0, 0) (exact transpose).</summary>
    let baseHexVertical : (float * float)[] = [|
        ( 0.0, -2.0 * W); ( H, -W); ( H,  W)
        ( 0.0,  2.0 * W); (-H,  W); (-H, -W)
    |]

    /// <summary>Maps a Hywe.Core Hexel planar coordinate into its exact 3×2 dyadic center (cx, cy).</summary>
    let toDodecaCenter (sqn: Hexel.Sqn) (x: int) (y: int) : float * float =
        match sqn with
        | Hexel.Horizontal -> (float x * PitchScale, float y)
        | Hexel.Vertical -> (float x, float y * PitchScale)

    /// <summary>A single flat quad face of an elongated dodecahedron room shell.</summary>
    type MassingFace = {
        RoomId: string
        RoomName: string
        Level: int
        Kind: string
        Vertices: (float * float * float)[]
        Normal: float * float * float
    }

    /// <summary>Compiled elongated dodecahedron massing for a multi-level Hywe layout.</summary>
    type MassingResult = {
        Rooms: (string * string * int * int)[] // (rfid, name, level, cellCount)
        Faces: MassingFace[]
        RawFaceCount: int
        ShellFaceCount: int
        CellCount: int
    }

    let private edgeNbrHorizontal = [| (-2, 1); (0, 2); (2, 1); (2, -1); (0, -2); (-2, -1) |]
    let private edgeNbrVertical   = [| (1, -2); (2, 0); (1, 2); (-1, 2); (-2, 0); (-1, -2) |]

    // Exact 3 upper/lower inter-layer neighbor deltas in Hywe.Core Hexel indices
    // Even (z) -> Odd (z±1): shift +(w, h) lands over alternating vertices v0, v2, v4
    let private evenToOddH = [| (0, 0); (0, -2); (-2, -1) |]
    let private oddToEvenH = [| (0, 0); (0,  2); ( 2,  1) |]
    let private evenToOddV = [| (0, 0); (-2, 0); (-1, -2) |]
    let private oddToEvenV = [| (0, 0); ( 2, 0); ( 1,  2) |]

    let private faceNormal (pts: (float * float * float)[]) : float * float * float =
        let x0, y0, z0 = pts.[0]
        let x1, y1, z1 = pts.[1]
        let x2, y2, z2 = pts.[2]
        let ux, uy, uz = x1 - x0, y1 - y0, z1 - z0
        let vx, vy, vz = x2 - x0, y2 - y0, z2 - z0
        let nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        let l = sqrt (nx * nx + ny * ny + nz * nz)
        if l < 1e-12 then (0.0, 0.0, 1.0) else (nx / l, ny / l, nz / l)

    /// <summary>
    /// Compiles an array of <see cref="Hywe.Core.Coxel.Cxl"/> rooms into a 100% space-filling,
    /// zero-filler 3×2 Elongated Dodecahedron 3D massing with per-room opposing-face shell dissolution.
    /// </summary>
    let fromCoxels (beltHeight: float) (capHeight: float) (dissolveSameRoom: bool) (cxls: Coxel.Cxl[]) : MassingResult =
        let b = beltHeight * 0.5
        let c = capHeight * 0.5
        let step = 2.0 * b

        // Build occupancy map: (x, y, z) -> rfid
        let ownerMap = Dictionary<int64, string>()
        let roomSummaries = ResizeArray<string * string * int * int>()
        let allEntries = ResizeArray<Coxel.Cxl * string * string * Hexel.Hxl>()

        for cxl in cxls do
            let rfid = Coxel.prpVlu cxl.Rfid
            let name = Coxel.prpVlu cxl.Name
            let _, _, lvl = Hexel.hxlCrd cxl.Base
            let cells =
                Array.append [| cxl.Base |] cxl.Hxls
                |> Array.distinctBy Hexel.packHxl
            roomSummaries.Add((rfid, name, lvl, cells.Length))
            for h in cells do
                let x, y, z = Hexel.hxlCrd h
                ownerMap.[packXYZ x y z] <- rfid
                allEntries.Add((cxl, rfid, name, h))

        let faces = ResizeArray<MassingFace>()
        let mutable rawCount = 0

        let shouldEmit (rfid: string) (nx: int) (ny: int) (nz: int) =
            if not dissolveSameRoom then true
            else
                match ownerMap.TryGetValue(packXYZ nx ny nz) with
                | true, other -> other <> rfid
                | false, _ -> true

        for (cxl, rfid, name, h) in allEntries do
            let x, y, z = Hexel.hxlCrd h
            let odd = (abs z % 2) = 1
            let sign = if odd then -1.0 else 1.0
            let isHoriz = match cxl.Seqn with | Hexel.Horizontal -> true | Hexel.Vertical -> false
            let rawCx, rawCy = toDodecaCenter cxl.Seqn x y
            let ox = rawCx + (if odd then (if isHoriz then W else H) else 0.0)
            let oy = rawCy + (if odd then (if isHoriz then H else W) else 0.0)
            let oz = float z * step

            let v2D = if isHoriz then baseHexHorizontal else baseHexVertical
            let pt (vx, vy) dz = (ox + vx * sign, oy + vy * sign, oz + dz)

            // Exact coplanar alternating cap heights: z_apex + z_valley = 2 * z_ridge
            let topZ = [| b - c; b; b - c; b; b - c; b |]
            let botZ = [| -b + c; -b; -b + c; -b; -b + c; -b |]
            let topApex = (ox, oy, oz + b + c)
            let botApex = (ox, oy, oz - b - c)

            // 6 vertical walls
            let edgeNbr = if isHoriz then edgeNbrHorizontal else edgeNbrVertical
            for i = 0 to 5 do
                rawCount <- rawCount + 1
                let dx0, dy0 = edgeNbr.[i]
                let dx = if odd then -dx0 else dx0
                let dy = if odd then -dy0 else dy0
                if shouldEmit rfid (x + dx) (y + dy) z then
                    let j = (i + 1) % 6
                    let p0 = pt v2D.[i] botZ.[i]
                    let p1 = pt v2D.[j] botZ.[j]
                    let p2 = pt v2D.[j] topZ.[j]
                    let p3 = pt v2D.[i] topZ.[i]
                    let mx = (fst v2D.[i] + fst v2D.[j]) * 0.5 * sign
                    let my = (snd v2D.[i] + snd v2D.[j]) * 0.5 * sign
                    let nx, ny, nz = faceNormal [| p0; p1; p2 |]
                    let n = if nx * mx + ny * my < 0.0 then (-nx, -ny, -nz) else (nx, ny, nz)
                    faces.Add({
                        RoomId = rfid; RoomName = name; Level = z; Kind = "wall"
                        Vertices = [| p0; p1; p2; p3 |]
                        Normal = n
                    })

            // 3 upper + 3 lower exact planar rhombic cap faces
            let nbrD =
                match isHoriz, odd with
                | true, false -> evenToOddH
                | true, true -> oddToEvenH
                | false, false -> evenToOddV
                | false, true -> oddToEvenV

            let upRhombi = [|
                [| topApex; pt v2D.[1] topZ.[1]; pt v2D.[2] topZ.[2]; pt v2D.[3] topZ.[3] |]
                [| topApex; pt v2D.[3] topZ.[3]; pt v2D.[4] topZ.[4]; pt v2D.[5] topZ.[5] |]
                [| topApex; pt v2D.[5] topZ.[5]; pt v2D.[0] topZ.[0]; pt v2D.[1] topZ.[1] |]
            |]
            let dnRhombi = [|
                [| botApex; pt v2D.[3] botZ.[3]; pt v2D.[2] botZ.[2]; pt v2D.[1] botZ.[1] |]
                [| botApex; pt v2D.[5] botZ.[5]; pt v2D.[4] botZ.[4]; pt v2D.[3] botZ.[3] |]
                [| botApex; pt v2D.[1] botZ.[1]; pt v2D.[0] botZ.[0]; pt v2D.[5] botZ.[5] |]
            |]

            for k = 0 to 2 do
                let dx, dy = nbrD.[k]
                rawCount <- rawCount + 1
                if shouldEmit rfid (x + dx) (y + dy) (z + 1) then
                    let nx, ny, nz = faceNormal upRhombi.[k]
                    let n = if nz < 0.0 then (-nx, -ny, -nz) else (nx, ny, nz)
                    faces.Add({ RoomId = rfid; RoomName = name; Level = z; Kind = "cap-up"; Vertices = upRhombi.[k]; Normal = n })
                rawCount <- rawCount + 1
                if shouldEmit rfid (x + dx) (y + dy) (z - 1) then
                    let nx, ny, nz = faceNormal dnRhombi.[k]
                    let n = if nz > 0.0 then (-nx, -ny, -nz) else (nx, ny, nz)
                    faces.Add({ RoomId = rfid; RoomName = name; Level = z; Kind = "cap-down"; Vertices = dnRhombi.[k]; Normal = n })

        {
            Rooms = roomSummaries.ToArray()
            Faces = faces.ToArray()
            RawFaceCount = rawCount
            ShellFaceCount = faces.Count
            CellCount = allEntries.Count
        }

    /// <summary>
    /// Compiles a real multi-level <c>Hywe</c> <c>.hyw</c> program string directly into a
    /// 3×2 Elongated Dodecahedron 3D massing using <see cref="Hywe.Core.Zaxel.generateMultiLevelLayout"/>.
    /// </summary>
    let fromHyweProgram (hyweStr: string) (beltHeight: float) (capHeight: float) (dissolveSameRoom: bool) : MassingResult =
        let rooms, _, _, _ = Zaxel.generateMultiLevelLayout hyweStr "0,0" [||] None None None
        fromCoxels beltHeight capHeight dissolveSameRoom rooms
