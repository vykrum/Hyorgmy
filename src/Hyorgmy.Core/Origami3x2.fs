namespace Hyorgmy.Core

open System
open Hywe.Core

/// <summary>
/// Zero-cut, strictly rigid flat-folding kinematics for the 3×2 elongated dodecahedron top cap
/// (<see cref="Dodecahedron"/> / <c>Hywe.Core.Asxel.Dodeca3x2</c>).
/// </summary>
/// <remarks>
/// Adding the 3 long radial diagonal creases (A -> v0, A -> v2, A -> v4) splits the locked
/// degree-3 apex (3 quads) into a Kawasaki-exact degree-6 vertex (6 triangles:
/// theta0 + theta2 + theta4 = theta1 + theta3 + theta5 exactly for every capHeight > 0).
/// Every cell collapses smoothly and rigidly from the closed 3D dodecahedron top cap (t = 0)
/// into a zero-thickness flat-folded 6-triangle packet (t = 1) with zero edge stretch.
/// </remarks>
module Origami3x2 =

    /// <summary>A single rigid triangular panel after folding.</summary>
    type FoldPanel = {
        RoomId: string
        RoomName: string
        ColorIndex: int
        IsRidgeHalf: bool
        Vertices: (float * float * float)[]
        Normal: float * float * float
    }

    /// <summary>Result of folding a single level of 3×2 hexel dodecahedron top caps.</summary>
    type FoldedLevel = {
        LevelIndex: int
        CellCount: int
        PanelCount: int
        Panels: FoldPanel[]
        MaxEdgeError: float
        MaxOutOfPlaneAtFlat: float
    }

    let private add (a1, a2, a3) (b1, b2, b3) = (a1 + b1, a2 + b2, a3 + b3)
    let private scale s (a1, a2, a3) = (s * a1, s * a2, s * a3)
    let private sub (x1, y1, z1) (x2, y2, z2) = (x1 - x2, y1 - y2, z1 - z2)
    let private dot (x1, y1, z1) (x2, y2, z2) = x1 * x2 + y1 * y2 + z1 * z2
    let private cross (x1, y1, z1) (x2, y2, z2) =
        (y1 * z2 - z1 * y2, z1 * x2 - x1 * z2, x1 * y2 - y1 * x2)
    let private length v = sqrt (dot v v)
    let private unit v =
        let l = length v
        if l < 1e-12 then (1.0, 0.0, 0.0) else scale (1.0 / l) v
    let private angle u v = acos (max -1.0 (min 1.0 (dot (unit u) (unit v))))

    let private triNormal (pts: (float * float * float)[]) =
        unit (cross (sub pts.[1] pts.[0]) (sub pts.[2] pts.[0]))

    /// <summary>
    /// Solves the zero-cut symmetric degree-6 dodecahedron top cap at fold fraction
    /// <paramref name="foldFrac"/> in [0, 1] (0 = closed 3D cap, 1 = zero-thickness flat packet).
    /// Returns the 6 outer vertices in local cell coordinates centered at the apex.
    /// </summary>
    let private solveSingleCap (capHeight: float) (foldFrac: float) (isHoriz: bool) : (float * float * float)[] * (float * float * float)[] * float =
        let c = capHeight * 0.5
        let tTarget = max 0.0 (min 1.0 foldFrac)

        // Canonical Horizontal cap centered at (0,0) with mirror plane XZ (y = 0)
        // v0 valley (-1.5, 0, -c) and v3 ridge (+1.5, 0, 0) lie in the mirror plane
        let baseH = [|
            (-1.50,  0.00, -c)
            (-0.75,  1.00, 0.0)
            ( 0.75,  1.00, -c)
            ( 1.50,  0.00, 0.0)
            ( 0.75, -1.00, -c)
            (-0.75, -1.00, 0.0)
        |]
        let apexLocal = (0.0, 0.0, c)
        let rOrig = baseH |> Array.map (fun p -> sub p apexLocal)
        let lenR = rOrig |> Array.map length
        let uOrig = rOrig |> Array.map unit

        let t0 = angle rOrig.[0] rOrig.[1]
        let t1 = angle rOrig.[1] rOrig.[2]
        let t2 = angle rOrig.[2] rOrig.[3]
        let ct1 = cos t1

        // Mirror-aligned orthonormal frame where uOrig.[0] = ex, mirror normal = ey
        let ex = uOrig.[0]
        let ey = (0.0, 1.0, 0.0)
        let ez = unit (cross ey ex)
        let toFrame v = (dot v ex, dot v ey, dot v ez)
        let fromFrame (x, y, z) = add (scale x ex) (add (scale y ey) (scale z ez))

        let p1 = toFrame uOrig.[1]
        let p2 = toFrame uOrig.[2]
        let p3 = toFrame uOrig.[3]
        let g0 = atan2 (let (_, _, z) = p3 in z) (let (x, _, _) = p3 in x)
        let a1_0 = atan2 (let (_, y, _) = p1 in y) (let (_, _, z) = p1 in z)
        let u2z = (let (x, _, z) = p2 in -x * sin g0 + z * cos g0)
        let a2_0 = atan2 (let (_, y, _) = p2 in y) (-u2z)

        let evalF a1 a2 g =
            let u1 = (cos t0, sin t0 * sin a1, sin t0 * cos a1)
            let u2 = (cos g * cos t2 + sin g * sin t2 * cos a2,
                      sin t2 * sin a2,
                      sin g * cos t2 - cos g * sin t2 * cos a2)
            dot u1 u2 - ct1

        // Continuous Newton branch continuation from closed 3D cap (t=0) to target (t=tTarget)
        let steps = max 1 (int (ceil (tTarget * 24.0)))
        let mutable curG = g0
        let mutable a1 = a1_0
        let mutable a2 = a2_0
        for s = 1 to steps do
            let t = tTarget * (float s / float steps)
            a1 <- a1_0 * (1.0 - t)
            a2 <- a2_0 * (1.0 - t) + Math.PI * t
            for _ = 1 to 20 do
                let fg = evalF a1 a2 curG
                let df = (evalF a1 a2 (curG + 1e-7) - fg) / 1e-7
                if abs df > 1e-12 then curG <- curG - fg / df

        let u0F = (1.0, 0.0, 0.0)
        let u1F = (cos t0, sin t0 * sin a1, sin t0 * cos a1)
        let u2F = (cos curG * cos t2 + sin curG * sin t2 * cos a2,
                   sin t2 * sin a2,
                   sin curG * cos t2 - cos curG * sin t2 * cos a2)
        let u3F = (cos curG, 0.0, sin curG)
        let mirrorY (x, y, z) = (x, -y, z)
        let maxY = max (abs (let (_, y, _) = u1F in y)) (abs (let (_, y, _) = u2F in y))

        let dirsFrame = [| u0F; u1F; u2F; u3F; mirrorY u2F; mirrorY u1F |]
        let ptsCur =
            dirsFrame
            |> Array.mapi (fun i d ->
                let w = add apexLocal (scale lenR.[i] (fromFrame d))
                if isHoriz then w else (let (x, y, z) = w in (y, x, z)))
        let ptsOrig =
            baseH
            |> Array.map (fun w -> if isHoriz then w else (let (x, y, z) = w in (y, x, z)))

        (ptsOrig, ptsCur, maxY)

    /// <summary>
    /// Folds every 3×2 dodecahedron top cap on a single level with ZERO cuts by adding the
    /// 3 long radial diagonal creases (A -> v0, A -> v2, A -> v4), collapsing rigidly from
    /// closed 3D cap (foldFrac = 0.0) to a flat-folded zero-thickness packet (foldFrac = 1.0).
    /// </summary>
    let dodecaTopFlatFold (capHeight: float) (foldFrac: float) (levelIndex: int) (cxls: Coxel.Cxl[]) : FoldedLevel =
        let c = capHeight * 0.5
        let panels = ResizeArray<FoldPanel>()
        let mutable cellCount = 0
        let mutable maxEdgeErr = 0.0
        let mutable maxOutOfPlane = 0.0

        cxls
        |> Array.iteri (fun ci cxl ->
            let _, _, lvl = Hexel.hxlCrd cxl.Base
            if lvl = levelIndex then
                let rfid = Coxel.prpVlu cxl.Rfid
                let name = Coxel.prpVlu cxl.Name
                let isHoriz = match cxl.Seqn with | Hexel.Horizontal -> true | Hexel.Vertical -> false
                let ptsOrig, ptsCur, cellMaxY = solveSingleCap capHeight foldFrac isHoriz
                maxOutOfPlane <- max maxOutOfPlane cellMaxY

                let cells =
                    Array.append [| cxl.Base |] cxl.Hxls
                    |> Array.distinctBy Hexel.packHxl
                for h in cells do
                    let x, y, _ = Hexel.hxlCrd h
                    cellCount <- cellCount + 1
                    let cx, cy = Dodecahedron.toDodecaCenter cxl.Seqn x y
                    let shift (px, py, pz) = (cx + px, cy + py, pz)
                    let apex = (cx, cy, c)

                    for i = 0 to 5 do
                        let j = (i + 1) % 6
                        let oA, oB, oC = (cx, cy, c), shift ptsOrig.[i], shift ptsOrig.[j]
                        let cA, cB, cC = apex, shift ptsCur.[i], shift ptsCur.[j]
                        // Check all 3 triangle edge lengths rigidly
                        maxEdgeErr <- max maxEdgeErr (abs (length (sub cB cA) - length (sub oB oA)))
                        maxEdgeErr <- max maxEdgeErr (abs (length (sub cC cA) - length (sub oC oA)))
                        maxEdgeErr <- max maxEdgeErr (abs (length (sub cC cB) - length (sub oC oB)))
                        let tri = [| cA; cB; cC |]
                        panels.Add({
                            RoomId = rfid
                            RoomName = name
                            ColorIndex = ci
                            IsRidgeHalf = (i % 2 = 0)
                            Vertices = tri
                            Normal = triNormal tri
                        }))

        {
            LevelIndex = levelIndex
            CellCount = cellCount
            PanelCount = panels.Count
            Panels = panels.ToArray()
            MaxEdgeError = maxEdgeErr
            MaxOutOfPlaneAtFlat = maxOutOfPlane
        }

    /// <summary>
    /// Compiles a Hywe <c>.hyw</c> program string and runs the zero-cut 6-triangle rigid flat-fold
    /// of the 3×2 dodecahedron top caps on a single level.
    /// </summary>
    let dodecaTopFlatFoldHyweLevel (hyweStr: string) (levelIndex: int) (capHeight: float) (foldFrac: float) : FoldedLevel =
        let rooms, _, _, _ = Zaxel.generateMultiLevelLayout hyweStr "0,0" [||] None None None
        dodecaTopFlatFold capHeight foldFrac levelIndex rooms

    /// <summary>A single pin-jointed bar in the deployable 3×2 dodecahedron top frame.</summary>
    type FrameBar = {
        A: float * float * float
        B: float * float * float
        Kind: string // "hex" | "ridge" | "lock"
        ColorIndex: int
    }

    /// <summary>Result of folding a connected 3-spoke pin-jointed 3×2 dodecahedron floor-plate frame.</summary>
    type FoldedFrame = {
        LevelIndex: int
        CellCount: int
        Bars: FrameBar[]
        ScaleX: float
        ScaleY: float
        MaxZ: float
        MaxBarError: float
        MaxLockGap: float
    }

    /// <summary>
    /// Exact zero-stretch flat collapse of a CONNECTED 3-spoke 3×2 dodecahedron top frame
    /// (outer hex edges + ridge spokes A -> v1, v3, v5; no panels).
    /// At foldFrac = 0.0 (deployed), the 3 locking diagonal tie-bars (A -> v0, v2, v4) snap in
    /// with 0.0 gap, turning the flexible frame (DOF ≈ 3N - 6) into a rigid space truss (DOF ≈ -6).
    /// At foldFrac = 1.0, the entire connected floor plate lies flat in z = 0.0 with zero bar stretch.
    /// </summary>
    let dodecaFrameFold (capHeight: float) (foldFrac: float) (levelIndex: int) (cxls: Coxel.Cxl[]) : FoldedFrame =
        let c = capHeight * 0.5
        let t = max 0.0 (min 1.0 foldFrac)
        let u = 1.0 - (1.0 - t) * (1.0 - t)
        let sx = sqrt (1.0 + c * c * u / 2.25)
        let sy = sqrt (1.0 + 0.75 * c * c * u)
        let sz = 1.0 - t

        let lSlant = sqrt (1.5625 + c * c)
        let lFlat  = sqrt (2.25   + c * c)
        let lDiag0 = sqrt (2.25   + 4.0 * c * c)
        let lDiag2 = sqrt (1.5625 + 4.0 * c * c)

        let bars = ResizeArray<FrameBar>()
        let mutable cellCount = 0
        let mutable maxBarErr = 0.0
        let mutable maxLockGap = 0.0
        let mutable maxZ = 0.0

        cxls
        |> Array.iteri (fun ci cxl ->
            let _, _, lvl = Hexel.hxlCrd cxl.Base
            if lvl = levelIndex then
                let isHoriz = match cxl.Seqn with | Hexel.Horizontal -> true | Hexel.Vertical -> false
                let base2D = if isHoriz then Dodecahedron.baseHexHorizontal else Dodecahedron.baseHexVertical
                let cells =
                    Array.append [| cxl.Base |] cxl.Hxls
                    |> Array.distinctBy Hexel.packHxl
                for h in cells do
                    let x, y, _ = Hexel.hxlCrd h
                    cellCount <- cellCount + 1
                    let cx, cy = Dodecahedron.toDodecaCenter cxl.Seqn x y
                    let topZ = [| -c; 0.0; -c; 0.0; -c; 0.0 |]
                    // Exact anisotropic scaling preserves every hex & ridge bar length to machine precision
                    let xf (px, py, pz) =
                        let z' = pz * sz
                        if abs z' > maxZ then maxZ <- abs z'
                        if isHoriz then (px * sx, py * sy, z')
                        else (px * sy, py * sx, z')

                    let vs = Array.init 6 (fun i -> xf (cx + fst base2D.[i], cy + snd base2D.[i], topZ.[i]))
                    let apex = xf (cx, cy, c)

                    for i = 0 to 5 do
                        let j = (i + 1) % 6
                        let expLen = if i = 1 || i = 4 then lFlat else lSlant
                        maxBarErr <- max maxBarErr (abs (length (sub vs.[j] vs.[i]) - expLen))
                        bars.Add({ A = vs.[i]; B = vs.[j]; Kind = "hex"; ColorIndex = ci })

                    // 3 primary ridge spokes (foldable frame)
                    for (i, expLen) in [| (1, lSlant); (3, lFlat); (5, lSlant) |] do
                        maxBarErr <- max maxBarErr (abs (length (sub vs.[i] apex) - expLen))
                        bars.Add({ A = apex; B = vs.[i]; Kind = "ridge"; ColorIndex = ci })

                    // 3 snap-in locking diagonal tie-bars (fit exactly only at t = 0)
                    for (i, expLen) in [| (0, lDiag0); (2, lDiag2); (4, lDiag2) |] do
                        maxLockGap <- max maxLockGap (abs (length (sub vs.[i] apex) - expLen))
                        bars.Add({ A = apex; B = vs.[i]; Kind = "lock"; ColorIndex = ci }))

        {
            LevelIndex = levelIndex
            CellCount = cellCount
            Bars = bars.ToArray()
            ScaleX = sx
            ScaleY = sy
            MaxZ = maxZ
            MaxBarError = maxBarErr
            MaxLockGap = maxLockGap
        }

    /// <summary>
    /// Compiles a Hywe <c>.hyw</c> program string and folds the connected 3-spoke 3×2
    /// dodecahedron top frame on a single level.
    /// </summary>
    let dodecaFrameFoldHyweLevel (hyweStr: string) (levelIndex: int) (capHeight: float) (foldFrac: float) : FoldedFrame =
        let rooms, _, _, _ = Zaxel.generateMultiLevelLayout hyweStr "0,0" [||] None None None
        dodecaFrameFold capHeight foldFrac levelIndex rooms
