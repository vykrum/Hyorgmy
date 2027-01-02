namespace Hyorgmy.Core

open System
open Hywe.Core

/// <summary>
/// 1-DOF strictly rigid cut-and-fold kinematics for the 3-face top cap of the adjusted dyadic
/// 3×2 elongated dodecahedron (<see cref="Dodecahedron"/> / <c>Hywe.Core.Asxel.Dodeca3x2</c>).
/// </summary>
/// <remarks>
/// Cutting the single ridge edge A -> v3 on each cap breaks the degree-3 tripod lock.
/// The true rhombus (Face 2: A · v5 · v0 · v1) remains fixed while the two wing parallelograms
/// (Face 0: A · v1 · v2 · v3 and Face 1: A · v3 · v4 · v5) hinge rigidly around A -> v1 and
/// A -> v5 via Rodrigues' rotation — unfolding cleanly from closed 3D cap to flat 3-face net
/// with zero edge stretch and exact planarity.
/// </remarks>
module Origami3x2 =

    /// <summary>A single rigid planar quad panel after folding.</summary>
    type FoldPanel = {
        RoomId: string
        RoomName: string
        ColorIndex: int
        IsBaseRhombus: bool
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
        MaxPlanarityError: float
    }

    let private sub (x1, y1, z1) (x2, y2, z2) = (x1 - x2, y1 - y2, z1 - z2)
    let private dot (x1, y1, z1) (x2, y2, z2) = x1 * x2 + y1 * y2 + z1 * z2
    let private cross (x1, y1, z1) (x2, y2, z2) =
        (y1 * z2 - z1 * y2, z1 * x2 - x1 * z2, x1 * y2 - y1 * x2)
    let private length (x, y, z) = sqrt (x * x + y * y + z * z)

    let private faceNormal (pts: (float * float * float)[]) =
        let n = cross (sub pts.[1] pts.[0]) (sub pts.[2] pts.[0])
        let l = length n
        if l < 1e-12 then (0.0, 0.0, 1.0)
        else
            let nx, ny, nz = n
            (nx / l, ny / l, nz / l)

    let private rotateAroundAxis (origin: float * float * float) (axis: float * float * float) (angle: float) (p: float * float * float) =
        let ox, oy, oz = origin
        let kx, ky, kz = axis
        let vx, vy, vz = sub p origin
        let ca = cos angle
        let sa = sin angle
        let kdotv = dot axis (vx, vy, vz)
        let cx, cy, cz = cross axis (vx, vy, vz)
        (ox + vx * ca + cx * sa + kx * kdotv * (1.0 - ca),
         oy + vy * ca + cy * sa + ky * kdotv * (1.0 - ca),
         oz + vz * ca + cz * sa + kz * kdotv * (1.0 - ca))

    /// <summary>
    /// 1-DOF strictly rigid cut-and-fold unfolding of the 3-face dodecahedron top cap across a
    /// single level of 3×2 hexels. Cuts ridge edge A -> v3 on each cap so Face 0 and Face 1
    /// hinge rigidly around A -> v1 and A -> v5 relative to the true rhombus (Face 2).
    /// </summary>
    /// <param name="capHeight">Fixed cap height of the closed dodecahedron top (e.g. 1.4).</param>
    /// <param name="foldFrac">0.0 = completely flat 3-face rigid net; 1.0 = completely closed 3D cap.</param>
    let dodecaTopCutFold (capHeight: float) (foldFrac: float) (levelIndex: int) (cxls: Coxel.Cxl[]) : FoldedLevel =
        let c = capHeight * 0.5
        let t = max 0.0 (min 1.0 foldFrac)
        let panels = ResizeArray<FoldPanel>()
        let mutable cellCount = 0
        let mutable maxEdgeErr = 0.0
        let mutable maxPlanErr = 0.0

        let checkRigidity (orig: (float * float * float)[]) (cur: (float * float * float)[]) =
            for i = 0 to 3 do
                let d0 = length (sub orig.[(i + 1) % 4] orig.[i])
                let d1 = length (sub cur.[(i + 1) % 4] cur.[i])
                maxEdgeErr <- max maxEdgeErr (abs (d1 - d0))
            let n = faceNormal cur
            for p in cur do
                maxPlanErr <- max maxPlanErr (abs (dot (sub p cur.[0]) n))

        cxls
        |> Array.iteri (fun ci cxl ->
            let _, _, lvl = Hexel.hxlCrd cxl.Base
            if lvl = levelIndex then
                let rfid = Coxel.prpVlu cxl.Rfid
                let name = Coxel.prpVlu cxl.Name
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
                    let pt i = (cx + fst base2D.[i], cy + snd base2D.[i], topZ.[i])
                    let apex = (cx, cy, c)

                    let f0Orig = [| apex; pt 1; pt 2; pt 3 |]
                    let f1Orig = [| apex; pt 3; pt 4; pt 5 |]
                    let f2Orig = [| apex; pt 5; pt 0; pt 1 |]

                    let orientUp q =
                        let nx, ny, nz = faceNormal q
                        if nz < 0.0 then (-nx, -ny, -nz) else (nx, ny, nz)

                    let n0 = orientUp f0Orig
                    let n1 = orientUp f1Orig
                    let n2 = orientUp f2Orig

                    let unit v =
                        let l = length v
                        let vx, vy, vz = v
                        if l < 1e-12 then (1.0, 0.0, 0.0) else (vx / l, vy / l, vz / l)

                    let axis0 = unit (sub (pt 1) apex)
                    let axis1 = unit (sub (pt 5) apex)

                    let angleToFlat nFrom nTo axis =
                        let dp = max -1.0 (min 1.0 (dot nFrom nTo))
                        let ang = acos dp
                        let s = dot (cross nFrom nTo) axis
                        if s >= 0.0 then ang else -ang

                    let flatAng0 = angleToFlat n0 n2 axis0
                    let flatAng1 = angleToFlat n1 n2 axis1

                    let f0 = f0Orig |> Array.map (rotateAroundAxis apex axis0 (flatAng0 * (1.0 - t)))
                    let f1 = f1Orig |> Array.map (rotateAroundAxis apex axis1 (flatAng1 * (1.0 - t)))

                    checkRigidity f0Orig f0
                    checkRigidity f1Orig f1
                    checkRigidity f2Orig f2Orig

                    panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsBaseRhombus = false; Vertices = f0;     Normal = faceNormal f0 })
                    panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsBaseRhombus = false; Vertices = f1;     Normal = faceNormal f1 })
                    panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsBaseRhombus = true;  Vertices = f2Orig; Normal = n2 })
        )

        {
            LevelIndex = levelIndex
            CellCount = cellCount
            PanelCount = panels.Count
            Panels = panels.ToArray()
            MaxEdgeError = maxEdgeErr
            MaxPlanarityError = maxPlanErr
        }

    /// <summary>
    /// Compiles a Hywe <c>.hyw</c> program string and runs the 1-cut rigid dodecahedron top
    /// unfolding on a single level.
    /// </summary>
    let dodecaTopCutFoldHyweLevel (hyweStr: string) (levelIndex: int) (capHeight: float) (foldFrac: float) : FoldedLevel =
        let rooms, _, _, _ = Zaxel.generateMultiLevelLayout hyweStr "0,0" [||] None None None
        dodecaTopCutFold capHeight foldFrac levelIndex rooms
