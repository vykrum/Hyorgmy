namespace Hyorgmy.Core

open System
open Hywe.Core

/// <summary>
/// Closed-form 1-DOF rigid origami kinematics on the adjusted dyadic 3×2 hexel lattice
/// (<see cref="Dodecahedron"/> / <c>Hywe.Core.Asxel.Dodeca3x2</c>).
/// </summary>
/// <remarks>
/// Every slanted edge has exact 3–4–5 Pythagorean ratio (dx = 0.75, dy = 1.0, len = 1.25),
/// so alpha = atan(4/3) = 53.130102°. Adding a horizontal midline bisector turns every
/// 106.26° / 126.87° / 126.87° degree-3 vertex into a flat-foldable degree-4 vertex
/// (126.87° — 53.13° — 53.13° — 126.87°) satisfying Kawasaki's and Maekawa's theorems.
/// </remarks>
module Origami3x2 =

    /// <summary>Slant angle alpha = atan(4/3) ≈ 53.130102° (radians).</summary>
    let Alpha : float = atan2 4.0 3.0

    /// <summary>Exact tangent tan(alpha) = 4/3.</summary>
    [<Literal>]
    let TanAlpha = 4.0 / 3.0

    /// <summary>Exact flat horizontal edge length of a 3×2 cell.</summary>
    [<Literal>]
    let FlatLen = 1.5

    /// <summary>Exact slanted 3–4–5 edge length of a 3×2 cell.</summary>
    [<Literal>]
    let SlantLen = 1.25

    /// <summary>Exact half-height of a 3×2 cell (height of each bisected trapezoid).</summary>
    [<Literal>]
    let HalfHeight = 1.0

    /// <summary>A single rigid planar quad panel after folding.</summary>
    type FoldPanel = {
        RoomId: string
        RoomName: string
        ColorIndex: int
        IsTopHalf: bool
        Vertices: (float * float * float)[]
        Normal: float * float * float
    }

    /// <summary>Result of solving a single degree-4 vertex at plate tilt angle psi.</summary>
    type VertexState = {
        PsiRad: float
        DeltaRad: float
        E0: float * float * float
        E1: float * float * float
        E2: float * float * float
        E3: float * float * float
    }

    /// <summary>Result of folding a single level of 3×2 hexels generated from Hywe syntax.</summary>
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

    /// <summary>
    /// Exact closed-form 1-DOF solver for the 3×2 degree-4 vertex
    /// (126.87° — 53.13° — 53.13° — 126.87°).
    /// </summary>
    /// <param name="psiRad">Plate tilt angle in radians, [0, π/2] (0 = flat, π/2 = fully flat-folded).</param>
    let solveDegree4Vertex (psiRad: float) : VertexState =
        let psi = max 0.0 (min (Math.PI * 0.5) psiRad)
        let delta = 2.0 * atan (TanAlpha * sin psi)
        let ca = cos Alpha
        let sa = sin Alpha
        {
            PsiRad = psi
            DeltaRad = delta
            E0 = (-1.0, 0.0, 0.0)
            E1 = (-ca,  sa * cos psi, sa * sin psi)
            E2 = (-ca, -sa * cos psi, sa * sin psi)
            E3 = (cos delta, 0.0, -sin delta)
        }

    /// <summary>
    /// Exact 1-DOF rigid Miura-ori sheet on the 3×2 parallelogram cell
    /// (horizontal edge = 1.5, slanted edge = 1.25, angle = atan(4/3) = 53.13°).
    /// Contracts simultaneously along both X and Y while rising along Z.
    /// </summary>
    /// <param name="psiRad">Fold angle parameter in radians, [0, π/2].</param>
    /// <param name="rows">Number of rows of parallelogram panels.</param>
    /// <param name="cols">Number of columns of parallelogram panels.</param>
    let foldMiura3x2Sheet (psiRad: float) (rows: int) (cols: int) : (float * float * float)[][] =
        let psi = max 0.0 (min (Math.PI * 0.5) psiRad)
        // Exact Schenk & Guest (2013) Miura-ori parameterization with alpha = atan(4/3):
        //   slant edge = 1.25, straight edge = 1.50
        let sa = sin Alpha
        let ca = cos Alpha
        let st = sin psi
        let ct = cos psi
        let denom = sqrt (max 1e-12 (1.0 - (sa * st) * (sa * st)))
        let sgH = SlantLen * st * sa
        let sgL = SlantLen * denom
        let sgW = FlatLen * ct / denom
        let sgS = FlatLen * st * ca / denom

        let grid = Array2D.init (rows + 1) (cols + 1) (fun r c ->
            let x = float c * sgL + (if r % 2 = 1 then sgS else 0.0)
            let y = float r * sgW
            let z = if c % 2 = 1 then sgH else 0.0
            (x, y, z))

        [|
            for r = 0 to rows - 1 do
                for c = 0 to cols - 1 do
                    yield [|
                        grid.[r, c]
                        grid.[r, c + 1]
                        grid.[r + 1, c + 1]
                        grid.[r + 1, c]
                    |]
        |]

    /// <summary>
    /// Folds an arbitrary single level of 3×2 hexels into a strictly 1-DOF rigid pleated surface.
    /// Each hexagon is split along its exact horizontal (or vertical) midline bisector crease into
    /// two congruent symmetric trapezoids (bases 3.0 and 1.5, height 1.0, slant 1.25).
    /// Zero stretch, zero warp, and exact planarity for any subset of hexels.
    /// </summary>
    let foldLevelPleat (psiRad: float) (levelIndex: int) (cxls: Coxel.Cxl[]) : FoldedLevel =
        let psi = max 0.0 (min (Math.PI * 0.5) psiRad)
        let cp = cos psi
        let sp = sin psi
        let panels = ResizeArray<FoldPanel>()
        let mutable cellCount = 0
        let mutable maxEdgeErr = 0.0
        let mutable maxPlanErr = 0.0

        let checkQuad (q: (float * float * float)[]) =
            let expected = [| 3.0; 1.25; 1.5; 1.25 |]
            for i = 0 to 3 do
                let d = length (sub q.[(i + 1) % 4] q.[i])
                maxEdgeErr <- max maxEdgeErr (abs (d - expected.[i]))
            let n = faceNormal q
            for p in q do
                maxPlanErr <- max maxPlanErr (abs (dot (sub p q.[0]) n))

        // Map an integer strip coordinate k (0, 1, 2, ...) to folded (u, z)
        let foldAxis (k: int) =
            let u = float k * cp
            let z = if abs k % 2 = 1 then sp else 0.0
            (u, z)

        cxls
        |> Array.iteri (fun ci cxl ->
            let _, _, lvl = Hexel.hxlCrd cxl.Base
            if lvl = levelIndex then
                let rfid = Coxel.prpVlu cxl.Rfid
                let name = Coxel.prpVlu cxl.Name
                let isHoriz = match cxl.Seqn with | Hexel.Horizontal -> true | Hexel.Vertical -> false
                let cells =
                    Array.append [| cxl.Base |] cxl.Hxls
                    |> Array.distinctBy Hexel.packHxl
                for h in cells do
                    let x, y, _ = Hexel.hxlCrd h
                    cellCount <- cellCount + 1
                    let cx, cy = Dodecahedron.toDodecaCenter cxl.Seqn x y
                    if isHoriz then
                        // Crease lines lie at exact integer y: y-1 (bottom), y (midline), y+1 (top)
                        let yBot, zBot = foldAxis (y - 1)
                        let yMid, zMid = foldAxis y
                        let yTop, zTop = foldAxis (y + 1)
                        let qBot = [|
                            (cx - 1.5,  yMid, zMid)
                            (cx + 1.5,  yMid, zMid)
                            (cx + 0.75, yBot, zBot)
                            (cx - 0.75, yBot, zBot)
                        |]
                        let qTop = [|
                            (cx - 1.5,  yMid, zMid)
                            (cx + 1.5,  yMid, zMid)
                            (cx + 0.75, yTop, zTop)
                            (cx - 0.75, yTop, zTop)
                        |]
                        checkQuad qBot; checkQuad qTop
                        panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = false; Vertices = qBot; Normal = faceNormal qBot })
                        panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = true;  Vertices = qTop; Normal = faceNormal qTop })
                    else
                        // Vertical transpose: crease lines lie at exact integer x: x-1, x, x+1
                        let xL, zL = foldAxis (x - 1)
                        let xM, zM = foldAxis x
                        let xR, zR = foldAxis (x + 1)
                        let qL = [|
                            (xM, cy - 1.5,  zM)
                            (xM, cy + 1.5,  zM)
                            (xL, cy + 0.75, zL)
                            (xL, cy - 0.75, zL)
                        |]
                        let qR = [|
                            (xM, cy - 1.5,  zM)
                            (xM, cy + 1.5,  zM)
                            (xR, cy + 0.75, zR)
                            (xR, cy - 0.75, zR)
                        |]
                        checkQuad qL; checkQuad qR
                        panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = false; Vertices = qL; Normal = faceNormal qL })
                        panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = true;  Vertices = qR; Normal = faceNormal qR }))

        {
            LevelIndex = levelIndex
            CellCount = cellCount
            PanelCount = panels.Count
            Panels = panels.ToArray()
            MaxEdgeError = maxEdgeErr
            MaxPlanarityError = maxPlanErr
        }

    /// <summary>
    /// Compiles a Hywe <c>.hyw</c> program string and rigidly folds a single level of 3×2 hexels.
    /// </summary>
    let foldHyweLevel (hyweStr: string) (levelIndex: int) (psiRad: float) : FoldedLevel =
        let rooms, _, _, _ = Zaxel.generateMultiLevelLayout hyweStr "0,0" [||] None None None
        foldLevelPleat psiRad levelIndex rooms

    /// <summary>
    /// Generates the exact interlocking 3-face dodecahedron top cap profile across a single level
    /// of 3×2 hexels. Every shared boundary edge between adjacent hexels matches height exactly
    /// (zero seams/gaps) and every cap face is strictly planar (v1 + v3 = v2) for any capHeight >= 0.
    /// </summary>
    let dodecaTopProfile (capHeight: float) (levelIndex: int) (cxls: Coxel.Cxl[]) : FoldedLevel =
        let c = capHeight * 0.5
        let panels = ResizeArray<FoldPanel>()
        let mutable cellCount = 0
        let mutable maxPlanErr = 0.0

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
                    let caps = [|
                        [| apex; pt 1; pt 2; pt 3 |]
                        [| apex; pt 3; pt 4; pt 5 |]
                        [| apex; pt 5; pt 0; pt 1 |]
                    |]
                    for k = 0 to 2 do
                        let q = caps.[k]
                        let nx, ny, nz = faceNormal q
                        let n = if nz < 0.0 then (-nx, -ny, -nz) else (nx, ny, nz)
                        for p in q do
                            maxPlanErr <- max maxPlanErr (abs (dot (sub p q.[0]) n))
                        panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = (k % 2 = 0); Vertices = q; Normal = n }))

        {
            LevelIndex = levelIndex
            CellCount = cellCount
            PanelCount = panels.Count
            Panels = panels.ToArray()
            MaxEdgeError = 0.0
            MaxPlanarityError = maxPlanErr
        }

    /// <summary>
    /// Compiles a Hywe <c>.hyw</c> program string and generates the interlocking 3×2 dodecahedron
    /// top cap profile for a single level.
    /// </summary>
    let dodecaTopProfileHyweLevel (hyweStr: string) (levelIndex: int) (capHeight: float) : FoldedLevel =
        let rooms, _, _, _ = Zaxel.generateMultiLevelLayout hyweStr "0,0" [||] None None None
        dodecaTopProfile capHeight levelIndex rooms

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
    /// single level of 3×2 hexels. Cuts ridge edge A -> v3 on each cap so the two side parallelograms
    /// (Face 0 and Face 1) hinge rigidly around A -> v1 and A -> v5 relative to the true rhombus (Face 2).
    /// </summary>
    /// <param name="capHeight">Fixed cap height of the closed dodecahedron top (e.g. 1.2).</param>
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

                    // Hinge axes shared with Face 2 (true rhombus)
                    let axis0 = unit (sub (pt 1) apex)
                    let axis1 = unit (sub (pt 5) apex)

                    // Signed unfolding angles that make n0 -> n2 and n1 -> n2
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

                    panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = false; Vertices = f0;     Normal = faceNormal f0 })
                    panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = false; Vertices = f1;     Normal = faceNormal f1 })
                    panels.Add({ RoomId = rfid; RoomName = name; ColorIndex = ci; IsTopHalf = true;  Vertices = f2Orig; Normal = n2 })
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
