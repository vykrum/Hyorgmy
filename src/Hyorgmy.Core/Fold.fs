namespace Hyorgmy.Core

open System

/// <summary>
/// Closed-form 1-DOF rigid-origami kinematics for the bisected Hygrid degree-4 vertex
/// with exact sector angles (135°, 45°, 45°, 135°), preserving every panel edge length
/// and interior sector angle across the entire fold range from flat (0) to folded flat (pi/2).
/// </summary>
module Fold =

    /// <summary>3D floating-point vector for kinematic fold output.</summary>
    [<Struct>]
    type Vec3 = { X: float; Y: float; Z: float }

    let inline dot (a: Vec3) (b: Vec3) = a.X * b.X + a.Y * b.Y + a.Z * b.Z
    let inline norm (a: Vec3) = sqrt (dot a a)
    let inline cross (a: Vec3) (b: Vec3) =
        { X = a.Y * b.Z - a.Z * b.Y
          Y = a.Z * b.X - a.X * b.Z
          Z = a.X * b.Y - a.Y * b.X }
    let inline normalize (a: Vec3) =
        let l = norm a
        if l <= 1e-12 then { X = 0.0; Y = 0.0; Z = 0.0 }
        else { X = a.X / l; Y = a.Y / l; Z = a.Z / l }

    /// <summary>Angle between two 3D vectors in degrees.</summary>
    let angleDeg (a: Vec3) (b: Vec3) : float =
        let c = dot (normalize a) (normalize b) |> max -1.0 |> min 1.0
        acos c * (180.0 / Math.PI)

    /// <summary>Instantaneous state of the four crease unit rays around the bisected Hygrid vertex.</summary>
    type VertexFoldState = {
        /// <summary>Half-fold driving angle psi in radians (0 = flat, pi/2 = flat-folded).</summary>
        PsiRad: float
        /// <summary>Crease 1 (Mountain, 0° reference edge on symmetry plane).</summary>
        E1: Vec3
        /// <summary>Crease 2 (Mountain, 135° diagonal edge).</summary>
        E2: Vec3
        /// <summary>Crease 3 (Valley, 180° added bisector on symmetry plane).</summary>
        E3: Vec3
        /// <summary>Crease 4 (Mountain, 225° diagonal edge).</summary>
        E4: Vec3
        /// <summary>Dihedral fold angle on crease 1 (degrees, 0 = flat, 180 = fully folded).</summary>
        Fold1Deg: float
        /// <summary>Dihedral fold angle on crease 3 (the added Valley bisector, degrees).</summary>
        Fold3Deg: float
    }

    /// <summary>
    /// Computes the exact 3D unit vectors of all four creases around a bisected Hygrid vertex
    /// for driving parameter <paramref name="psiRad"/> in <c>[0, pi/2]</c>.
    /// </summary>
    /// <remarks>
    /// Because <c>delta = atan(sin(psi))</c> and <c>E3 = (-cos(2*delta), 0, -sin(2*delta))</c>,
    /// all four sector angles remain identically (135°, 45°, 45°, 135°) for every <c>psi</c>.
    /// </remarks>
    let solveDegree4Vertex (psiRad: float) : VertexFoldState =
        let psi = psiRad |> max 0.0 |> min (Math.PI / 2.0)
        let s2 = Math.Sqrt(2.0) / 2.0
        let sinP = sin psi
        let cosP = cos psi
        let delta = atan sinP

        let e1 = { X = 1.0; Y = 0.0; Z = 0.0 }
        let e2 = { X = -s2; Y = s2 * cosP; Z = -s2 * sinP }
        let e3 = { X = -cos (2.0 * delta); Y = 0.0; Z = -sin (2.0 * delta) }
        let e4 = { X = -s2; Y = -s2 * cosP; Z = -s2 * sinP }

        // Panel normals for dihedral fold readouts
        let n12 = cross e1 e2 |> normalize
        let n41 = cross e4 e1 |> normalize
        let n23 = cross e2 e3 |> normalize
        let n34 = cross e3 e4 |> normalize

        let fold1Deg = angleDeg n41 n12
        let fold3Deg = angleDeg n23 n34

        {
            PsiRad = psi
            E1 = e1
            E2 = e2
            E3 = e3
            E4 = e4
            Fold1Deg = fold1Deg
            Fold3Deg = fold3Deg
        }

    /// <summary>Returns the four cyclic sector angles (in degrees) of a solved vertex state.</summary>
    let sectorAnglesDeg (state: VertexFoldState) : float[] =
        [|
            angleDeg state.E1 state.E2
            angleDeg state.E2 state.E3
            angleDeg state.E3 state.E4
            angleDeg state.E4 state.E1
        |]

    /// <summary>A single rigid planar parallelogram panel in a continuous Miura-style Hygrid sheet.</summary>
    type RigidPanel = {
        Row: int
        Col: int
        P0: Vec3
        P1: Vec3
        P2: Vec3
        P3: Vec3
    }

    /// <summary>Continuous multi-row × multi-column rigid-origami sheet using exact Hygrid 45°/135° panel angles.</summary>
    type RigidSheetState = {
        Rows: int
        Cols: int
        ThetaRad: float
        /// <summary>Shared vertex grid of size (Rows + 1) × (Cols + 1).</summary>
        Vertices: Vec3[][]
        Panels: RigidPanel[]
    }

    /// <summary>
    /// Computes exact 1-DOF rigid-origami coordinates for a continuous <paramref name="rows"/> × <paramref name="cols"/>
    /// Hygrid sheet with straight edge length <c>b = 1</c>, diagonal edge length <c>a = sqrt(2)</c>,
    /// and exact interior panel angles <c>45° / 135°</c>.
    /// </summary>
    let solveRigidSheet (rows: int) (cols: int) (thetaRad: float) : RigidSheetState =
        let rCount = max 1 rows
        let cCount = max 1 cols
        let th = thetaRad |> max 0.0 |> min (Math.PI / 2.0 - 1e-6)
        let a = Math.Sqrt(2.0)
        let b = 1.0
        let sa = Math.Sqrt(2.0) / 2.0
        let ca = Math.Sqrt(2.0) / 2.0

        let sinPsi = sin th * sa
        let cosPsi = sqrt (max 0.0 (1.0 - sinPsi * sinPsi))
        let dx = b * cosPsi
        let dz = b * sinPsi

        let vx = a * ca / max 1e-12 cosPsi
        let vy = sqrt (max 0.0 (a * a - vx * vx))

        // Build shared vertex grid P[r][c]
        let verts =
            Array.init (rCount + 1) (fun r ->
                let xZig = if r % 2 = 0 then 0.0 else vx
                let y = float r * vy
                Array.init (cCount + 1) (fun c ->
                    let x = float c * dx + xZig
                    let z = if c % 2 = 0 then 0.0 else dz
                    { X = x; Y = y; Z = z }))

        // Center sheet at origin
        let cx = (float cCount * dx + vx) * 0.5
        let cy = (float rCount * vy) * 0.5
        let cz = dz * 0.5
        let centered =
            verts
            |> Array.map (Array.map (fun p -> { X = p.X - cx; Y = p.Y - cy; Z = p.Z - cz }))

        let panels =
            [|
                for r = 0 to rCount - 1 do
                    for c = 0 to cCount - 1 do
                        yield {
                            Row = r
                            Col = c
                            P0 = centered.[r].[c]
                            P1 = centered.[r].[c + 1]
                            P2 = centered.[r + 1].[c + 1]
                            P3 = centered.[r + 1].[c]
                        }
            |]

        {
            Rows = rCount
            Cols = cCount
            ThetaRad = th
            Vertices = centered
            Panels = panels
        }

    /// <summary>A multi-layer rigidly coupled 3D Miura-ori cellular block (Schenk &amp; Guest 2013).</summary>
    type StackedMiuraState = {
        Layers: int
        Rows: int
        Cols: int
        ThetaRad: float
        /// <summary>3D vertex grid indexed [layer][row][col].</summary>
        Vertices: Vec3[][][]
        /// <summary>All rigid planar parallelogram panels across all layers.</summary>
        Panels: (int * RigidPanel)[]
        /// <summary>Current overall bounding-box dimensions (width X, depth Y, height Z).</summary>
        BoundsXYZ: Vec3
    }

    /// <summary>
    /// Computes exact 1-DOF rigid-origami coordinates for a stacked 3D cellular block of
    /// <paramref name="layers"/> × <paramref name="rows"/> × <paramref name="cols"/> Hygrid Miura-ori panels.
    /// Adjacent layers mirror in Z and share exact mountain/valley ridge lines.
    /// </summary>
    let solveStackedMiura (layers: int) (rows: int) (cols: int) (thetaRad: float) : StackedMiuraState =
        let lCount = max 1 layers
        let rCount = max 1 rows
        let cCount = max 1 cols
        let th = thetaRad |> max 0.0 |> min (Math.PI / 2.0 - 1e-6)
        let a = Math.Sqrt(2.0)
        let b = 1.0
        let sa = Math.Sqrt(2.0) / 2.0
        let ca = Math.Sqrt(2.0) / 2.0

        let sinPsi = sin th * sa
        let cosPsi = sqrt (max 0.0 (1.0 - sinPsi * sinPsi))
        let dx = b * cosPsi
        let dz = b * sinPsi

        let vx = a * ca / max 1e-12 cosPsi
        let vy = sqrt (max 0.0 (a * a - vx * vx))

        let totalX = float cCount * dx + vx
        let totalY = float rCount * vy
        let totalZ = float lCount * dz
        let cx = totalX * 0.5
        let cy = totalY * 0.5
        let cz = totalZ * 0.5

        let verts =
            Array.init lCount (fun l ->
                Array.init (rCount + 1) (fun r ->
                    let xZig = if r % 2 = 0 then 0.0 else vx
                    let y = float r * vy - cy
                    Array.init (cCount + 1) (fun c ->
                        let x = float c * dx + xZig - cx
                        let z = float l * dz + (if (l + c) % 2 = 0 then 0.0 else dz) - cz
                        { X = x; Y = y; Z = z })))

        let panels =
            [|
                for l = 0 to lCount - 1 do
                    for r = 0 to rCount - 1 do
                        for c = 0 to cCount - 1 do
                            yield l, {
                                Row = r
                                Col = c
                                P0 = verts.[l].[r].[c]
                                P1 = verts.[l].[r].[c + 1]
                                P2 = verts.[l].[r + 1].[c + 1]
                                P3 = verts.[l].[r + 1].[c]
                            }
            |]

        {
            Layers = lCount
            Rows = rCount
            Cols = cCount
            ThetaRad = th
            Vertices = verts
            Panels = panels
            BoundsXYZ = { X = totalX; Y = totalY; Z = totalZ }
        }
