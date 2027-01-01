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
