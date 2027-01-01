namespace Hyorgmy.Core

open Hywe.Core
open Crease

/// <summary>
/// Pluggable, strictly rigid-foldable origami tessellation strategies for Hygrid layouts built on
/// <see cref="Hywe.Core.Hexel"/> and <see cref="Hywe.Core.Coxel"/>.
/// Mirrors the strategy architecture of <see cref="Hywe.Core.Asxel"/>.
/// Only strategies with verified zero-stretch rigid-foldable kinematics are included.
/// </summary>
module Tessellation =

    /// <summary>Named tessellation pattern strategy compiling Hygrid cells into a <see cref="CreaseGraph"/>.</summary>
    type PatternStrategy = {
        /// <summary>Stable machine-readable identifier.</summary>
        Id: string
        /// <summary>Human-readable pattern name.</summary>
        Name: string
        /// <summary>Short description of the pattern's rigid fold behavior.</summary>
        Description: string
        /// <summary>Generates a crease graph for a set of Hygrid hexels under sequence <c>sqn</c>.</summary>
        Build: Hexel.Sqn -> Hexel.Hxl[] -> CreaseGraph
    }

    let private addHexEdge (kind: FoldKind) (p1: Pt2) (p2: Pt2) (g: CreaseGraph) =
        addEdge kind p1 p2 g

    /// <summary>
    /// Splits every Hygrid irregular hexagon along its axis of symmetry (bisecting both 90° corners
    /// into 45° + 45°), turning every interior degree-3 vertex (135°, 90°, 135°) into a flat-foldable
    /// degree-4 vertex (135°, 45°, 45°, 135°).
    /// </summary>
    let bisectHexels (sqn: Hexel.Sqn) (hxls: Hexel.Hxl[]) : CreaseGraph =
        let baseGraph = fromHexels sqn hxls
        hxls
        |> Array.fold (fun g h ->
            let poly = hexelPolygon sqn h
            if poly.Length = 6 then
                // In both Horizontal and Vertical irregularHexagon, vertex 0 and vertex 3 are the two 90° corners.
                addEdge Unassigned poly.[0] poly.[3] g
            else g) baseGraph

    /// <summary>
    /// Applies a canonical deterministic Mountain/Valley assignment to a bisected Hygrid crease graph
    /// so every interior degree-4 vertex satisfies Maekawa's theorem (3M + 1V).
    /// </summary>
    let assignCanonicalMV (graph: CreaseGraph) : CreaseGraph =
        let assigned =
            graph.Edges
            |> Map.map (fun e kind ->
                match kind with
                | Boundary -> Boundary
                | _ ->
                    // Axis-aligned interior bisectors become Valley; diagonal/perimeter creases become Mountain.
                    match tryOctant e.A e.B with
                    | Some 0 | Some 4 | Some 2 | Some 6 ->
                        let len = max (abs (e.B.X - e.A.X)) (abs (e.B.Y - e.A.Y))
                        // Bisector spans length 6 in 2x space; shared short flat edge spans length 2.
                        if len = 6 then Valley else Mountain
                    | _ -> Mountain)
        { Edges = assigned }

    /// <summary>
    /// Strategy 1: Bisected Hygrid (rigid 1-DOF trapezoid accordion with 135°–45°–45°–135° degree-4 vertices, 3M + 1V).
    /// </summary>
    let bisected : PatternStrategy = {
        Id = "bisected"
        Name = "Bisected Hygrid"
        Description = "Splits both 90° corners into 45° + 45°. Rigid 1-DOF trapezoid accordion with exact Kawasaki/Maekawa vertices."
        Build = fun sqn hxls -> bisectHexels sqn hxls |> assignCanonicalMV
    }

    /// <summary>
    /// Strategy 2: Miura-Herringbone (rigid 1-DOF biaxially collapsing parallelogram sheet aligned to 0° and ±45°).
    /// Matches <see cref="Fold.solveRigidSheet"/> with exact edge-length and angle preservation.
    /// </summary>
    let miuraHerringbone : PatternStrategy = {
        Id = "miura-herringbone"
        Name = "Miura-Herringbone"
        Description = "Adds flat-edge interior creases for a rigid 1-DOF biaxially collapsing parallelogram sheet (Fold.solveRigidSheet)."
        Build = fun sqn hxls ->
            let g0 = fromHexels sqn hxls
            let withCreases =
                hxls
                |> Array.fold (fun g h ->
                    let poly = hexelPolygon sqn h
                    if poly.Length = 6 then
                        g
                        |> addHexEdge Valley poly.[0] poly.[3]
                        |> addHexEdge Mountain poly.[1] poly.[5]
                        |> addHexEdge Mountain poly.[2] poly.[4]
                    else g) g0
            let assigned =
                withCreases.Edges
                |> Map.map (fun e kind ->
                    match kind with
                    | Boundary -> Boundary
                    | Unassigned ->
                        match tryOctant e.A e.B with
                        | Some 0 | Some 4 | Some 2 | Some 6 -> Mountain
                        | _ ->
                            let parity = (e.A.X + e.A.Y + e.B.X + e.B.Y) / 2
                            if abs parity % 2 = 0 then Mountain else Valley
                    | other -> other)
            { Edges = assigned }
    }

    /// <summary>All built-in strictly rigid-foldable Hygrid origami tessellation strategies.</summary>
    let strategies : PatternStrategy[] = [|
        bisected
        miuraHerringbone
    |]

    /// <summary>Builds a crease graph from a <see cref="Hywe.Core.Coxel.Cxl"/> using the given strategy.</summary>
    let fromCoxelWithStrategy (strategy: PatternStrategy) (cxl: Coxel.Cxl) : CreaseGraph =
        let allHxls =
            Array.append [| cxl.Base |] cxl.Hxls
            |> Array.distinctBy Hexel.packHxl
        strategy.Build cxl.Seqn allHxls

    /// <summary>
    /// Builds a complete flat-foldable bisected Hygrid crease pattern from a <see cref="Hywe.Core.Coxel.Cxl"/>.
    /// </summary>
    let fromCoxelFlatFoldable (cxl: Coxel.Cxl) : CreaseGraph =
        fromCoxelWithStrategy bisected cxl
