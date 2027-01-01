namespace Hyorgmy.Core

open Hywe.Core
open Crease

/// <summary>
/// Pluggable origami tessellation strategies for Hygrid layouts built on
/// <see cref="Hywe.Core.Hexel"/> and <see cref="Hywe.Core.Coxel"/>.
/// Mirrors the strategy architecture of <see cref="Hywe.Core.Asxel"/>.
/// </summary>
module Tessellation =

    /// <summary>Named tessellation pattern strategy compiling Hygrid cells into a <see cref="CreaseGraph"/>.</summary>
    type PatternStrategy = {
        /// <summary>Stable machine-readable identifier.</summary>
        Id: string
        /// <summary>Human-readable pattern name.</summary>
        Name: string
        /// <summary>Short description of the pattern's fold behavior.</summary>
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
    /// Strategy 1: Bisected Hygrid (135°–45°–45°–135° flat-foldable degree-4 pleats, 3M + 1V).
    /// </summary>
    let bisected : PatternStrategy = {
        Id = "bisected"
        Name = "Bisected Hygrid"
        Description = "Splits both 90° corners into 45° + 45° for exact Kawasaki/Maekawa flat-foldable degree-4 vertices."
        Build = fun sqn hxls -> bisectHexels sqn hxls |> assignCanonicalMV
    }

    /// <summary>
    /// Strategy 2: Miura-Herringbone (1-DOF rigidly foldable strip creases aligned to 0° and ±45°).
    /// Adds the two parallel interior creases across each cell's flat edges for alternating M/V corrugation.
    /// </summary>
    let miuraHerringbone : PatternStrategy = {
        Id = "miura-herringbone"
        Name = "Miura-Herringbone"
        Description = "Aligns straight ridges with alternating ±45° diagonals matching Fold.solveRigidSheet."
        Build = fun sqn hxls ->
            let g0 = fromHexels sqn hxls
            let withCreases =
                hxls
                |> Array.fold (fun g h ->
                    let poly = hexelPolygon sqn h
                    if poly.Length = 6 then
                        // Connect the flat-edge pairs across the interior so every panel is a crisp trapezoid/parallelogram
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

    /// <summary>
    /// Strategy 3: Waterbomb / Radial Cell (pops each Hygrid hexagon into a 3D pyramid or concave bowl).
    /// </summary>
    let waterbomb : PatternStrategy = {
        Id = "waterbomb"
        Name = "Waterbomb Radial"
        Description = "Connects each cell's center to all 6 perimeter vertices (alternating M/V spokes for radial pop-up)."
        Build = fun sqn hxls ->
            let g0 = fromHexels sqn hxls
            let withSpokes =
                hxls
                |> Array.fold (fun g h ->
                    let poly = hexelPolygon sqn h
                    if poly.Length = 6 then
                        let x, y, _ = Hexel.hxlCrd h
                        let c = { X = 2 * x; Y = 2 * y }
                        poly
                        |> Array.mapi (fun i v -> i, v)
                        |> Array.fold (fun acc (i, v) ->
                            let kind = if i % 2 = 0 then Mountain else Valley
                            addHexEdge kind c v acc) g
                    else g) g0
            let assigned =
                withSpokes.Edges
                |> Map.map (fun _ kind ->
                    match kind with
                    | Unassigned -> Valley
                    | other -> other)
            { Edges = assigned }
    }

    /// <summary>
    /// Strategy 4: Diamond Twist (pure 0°/45°/90° integer box-pleat twist inside every Hygrid hexagon).
    /// </summary>
    let diamondTwist : PatternStrategy = {
        Id = "diamond-twist"
        Name = "Diamond Twist"
        Description = "Inserts a centered 45° integer diamond inside each hexagon with 0°/90° spokes (pure box-pleat angles)."
        Build = fun sqn hxls ->
            let g0 = fromHexels sqn hxls
            let withTwists =
                hxls
                |> Array.fold (fun g h ->
                    let poly = hexelPolygon sqn h
                    if poly.Length = 6 then
                        let x, y, _ = Hexel.hxlCrd h
                        let cx, cy = 2 * x, 2 * y
                        match sqn with
                        | Hexel.Horizontal ->
                            let dW = { X = cx - 1; Y = cy }
                            let dN = { X = cx; Y = cy + 1 }
                            let dE = { X = cx + 1; Y = cy }
                            let dS = { X = cx; Y = cy - 1 }
                            g
                            |> addHexEdge Mountain dW dN
                            |> addHexEdge Mountain dN dE
                            |> addHexEdge Mountain dE dS
                            |> addHexEdge Mountain dS dW
                            |> addHexEdge Valley dW poly.[0]
                            |> addHexEdge Valley dE poly.[3]
                            |> addHexEdge Valley dW poly.[1]
                            |> addHexEdge Valley dW poly.[5]
                            |> addHexEdge Valley dE poly.[2]
                            |> addHexEdge Valley dE poly.[4]
                            |> addHexEdge Mountain dN poly.[1]
                            |> addHexEdge Mountain dN poly.[2]
                            |> addHexEdge Mountain dS poly.[4]
                            |> addHexEdge Mountain dS poly.[5]
                        | Hexel.Vertical ->
                            let dS = { X = cx; Y = cy - 1 }
                            let dE = { X = cx + 1; Y = cy }
                            let dN = { X = cx; Y = cy + 1 }
                            let dW = { X = cx - 1; Y = cy }
                            g
                            |> addHexEdge Mountain dS dE
                            |> addHexEdge Mountain dE dN
                            |> addHexEdge Mountain dN dW
                            |> addHexEdge Mountain dW dS
                            |> addHexEdge Valley dS poly.[0]
                            |> addHexEdge Valley dN poly.[3]
                            |> addHexEdge Valley dS poly.[1]
                            |> addHexEdge Valley dS poly.[5]
                            |> addHexEdge Valley dN poly.[2]
                            |> addHexEdge Valley dN poly.[4]
                            |> addHexEdge Mountain dE poly.[1]
                            |> addHexEdge Mountain dE poly.[2]
                            |> addHexEdge Mountain dW poly.[4]
                            |> addHexEdge Mountain dW poly.[5]
                    else g) g0
            let assigned =
                withTwists.Edges
                |> Map.map (fun _ kind ->
                    match kind with
                    | Unassigned -> Valley
                    | other -> other)
            { Edges = assigned }
    }

    /// <summary>All built-in Hygrid origami tessellation strategies.</summary>
    let strategies : PatternStrategy[] = [|
        bisected
        miuraHerringbone
        waterbomb
        diamondTwist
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
