namespace Hyorgmy.Core

open Hywe.Core
open Crease

/// <summary>
/// Generators for flat-foldable Hygrid origami crease patterns built from
/// <see cref="Hywe.Core.Hexel"/> and <see cref="Hywe.Core.Coxel"/> configurations.
/// </summary>
module Tessellation =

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
    /// Builds a complete flat-foldable bisected Hygrid crease pattern from a <see cref="Hywe.Core.Coxel.Cxl"/>.
    /// </summary>
    let fromCoxelFlatFoldable (cxl: Coxel.Cxl) : CreaseGraph =
        let allHxls =
            Array.append [| cxl.Base |] cxl.Hxls
            |> Array.distinctBy Hexel.packHxl
        bisectHexels cxl.Seqn allHxls |> assignCanonicalMV
