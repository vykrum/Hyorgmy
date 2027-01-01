namespace Hyorgmy.Core

open Hywe.Core

/// <summary>
/// Integer 2D crease graph representation (2x Hygrid lattice space)
/// built directly on top of <see cref="Hywe.Core.Asxel"/> primitives.
/// </summary>
module Crease =

    /// <summary>Exact integer point in 2x Hygrid lattice coordinates.</summary>
    [<Struct>]
    type Pt2 = { X: int; Y: int }

    /// <summary>Origami crease assignment.</summary>
    [<Struct>]
    type FoldKind =
        /// <summary>Mountain crease (+fold angle).</summary>
        | Mountain
        /// <summary>Valley crease (-fold angle).</summary>
        | Valley
        /// <summary>Unassigned interior crease.</summary>
        | Unassigned
        /// <summary>Outer sheet boundary (not folded).</summary>
        | Boundary

    /// <summary>Canonical undirected edge with endpoints ordered lexicographically.</summary>
    [<Struct>]
    type Edge = { A: Pt2; B: Pt2 }

    /// <summary>Constructs a canonical undirected edge.</summary>
    let canonicalEdge (p1: Pt2) (p2: Pt2) : Edge =
        if (p1.X, p1.Y) <= (p2.X, p2.Y) then { A = p1; B = p2 }
        else { A = p2; B = p1 }

    /// <summary>Returns the exact octant index (0..7, multiples of 45°) if the vector lies on the 0°/45°/90° box-pleat grid.</summary>
    let tryOctant (fromPt: Pt2) (toPt: Pt2) : int option =
        let dx = toPt.X - fromPt.X
        let dy = toPt.Y - fromPt.Y
        match dx, dy with
        | x, 0 when x > 0 -> Some 0
        | x, y when x > 0 && y > 0 && x = y -> Some 1
        | 0, y when y > 0 -> Some 2
        | x, y when x < 0 && y > 0 && -x = y -> Some 3
        | x, 0 when x < 0 -> Some 4
        | x, y when x < 0 && y < 0 && x = y -> Some 5
        | 0, y when y < 0 -> Some 6
        | x, y when x > 0 && y < 0 && x = -y -> Some 7
        | _ -> None

    /// <summary>Crease graph storing unique edges, their fold assignments, and incident vertex adjacency.</summary>
    type CreaseGraph = {
        Edges: Map<Edge, FoldKind>
    }

    /// <summary>Empty crease graph.</summary>
    let empty : CreaseGraph = { Edges = Map.empty }

    /// <summary>Adds or updates an edge in the crease graph.</summary>
    let addEdge (kind: FoldKind) (p1: Pt2) (p2: Pt2) (graph: CreaseGraph) : CreaseGraph =
        if p1 = p2 then graph
        else
            let e = canonicalEdge p1 p2
            { Edges = Map.add e kind graph.Edges }

    /// <summary>Extracts the unique neighbor vertices incident to <paramref name="v"/> along with their fold kind.</summary>
    let incidentEdges (v: Pt2) (graph: CreaseGraph) : (Pt2 * FoldKind)[] =
        graph.Edges
        |> Map.toSeq
        |> Seq.choose (fun (e, kind) ->
            if e.A = v then Some (e.B, kind)
            elif e.B = v then Some (e.A, kind)
            else None)
        |> Seq.toArray

    /// <summary>Returns all unique vertices present in the crease graph.</summary>
    let vertices (graph: CreaseGraph) : Pt2[] =
        graph.Edges
        |> Map.toSeq
        |> Seq.collect (fun (e, _) -> seq { yield e.A; yield e.B })
        |> Seq.distinct
        |> Seq.sortBy (fun p -> p.X, p.Y)
        |> Seq.toArray

    /// <summary>
    /// Converts a <see cref="Hywe.Core.Hexel.Hxl"/> into its canonical 6-vertex integer polygon
    /// using <see cref="Hywe.Core.Asxel.Primitives.irregularHexagon"/>.
    /// </summary>
    let hexelPolygon (sqn: Hexel.Sqn) (hxl: Hexel.Hxl) : Pt2[] =
        match Asxel.Primitives.irregularHexagon sqn hxl with
        | Asxel.Cell(_, _, verts) -> verts |> Array.map (fun (x, y) -> { X = x; Y = y })
        | Asxel.LoopSet _ -> [||]

    /// <summary>
    /// Extracts a crease graph from a collection of Hygrid hexels.
    /// Shared edges between two cells become <see cref="FoldKind.Unassigned"/> interior creases;
    /// edges belonging to only one cell become <see cref="FoldKind.Boundary"/> edges.
    /// </summary>
    let fromHexels (sqn: Hexel.Sqn) (hxls: Hexel.Hxl[]) : CreaseGraph =
        let edgeCounts =
            hxls
            |> Array.collect (fun h ->
                let poly = hexelPolygon sqn h
                let n = poly.Length
                Array.init n (fun i -> canonicalEdge poly.[i] poly.[(i + 1) % n]))
            |> Array.countBy id

        let edges =
            edgeCounts
            |> Array.map (fun (e, count) ->
                let kind = if count >= 2 then Unassigned else Boundary
                e, kind)
            |> Map.ofArray

        { Edges = edges }

    /// <summary>Extracts a crease graph directly from a <see cref="Hywe.Core.Coxel.Cxl"/> cluster.</summary>
    let fromCoxel (cxl: Coxel.Cxl) : CreaseGraph =
        let allHxls =
            Array.append [| cxl.Base |] cxl.Hxls
            |> Array.distinctBy Hexel.packHxl
        fromHexels cxl.Seqn allHxls
