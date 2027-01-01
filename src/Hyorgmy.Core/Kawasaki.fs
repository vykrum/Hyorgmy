namespace Hyorgmy.Core

open Crease

/// <summary>
/// Exact integer local flat-foldability checks for 0°/45°/90° box-pleated vertices
/// using Kawasaki's theorem (alternating sector sums = 180°) and Maekawa's theorem (|M - V| = 2).
/// </summary>
module Kawasaki =

    /// <summary>Summary of an interior vertex's cyclic sector angles in exact 45° octant units.</summary>
    type VertexAnalysis = {
        Vertex: Pt2
        Degree: int
        /// <summary>Cyclic sector gaps in 45° octant units (e.g. 2 = 90°, 3 = 135°, 1 = 45°).</summary>
        OctantSectors: int[]
        /// <summary>Cyclic sector gaps in degrees.</summary>
        DegreeSectors: int[]
        /// <summary>True when vertex is even-degree and alternating angle sums both equal 180° (4 octants).</summary>
        SatisfiesKawasaki: bool
        /// <summary>True when all creases are assigned M/V and |M - V| = 2.</summary>
        SatisfiesMaekawa: bool
        MountainCount: int
        ValleyCount: int
        UnassignedCount: int
        IsBoundary: bool
    }

    /// <summary>
    /// Computes cyclic sector angles (in 45° octants) for the edges incident to <paramref name="v"/>.
    /// Returns <c>None</c> if any incident edge does not lie on the 0°/45°/90° integer grid.
    /// </summary>
    let trySectors (v: Pt2) (incident: (Pt2 * FoldKind)[]) : int[] option =
        if incident.Length < 2 then None
        else
            let octs =
                incident
                |> Array.choose (fun (nbr, _) -> tryOctant v nbr)
                |> Array.sort
            if octs.Length <> incident.Length then None
            else
                let n = octs.Length
                let sectors =
                    Array.init n (fun i ->
                        let curr = octs.[i]
                        let next = octs.[(i + 1) % n]
                        (next - curr + 8) % 8)
                Some sectors

    /// <summary>Analyzes a single vertex in a <see cref="CreaseGraph"/>.</summary>
    let analyzeVertex (v: Pt2) (graph: CreaseGraph) : VertexAnalysis =
        let inc = incidentEdges v graph
        let isBoundary = inc |> Array.exists (fun (_, k) -> k = Boundary)
        let mCount = inc |> Array.sumBy (fun (_, k) -> if k = Mountain then 1 else 0)
        let vCount = inc |> Array.sumBy (fun (_, k) -> if k = Valley then 1 else 0)
        let uCount = inc |> Array.sumBy (fun (_, k) -> if k = Unassigned then 1 else 0)

        let octSectors =
            trySectors v inc
            |> Option.defaultValue [||]

        let degSectors = octSectors |> Array.map (fun s -> s * 45)

        let satisfiesKawasaki =
            octSectors.Length >= 4
            && octSectors.Length % 2 = 0
            && (let evenSum = octSectors |> Array.mapi (fun i s -> if i % 2 = 0 then s else 0) |> Array.sum
                let oddSum = octSectors |> Array.mapi (fun i s -> if i % 2 = 1 then s else 0) |> Array.sum
                evenSum = 4 && oddSum = 4)

        let satisfiesMaekawa =
            not isBoundary
            && uCount = 0
            && inc.Length >= 4
            && abs (mCount - vCount) = 2

        {
            Vertex = v
            Degree = inc.Length
            OctantSectors = octSectors
            DegreeSectors = degSectors
            SatisfiesKawasaki = satisfiesKawasaki
            SatisfiesMaekawa = satisfiesMaekawa
            MountainCount = mCount
            ValleyCount = vCount
            UnassignedCount = uCount
            IsBoundary = isBoundary
        }

    /// <summary>
    /// If <paramref name="v"/> is an interior degree-3 Hygrid vertex with sectors <c>(135°, 90°, 135°)</c>,
    /// returns the exact unit bisector direction splitting the <c>90°</c> sector into <c>45° + 45°</c>.
    /// </summary>
    let tryBisect90Direction (v: Pt2) (graph: CreaseGraph) : (int * int) option =
        let inc = incidentEdges v graph
        if inc.Length <> 3 then None
        else
            let octs =
                inc
                |> Array.choose (fun (nbr, _) -> tryOctant v nbr)
                |> Array.sort
            if octs.Length <> 3 then None
            else
                let sectors = Array.init 3 (fun i -> (octs.[(i + 1) % 3] - octs.[i] + 8) % 8)
                match Array.tryFindIndex (fun s -> s = 2) sectors with
                | None -> None
                | Some idx ->
                    let bisectOct = (octs.[idx] + 1) % 8
                    let dir =
                        match bisectOct with
                        | 0 -> (1, 0)
                        | 1 -> (1, 1)
                        | 2 -> (0, 1)
                        | 3 -> (-1, 1)
                        | 4 -> (-1, 0)
                        | 5 -> (-1, -1)
                        | 6 -> (0, -1)
                        | _ -> (1, -1)
                    Some dir
