namespace Hyorgmy.Core

open System.Collections.Generic
open Hywe.Core

/// <summary>
/// True Hygrid-native 3D substrate built directly on <see cref="Hywe.Core.Hexel"/> coordinates,
/// parity rules, Q24 sequence operators (<see cref="Hexel.Sqn"/>), and exact
/// <see cref="Asxel.Primitives.irregularHexagon"/> cell profiles.
/// </summary>
/// <remarks>
/// Every Z slice is literally a valid <c>Hywe.Core.Hexel</c> lattice — zero coordinate snapping drift
/// and exact 6 + 2 neighbor adjacency (6 planar Hygrid neighbors + Z+1 and Z-1).
/// </remarks>
module Hygrid3D =

    [<Literal>]
    let private AxisMask = 0x1FFFFFL

    [<Literal>]
    let private AxisSignBit = 0x100000L

    [<Literal>]
    let private AxisSignExtend = -0x200000L

    /// <summary>Packs a 3D integer Hygrid coordinate (x, y, z) into a single int64 key (21/21/21 bits).</summary>
    let inline packXYZ (x: int) (y: int) (z: int) : int64 =
        ((int64 x &&& AxisMask) <<< 42)
        ||| ((int64 y &&& AxisMask) <<< 21)
        ||| (int64 z &&& AxisMask)

    let inline private signExtend21 (v: int64) : int =
        let masked = v &&& AxisMask
        if (masked &&& AxisSignBit) <> 0L then int (masked ||| AxisSignExtend)
        else int masked

    /// <summary>Unpacks signed 21-bit X coordinate.</summary>
    let inline unpackX (k: int64) : int = signExtend21 (k >>> 42)

    /// <summary>Unpacks signed 21-bit Y coordinate.</summary>
    let inline unpackY (k: int64) : int = signExtend21 (k >>> 21)

    /// <summary>Unpacks signed 21-bit Z coordinate.</summary>
    let inline unpackZ (k: int64) : int = signExtend21 k

    /// <summary>Packs a <see cref="Hexel.Hxl"/> preserving its exact (x, y, z) coordinates.</summary>
    let inline packHxl3D (h: Hexel.Hxl) : int64 =
        let x, y, z = Hexel.hxlCrd h
        packXYZ x y z

    /// <summary>Unpacks a packed key into an available <see cref="Hexel.Hxl.AV"/>.</summary>
    let inline unpackAV (k: int64) : Hexel.Hxl =
        Hexel.AV(unpackX k, unpackY k, unpackZ k)

    /// <summary>Vertical expansion order paired with a planar <see cref="Hexel.Sqn"/> operator.</summary>
    [<Struct>]
    type VerticalMode =
        /// <summary>Planar neighbors first, then +Z, then -Z.</summary>
        | PlanarFirst
        /// <summary>Expand upward (+Z) before planar spread (cores, shafts, towers).</summary>
        | UpFirst
        /// <summary>Symmetric vertical + planar growth.</summary>
        | Balanced

    /// <summary>
    /// Returns the exact 8 Hygrid 3D neighbor offsets: the 6 exact <see cref="Hexel.neighborOffsets"/>
    /// planar offsets plus (0, 0, +1) and (0, 0, -1).
    /// </summary>
    let neighborOffsets (sqn: Hexel.Sqn) (vMode: VerticalMode) : (int * int * int)[] =
        let planar = Hexel.neighborOffsets sqn |> Array.map (fun (dx, dy) -> (dx, dy, 0))
        match vMode with
        | PlanarFirst -> Array.append planar [| (0, 0, 1); (0, 0, -1) |]
        | UpFirst -> Array.append [| (0, 0, 1) |] (Array.append planar [| (0, 0, -1) |])
        | Balanced ->
            [|
                yield planar.[0]
                yield planar.[1]
                yield (0, 0, 1)
                yield planar.[2]
                yield planar.[3]
                yield (0, 0, -1)
                yield planar.[4]
                yield planar.[5]
            |]

    /// <summary>Checks whether all packed 3D Hygrid cells form a single connected component.</summary>
    let isConnected (sqn: Hexel.Sqn) (keys: HashSet<int64>) : bool =
        if keys.Count <= 1 then true
        else
            let offsets = neighborOffsets sqn PlanarFirst
            let start = keys |> Seq.head
            let visited = HashSet<int64>()
            let q = Queue<int64>()
            visited.Add(start) |> ignore
            q.Enqueue(start)
            while q.Count > 0 do
                let k = q.Dequeue()
                let x, y, z = unpackX k, unpackY k, unpackZ k
                for (dx, dy, dz) in offsets do
                    let nk = packXYZ (x + dx) (y + dy) (z + dz)
                    if keys.Contains(nk) && visited.Add(nk) then
                        q.Enqueue(nk)
            visited.Count = keys.Count

    /// <summary>
    /// Deterministically grows a connected 3D Hygrid cluster preserving exact <see cref="Hexel"/> parity
    /// and 6 + 2 adjacency.
    /// </summary>
    let growCluster (sqn: Hexel.Sqn) (vMode: VerticalMode) (seed: Hexel.Hxl) (targetCount: int) (minZ: int) (maxZ: int) (obstacles: HashSet<int64>) : Hexel.Hxl[] =
        if targetCount <= 0 then [||]
        else
            let offsets = neighborOffsets sqn vMode
            let validSeed = Hexel.hxlVld sqn seed
            let sx, sy, sz = Hexel.hxlCrd validSeed
            let clampedZ = sz |> max minZ |> min maxZ
            let sKey = packXYZ sx sy clampedZ
            let owned = HashSet<int64>()
            let ordered = ResizeArray<Hexel.Hxl>(targetCount)
            if not (obstacles.Contains(sKey)) then
                owned.Add(sKey) |> ignore
                ordered.Add(Hexel.AV(sx, sy, clampedZ))

            let mutable keepGoing = ordered.Count > 0
            while keepGoing && ordered.Count < targetCount do
                let mutable bestKey = 0L
                let mutable bestScore = -1
                let mutable bestHxl = validSeed
                let mutable found = false

                for i = 0 to ordered.Count - 1 do
                    let cx, cy, cz = Hexel.hxlCrd ordered.[i]
                    for d = 0 to offsets.Length - 1 do
                        let dx, dy, dz = offsets.[d]
                        let nx, ny, nz = cx + dx, cy + dy, cz + dz
                        if nz >= minZ && nz <= maxZ then
                            let nk = packXYZ nx ny nz
                            if not (owned.Contains(nk)) && not (obstacles.Contains(nk)) then
                                let mutable ownNbrs = 0
                                for d2 = 0 to offsets.Length - 1 do
                                    let dx2, dy2, dz2 = offsets.[d2]
                                    if owned.Contains(packXYZ (nx + dx2) (ny + dy2) (nz + dz2)) then
                                        ownNbrs <- ownNbrs + 1
                                // Slight bonus for UpFirst when growing vertically
                                let score = ownNbrs + (if vMode = UpFirst && dz = 1 then 1 else 0)
                                if not found || score > bestScore then
                                    found <- true
                                    bestScore <- score
                                    bestKey <- nk
                                    bestHxl <- Hexel.AV(nx, ny, nz)

                if found then
                    owned.Add(bestKey) |> ignore
                    ordered.Add(bestHxl)
                else
                    keepGoing <- false

            ordered.ToArray()

    /// <summary>An oriented face of an extruded exact Hygrid prism (wall or floor/ceiling cap).</summary>
    type PrismFace = {
        Cell: Hexel.Hxl
        Kind: string
        Vertices: (float * float * float)[]
    }

    /// <summary>Result of exact 3D opposing-face dissolution over a Hygrid 3D cluster.</summary>
    type PrismShellResult = {
        CellCount: int
        RawFaceCount: int
        ShellFaceCount: int
        Faces: PrismFace[]
    }

    // Edge-index to neighbor-offset mapping for canonical Asxel.Primitives.irregularHexagon
    let private edgeNbrHorizontal = [| (-2, 1); (0, 2); (2, 1); (2, -1); (0, -2); (-2, -1) |]
    let private edgeNbrVertical   = [| (1, -2); (2, 0); (1, 2); (-1, 2); (-2, 0); (-1, -2) |]

    let private floorDiv2 v = if v >= 0 then v / 2 else (v - 1) / 2

    /// <summary>
    /// Lossless pure-integer bijection from core <see cref="Hexel.Hxl"/> (2,0)/(1,2) coordinates
    /// onto the 12x8 3D/fabrication lattice: (0,8)/(9,4) for <c>Horizontal</c> and (8,0)/(4,9) for <c>Vertical</c>.
    /// </summary>
    let toHex12x8Center (sqn: Hexel.Sqn) (hxl: Hexel.Hxl) : int * int =
        let x, y, _ = Hexel.hxlCrd hxl
        match sqn with
        | Hexel.Horizontal -> floorDiv2 (9 * x), 4 * y
        | Hexel.Vertical -> 4 * x, floorDiv2 (9 * y)

    /// <summary>
    /// Pure-integer 12x8 hexagon corner vertices (area 72, exact 3-4-5 slanted edges) for a <see cref="Hexel.Hxl"/>.
    /// For <c>Horizontal</c> (flat-top), centered at (0,0) this is (-6,0)-(-3,4)-(3,4)-(6,0)-(3,-4)-(-3,-4).
    /// For <c>Vertical</c> (pointy-top), it is the exact transpose.
    /// </summary>
    let hex12x8Polygon (sqn: Hexel.Sqn) (hxl: Hexel.Hxl) : (int * int)[] =
        let cx, cy = toHex12x8Center sqn hxl
        match sqn with
        | Hexel.Horizontal ->
            [| (cx - 6, cy); (cx - 3, cy + 4); (cx + 3, cy + 4); (cx + 6, cy); (cx + 3, cy - 4); (cx - 3, cy - 4) |]
        | Hexel.Vertical ->
            [| (cx, cy - 6); (cx + 4, cy - 3); (cx + 4, cy + 3); (cx, cy + 6); (cx - 4, cy + 3); (cx - 4, cy - 3) |]

    /// <summary>
    /// Dissolves all internal shared walls and floors/ceilings between adjacent cells in a 3D Hygrid cluster
    /// using the pure-integer 12x8 3-4-5 hexagon footprint (<see cref="hex12x8Polygon"/>).
    /// </summary>
    let extractShell12x8 (sqn: Hexel.Sqn) (layerHeight: float) (hxls: Hexel.Hxl[]) : PrismShellResult =
        let occ = HashSet<int64>()
        for h in hxls do
            occ.Add(packHxl3D h) |> ignore

        let edgeNbrs =
            match sqn with
            | Hexel.Horizontal -> edgeNbrHorizontal
            | Hexel.Vertical -> edgeNbrVertical

        let faces = ResizeArray<PrismFace>()
        let mutable rawCount = 0

        for h in hxls do
            let x, y, z = Hexel.hxlCrd h
            let z0 = float z * layerHeight
            let z1 = z0 + layerHeight
            let poly = hex12x8Polygon sqn h |> Array.map (fun (px, py) -> float px, float py)

            for i = 0 to 5 do
                rawCount <- rawCount + 1
                let dx, dy = edgeNbrs.[i]
                if not (occ.Contains(packXYZ (x + dx) (y + dy) z)) then
                    let j = (i + 1) % 6
                    let x0, y0 = poly.[i]
                    let x1, y1 = poly.[j]
                    faces.Add({
                        Cell = h
                        Kind = "wall"
                        Vertices = [| (x0, y0, z0); (x1, y1, z0); (x1, y1, z1); (x0, y0, z1) |]
                    })

            rawCount <- rawCount + 1
            if not (occ.Contains(packXYZ x y (z + 1))) then
                faces.Add({
                    Cell = h
                    Kind = "top"
                    Vertices = poly |> Array.map (fun (px, py) -> (px, py, z1))
                })

            rawCount <- rawCount + 1
            if not (occ.Contains(packXYZ x y (z - 1))) then
                faces.Add({
                    Cell = h
                    Kind = "bottom"
                    Vertices = poly |> Array.rev |> Array.map (fun (px, py) -> (px, py, z0))
                })

        {
            CellCount = hxls.Length
            RawFaceCount = rawCount
            ShellFaceCount = faces.Count
            Faces = faces.ToArray()
        }

    /// <summary>
    /// Dissolves all internal shared walls and floors/ceilings between adjacent cells in a 3D Hygrid cluster.
    /// Every cell keeps the exact canonical <see cref="Asxel.Primitives.irregularHexagon"/> footprint in plan.
    /// </summary>
    let extractShell (sqn: Hexel.Sqn) (layerHeight: float) (hxls: Hexel.Hxl[]) : PrismShellResult =
        let occ = HashSet<int64>()
        for h in hxls do
            occ.Add(packHxl3D h) |> ignore

        let edgeNbrs =
            match sqn with
            | Hexel.Horizontal -> edgeNbrHorizontal
            | Hexel.Vertical -> edgeNbrVertical

        let faces = ResizeArray<PrismFace>()
        let mutable rawCount = 0

        for h in hxls do
            let x, y, z = Hexel.hxlCrd h
            let z0 = float z * layerHeight
            let z1 = z0 + layerHeight
            let poly =
                match Asxel.Primitives.irregularHexagon sqn h with
                | Asxel.Cell(_, _, verts) -> verts |> Array.map (fun (px, py) -> float px * 0.5, float py * 0.5)
                | Asxel.LoopSet _ -> [||]

            if poly.Length = 6 then
                // 6 vertical side walls
                for i = 0 to 5 do
                    rawCount <- rawCount + 1
                    let dx, dy = edgeNbrs.[i]
                    if not (occ.Contains(packXYZ (x + dx) (y + dy) z)) then
                        let j = (i + 1) % 6
                        let x0, y0 = poly.[i]
                        let x1, y1 = poly.[j]
                        faces.Add({
                            Cell = h
                            Kind = "wall"
                            Vertices = [| (x0, y0, z0); (x1, y1, z0); (x1, y1, z1); (x0, y0, z1) |]
                        })

                // Top cap (+Z)
                rawCount <- rawCount + 1
                if not (occ.Contains(packXYZ x y (z + 1))) then
                    faces.Add({
                        Cell = h
                        Kind = "top"
                        Vertices = poly |> Array.map (fun (px, py) -> (px, py, z1))
                    })

                // Bottom cap (-Z)
                rawCount <- rawCount + 1
                if not (occ.Contains(packXYZ x y (z - 1))) then
                    faces.Add({
                        Cell = h
                        Kind = "bottom"
                        Vertices = poly |> Array.rev |> Array.map (fun (px, py) -> (px, py, z0))
                    })

        {
            CellCount = hxls.Length
            RawFaceCount = rawCount
            ShellFaceCount = faces.Count
            Faces = faces.ToArray()
        }

    /// <summary>Component type inside the 100% space-filling 3-part Hygrid composite honeycomb.</summary>
    [<Struct>]
    type CompositePart =
        /// <summary>Primary faceted Hygrid crystal (exact (0,1)..(1,0) belt + 6-face roof/floor pyramids).</summary>
        | PrimaryCrystal
        /// <summary>Triangular bipyramid filler sitting at every 135°-90°-135° vertex P (2 per cell).</summary>
        | VertexBipyramid
        /// <summary>Tetrahedral connector filler sitting over every shared wall edge (3 per cell).</summary>
        | EdgeTetrahedron

    /// <summary>A single flat triangular/quad facet belonging to a composite honeycomb part.</summary>
    type CompositeFacet = {
        Part: CompositePart
        Vertices: (float * float * float)[]
    }

    /// <summary>Exact signed tetrahedron volume for verifying space-filling closure.</summary>
    let tetVolume (p0: float * float * float) (p1: float * float * float) (p2: float * float * float) (p3: float * float * float) : float =
        let x0, y0, z0 = p0
        let x1, y1, z1 = p1
        let x2, y2, z2 = p2
        let x3, y3, z3 = p3
        let ax, ay, az = x1 - x0, y1 - y0, z1 - z0
        let bx, by, bz = x2 - x0, y2 - y0, z2 - z0
        let cx, cy, cz = x3 - x0, y3 - y0, z3 - z0
        let det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)
        abs det / 6.0

    /// <summary>
    /// Computes the exact 1/3 + 1/3 + 1/3 cap-slab volume breakdown for one canonical
    /// Horizontal Hygrid unit cell (area = 4.0) with cap height <paramref name="hCap"/>.
    /// </summary>
    let compositeCapVolumes (hCap: float) : float * float * float * float =
        let v = [|
            (-1.5,  0.0, 0.0); (-0.5,  1.0, 0.0); ( 0.5,  1.0, 0.0)
            ( 1.5,  0.0, 0.0); ( 0.5, -1.0, 0.0); (-0.5, -1.0, 0.0)
        |]
        let a = (0.0, 0.0, hCap)
        let vPrimary =
            Array.init 6 (fun i -> tetVolume (0.0, 0.0, 0.0) v.[i] v.[(i + 1) % 6] a)
            |> Array.sum
        let vVertex =
            tetVolume v.[3] a ( 2.0,  1.0, hCap) ( 2.0, -1.0, hCap)
            + tetVolume v.[0] a (-2.0,  1.0, hCap) (-2.0, -1.0, hCap)
        let vEdge =
            tetVolume v.[1] v.[2] a (0.0,  2.0, hCap)
            + tetVolume v.[2] v.[3] a (2.0,  1.0, hCap)
            + tetVolume v.[3] v.[4] a (2.0, -1.0, hCap)
        (vPrimary, vVertex, vEdge, vPrimary + vVertex + vEdge)

    /// <summary>
    /// Builds the composite 3-part faceted Hygrid honeycomb facets for a set of Horizontal
    /// <see cref="Hexel.Hxl"/> cells with belt height <paramref name="hBelt"/> and cap height <paramref name="hCap"/>.
    /// </summary>
    let buildCompositeHoneycomb (hBelt: float) (hCap: float) (hxls: Hexel.Hxl[]) : CompositeFacet[] =
        let step = hBelt + 2.0 * hCap
        let facets = ResizeArray<CompositeFacet>()
        let baseHex = [| (-1.5, 0.0); (-0.5, 1.0); (0.5, 1.0); (1.5, 0.0); (0.5, -1.0); (-0.5, -1.0) |]

        for h in hxls do
            let x, y, z = Hexel.hxlCrd h
            let fx, fy = float x, float y
            let zMid = float z * step
            let z0 = zMid - hBelt * 0.5
            let z1 = zMid + hBelt * 0.5
            let zTop = z1 + hCap
            let zBot = z0 - hCap

            let vBot = baseHex |> Array.map (fun (px, py) -> fx + px, fy + py, z0)
            let vTop = baseHex |> Array.map (fun (px, py) -> fx + px, fy + py, z1)
            let topApex = (fx, fy, zTop)
            let botApex = (fx, fy, zBot)

            // 1. Primary faceted Hygrid crystal (6 walls + 6 top + 6 bottom triangles)
            for i = 0 to 5 do
                let j = (i + 1) % 6
                facets.Add({ Part = PrimaryCrystal; Vertices = [| vBot.[i]; vBot.[j]; vTop.[j]; vTop.[i] |] })
                facets.Add({ Part = PrimaryCrystal; Vertices = [| topApex; vTop.[i]; vTop.[j] |] })
                facets.Add({ Part = PrimaryCrystal; Vertices = [| botApex; vBot.[j]; vBot.[i] |] })

            // 2. Two Vertex Bipyramid lower halves on the upper cap interface (exact 1:2 ratio)
            let n1 = (fx + 2.0, fy + 1.0, zTop)
            let n2 = (fx + 2.0, fy - 1.0, zTop)
            let n3 = (fx - 2.0, fy + 1.0, zTop)
            let n4 = (fx - 2.0, fy - 1.0, zTop)
            let nTop = (fx, fy + 2.0, zTop)

            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[3]; topApex; n1 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[3]; n1; n2 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[3]; n2; topApex |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[0]; topApex; n4 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[0]; n4; n3 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[0]; n3; topApex |] })

            // 3. Three Edge Tetrahedron connectors over the 3 unique shared edges
            let addTet a b c d =
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| a; b; c |] })
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| a; c; d |] })
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| a; d; b |] })
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| b; d; c |] })

            addTet vTop.[1] vTop.[2] topApex nTop
            addTet vTop.[2] vTop.[3] topApex n1
            addTet vTop.[3] vTop.[4] topApex n2

        facets.ToArray()

    /// <summary>
    /// Computes the exact 1/3 + 1/3 + 1/3 cap-slab volume breakdown for one Horizontal 12x8
    /// Hygrid cell (area = 72.0, 3-4-5 slanted edges) with cap height <paramref name="hCap"/>.
    /// </summary>
    let compositeCapVolumes12x8 (hCap: float) : float * float * float * float =
        let v = [|
            (-6.0,  0.0, 0.0); (-3.0,  4.0, 0.0); ( 3.0,  4.0, 0.0)
            ( 6.0,  0.0, 0.0); ( 3.0, -4.0, 0.0); (-3.0, -4.0, 0.0)
        |]
        let a = (0.0, 0.0, hCap)
        let vPrimary =
            Array.init 6 (fun i -> tetVolume (0.0, 0.0, 0.0) v.[i] v.[(i + 1) % 6] a)
            |> Array.sum
        let vVertex =
            tetVolume v.[3] a ( 9.0,  4.0, hCap) ( 9.0, -4.0, hCap)
            + tetVolume v.[0] a (-9.0,  4.0, hCap) (-9.0, -4.0, hCap)
        let vEdge =
            tetVolume v.[1] v.[2] a (0.0,  8.0, hCap)
            + tetVolume v.[2] v.[3] a (9.0,  4.0, hCap)
            + tetVolume v.[3] v.[4] a (9.0, -4.0, hCap)
        (vPrimary, vVertex, vEdge, vPrimary + vVertex + vEdge)

    /// <summary>
    /// Builds the composite 3-part faceted 12x8 Hygrid honeycomb facets for a set of Horizontal
    /// <see cref="Hexel.Hxl"/> cells with belt height <paramref name="hBelt"/> and cap height <paramref name="hCap"/>.
    /// </summary>
    let buildCompositeHoneycomb12x8 (hBelt: float) (hCap: float) (hxls: Hexel.Hxl[]) : CompositeFacet[] =
        let step = hBelt + 2.0 * hCap
        let facets = ResizeArray<CompositeFacet>()
        let baseHex = [| (-6.0, 0.0); (-3.0, 4.0); (3.0, 4.0); (6.0, 0.0); (3.0, -4.0); (-3.0, -4.0) |]

        for h in hxls do
            let cx, cy = toHex12x8Center Hexel.Sqn.HRCWNN h
            let _, _, z = Hexel.hxlCrd h
            let fx, fy = float cx, float cy
            let zMid = float z * step
            let z0 = zMid - hBelt * 0.5
            let z1 = zMid + hBelt * 0.5
            let zTop = z1 + hCap
            let zBot = z0 - hCap

            let vBot = baseHex |> Array.map (fun (px, py) -> fx + px, fy + py, z0)
            let vTop = baseHex |> Array.map (fun (px, py) -> fx + px, fy + py, z1)
            let topApex = (fx, fy, zTop)
            let botApex = (fx, fy, zBot)

            // 1. Primary faceted Hygrid crystal (6 walls + 6 top + 6 bottom triangles)
            for i = 0 to 5 do
                let j = (i + 1) % 6
                facets.Add({ Part = PrimaryCrystal; Vertices = [| vBot.[i]; vBot.[j]; vTop.[j]; vTop.[i] |] })
                facets.Add({ Part = PrimaryCrystal; Vertices = [| topApex; vTop.[i]; vTop.[j] |] })
                facets.Add({ Part = PrimaryCrystal; Vertices = [| botApex; vBot.[j]; vBot.[i] |] })

            // 2. Two Vertex Bipyramid lower halves on the upper cap interface (exact 1:2 ratio)
            let n1 = (fx + 9.0, fy + 4.0, zTop)
            let n2 = (fx + 9.0, fy - 4.0, zTop)
            let n3 = (fx - 9.0, fy + 4.0, zTop)
            let n4 = (fx - 9.0, fy - 4.0, zTop)
            let nTop = (fx, fy + 8.0, zTop)

            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[3]; topApex; n1 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[3]; n1; n2 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[3]; n2; topApex |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[0]; topApex; n4 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[0]; n4; n3 |] })
            facets.Add({ Part = VertexBipyramid; Vertices = [| vTop.[0]; n3; topApex |] })

            // 3. Three Edge Tetrahedron connectors over the 3 unique shared edges
            let addTet a b c d =
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| a; b; c |] })
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| a; c; d |] })
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| a; d; b |] })
                facets.Add({ Part = EdgeTetrahedron; Vertices = [| b; d; c |] })

            addTet vTop.[1] vTop.[2] topApex nTop
            addTet vTop.[2] vTop.[3] topApex n1
            addTet vTop.[3] vTop.[4] topApex n2

        facets.ToArray()
