namespace Gravemaskin

// Pinned arrays read through pointers in the contact kernels: the hottest
// loops in the game, where bounds checks cost a third of the time.
#nowarn "9"
#nowarn "51"

open System
open System.Numerics
open System.Runtime.InteropServices
open System.Threading
open Microsoft.FSharp.NativeInterop
open BepuUtilities

/// Steel the grains collide with: a rigid set of plates (boxes) sharing one
/// frame. `Machine.FillTools` describes the machine's parts; tests describe a
/// flat blade. Poses are stored for the start and end of the tick, so the
/// solver sweeps a tool through its substeps instead of jumping it.
type GrainTool(maxPlates: int) =
    member val PlateCount = 0 with get, set
    /// Plate centers and half extents in the tool frame (m).
    member val Centers = Array.zeroCreate<Vector3> maxPlates
    member val Halves = Array.zeroCreate<Vector3> maxPlates
    /// Belt speed per plate (m/s): the plate's skin runs round it like a
    /// crawler track, backwards along the bottom when positive.
    member val Belts = Array.zeroCreate<float32> maxPlates
    /// Plates that break up the loose terrain they are about to meet.
    member val Breaks = Array.zeroCreate<bool> maxPlates
    /// Plates that press the grains beneath them into the ground.
    member val Presses = Array.zeroCreate<bool> maxPlates
    member val StartPosition = Vector3.Zero with get, set
    member val StartOrientation = Quaternion.Identity with get, set
    member val EndPosition = Vector3.Zero with get, set
    member val EndOrientation = Quaternion.Identity with get, set
    /// The space the plates enclose, in the tool frame. Zero = not a bucket.
    member val BowlCenter = Vector3.Zero with get, set
    member val BowlHalf = Vector3.Zero with get, set
    /// Mass the tool yields with while grains push on it (kg). The rigid-body
    /// solver only hears about the grains a tick later; an immovable tool
    /// would build up any force in that tick and then throw the arm back.
    /// Yielding like the real arm caps the exchange at stopping the tool.
    member val YieldMass = 1.0e9f with get, set
    /// Bounding radius about the tool origin (m), plates included.
    member val Reach = 0.0f with get, set

    /// Impulse the grains put on the tool last tick (N·s), and its moment
    /// about the end-of-tick origin.
    member val Impulse = Vector3.Zero with get, set
    member val Moment = Vector3.Zero with get, set
    // Solver state: velocity as the grains see it, and the substep pose.
    member val internal Linear = Vector3.Zero with get, set
    member val internal Angular = Vector3.Zero with get, set
    member val internal Position = Vector3.Zero with get, set
    member val internal Orientation = Quaternion.Identity with get, set

    /// How fast the tool really moved over the last tick: a held arm reports
    /// centimetres per second of servo hum while standing still, so this
    /// reads the poses instead (m/s at the tool's outer edge).
    member this.Speed(dt: float32) =
        let turn = this.EndOrientation * Quaternion.Conjugate this.StartOrientation
        let swing = 2.0f * Vector3(turn.X, turn.Y, turn.Z).Length() * this.Reach
        ((this.EndPosition - this.StartPosition).Length() + swing) / dt

/// One contact between two grains, 64 bytes: one cache line. Impulses are
/// per unit mass (m/s): grains have equal volume and near-equal density, so
/// they are solved as equals.
[<Struct; StructLayout(LayoutKind.Sequential, Pack = 16, Size = 64)>]
type GrainContact =
    { /// Unit normal from B to A, fixed for the tick; W is the center distance
      /// minus touching distance at the start of the tick (m).
      mutable Normal: Vector4
      /// Friction impulse; W is the normal impulse.
      mutable Slide: Vector4
      mutable A: int
      mutable B: int
      mutable Friction: float32
      /// Largest tension the bond carries this substep (m/s).
      mutable Glue: float32
      /// Twice the share of each correction the grains take: 1 each, or 2 and
      /// 0 when the other one is frozen.
      mutable ShareA: float32
      mutable ShareB: float32 }

/// Impulses of one contact between ticks, kept with its older grain.
[<Struct>]
type GrainMemory =
    { mutable Other: int
      mutable Push: float32
      mutable Slide: Vector3 }

/// One contact between a grain and a plate of a tool.
[<Struct>]
type ToolContact =
    { mutable Grain: int
      mutable Tool: int
      /// Slot in the grain's plate memory.
      mutable Slot: int
      /// Contact plane in the tool frame.
      mutable LocalNormal: Vector3
      /// Belt velocity at the contact, in the tool frame.
      mutable LocalBelt: Vector3
      mutable Offset: float32
      mutable Push: float32
      mutable Slide: Vector3 }

type private GrainPhase =
    | Find = 0
    | Integrate = 1
    | Warm = 2
    | SolvePairs = 3
    | SolveGround = 4
    | RelaxPairs = 5
    | RelaxGround = 6
    | Forget = 7
    | Remember = 8
    | Finish = 9

/// Loose soil in contact with steel: a capped pool of colliding grains.
///
/// A velocity-level solver in small substeps with soft contacts and stored
/// impulses (the "TGS soft" scheme of current rigid-body engines). Impulses
/// are carried from tick to tick: that is what lets a pile stand still under
/// Coulomb friction. (A position-based version was tried first; its friction
/// limit is only the overlap of the current iteration, so heaps oozed flat.)
///
/// A grain has a position and NO rotation: contacts resist sliding and
/// rolling is locked outright. That is the rolling-resistance answer to the
/// 2026-11-12 marbles — irregular crumbs interlock, they don't bowl along.
///
/// Built for tens of thousands of grains:
///  - Work is split into ground TILES a few grains wide. Contacts belong to
///    the tile of one of their grains and reach at most one cell outside it,
///    so tiles are solved in four checkerboard colors, each color in
///    parallel without two threads ever touching the same grain. The result
///    does not depend on the thread count: runs stay bit-identical.
///  - Tiles where everything has come to rest FREEZE, and cost nothing until
///    a neighbour moves or the ground under them changes.
///  - Grains are re-sorted by tile now and then, so neighbours in the ground
///    are neighbours in memory.
///
/// Every grain carries ledger mass. Loose soil has exactly one owner at any
/// time: a terrain cell, a flying packet, a grain, the payload, pending spill
/// or an unbanked residual.
type ActiveGrainPool(state: SoilState, dispatcher: IThreadDispatcher) as this =
    let capacity = Tuning.GrainCapacity
    let config = state.Config
    let worldX = float32 config.CellsX * config.CellSize
    let worldZ = float32 config.CellsZ * config.CellSize

    let ids = Array.zeroCreate<int> capacity
    let x = GC.AllocateArray<Vector4>(capacity, true)
    // How far each grain has moved this tick (x − x0).
    let moved = GC.AllocateArray<Vector4>(capacity, true)
    // Position at the start of the tick: contact gaps are measured from it
    // and the shell interpolates from it.
    let x0 = Array.zeroCreate<Vector4> capacity
    let v = GC.AllocateArray<Vector4>(capacity, true)
    let masses = Array.zeroCreate<float> capacity
    let friction = Array.zeroCreate<float32> capacity
    // Cohesive pull per contact as an acceleration (m/s²).
    let cohesion = Array.zeroCreate<float32> capacity
    let materials = Array.zeroCreate<byte> capacity
    let restTicks = Array.zeroCreate<int> capacity
    let frozen = Array.zeroCreate<bool> capacity
    // Row of a grain's contact and plate memory; stays put when it is moved.
    let rows = Array.zeroCreate<int> capacity
    let mutable count = 0
    let mutable nextId = 1
    let mutable radius = Tuning.GrainRadius
    let mutable asleep = false
    let mutable moving = 0
    let mutable stepsTaken = 0

    // Ground contact per grain: a plane, refreshed once per tick.
    let groundNormal = Array.zeroCreate<Vector4> capacity
    let groundGap = Array.zeroCreate<float32> capacity
    let groundPush = Array.zeroCreate<float32> capacity
    let groundSlide = Array.zeroCreate<Vector4> capacity

    // Mass per material waiting to make up a whole grain (kg).
    let pending = Array.zeroCreate<float> MaterialCount
    let mutable pendingAt = Vector3.Zero

    // ---- contact memory ----
    let memoryPerRow = 16
    let memory = Array.zeroCreate<GrainMemory> (capacity * memoryPerRow)
    let memoryCount = Array.zeroCreate<byte> capacity
    let freeRows = Array.init capacity (fun i -> capacity - 1 - i)
    let mutable freeCount = capacity

    // ---- neighbour grid: counting sort into a hashed table ----
    let tableSize = 32768
    let cellStart = Array.zeroCreate<int> (tableSize + 1)
    let cellOf = Array.zeroCreate<int> capacity
    let gx = Array.zeroCreate<int> capacity
    let gy = Array.zeroCreate<int> capacity
    let gz = Array.zeroCreate<int> capacity
    // Grains in cell order: position, with the grain's index in the bits of W.
    // Contiguous, so scanning a cell is a straight run through memory.
    let sorted = GC.AllocateArray<Vector4>(capacity, true)
    let sortedPtr: nativeptr<Vector4> = NativePtr.ofNativeInt (Marshal.UnsafeAddrOfPinnedArrayElement(sorted, 0))

    // ---- tiles ----
    let tileCells = 4
    // Smallest grain the table is sized for: half the reference radius.
    let tileMeters = 0.5f * Tuning.GrainRadius * (2.0f + Tuning.GrainContactMargin) * float32 tileCells
    let tileStride = int (worldX / tileMeters) + 3
    let tileIndex = Array.create (tileStride * (int (worldZ / tileMeters) + 3)) -1
    let tileKey = Array.zeroCreate<int> capacity
    let tileOf = Array.zeroCreate<int> capacity
    // Grain range of each occupied tile in `order`, and its contact range.
    let tileStart = Array.zeroCreate<int> (capacity + 1)
    let tileContacts = Array.zeroCreate<int> capacity
    let tileQuiet = Array.zeroCreate<bool> capacity
    let tileMoving = Array.zeroCreate<int> capacity
    let order = Array.zeroCreate<int> capacity
    let mutable tileCount = 0
    // Occupied tiles by color.
    let colorTiles = Array.init 4 (fun _ -> Array.zeroCreate<int> capacity)
    let colorCount = Array.zeroCreate<int> 4

    let contacts = GC.AllocateArray<GrainContact>(capacity * Tuning.GrainContactsPerGrain, true)

    // The arrays above are pinned and live as long as the pool does.
    let pointer (values: 'a[]) : nativeptr<'a> =
        NativePtr.ofNativeInt (Marshal.UnsafeAddrOfPinnedArrayElement(values, 0))

    let vPtr: nativeptr<Vector4> = pointer v
    let movedPtr: nativeptr<Vector4> = pointer moved
    let contactPtr: nativeptr<GrainContact> = pointer contacts

    // ---- tools ----
    let plateSlots = Tuning.GrainPlateSlots
    let toolContacts = Array.zeroCreate<ToolContact> 32768
    let mutable toolContactCount = 0
    let platePush = Array.zeroCreate<float32> (capacity * plateSlots)
    let plateSlide = Array.zeroCreate<Vector3> (capacity * plateSlots)
    let plateUsed = Array.zeroCreate<bool> capacity
    let oneTool = Array.zeroCreate<GrainTool> 1

    // Surface corner heights, filled on demand and stamped. Same corner
    // averaging as the collision and render meshes, so grains rest on the
    // ground you see.
    let corners = Array.zeroCreate<float32> ((config.CellsX + 1) * (config.CellsZ + 1))
    let cornerStamp = Array.zeroCreate<int> corners.Length
    let mutable stamp = 1

    // Mass on its way back into terrain, summed per column and material: one
    // deposit per column instead of four per grain.
    let landing = Array.zeroCreate<float> (config.CellsX * config.CellsZ * MaterialCount)
    let landingTouched = Array.zeroCreate<int> (config.CellsX * config.CellsZ * MaterialCount)
    let mutable landingCount = 0

    // ---- parallel phases ----
    let mutable phase = GrainPhase.Find
    let mutable phaseTiles: int[] = null
    let mutable phaseCount = 0
    let mutable nextTile = 0
    let worker = Action<int>(fun _ -> this.Work())
    let mutable h = 0.0f
    let mutable invH = 0.0f
    let mutable biasRate = 0.0f
    let mutable softMass = 0.0f
    let mutable softImpulse = 0.0f
    let mutable dtTick = 0.0f

    let cornerHeight (cornerX: int) (cornerZ: int) =
        let index = cornerZ * (config.CellsX + 1) + cornerX

        if cornerStamp.[index] = stamp then
            corners.[index]
        else
            let mutable total = 0.0f
            let mutable n = 0

            for dz in -1 .. 0 do
                for dx in -1 .. 0 do
                    let cx = cornerX + dx
                    let cz = cornerZ + dz

                    if cx >= 0 && cx < config.CellsX && cz >= 0 && cz < config.CellsZ then
                        total <- total + state.Heights.[cz * config.CellsX + cx]
                        n <- n + 1

            let height = total / float32 n
            corners.[index] <- height
            cornerStamp.[index] <- stamp
            height

    // The 27 cells around a cell; 13 is the cell itself.
    let stepX = Array.init 27 (fun n -> n % 3 - 1)
    let stepY = Array.init 27 (fun n -> n / 9 - 1)
    let stepZ = Array.init 27 (fun n -> (n / 3) % 3 - 1)

    let hashCell (cx: int) (cy: int) (cz: int) =
        ((cx * 73856093) ^^^ (cy * 19349663) ^^^ (cz * 83492791)) &&& (tableSize - 1)

    let looseDensity (materialIndex: int) =
        float (Volume.looseDensity (Tuning.soil (Volume.materialOfByte (byte materialIndex))) / 1.0f<kg/m^3>)

    let grainMass (materialIndex: int) =
        let solid = 4.0 / 3.0 * Math.PI * float radius * float radius * float radius
        solid / float Tuning.GrainPacking * looseDensity materialIndex

    let drop (column: int) (material: byte) (mass: float) =
        let index = column * MaterialCount + int material

        if landing.[index] = 0.0 && mass <> 0.0 then
            landingTouched.[landingCount] <- index
            landingCount <- landingCount + 1

        landing.[index] <- landing.[index] + mass

    member _.Capacity = capacity
    member _.Count = count
    member _.Radius = radius
    member _.Ids = ids
    member _.Position(i: int) = Vector3(x.[i].X, x.[i].Y, x.[i].Z)
    member _.PreviousPosition(i: int) = Vector3(x0.[i].X, x0.[i].Y, x0.[i].Z)
    member _.Velocity(i: int) = Vector3(v.[i].X, v.[i].Y, v.[i].Z)
    member _.Masses = masses
    member _.Materials = materials
    member _.Pending = pending
    /// True while everything is at rest and the tools are parked: the solver
    /// is skipped and the machine may sleep.
    member _.Asleep = asleep
    /// Grains that were free to move last tick (the rest were frozen).
    member _.MovingCount = moving

    member _.ContactCount =
        let mutable total = 0

        for t in 0 .. tileCount - 1 do
            total <- total + tileContacts.[t]

        total

    /// Mass of one whole grain of a material (kg).
    member _.GrainMass(materialIndex: int) = grainMass materialIndex

    /// Grain size follows the machine. Only legal while the pool is empty.
    member _.SetRadius(value: float32) =
        if count > 0 then
            invalidOp "bank the grains before changing their size"

        radius <- MathF.Max(value, 0.5f * Tuning.GrainRadius)

    member _.AddMassTotals(totals: float[]) =
        for i in 0 .. count - 1 do
            totals.[int materials.[i]] <- totals.[int materials.[i]] + masses.[i]

        for i in 0 .. MaterialCount - 1 do
            totals.[i] <- totals.[i] + pending.[i]

    member _.TotalMass =
        let mutable total = 0.0

        for i in 0 .. MaterialCount - 1 do
            total <- total + pending.[i]

        for i in 0 .. count - 1 do
            total <- total + masses.[i]

        total

    /// Smoothed terrain height under a point — the surface grains rest on.
    member _.GroundHeight(atX: float32, atZ: float32) =
        let fx = Math.Clamp(atX / config.CellSize, 0.0f, float32 config.CellsX - 0.001f)
        let fz = Math.Clamp(atZ / config.CellSize, 0.0f, float32 config.CellsZ - 0.001f)
        let ix = int fx
        let iz = int fz
        let ax = fx - float32 ix
        let az = fz - float32 iz
        let low = cornerHeight ix iz * (1.0f - ax) + cornerHeight (ix + 1) iz * ax
        let high = cornerHeight ix (iz + 1) * (1.0f - ax) + cornerHeight (ix + 1) (iz + 1) * ax
        low * (1.0f - az) + high * az

    /// Forget cached surface heights; call after the terrain changed.
    member _.InvalidateGround() = stamp <- stamp + 1

    /// Thaw every grain within `reach` of a point (XZ): the ground or the
    /// soil next to them is about to change.
    member _.Wake(at: Vector3, reach: float32) =
        for i in 0 .. count - 1 do
            let dx = x.[i].X - at.X
            let dz = x.[i].Z - at.Z

            if dx * dx + dz * dz < reach * reach then
                restTicks.[i] <- 0

    /// One grain of explicit mass. False when the pool is full.
    member _.TrySpawn(position: Vector3, velocity: Vector3, mass: float, materialIndex: int, moisture: byte) =
        if count >= capacity || mass <= 0.0 then
            false
        else
            let i = count
            count <- count + 1
            asleep <- false
            ids.[i] <- nextId
            nextId <- nextId + 1
            freeCount <- freeCount - 1
            let row = freeRows.[freeCount]
            rows.[i] <- row
            memoryCount.[row] <- 0uy

            let at =
                Vector4(
                    Math.Clamp(position.X, radius, worldX - radius),
                    position.Y,
                    Math.Clamp(position.Z, radius, worldZ - radius),
                    0.0f
                )

            x.[i] <- at
            x0.[i] <- at
            v.[i] <- Vector4(velocity, 0.0f)
            masses.[i] <- mass
            materials.[i] <- byte materialIndex
            restTicks.[i] <- 0
            frozen.[i] <- false
            groundPush.[i] <- 0.0f
            groundSlide.[i] <- Vector4.Zero

            if plateUsed.[row] then
                plateUsed.[row] <- false
                Array.Clear(platePush, row * plateSlots, plateSlots)
                Array.Clear(plateSlide, row * plateSlots, plateSlots)

            let props = Tuning.soil (Volume.materialOfByte (byte materialIndex))
            friction.[i] <- MathF.Tan props.FrictionAngle * Tuning.GrainFrictionShare

            // Cohesion (Pa) over a grain's cross-section, as an acceleration
            // on a typical grain. Expressed at the reference radius: smaller
            // grains stand for finer sampling of the same soil, not for a
            // stickier one.
            let reference = Tuning.GrainCohesionRadius
            let pull =
                Moisture.effectiveCohesion props moisture
                * 1000.0f
                * Tuning.GrainCohesionShare
                * MathF.PI
                * reference
                * reference

            let referenceMass =
                4.0f / 3.0f * MathF.PI * reference * reference * reference / Tuning.GrainPacking
                * float32 (looseDensity materialIndex)

            cohesion.[i] <- pull / referenceMass
            true

    /// Queue mass for a material; `TakeWhole` hands it back one grain at a
    /// time and the remainder waits here, still counted by the ledger.
    member _.AddPending(materialIndex: int, mass: float, at: Vector3) =
        pending.[materialIndex] <- pending.[materialIndex] + mass
        pendingAt <- at

    /// One whole grain's mass out of the queue, or 0.
    member _.TakeWhole(materialIndex: int) =
        let whole = grainMass materialIndex

        if pending.[materialIndex] >= whole then
            pending.[materialIndex] <- pending.[materialIndex] - whole
            whole
        else
            0.0

    /// Swap-remove grain i.
    member _.RemoveAt(i: int) =
        freeRows.[freeCount] <- rows.[i]
        freeCount <- freeCount + 1
        count <- count - 1
        let last = count

        if i < last then
            ids.[i] <- ids.[last]
            x.[i] <- x.[last]
            x0.[i] <- x0.[last]
            v.[i] <- v.[last]
            masses.[i] <- masses.[last]
            materials.[i] <- materials.[last]
            friction.[i] <- friction.[last]
            cohesion.[i] <- cohesion.[last]
            restTicks.[i] <- restTicks.[last]
            frozen.[i] <- frozen.[last]
            rows.[i] <- rows.[last]
            groundPush.[i] <- groundPush.[last]
            groundSlide.[i] <- groundSlide.[last]

    /// Queue grain i's mass on the columns under it and remove it.
    member private this.Land(i: int) = this.LandAt(i, x.[i].X, x.[i].Z)

    member private this.LandAt(i: int, atX: float32, atZ: float32) =
        let fx = Math.Clamp(atX, 0.0f, worldX) / config.CellSize - 0.5f
        let fz = Math.Clamp(atZ, 0.0f, worldZ) / config.CellSize - 0.5f
        let cx = int (MathF.Floor fx)
        let cz = int (MathF.Floor fz)
        let ax = float (fx - float32 cx)
        let az = float (fz - float32 cz)
        let mass = masses.[i]
        let x0 = Math.Clamp(cx, 0, config.CellsX - 1)
        let x1 = Math.Clamp(cx + 1, 0, config.CellsX - 1)
        let z0 = Math.Clamp(cz, 0, config.CellsZ - 1)
        let z1 = Math.Clamp(cz + 1, 0, config.CellsZ - 1)
        let m00 = mass * (1.0 - ax) * (1.0 - az)
        let m10 = mass * ax * (1.0 - az)
        let m01 = mass * (1.0 - ax) * az
        drop (z0 * config.CellsX + x0) materials.[i] m00
        drop (z0 * config.CellsX + x1) materials.[i] m10
        drop (z1 * config.CellsX + x0) materials.[i] m01
        // The last share is the remainder, so the four add up exactly.
        drop (z1 * config.CellsX + x1) materials.[i] (mass - m00 - m10 - m01)
        this.RemoveAt i

    /// Bank all queued landings into the terrain.
    member private _.FlushLandings() =
        for k in 0 .. landingCount - 1 do
            let index = landingTouched.[k]
            let mass = landing.[index]
            landing.[index] <- 0.0
            let column = index / MaterialCount
            let material = Volume.materialOfByte (byte (index % MaterialCount))

            if mass > 0.0 then
                Volume.deposit state (column % config.CellsX) (column / config.CellsX) mass material
            else
                state.Unbanked.[index % MaterialCount] <- state.Unbanked.[index % MaterialCount] + mass

        if landingCount > 0 then
            stamp <- stamp + 1

        landingCount <- 0

    /// Return queued sub-grain mass to the terrain.
    member _.BankPending() =
        for m in 0 .. MaterialCount - 1 do
            if pending.[m] > 0.0 then
                Soil.deposit state pendingAt pending.[m] (Volume.materialOfByte (byte m))
                pending.[m] <- 0.0

    /// Return every grain to the terrain where it lies (saves, rig swaps).
    member this.BankAll() =
        while count > 0 do
            this.Land(count - 1)

        this.FlushLandings()
        this.BankPending()
        stamp <- stamp + 1

    /// Hand grains that have come to rest back to the terrain, except within
    /// `keepRadius` of the points in `keep`. That is wider than the
    /// activation margin, so soil at the edge of the zone doesn't flicker
    /// between the two.
    member this.Settle(keep: Vector3[], keepCount: int, keepRadius: float32) =
        let keepSq = keepRadius * keepRadius
        let mutable i = 0
        let mutable landed = 0

        while i < count do
            let mutable away = restTicks.[i] >= Tuning.GrainRestTicks

            for k in 0 .. keepCount - 1 do
                let dx = x.[i].X - keep.[k].X
                let dz = x.[i].Z - keep.[k].Z
                away <- away && dx * dx + dz * dz > keepSq

            if away then
                this.Land i
                landed <- landed + 1
            else
                i <- i + 1

        this.FlushLandings()

        if count = 0 then
            this.BankPending()

        landed

    /// Grains caught between a pressing plate (a track) and the ground go
    /// into the ground: that is how a pile gets run over instead of standing
    /// under the machine like ball bearings. The ground takes a loose layer of
    /// `layer` metres; what is more is squeezed out past the plate's outer
    /// edge and makes the berm beside the rut.
    member this.Press(tool: GrainTool, layer: float32) =
        let inverse = Quaternion.Conjugate tool.EndOrientation
        let mutable i = 0

        while i < count do
            let offset = Vector3(x.[i].X, x.[i].Y, x.[i].Z) - tool.EndPosition
            let mutable pressed = false
            let mutable outward = 0.0f

            if offset.LengthSquared() < tool.Reach * tool.Reach then
                let local = Vector3.Transform(offset, inverse)

                for plate in 0 .. tool.PlateCount - 1 do
                    if tool.Presses.[plate] then
                        let q = local - tool.Centers.[plate]
                        let half = tool.Halves.[plate]

                        if
                            MathF.Abs q.X < half.X
                            && MathF.Abs q.Z < half.Z + radius * 0.5f
                            && q.Y < -half.Y + radius * 0.5f
                            && q.Y > -half.Y - radius * 5.0f
                        then
                            pressed <- true
                            let outer = float32 (MathF.Sign tool.Centers.[plate].Z)
                            outward <- outer * (half.Z + config.CellSize * 0.6f) - q.Z

            if pressed then
                let cx = Math.Clamp(int (x.[i].X / config.CellSize), 0, config.CellsX - 1)
                let cz = Math.Clamp(int (x.[i].Z / config.CellSize), 0, config.CellsZ - 1)

                if Soil.looseDepth state cx cz < layer then
                    this.Land i
                else
                    let side = Vector3.Transform(Vector3.UnitZ, tool.EndOrientation) * outward
                    this.LandAt(i, x.[i].X + side.X, x.[i].Z + side.Z)
            else
                i <- i + 1

        this.FlushLandings()

    // ------------------------------------------------------------------
    // Per-tick setup
    // ------------------------------------------------------------------

    /// Put grains in tile order in memory. Contact memory is found through
    /// `rows`, so it stays where it is.
    member private _.Reorder() =
        let inline permute (values: 'a[]) (scratch: 'a[]) =
            for k in 0 .. count - 1 do
                scratch.[k] <- values.[order.[k]]

            Array.Copy(scratch, values, count)

        permute ids gx
        permute rows gx
        permute restTicks gx
        permute x groundNormal
        permute x0 groundNormal
        permute v groundNormal
        permute groundSlide groundNormal
        permute friction groundGap
        permute cohesion groundGap
        permute groundPush groundGap

        // No spare arrays of these types: go through ones about to be rebuilt.
        for k in 0 .. count - 1 do
            groundGap.[k] <- float32 materials.[order.[k]]

        for k in 0 .. count - 1 do
            materials.[k] <- byte groundGap.[k]

        for k in 0 .. count - 1 do
            gx.[k] <- if frozen.[order.[k]] then 1 else 0

        for k in 0 .. count - 1 do
            frozen.[k] <- gx.[k] = 1

        for k in 0 .. count - 1 do
            let bits = BitConverter.DoubleToInt64Bits masses.[order.[k]]
            gx.[k] <- int (bits >>> 32)
            gy.[k] <- int (bits &&& 0xFFFFFFFFL)

        for k in 0 .. count - 1 do
            masses.[k] <- BitConverter.Int64BitsToDouble((int64 gx.[k] <<< 32) ||| (int64 gy.[k] &&& 0xFFFFFFFFL))

    /// Sort grains into tiles and grid cells, and decide what is frozen.
    member private this.BuildTiles() =
        let reach = radius * (2.0f + Tuning.GrainContactMargin)
        let inv = 1.0f / reach

        tileCount <- 0

        for i in 0 .. count - 1 do
            let at = x.[i]
            let tx = int (at.X * inv) / tileCells
            let tz = int (at.Z * inv) / tileCells
            let key = tz * tileStride + tx
            let mutable tile = tileIndex.[key]

            if tile < 0 then
                tile <- tileCount
                tileIndex.[key] <- tile
                tileKey.[tile] <- key
                tileStart.[tile] <- 0
                tileCount <- tileCount + 1

            tileOf.[i] <- tile
            tileStart.[tile] <- tileStart.[tile] + 1

        let mutable running = 0

        for t in 0 .. tileCount - 1 do
            running <- running + tileStart.[t]
            tileStart.[t] <- running

        tileStart.[tileCount] <- running

        for i in count - 1 .. -1 .. 0 do
            let tile = tileOf.[i]
            tileStart.[tile] <- tileStart.[tile] - 1
            order.[tileStart.[tile]] <- i

        if stepsTaken % Tuning.GrainReorderInterval = 0 then
            this.Reorder()

            for k in 0 .. count - 1 do
                order.[k] <- k

            for t in 0 .. tileCount - 1 do
                for k in tileStart.[t] .. tileStart.[t + 1] - 1 do
                    tileOf.[k] <- t

        stepsTaken <- stepsTaken + 1
        Array.Clear(cellStart, 0, cellStart.Length)

        for i in 0 .. count - 1 do
            let at = x.[i]
            // Positions are positive in the world; y can dip slightly below 0.
            let cx = int (at.X * inv)
            let cy = int (at.Y * inv + 64.0f)
            let cz = int (at.Z * inv)
            gx.[i] <- cx
            gy.[i] <- cy
            gz.[i] <- cz
            let cell = hashCell cx cy cz
            cellOf.[i] <- cell
            cellStart.[cell] <- cellStart.[cell] + 1

        running <- 0

        for c in 0 .. tableSize - 1 do
            running <- running + cellStart.[c]
            cellStart.[c] <- running

        cellStart.[tableSize] <- running

        for i in count - 1 .. -1 .. 0 do
            let cell = cellOf.[i]
            let slot = cellStart.[cell] - 1
            cellStart.[cell] <- slot
            let at = x.[i]
            sorted.[slot] <- Vector4(at.X, at.Y, at.Z, BitConverter.Int32BitsToSingle i)

        Array.Clear(colorCount, 0, 4)

        for t in 0 .. tileCount - 1 do
            let mutable quiet = true

            for k in tileStart.[t] .. tileStart.[t + 1] - 1 do
                quiet <- quiet && restTicks.[order.[k]] >= Tuning.GrainFreezeTicks

            tileQuiet.[t] <- quiet
            let key = tileKey.[t]
            let color = ((key % tileStride) &&& 1) ||| (((key / tileStride) &&& 1) <<< 1)
            colorTiles.[color].[colorCount.[color]] <- t
            colorCount.[color] <- colorCount.[color] + 1

        // A tile freezes only when all its neighbours are quiet too, so what
        // moves is always surrounded by grains that can react.
        moving <- 0

        for t in 0 .. tileCount - 1 do
            let mutable quiet = tileQuiet.[t]

            if quiet then
                let key = tileKey.[t]
                let tx = key % tileStride
                let tz = key / tileStride

                for dz in -1 .. 1 do
                    for dx in -1 .. 1 do
                        let nx = tx + dx
                        let nz = tz + dz

                        if nx >= 0 && nz >= 0 && nx < tileStride then
                            let neighbour = nz * tileStride + nx

                            if neighbour < tileIndex.Length then
                                let index = tileIndex.[neighbour]
                                quiet <- quiet && (index < 0 || tileQuiet.[index])

            for k in tileStart.[t] .. tileStart.[t + 1] - 1 do
                let i = order.[k]
                frozen.[i] <- quiet

                if quiet then v.[i] <- Vector4.Zero else moving <- moving + 1

        for t in 0 .. tileCount - 1 do
            tileIndex.[tileKey.[t]] <- -1

        // Fill the corner cache here, on one thread, so the parallel phases
        // only ever read it.
        for i in 0 .. count - 1 do
            if not frozen.[i] then
                let ix = int (Math.Clamp(x.[i].X / config.CellSize, 0.0f, float32 config.CellsX - 0.001f))
                let iz = int (Math.Clamp(x.[i].Z / config.CellSize, 0.0f, float32 config.CellsZ - 0.001f))
                cornerHeight ix iz |> ignore
                cornerHeight (ix + 1) iz |> ignore
                cornerHeight ix (iz + 1) |> ignore
                cornerHeight (ix + 1) (iz + 1) |> ignore

    /// Contacts between grains and plates, as planes in the tool frame.
    /// Grains the steel could reach this tick are included early.
    member private _.FindToolContacts(tools: GrainTool[], toolCount: int) =
        toolContactCount <- 0
        let mutable firstSlot = 0

        for t in 0 .. toolCount - 1 do
            let tool = tools.[t]
            let travel = (tool.EndPosition - tool.StartPosition).Length()
            let margin = radius + travel + radius * Tuning.GrainContactMargin
            let reachSq = (tool.Reach + margin) * (tool.Reach + margin)
            let inverse = Quaternion.Conjugate tool.StartOrientation

            for i in 0 .. count - 1 do
                let toTool = Vector3(x.[i].X, x.[i].Y, x.[i].Z) - tool.StartPosition

                if not frozen.[i] && toTool.LengthSquared() < reachSq then
                    let local = Vector3.Transform(toTool, inverse)
                    let row = rows.[i]

                    for plate in 0 .. tool.PlateCount - 1 do
                        let half = tool.Halves.[plate]
                        let q = local - tool.Centers.[plate]
                        let closest = Vector3.Clamp(q, -half, half)
                        let offset = q - closest
                        let distSq = offset.LengthSquared()
                        let slot = row * plateSlots + firstSlot + plate

                        if distSq < margin * margin && toolContactCount < toolContacts.Length then
                            let mutable normal = Vector3.UnitY
                            let mutable surface = closest

                            if distSq > 1.0e-10f then
                                normal <- offset / MathF.Sqrt distSq
                            else
                                // Center inside the plate: leave by the nearest face.
                                let depth = half - Vector3.Abs q

                                if depth.X <= depth.Y && depth.X <= depth.Z then
                                    normal <- Vector3((if q.X >= 0.0f then 1.0f else -1.0f), 0.0f, 0.0f)
                                elif depth.Y <= depth.Z then
                                    normal <- Vector3(0.0f, (if q.Y >= 0.0f then 1.0f else -1.0f), 0.0f)
                                else
                                    normal <- Vector3(0.0f, 0.0f, (if q.Z >= 0.0f then 1.0f else -1.0f))

                                surface <- normal * half

                            let contact = &toolContacts.[toolContactCount]
                            toolContactCount <- toolContactCount + 1
                            contact.Grain <- i
                            contact.Tool <- t
                            contact.Slot <- slot
                            contact.LocalNormal <- normal
                            // Round the loop: bottom backwards, front down.
                            contact.LocalBelt <- Vector3(normal.Y, -normal.X, 0.0f) * tool.Belts.[plate]
                            contact.Offset <- Vector3.Dot(surface + tool.Centers.[plate], normal) + radius
                            contact.Push <- platePush.[slot]
                            contact.Slide <- plateSlide.[slot]
                            plateUsed.[row] <- true
                        elif plateUsed.[row] then
                            platePush.[slot] <- 0.0f
                            plateSlide.[slot] <- Vector3.Zero

            firstSlot <- firstSlot + tool.PlateCount

    // ------------------------------------------------------------------
    // Tile kernels: each touches only grains its color may touch
    // ------------------------------------------------------------------

    /// Grain–grain contacts found from this tile's grains, with last tick's
    /// impulses, and the ground plane under each grain.
    member private _.FindTile(tile: int) =
        let touch = 2.0f * radius
        let reach = touch + radius * Tuning.GrainContactMargin
        let reachSq = reach * reach
        let first = tileStart.[tile] * Tuning.GrainContactsPerGrain
        let limit = tileStart.[tile + 1] * Tuning.GrainContactsPerGrain
        let mutable next = first
        let keepXyz = Vector4(1.0f, 1.0f, 1.0f, 0.0f)

        for k in tileStart.[tile] .. tileStart.[tile + 1] - 1 do
            let i = order.[k]
            let at = x.[i]
            let still = frozen.[i]

            if not still then
                // Bilinear patch under the grain: height and slope at once.
                let fx = Math.Clamp(at.X / config.CellSize, 0.0f, float32 config.CellsX - 0.001f)
                let fz = Math.Clamp(at.Z / config.CellSize, 0.0f, float32 config.CellsZ - 0.001f)
                let ix = int fx
                let iz = int fz
                let ax = fx - float32 ix
                let az = fz - float32 iz
                let corner = iz * (config.CellsX + 1) + ix
                let h00 = corners.[corner]
                let h10 = corners.[corner + 1]
                let h01 = corners.[corner + config.CellsX + 1]
                let h11 = corners.[corner + config.CellsX + 2]
                let low = h00 + (h10 - h00) * ax
                let high = h01 + (h11 - h01) * ax
                let ground = low + (high - low) * az
                let gradX = ((h10 - h00) * (1.0f - az) + (h11 - h01) * az) / config.CellSize
                let gradZ = (high - low) / config.CellSize
                let up = 1.0f / MathF.Sqrt(1.0f + gradX * gradX + gradZ * gradZ)
                let normal = Vector4(-gradX * up, up, -gradZ * up, 0.0f)
                groundNormal.[i] <- normal
                groundGap.[i] <- (at.Y - ground) * up - radius
                let slide = groundSlide.[i]
                groundSlide.[i] <- slide - normal * Vector4.Dot(slide, normal)

            // Own cell plus 13 forward neighbours: each pair is found once.
            let cx = gx.[i]
            let cy = gy.[i]
            let cz = gz.[i]

            for n in 13..26 do
                let nx = cx + stepX.[n]
                let ny = cy + stepY.[n]
                let nz = cz + stepZ.[n]
                let cell = hashCell nx ny nz
                let mutable s = cellStart.[cell]
                let stop = cellStart.[cell + 1]

                while s < stop do
                    let candidate = NativePtr.get sortedPtr s
                    s <- s + 1
                    let offset = (at - candidate) * keepXyz
                    let distSq = Vector4.Dot(offset, offset)

                    if distSq < reachSq then
                        let j = BitConverter.SingleToInt32Bits candidate.W

                        if
                            distSq > 1.0e-12f
                            && (n > 13 || j > i)
                            // Frozen pairs keep their stored impulses untouched.
                            && not (still && frozen.[j])
                            && gx.[j] = nx
                            && gy.[j] = ny
                            && gz.[j] = nz
                            && next < limit
                        then
                            // The older grain is always A, so stored impulses
                            // keep their sign from tick to tick.
                            let older = ids.[i] < ids.[j]
                            let a = if older then i else j
                            let b = if older then j else i
                            let dist = MathF.Sqrt distSq
                            let contact = &contacts.[next]
                            next <- next + 1
                            contact.A <- a
                            contact.B <- b
                            contact.Friction <- 0.5f * (friction.[i] + friction.[j])
                            contact.Glue <- 0.5f * (cohesion.[i] + cohesion.[j]) * h
                            contact.ShareA <- if frozen.[a] then 0.0f elif frozen.[b] then 2.0f else 1.0f
                            contact.ShareB <- if frozen.[b] then 0.0f elif frozen.[a] then 2.0f else 1.0f
                            let normal = (if older then offset else -offset) * (1.0f / dist)
                            contact.Normal <- Vector4(normal.X, normal.Y, normal.Z, dist - touch)
                            contact.Slide <- Vector4.Zero
                            let row = rows.[a]
                            let mutable m = row * memoryPerRow
                            let last = m + int memoryCount.[row]
                            let other = ids.[b]

                            while m < last && memory.[m].Other <> other do
                                m <- m + 1

                            if m < last then
                                let slide = Vector4(memory.[m].Slide, 0.0f)
                                let slide = slide - normal * Vector4.Dot(slide, normal)
                                contact.Slide <- Vector4(slide.X, slide.Y, slide.Z, memory.[m].Push)

        tileContacts.[tile] <- next - first

    /// Gravity plus last substep's ground impulse.
    member private _.IntegrateTile(tile: int) =
        let gravity = Vector4(0.0f, -9.81f * h, 0.0f, 0.0f)

        for k in tileStart.[tile] .. tileStart.[tile + 1] - 1 do
            let i = order.[k]

            if not frozen.[i] then
                v.[i] <- v.[i] + gravity + groundNormal.[i] * groundPush.[i] + groundSlide.[i]

    member private _.WarmTile(tile: int) =
        let first = tileStart.[tile] * Tuning.GrainContactsPerGrain

        for c in first .. first + tileContacts.[tile] - 1 do
            let contact = NativePtr.toByRef (NativePtr.add contactPtr c)
            let push = contact.Slide.W

            if push <> 0.0f then
                // Splat with W = 0: the packed gap and impulse stay out of v.
                let mutable kick = contact.Normal * push + contact.Slide
                kick.W <- 0.0f
                let a = NativePtr.add vPtr contact.A
                let b = NativePtr.add vPtr contact.B
                NativePtr.write a (NativePtr.read a + kick * contact.ShareA)
                NativePtr.write b (NativePtr.read b - kick * contact.ShareB)

    /// One Gauss–Seidel sweep over a tile's contacts. `bias` true solves with
    /// soft push-out; false relaxes the speed that push-out added.
    ///
    /// v and moved always have W = 0, so dot products ignore what a contact
    /// packs into W; anything added to v is multiplied by a W-less splat.
    member private _.SolveTile(tile: int, bias: bool) =
        let maxPush = -Tuning.GrainSeparationSpeed
        let bondGap = 2.0f * radius * Tuning.GrainCohesionGap
        let first = tileStart.[tile] * Tuning.GrainContactsPerGrain
        let inverse = invH
        let rate = biasRate
        let stiff = -0.5f * softMass
        let leak = softImpulse

        for c in first .. first + tileContacts.[tile] - 1 do
            let contact = NativePtr.toByRef (NativePtr.add contactPtr c)
            let a = contact.A
            let b = contact.B
            let normal = contact.Normal
            let slideOld = contact.Slide
            let old = slideOld.W
            let gap = normal.W + Vector4.Dot(NativePtr.get movedPtr a - NativePtr.get movedPtr b, normal)
            let relative = NativePtr.get vPtr a - NativePtr.get vPtr b
            let approach = Vector4.Dot(relative, normal)

            // Not touching, not closing, nothing stored: most candidates.
            if gap < bondGap || old <> 0.0f || approach < -gap * inverse then
                let glue = if gap < bondGap then contact.Glue else 0.0f

                let change =
                    if gap > 0.0f then -0.5f * (approach + gap * inverse)
                    elif bias then stiff * (approach + MathF.Max(rate * gap, maxPush)) - leak * old
                    else -0.5f * approach

                let push = MathF.Max(old + change, -glue)
                // Friction acts on the slide across the normal, which the
                // normal impulse can't change: both fit in one update.
                let mutable wanted = slideOld - (relative - normal * approach) * 0.5f
                wanted.W <- 0.0f
                let limit = contact.Friction * (push + glue)
                let lengthSq = Vector4.Dot(wanted, wanted)

                let slide =
                    if lengthSq > limit * limit then
                        wanted * (limit / MathF.Sqrt lengthSq)
                    else
                        wanted

                let mutable kick = normal * (push - old) + slide - slideOld
                kick.W <- 0.0f
                let mutable packed = slide
                packed.W <- push
                contact.Slide <- packed
                NativePtr.set vPtr a (NativePtr.get vPtr a + kick * contact.ShareA)
                NativePtr.set vPtr b (NativePtr.get vPtr b - kick * contact.ShareB)

    /// Ground contacts of a tile; the biased pass then moves the grains.
    member private _.SolveGroundTile(tile: int, bias: bool) =
        let maxPush = Tuning.GrainSeparationSpeed
        // Terrain isn't made of locked grains: it gets the soil's full friction.
        let groundShare = 1.0f / Tuning.GrainFrictionShare

        for k in tileStart.[tile] .. tileStart.[tile + 1] - 1 do
            let i = order.[k]

            if not frozen.[i] then
                let normal = groundNormal.[i]
                let mutable speed = v.[i]
                let gap = groundGap.[i] + Vector4.Dot(moved.[i], normal)
                let approach = Vector4.Dot(speed, normal)
                let old = groundPush.[i]

                if old <> 0.0f || approach < -gap * invH then
                    let change =
                        if gap > 0.0f then
                            -(approach + gap * invH)
                        elif bias then
                            -softMass * (approach + MathF.Max(biasRate * gap, -maxPush)) - softImpulse * old
                        else
                            -approach

                    let push = MathF.Max(old + change, 0.0f)
                    groundPush.[i] <- push
                    speed <- speed + normal * (push - old)
                    let lateral = speed - normal * Vector4.Dot(speed, normal)
                    let wanted = groundSlide.[i] - lateral

                    let limit =
                        friction.[i] * groundShare * (push + (if push > 0.0f then cohesion.[i] * h else 0.0f))

                    let lengthSq = Vector4.Dot(wanted, wanted)

                    let slide =
                        if lengthSq > limit * limit then
                            wanted * (limit / MathF.Sqrt lengthSq)
                        else
                            wanted

                    speed <- speed + (slide - groundSlide.[i])
                    groundSlide.[i] <- slide

                if bias then
                    let speedSq = Vector4.Dot(speed, speed)

                    if speedSq > Tuning.GrainMaxSpeed * Tuning.GrainMaxSpeed then
                        speed <- speed * (Tuning.GrainMaxSpeed / MathF.Sqrt speedSq)

                    let mutable at = x.[i] + speed * h
                    at.X <- Math.Clamp(at.X, radius, worldX - radius)
                    at.Z <- Math.Clamp(at.Z, radius, worldZ - radius)
                    x.[i] <- at
                    moved.[i] <- at - x0.[i]

                v.[i] <- speed

    /// Store impulses for the next tick's warm start.
    member private _.RememberTile(tile: int) =
        let first = tileStart.[tile] * Tuning.GrainContactsPerGrain

        for c in first .. first + tileContacts.[tile] - 1 do
            let contact = &contacts.[c]

            if contact.Slide.W <> 0.0f then
                let row = rows.[contact.A]
                let other = ids.[contact.B]
                let start = row * memoryPerRow
                let used = int memoryCount.[row]
                let mutable m = 0

                // Only a frozen grain's row can already hold this partner.
                if frozen.[contact.A] then
                    while m < used && memory.[start + m].Other <> other do
                        m <- m + 1
                else
                    m <- used

                if m < memoryPerRow then
                    let entry = &memory.[start + m]
                    entry.Other <- other
                    entry.Push <- contact.Slide.W
                    entry.Slide <- Vector3(contact.Slide.X, contact.Slide.Y, contact.Slide.Z)

                    if m = used then
                        memoryCount.[row] <- byte (used + 1)

    /// Rest is judged over the whole tick.
    member private _.FinishTile(tile: int) =
        let quiet = Tuning.GrainRestSpeed * dtTick
        let mutable restless = 0

        for k in tileStart.[tile] .. tileStart.[tile + 1] - 1 do
            let i = order.[k]

            if (x.[i] - x0.[i]).LengthSquared() < quiet * quiet then
                restTicks.[i] <- restTicks.[i] + 1
            else
                restTicks.[i] <- 0

            if restTicks.[i] < Tuning.GrainRestTicks then
                restless <- restless + 1

        tileMoving.[tile] <- restless

    member private this.RunTile(tile: int) =
        match phase with
        | GrainPhase.Find -> this.FindTile tile
        | GrainPhase.Integrate -> this.IntegrateTile tile
        | GrainPhase.Warm -> this.WarmTile tile
        | GrainPhase.SolvePairs -> this.SolveTile(tile, true)
        | GrainPhase.SolveGround -> this.SolveGroundTile(tile, true)
        | GrainPhase.RelaxPairs -> this.SolveTile(tile, false)
        | GrainPhase.RelaxGround -> this.SolveGroundTile(tile, false)
        | GrainPhase.Forget ->
            for k in tileStart.[tile] .. tileStart.[tile + 1] - 1 do
                let i = order.[k]

                if not frozen.[i] then
                    memoryCount.[rows.[i]] <- 0uy
        | GrainPhase.Remember -> this.RememberTile tile
        | _ -> this.FinishTile tile

    member private this.Work() =
        let mutable k = Interlocked.Increment(&nextTile) - 1

        while k < phaseCount do
            this.RunTile(if isNull phaseTiles then k else phaseTiles.[k])
            k <- Interlocked.Increment(&nextTile) - 1

    member private this.Dispatch(what: GrainPhase, tiles: int[], tileTotal: int) =
        phase <- what
        phaseTiles <- tiles
        phaseCount <- tileTotal
        nextTile <- 0

        // Waking threads costs more than a small heap does.
        if isNull dispatcher || moving < Tuning.GrainParallelThreshold || tileTotal < 4 then
            this.Work()
        else
            dispatcher.DispatchWorkers(worker, min dispatcher.ThreadCount tileTotal)

    /// A phase where tiles touch only their own grains.
    member private this.RunAll(what: GrainPhase) = this.Dispatch(what, null, tileCount)

    /// A phase where tiles reach into their neighbours: one color at a time.
    member private this.RunColored(what: GrainPhase) =
        for color in 0..3 do
            this.Dispatch(what, colorTiles.[color], colorCount.[color])

    /// Grain–steel contacts at the current substep pose. The poses are given;
    /// speeds yield to the grains (see `GrainTool.YieldMass`).
    member private _.SolveTools(tools: GrainTool[], bias: bool) =
        let maxPush = Tuning.GrainSeparationSpeed
        // Steel isn't made of locked grains: full friction, scaled to steel.
        let steelShare = Tuning.GrainSteelFriction / Tuning.GrainFrictionShare

        for c in 0 .. toolContactCount - 1 do
            let contact = &toolContacts.[c]
            let tool = tools.[contact.Tool]
            let i = contact.Grain
            let arm = Vector3(x.[i].X, x.[i].Y, x.[i].Z) - tool.Position
            let normal = Vector3.Transform(contact.LocalNormal, tool.Orientation)
            let gap = Vector3.Dot(arm, normal) - contact.Offset
            let mutable steel = tool.Linear + Vector3.Cross(tool.Angular, arm)

            if contact.LocalBelt <> Vector3.Zero then
                steel <- steel + Vector3.Transform(contact.LocalBelt, tool.Orientation)

            let mutable speed = Vector3(v.[i].X, v.[i].Y, v.[i].Z)
            let approach = Vector3.Dot(speed - steel, normal)
            let old = contact.Push

            if old <> 0.0f || approach < -gap * invH then
                let change =
                    if gap > 0.0f then
                        -(approach + gap * invH)
                    elif bias then
                        -softMass * (approach + MathF.Max(biasRate * gap, -maxPush)) - softImpulse * old
                    else
                        -approach

                let push = MathF.Max(old + change, 0.0f)
                contact.Push <- push
                let normalKick = normal * (push - old)
                let sliding = speed + normalKick - steel
                let lateral = sliding - normal * Vector3.Dot(sliding, normal)
                let wanted = contact.Slide - lateral
                let grip = friction.[i] * steelShare
                let limit = grip * (push + (if push > 0.0f then cohesion.[i] * h else 0.0f))
                let length = wanted.Length()
                let slide = if length > limit then wanted * (limit / length) else wanted
                let kick = normalKick + (slide - contact.Slide)
                contact.Slide <- slide
                speed <- speed + kick
                v.[i] <- Vector4(speed, 0.0f)
                let answer = kick * -(float32 masses.[i])
                tool.Linear <- tool.Linear + answer / tool.YieldMass
                // Radius of gyration: about 0.6 of the bounding radius.
                tool.Angular <-
                    tool.Angular
                    + Vector3.Cross(arm, answer) / (tool.YieldMass * tool.Reach * tool.Reach * 0.36f)

    member private _.WarmTools(tools: GrainTool[]) =
        for c in 0 .. toolContactCount - 1 do
            let contact = &toolContacts.[c]

            if contact.Push <> 0.0f then
                let tool = tools.[contact.Tool]
                let i = contact.Grain
                let kick = Vector3.Transform(contact.LocalNormal, tool.Orientation) * contact.Push + contact.Slide
                v.[i] <- v.[i] + Vector4(kick, 0.0f)
                let answer = kick * -(float32 masses.[i])
                let arm = Vector3(x.[i].X, x.[i].Y, x.[i].Z) - tool.Position
                tool.Linear <- tool.Linear + answer / tool.YieldMass

                tool.Angular <-
                    tool.Angular
                    + Vector3.Cross(arm, answer) / (tool.YieldMass * tool.Reach * tool.Reach * 0.36f)

    /// Newton's third law: what pushed the grains pushed the steel.
    member private _.CollectReactions(tools: GrainTool[]) =
        for c in 0 .. toolContactCount - 1 do
            let contact = &toolContacts.[c]

            if contact.Push <> 0.0f then
                let tool = tools.[contact.Tool]
                let i = contact.Grain
                let kick = Vector3.Transform(contact.LocalNormal, tool.Orientation) * contact.Push + contact.Slide
                let impulse = kick * -(float32 masses.[i])
                tool.Impulse <- tool.Impulse + impulse
                let at = Vector3(x.[i].X, x.[i].Y, x.[i].Z)
                tool.Moment <- tool.Moment + Vector3.Cross(at - tool.EndPosition, impulse)

    /// Advance every grain one tick against the ground, the tools and each
    /// other. `parked` = no tool is moving, which lets the pool fall asleep
    /// once everything is still.
    member this.Step(tools: GrainTool[], toolCount: int, parked: bool, dt: float32) =
        for t in 0 .. toolCount - 1 do
            tools.[t].Impulse <- Vector3.Zero
            tools.[t].Moment <- Vector3.Zero

        if not parked then
            asleep <- false

        if count > 0 then
            Array.Copy(x, x0, count)

        if count > 0 && not asleep then
            let substeps = Tuning.GrainSubsteps
            dtTick <- dt
            h <- dt / float32 substeps
            invH <- 1.0f / h
            stamp <- stamp + 1

            // Whatever a moving tool may touch this tick must be free to move.
            for t in 0 .. toolCount - 1 do
                let tool = tools.[t]

                if tool.Speed dt > Tuning.GrainParkedSpeed then
                    let inverse = Quaternion.Conjugate tool.EndOrientation
                    let near = radius * 6.0f + tool.Speed dt * dt

                    for i in 0 .. count - 1 do
                        if restTicks.[i] > 0 then
                            let offset = Vector3(x.[i].X, x.[i].Y, x.[i].Z) - tool.EndPosition

                            if offset.LengthSquared() < (tool.Reach + near) * (tool.Reach + near) then
                                let local = Vector3.Transform(offset, inverse)

                                for plate in 0 .. tool.PlateCount - 1 do
                                    let outside =
                                        Vector3.Max(
                                            Vector3.Abs(local - tool.Centers.[plate]) - tool.Halves.[plate],
                                            Vector3.Zero
                                        )

                                    if outside.LengthSquared() < near * near then
                                        restTicks.[i] <- min restTicks.[i] (Tuning.GrainFreezeTicks - 1)

            this.BuildTiles()
            Array.Clear(moved, 0, count)
            this.RunAll GrainPhase.Find
            this.FindToolContacts(tools, toolCount)

            // Soft contact constants (Catto's formulation): overlap is pushed
            // out like a heavily damped spring, never as an explosion.
            let omega = MathF.Tau * Tuning.GrainContactHertz
            let a1 = 2.0f * Tuning.GrainContactDamping + h * omega
            let a2 = h * omega * a1
            softImpulse <- 1.0f / (1.0f + a2)
            softMass <- a2 * softImpulse
            biasRate <- omega / a1

            for t in 0 .. toolCount - 1 do
                let tool = tools.[t]
                tool.Linear <- (tool.EndPosition - tool.StartPosition) / dt
                let turn = tool.EndOrientation * Quaternion.Conjugate tool.StartOrientation
                let turn = if turn.W < 0.0f then -turn else turn
                // Small angle: 2·(vector part)/dt.
                tool.Angular <- Vector3(turn.X, turn.Y, turn.Z) * (2.0f / dt)

            for substep in 1..substeps do
                let part = float32 substep / float32 substeps

                for t in 0 .. toolCount - 1 do
                    let tool = tools.[t]
                    tool.Position <- Vector3.Lerp(tool.StartPosition, tool.EndPosition, part)

                    tool.Orientation <-
                        Quaternion.Normalize(Quaternion.Lerp(tool.StartOrientation, tool.EndOrientation, part))

                this.RunAll GrainPhase.Integrate
                this.RunColored GrainPhase.Warm
                this.WarmTools tools
                this.RunColored GrainPhase.SolvePairs
                this.SolveTools(tools, true)
                this.RunAll GrainPhase.SolveGround
                this.RunColored GrainPhase.RelaxPairs
                this.SolveTools(tools, false)
                this.RunAll GrainPhase.RelaxGround
                this.CollectReactions tools

            this.RunAll GrainPhase.Forget
            this.RunColored GrainPhase.Remember

            for c in 0 .. toolContactCount - 1 do
                let contact = &toolContacts.[c]
                platePush.[contact.Slot] <- contact.Push
                plateSlide.[contact.Slot] <- contact.Slide

            this.RunAll GrainPhase.Finish
            let mutable restless = 0

            for t in 0 .. tileCount - 1 do
                restless <- restless + tileMoving.[t]

            // A couple of crumbs rocking against the arm's own servo hum must
            // not keep a parked machine awake.
            if parked && restless * 50 <= count then
                asleep <- true

    /// One tool, or none: the shape tests use.
    member this.Step(tool: GrainTool, hasTool: bool, parked: bool, dt: float32) =
        oneTool.[0] <- tool
        this.Step(oneTool, (if hasTool then 1 else 0), parked, dt)

    /// FNV-1a over grain state, for the determinism gate.
    member _.Hash() =
        let mutable hash = 14695981039346656037UL

        for i in 0 .. count - 1 do
            hash <- (hash ^^^ uint64 (BitConverter.SingleToUInt32Bits x.[i].X)) * 1099511628211UL
            hash <- (hash ^^^ uint64 (BitConverter.SingleToUInt32Bits x.[i].Y)) * 1099511628211UL
            hash <- (hash ^^^ uint64 (BitConverter.SingleToUInt32Bits x.[i].Z)) * 1099511628211UL
            hash <- (hash ^^^ uint64 materials.[i]) * 1099511628211UL

        for m in 0 .. MaterialCount - 1 do
            hash <- (hash ^^^ BitConverter.DoubleToUInt64Bits pending.[m]) * 1099511628211UL

        hash
