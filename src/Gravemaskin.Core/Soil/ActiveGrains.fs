namespace Gravemaskin

open System
open System.Numerics

/// The steel the grains collide with: a rigid set of plates (boxes) sharing
/// one frame. `Machine.FillTool` describes the bucket shell; tests describe a
/// flat blade. Poses are stored for the start and end of the tick, so the
/// solver can sweep the tool through its substeps instead of jumping it.
type GrainTool(maxPlates: int) =
    member val PlateCount = 0 with get, set
    /// Plate centers and half extents in the tool frame (m).
    member val Centers = Array.zeroCreate<Vector3> maxPlates
    member val Halves = Array.zeroCreate<Vector3> maxPlates
    member val StartPosition = Vector3.Zero with get, set
    member val StartOrientation = Quaternion.Identity with get, set
    member val EndPosition = Vector3.Zero with get, set
    member val EndOrientation = Quaternion.Identity with get, set
    /// The space the plates enclose, in the tool frame. Zero = not a bucket.
    member val BowlCenter = Vector3.Zero with get, set
    member val BowlHalf = Vector3.Zero with get, set
    /// How fast the tool really moved over the last tick: a held arm reports
    /// centimetres per second of servo hum while standing still, so this
    /// reads the poses instead (m/s at the tool's outer edge).
    member this.Speed(dt: float32) =
        let turn = this.EndOrientation * Quaternion.Conjugate this.StartOrientation
        let swing = 2.0f * Vector3(turn.X, turn.Y, turn.Z).Length() * this.Reach
        ((this.EndPosition - this.StartPosition).Length() + swing) / dt

    /// Mass the tool yields with while grains push on it (kg). The rigid-body
    /// solver only hears about the grains a tick later; an immovable tool
    /// would build up any force in that tick and then throw the arm back.
    /// Yielding like the real arm caps the exchange at stopping the tool.
    member val YieldMass = 1.0e9f with get, set
    /// Bounding radius about the tool origin (m), plates included.
    member val Reach = 0.0f with get, set

/// One contact between two grains. Impulses are per unit mass (m/s): grains
/// have equal volume and near-equal density, so they are solved as equals.
[<Struct>]
type GrainContact =
    { mutable A: int
      mutable B: int
      /// Center distance minus touching distance at the start of the tick (m).
      mutable Gap: float32
      mutable Friction: float32
      /// Largest tension the bond carries this substep (m/s).
      mutable Glue: float32
      mutable Push: float32
      /// Unit normal from B to A, fixed for the tick.
      mutable Normal: Vector4
      mutable Slide: Vector4 }

/// One contact between a grain and a plate of the tool.
[<Struct>]
type ToolContact =
    { mutable Grain: int
      mutable Plate: int
      /// Contact plane in the tool frame.
      mutable LocalNormal: Vector3
      mutable Offset: float32
      mutable Push: float32
      mutable Slide: Vector3 }

/// Loose soil in contact with steel: a capped pool of colliding grains.
///
/// A velocity-level solver in small substeps with soft contacts and stored
/// impulses (the "TGS soft" scheme of current rigid-body engines), on one
/// thread in a fixed order, so a run is bit-identical. Impulses are carried
/// from tick to tick: that is what lets a pile stand still under Coulomb
/// friction. (A position-based version was tried first; its friction limit is
/// only the overlap of the current iteration, so heaps oozed flat.)
///
/// A grain has a position and NO rotation: contacts resist sliding and
/// rolling is locked outright. That is the rolling-resistance answer to the
/// 2026-11-12 marbles — irregular crumbs interlock, they don't bowl along.
///
/// Every grain carries ledger mass. Loose soil has exactly one owner at any
/// time: a terrain cell, a flying packet, a grain, the payload, pending spill
/// or an unbanked residual.
type ActiveGrainPool(state: SoilState) =
    let capacity = Tuning.GrainCapacity
    let config = state.Config
    let worldX = float32 config.CellsX * config.CellSize
    let worldZ = float32 config.CellsZ * config.CellSize

    let ids = Array.zeroCreate<int> capacity
    let x = Array.zeroCreate<Vector4> capacity
    // Position at the start of the tick: contact gaps are measured from it
    // and the shell interpolates from it.
    let x0 = Array.zeroCreate<Vector4> capacity
    let v = Array.zeroCreate<Vector4> capacity
    let masses = Array.zeroCreate<float> capacity
    let friction = Array.zeroCreate<float32> capacity
    // Cohesive pull per contact as an acceleration (m/s²).
    let cohesion = Array.zeroCreate<float32> capacity
    let materials = Array.zeroCreate<byte> capacity
    let restTicks = Array.zeroCreate<int> capacity
    let mutable count = 0
    let mutable nextId = 1
    let mutable radius = Tuning.GrainRadius
    let mutable asleep = false

    // Ground contact per grain: a plane, refreshed once per tick.
    let groundNormal = Array.zeroCreate<Vector4> capacity
    let groundGap = Array.zeroCreate<float32> capacity
    let groundPush = Array.zeroCreate<float32> capacity
    let groundSlide = Array.zeroCreate<Vector4> capacity

    // Mass per material waiting to make up a whole grain (kg).
    let pending = Array.zeroCreate<float> MaterialCount
    let mutable pendingAt = Vector3.Zero

    // Neighbour grid: counting sort into a hashed table.
    let tableSize = 8192
    let cellStart = Array.zeroCreate<int> (tableSize + 1)
    let cellOf = Array.zeroCreate<int> capacity
    let gx = Array.zeroCreate<int> capacity
    let gy = Array.zeroCreate<int> capacity
    let gz = Array.zeroCreate<int> capacity
    let sorted = Array.zeroCreate<int> capacity
    let contacts = Array.zeroCreate<GrainContact> (capacity * Tuning.GrainContactsPerGrain)
    let mutable contactCount = 0

    // Last tick's impulses by grain-id pair (open addressing, stamped).
    let memorySize = 1 <<< 17
    let memoryKey = Array.zeroCreate<int64> memorySize
    let memoryStamp = Array.zeroCreate<int> memorySize
    let memoryPush = Array.zeroCreate<float32> memorySize
    let memorySlide = Array.zeroCreate<Vector4> memorySize
    let mutable memoryTick = 1

    let toolContacts = Array.zeroCreate<ToolContact> 4096
    let mutable toolContactCount = 0
    // Last tick's tool impulses by grain and plate.
    let plateSlots = 6
    let platePush = Array.zeroCreate<float32> (capacity * plateSlots)
    let plateSlide = Array.zeroCreate<Vector3> (capacity * plateSlots)

    // Surface corner heights, filled on demand and stamped per tick. Same
    // corner averaging as the collision and render meshes, so grains rest on
    // the ground you see.
    let corners = Array.zeroCreate<float32> ((config.CellsX + 1) * (config.CellsZ + 1))
    let cornerStamp = Array.zeroCreate<int> corners.Length
    let mutable stamp = 1

    let mutable toolImpulse = Vector3.Zero
    let mutable toolMoment = Vector3.Zero
    // The tool's velocity as the grains see it this tick.
    let mutable toolLinear = Vector3.Zero
    let mutable toolAngular = Vector3.Zero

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

    let hashCell (cx: int) (cy: int) (cz: int) =
        ((cx * 73856093) ^^^ (cy * 19349663) ^^^ (cz * 83492791)) &&& (tableSize - 1)

    let memorySlot (key: int64) =
        int (uint64 (key * 0x9E3779B97F4A7C15L) >>> 47)

    let looseDensity (materialIndex: int) =
        float (Volume.looseDensity (Tuning.soil (Volume.materialOfByte (byte materialIndex))) / 1.0f<kg/m^3>)

    let grainMass (materialIndex: int) =
        let solid = 4.0 / 3.0 * Math.PI * float radius * float radius * float radius
        solid / float Tuning.GrainPacking * looseDensity materialIndex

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
    /// True while everything is at rest and the tool is parked: the solver is
    /// skipped and the machine may sleep.
    member _.Asleep = asleep
    /// Impulse the grains put on the tool last tick (N·s), and its moment
    /// about the tool's end-of-tick origin.
    member _.ToolImpulse = toolImpulse
    member _.ToolMoment = toolMoment

    member _.ContactCount = contactCount

    /// Mass of one whole grain of a material (kg).
    member _.GrainMass(materialIndex: int) = grainMass materialIndex

    /// Grain size follows the machine. Only legal while the pool is empty.
    member _.SetRadius(value: float32) =
        if count > 0 then
            invalidOp "bank the grains before changing their size"

        radius <- value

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
            groundPush.[i] <- 0.0f
            groundSlide.[i] <- Vector4.Zero

            for slot in 0 .. plateSlots - 1 do
                platePush.[i * plateSlots + slot] <- 0.0f
                plateSlide.[i * plateSlots + slot] <- Vector3.Zero

            let props = Tuning.soil (Volume.materialOfByte (byte materialIndex))
            friction.[i] <- MathF.Tan props.FrictionAngle * Tuning.GrainFrictionShare

            // Cohesion (Pa) over a grain's cross-section, as an acceleration
            // on a typical grain.
            let pull =
                Moisture.effectiveCohesion props moisture
                * 1000.0f
                * Tuning.GrainCohesionShare
                * MathF.PI
                * radius
                * radius

            cohesion.[i] <- pull / float32 (grainMass materialIndex)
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
            groundPush.[i] <- groundPush.[last]
            groundSlide.[i] <- groundSlide.[last]

            for slot in 0 .. plateSlots - 1 do
                platePush.[i * plateSlots + slot] <- platePush.[last * plateSlots + slot]
                plateSlide.[i * plateSlots + slot] <- plateSlide.[last * plateSlots + slot]

    /// Return queued sub-grain mass to the terrain.
    member _.BankPending() =
        for m in 0 .. MaterialCount - 1 do
            if pending.[m] > 0.0 then
                Soil.deposit state pendingAt pending.[m] (Volume.materialOfByte (byte m))
                pending.[m] <- 0.0

    /// Return every grain to the terrain where it lies (saves, rig swaps).
    member this.BankAll() =
        for i in 0 .. count - 1 do
            ClumpPool.Land(state, x.[i].X, x.[i].Z, masses.[i], Volume.materialOfByte materials.[i])

        count <- 0
        this.BankPending()
        stamp <- stamp + 1

    /// Hand grains that have come to rest away from the tool back to the
    /// terrain. `keepRadius` is wider than the activation margin, so soil at
    /// the edge of the zone doesn't flicker between the two.
    member this.Settle(tool: GrainTool, keepRadius: float32) =
        let keepSq = keepRadius * keepRadius
        let mutable i = 0
        let mutable landed = 0

        while i < count do
            let dx = x.[i].X - tool.EndPosition.X
            let dz = x.[i].Z - tool.EndPosition.Z
            let away = dx * dx + dz * dz > keepSq

            if away && restTicks.[i] >= Tuning.GrainRestTicks then
                ClumpPool.Land(state, x.[i].X, x.[i].Z, masses.[i], Volume.materialOfByte materials.[i])
                this.RemoveAt i
                landed <- landed + 1
            else
                i <- i + 1

        if landed > 0 then
            stamp <- stamp + 1

        if count = 0 then
            this.BankPending()

        landed

    /// Collect grain–grain contacts and pick up last tick's impulses.
    member private _.FindContacts(h: float32) =
        // Contacts can form within the tick, so pairs reach a little further
        // than touching.
        let touch = 2.0f * radius
        let reach = touch + radius * Tuning.GrainContactMargin
        let reachSq = reach * reach
        let inv = 1.0f / reach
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

        // Running totals, then fill backwards: cellStart ends up as each
        // bucket's first slot, and buckets keep ascending index order.
        let mutable running = 0

        for c in 0 .. tableSize - 1 do
            running <- running + cellStart.[c]
            cellStart.[c] <- running

        cellStart.[tableSize] <- running

        for i in count - 1 .. -1 .. 0 do
            let cell = cellOf.[i]
            let slot = cellStart.[cell] - 1
            cellStart.[cell] <- slot
            sorted.[slot] <- i

        contactCount <- 0
        let limit = contacts.Length

        for s in 0 .. count - 1 do
            let i = sorted.[s]
            let cx = gx.[i]
            let cy = gy.[i]
            let cz = gz.[i]
            let at = x.[i]

            // Own cell plus 13 forward neighbours: each pair is found once.
            for n in 13..26 do
                let nx = cx + n % 3 - 1
                let ny = cy + n / 9 - 1
                let nz = cz + (n / 3) % 3 - 1
                let cell = hashCell nx ny nz
                let mutable k = cellStart.[cell]
                let stop = cellStart.[cell + 1]

                while k < stop do
                    let j = sorted.[k]
                    k <- k + 1
                    let offset = at - x.[j]
                    let distSq = Vector4.Dot(offset, offset)

                    if
                        distSq < reachSq
                        && distSq > 1.0e-12f
                        && gx.[j] = nx
                        && gy.[j] = ny
                        && gz.[j] = nz
                        && (n > 13 || j > i)
                        && contactCount < limit
                    then
                        // The older grain is always A, so stored impulses
                        // keep their sign from tick to tick.
                        let older = ids.[i] < ids.[j]
                        let a = if older then i else j
                        let b = if older then j else i
                        let dist = MathF.Sqrt distSq
                        let contact = &contacts.[contactCount]
                        contactCount <- contactCount + 1
                        contact.A <- a
                        contact.B <- b
                        contact.Gap <- dist - touch
                        contact.Friction <- 0.5f * (friction.[i] + friction.[j])
                        contact.Glue <- 0.5f * (cohesion.[i] + cohesion.[j]) * h
                        let normal = (if older then offset else -offset) * (1.0f / dist)
                        contact.Normal <- normal
                        contact.Push <- 0.0f
                        contact.Slide <- Vector4.Zero

                        let key = (int64 ids.[a] <<< 32) ||| int64 ids.[b]
                        let mutable slot = memorySlot key

                        while memoryStamp.[slot] = memoryTick && memoryKey.[slot] <> key do
                            slot <- (slot + 1) &&& (memorySize - 1)

                        if memoryStamp.[slot] = memoryTick then
                            contact.Push <- memoryPush.[slot]
                            let slide = memorySlide.[slot]
                            contact.Slide <- slide - normal * Vector4.Dot(slide, normal)

    /// Store impulses for the next tick's warm start.
    member private _.Remember() =
        memoryTick <- memoryTick + 1

        for c in 0 .. contactCount - 1 do
            let contact = &contacts.[c]

            if contact.Push <> 0.0f then
                let key = (int64 ids.[contact.A] <<< 32) ||| int64 ids.[contact.B]
                let mutable slot = memorySlot key

                while memoryStamp.[slot] = memoryTick do
                    slot <- (slot + 1) &&& (memorySize - 1)

                memoryStamp.[slot] <- memoryTick
                memoryKey.[slot] <- key
                memoryPush.[slot] <- contact.Push
                memorySlide.[slot] <- contact.Slide

    member private this.FindGround() =
        let probe = config.CellSize * 0.25f

        for i in 0 .. count - 1 do
            let at = x.[i]
            let ground = this.GroundHeight(at.X, at.Z)

            if at.Y - ground < radius * 6.0f then
                let gradX = (this.GroundHeight(at.X + probe, at.Z) - this.GroundHeight(at.X - probe, at.Z)) / (2.0f * probe)
                let gradZ = (this.GroundHeight(at.X, at.Z + probe) - this.GroundHeight(at.X, at.Z - probe)) / (2.0f * probe)
                let up = 1.0f / MathF.Sqrt(1.0f + gradX * gradX + gradZ * gradZ)
                let normal = Vector4(-gradX * up, up, -gradZ * up, 0.0f)
                groundNormal.[i] <- normal
                groundGap.[i] <- (at.Y - ground) * up - radius
                let slide = groundSlide.[i]
                groundSlide.[i] <- slide - normal * Vector4.Dot(slide, normal)
            else
                groundNormal.[i] <- Vector4.UnitY
                groundGap.[i] <- at.Y - ground - radius
                groundPush.[i] <- 0.0f
                groundSlide.[i] <- Vector4.Zero

    /// Contacts between grains and the tool's plates, as planes in the tool
    /// frame. Grains the steel could reach this tick are included early.
    member private _.FindToolContacts(tool: GrainTool) =
        toolContactCount <- 0
        let travel = (tool.EndPosition - tool.StartPosition).Length()
        let margin = radius + travel + radius * Tuning.GrainContactMargin
        let reach = tool.Reach + margin
        let reachSq = reach * reach
        let inverse = Quaternion.Conjugate tool.StartOrientation

        for i in 0 .. count - 1 do
            let at = Vector3(x.[i].X, x.[i].Y, x.[i].Z)
            let toTool = at - tool.StartPosition

            if toTool.LengthSquared() < reachSq then
                let local = Vector3.Transform(toTool, inverse)

                for plate in 0 .. tool.PlateCount - 1 do
                    let half = tool.Halves.[plate]
                    let q = local - tool.Centers.[plate]
                    let closest = Vector3.Clamp(q, -half, half)
                    let offset = q - closest
                    let distSq = offset.LengthSquared()
                    let memory = i * plateSlots + plate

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
                        contact.Plate <- plate
                        contact.LocalNormal <- normal
                        contact.Offset <- Vector3.Dot(surface + tool.Centers.[plate], normal) + radius
                        contact.Push <- platePush.[memory]
                        contact.Slide <- plateSlide.[memory]
                    else
                        platePush.[memory] <- 0.0f
                        plateSlide.[memory] <- Vector3.Zero

    /// One Gauss–Seidel sweep over grain–grain contacts. `bias` true solves
    /// with soft push-out; false relaxes the speed that push-out added.
    member private _.SolvePairs(invH: float32, biasRate: float32, softMass: float32, softImpulse: float32, bias: bool) =
        let maxPush = Tuning.GrainSeparationSpeed
        let bondGap = 2.0f * radius * Tuning.GrainCohesionGap

        for c in 0 .. contactCount - 1 do
            let contact = &contacts.[c]
            let a = contact.A
            let b = contact.B
            let normal = contact.Normal
            let mutable va = v.[a]
            let mutable vb = v.[b]
            // x − x0 is how far each grain has moved since the gap was measured.
            let gap = contact.Gap + Vector4.Dot((x.[a] - x0.[a]) - (x.[b] - x0.[b]), normal)
            let relative = va - vb
            let approach = Vector4.Dot(relative, normal)

            // Not touching, not closing, nothing stored: most candidates.
            if gap < bondGap || contact.Push <> 0.0f || approach < -gap * invH then
                let glue = if gap < bondGap then contact.Glue else 0.0f
                let old = contact.Push

                let change =
                    if gap > 0.0f then
                        -0.5f * (approach + gap * invH)
                    elif bias then
                        -0.5f * softMass * (approach + MathF.Max(biasRate * gap, -maxPush)) - softImpulse * old
                    else
                        -0.5f * approach

                let push = MathF.Max(old + change, -glue)
                contact.Push <- push
                let kick = normal * (push - old)
                va <- va + kick
                vb <- vb - kick

                let sliding = va - vb
                let lateral = sliding - normal * Vector4.Dot(sliding, normal)
                let wanted = contact.Slide - lateral * 0.5f
                let limit = contact.Friction * (push + glue)
                let lengthSq = Vector4.Dot(wanted, wanted)

                let slide =
                    if lengthSq > limit * limit then
                        wanted * (limit / MathF.Sqrt lengthSq)
                    else
                        wanted

                let drag = slide - contact.Slide
                contact.Slide <- slide
                v.[a] <- va + drag
                v.[b] <- vb - drag

    member private _.SolveGround(h: float32, invH: float32, biasRate: float32, softMass: float32, softImpulse: float32, bias: bool) =
        let maxPush = Tuning.GrainSeparationSpeed
        let groundShare = 1.0f / Tuning.GrainFrictionShare

        for i in 0 .. count - 1 do
            let normal = groundNormal.[i]
            let mutable speed = v.[i]
            let gap = groundGap.[i] + Vector4.Dot(x.[i] - x0.[i], normal)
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
                let limit = friction.[i] * groundShare * (push + (if push > 0.0f then cohesion.[i] * h else 0.0f))
                let lengthSq = Vector4.Dot(wanted, wanted)

                let slide =
                    if lengthSq > limit * limit then
                        wanted * (limit / MathF.Sqrt lengthSq)
                    else
                        wanted

                v.[i] <- speed + (slide - groundSlide.[i])
                groundSlide.[i] <- slide

    /// Grain–steel contacts at one substep pose. The pose is given; the speed
    /// yields to the grains (see `GrainTool.YieldMass`). What the steel felt
    /// is `ToolImpulse`, applied to the bucket by the caller.
    member private _.SolveTool
        (
            position: Vector3,
            orientation: Quaternion,
            yieldMass: float32,
            yieldInertia: float32,
            h: float32,
            invH: float32,
            biasRate: float32,
            softMass: float32,
            softImpulse: float32,
            bias: bool
        ) =
        let maxPush = Tuning.GrainSeparationSpeed
        let inverse = Quaternion.Conjugate orientation
        // Steel and terrain aren't made of locked grains: they get the soil's
        // full friction, scaled to steel.
        let steelShare = Tuning.GrainSteelFriction / Tuning.GrainFrictionShare

        for c in 0 .. toolContactCount - 1 do
            let contact = &toolContacts.[c]
            let i = contact.Grain
            let arm = Vector3(x.[i].X, x.[i].Y, x.[i].Z) - position
            let gap = Vector3.Dot(Vector3.Transform(arm, inverse), contact.LocalNormal) - contact.Offset
            let normal = Vector3.Transform(contact.LocalNormal, orientation)
            let steel = toolLinear + Vector3.Cross(toolAngular, arm)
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
                speed <- speed + normal * (push - old)
                let sliding = speed - steel
                let lateral = sliding - normal * Vector3.Dot(sliding, normal)
                let wanted = contact.Slide - lateral
                let grip = friction.[i] * steelShare
                let limit = grip * (push + (if push > 0.0f then cohesion.[i] * h else 0.0f))
                let length = wanted.Length()
                let slide = if length > limit then wanted * (limit / length) else wanted
                let kick = normal * (push - old) + (slide - contact.Slide)
                contact.Slide <- slide
                v.[i] <- Vector4(speed + (kick - normal * (push - old)), 0.0f)
                let answer = kick * -(float32 masses.[i])
                toolLinear <- toolLinear + answer / yieldMass
                toolAngular <- toolAngular + Vector3.Cross(arm, answer) / yieldInertia

    /// Advance every grain one tick against the ground, the tool and each
    /// other. `hasTool` false = no steel in the world. `toolParked` lets the
    /// pool fall asleep once everything is still.
    member this.Step(tool: GrainTool, hasTool: bool, toolParked: bool, dt: float32) =
        toolImpulse <- Vector3.Zero
        toolMoment <- Vector3.Zero

        if not toolParked then
            asleep <- false

        if count > 0 then
            Array.Copy(x, x0, count)

        if count > 0 && not asleep then
            let substeps = Tuning.GrainSubsteps
            let h = dt / float32 substeps
            let invH = 1.0f / h
            stamp <- stamp + 1
            this.FindContacts h
            this.FindGround()
            toolContactCount <- 0

            if hasTool then
                this.FindToolContacts tool

            // Soft contact constants (Catto's formulation): overlap is pushed
            // out like a heavily damped spring, never as an explosion.
            let omega = MathF.Tau * Tuning.GrainContactHertz
            let a1 = 2.0f * Tuning.GrainContactDamping + h * omega
            let a2 = h * omega * a1
            let softImpulse = 1.0f / (1.0f + a2)
            let softMass = a2 * softImpulse
            let biasRate = omega / a1

            toolLinear <- (tool.EndPosition - tool.StartPosition) / dt

            toolAngular <-
                let turn = tool.EndOrientation * Quaternion.Conjugate tool.StartOrientation
                let turn = if turn.W < 0.0f then -turn else turn
                // Small angle: 2·(vector part)/dt.
                Vector3(turn.X, turn.Y, turn.Z) * (2.0f / dt)

            let gravity = Vector4(0.0f, -9.81f * h, 0.0f, 0.0f)
            let yieldMass = tool.YieldMass
            // Radius of gyration: about 0.6 of the bounding radius.
            let yieldInertia = yieldMass * tool.Reach * tool.Reach * 0.36f

            for substep in 1..substeps do
                let t = float32 substep / float32 substeps
                let position = Vector3.Lerp(tool.StartPosition, tool.EndPosition, t)

                let orientation =
                    Quaternion.Normalize(Quaternion.Lerp(tool.StartOrientation, tool.EndOrientation, t))

                // Gravity plus last substep's impulses.
                for i in 0 .. count - 1 do
                    v.[i] <- v.[i] + gravity + groundNormal.[i] * groundPush.[i] + groundSlide.[i]

                for c in 0 .. contactCount - 1 do
                    let contact = &contacts.[c]

                    if contact.Push <> 0.0f then
                        let kick = contact.Normal * contact.Push + contact.Slide
                        v.[contact.A] <- v.[contact.A] + kick
                        v.[contact.B] <- v.[contact.B] - kick

                for c in 0 .. toolContactCount - 1 do
                    let contact = &toolContacts.[c]

                    if contact.Push <> 0.0f then
                        let kick = Vector3.Transform(contact.LocalNormal, orientation) * contact.Push + contact.Slide
                        v.[contact.Grain] <- v.[contact.Grain] + Vector4(kick, 0.0f)
                        let answer = kick * -(float32 masses.[contact.Grain])
                        let arm = Vector3(x.[contact.Grain].X, x.[contact.Grain].Y, x.[contact.Grain].Z) - position
                        toolLinear <- toolLinear + answer / yieldMass
                        toolAngular <- toolAngular + Vector3.Cross(arm, answer) / yieldInertia

                this.SolvePairs(invH, biasRate, softMass, softImpulse, true)
                this.SolveTool(position, orientation, yieldMass, yieldInertia, h, invH, biasRate, softMass, softImpulse, true)
                this.SolveGround(h, invH, biasRate, softMass, softImpulse, true)

                for i in 0 .. count - 1 do
                    let mutable speed = v.[i]
                    let speedSq = Vector4.Dot(speed, speed)

                    if speedSq > Tuning.GrainMaxSpeed * Tuning.GrainMaxSpeed then
                        speed <- speed * (Tuning.GrainMaxSpeed / MathF.Sqrt speedSq)
                        v.[i] <- speed

                    let mutable at = x.[i] + speed * h
                    at.X <- Math.Clamp(at.X, radius, worldX - radius)
                    at.Z <- Math.Clamp(at.Z, radius, worldZ - radius)
                    x.[i] <- at

                this.SolvePairs(invH, 0.0f, 1.0f, 0.0f, false)
                this.SolveTool(position, orientation, yieldMass, yieldInertia, h, invH, 0.0f, 1.0f, 0.0f, false)
                this.SolveGround(h, invH, 0.0f, 1.0f, 0.0f, false)

                // Newton's third law: what pushed the grain pushed the steel.
                for c in 0 .. toolContactCount - 1 do
                    let contact = &toolContacts.[c]

                    if contact.Push <> 0.0f then
                        let i = contact.Grain
                        let kick = Vector3.Transform(contact.LocalNormal, orientation) * contact.Push + contact.Slide
                        let impulse = kick * -(float32 masses.[i])
                        toolImpulse <- toolImpulse + impulse
                        let at = Vector3(x.[i].X, x.[i].Y, x.[i].Z)
                        toolMoment <- toolMoment + Vector3.Cross(at - tool.EndPosition, impulse)

            this.Remember()

            for c in 0 .. toolContactCount - 1 do
                let contact = &toolContacts.[c]
                let memory = contact.Grain * plateSlots + contact.Plate
                platePush.[memory] <- contact.Push
                plateSlide.[memory] <- contact.Slide

            // Rest is judged over the whole tick.
            let quiet = Tuning.GrainRestSpeed * dt
            let mutable moving = 0

            for i in 0 .. count - 1 do
                if (x.[i] - x0.[i]).LengthSquared() < quiet * quiet then
                    restTicks.[i] <- restTicks.[i] + 1
                else
                    restTicks.[i] <- 0

                if restTicks.[i] < Tuning.GrainRestTicks then
                    moving <- moving + 1

            // A couple of crumbs rocking against the arm's own servo hum must
            // not keep a parked machine awake.
            if toolParked && moving * 50 <= count then
                asleep <- true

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
