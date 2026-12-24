namespace Gravemaskin

open System
open System.Numerics

/// The mutable world (bloom precedent). The house invariant is headless
/// determinism behind Step(InputFrame), not immutability: BEPU is pool-based
/// and soil is flat arrays.
type SoilSetup =
    | FlatSoil of SoilConfig * SoilMaterial * float32
    | TerrainSoil of SoilConfig * int * float32 * float32
    | PrebuiltSoil of SoilState

type World(seed: uint64, threadCount: int, soil: SoilSetup option) =
    let physics = new Physics(threadCount)
    let mutable rng = Rng.create seed
    let mutable tick = 0L
    // Pooled event buffer: cleared at the start of each Step, valid until the
    // next Step. Never allocated per tick (the zero-alloc gate depends on it).
    let events = ResizeArray<GameEvent>(64)
    // Carve scratch (per-material kg) — reused every carve, never allocated.
    let carveScratch = Array.zeroCreate<float> MaterialCount

    let soilState =
        match soil with
        | Some(FlatSoil(config, mat, groundHeight)) -> Some(Soil.create config mat groundHeight)
        | Some(TerrainSoil(config, terrainSeed, baseHeight, relief)) ->
            Some(Soil.createTerrain config terrainSeed baseHeight relief)
        | Some(PrebuiltSoil state) -> Some state
        | None ->
            // No soil volume: a plain rigid slab so physics tests have ground.
            Bepu.addStaticBox physics.Simulation (Vector3(0.0f, -0.5f, 0.0f)) (Vector3(200.0f, 1.0f, 200.0f))
            |> ignore

            None

    let clumps = ClumpPool()
    let mutable machine: Machine option = None
    // Low-passed FEE resistance (force never pops across cell boundaries).
    let mutable feeForce = Vector3.Zero
    // Wall-failure scratch (allocation-free after warmup).
    let wallFailures = ResizeArray<WallFailure>(16)
    // Loose soil touching the bucket (issue #1). Created on first use; None
    // means the packet model alone, exactly as before.
    let mutable grains: ActiveGrainPool option = None
    // The machine's steel, as `Machine.FillTools` lays it out; 0 = bucket.
    // Grains get their own workers: unlike BEPU's, their result does not depend
    // on how many there are, so they may use whatever the computer has.
    let grainThreads =
        lazy (new BepuUtilities.ThreadDispatcher(Math.Clamp(Environment.ProcessorCount, 1, 8)))

    let grainTools = Array.init 4 (fun _ -> GrainTool(6))
    let grainTool = grainTools.[0]
    // Low-passed reaction of the grains on each tool, and its moment.
    let grainForces = Array.zeroCreate<Vector3> 4
    let grainMoments = Array.zeroCreate<Vector3> 4
    // Places whose resting grains stay grains (see ActiveGrainPool.Settle).
    let grainKeep = Array.zeroCreate<Vector3> 5
    // Columns lifted by the current activation pass.
    let liftedColumns = Array.zeroCreate<int> 512
    let liftedSlices = Array.zeroCreate<float32> 512
    let liftedMass = Array.zeroCreate<float> (512 * MaterialCount)
    // Buried rocks: kinematic while buried, dynamic once exposed.
    let rockHandles = ResizeArray<BepuPhysics.BodyHandle>(64)
    let rockRadii = ResizeArray<float32>(64)
    let rockExposed = ResizeArray<bool>(64)
    let mutable rockStruckCooldown = 0
    // Rotating column cursor for the budgeted moisture pass.
    let mutable moistureCursor = 0
    // Cut soil the bucket didn't capture, waiting to leave the blade as a
    // shovelful clump (kg per material). Mass in flight: counted by the
    // conservation check alongside clumps and the payload.
    let spillPending = Array.zeroCreate<float> MaterialCount
    let mutable spillPosition = Vector3.Zero
    // Where the spill is thrown (blade motion) and how wide (lip half-span).
    let mutable spillVelocity = Vector3.Zero
    let mutable spillSpread = Vector3.Zero
    // Dig observables for the experiment harness (no effect on behaviour).
    let mutable lastCutDepth = 0.0f
    let mutable lastCutAvailable = 0.0f
    let mutable lastCutGate = 0.0f
    let mutable lastCutSurcharge = 0.0f
    // Hard ceiling on the applied soil reaction this tick. The smoothing must
    // not let the force exceed what the cylinders can deliver, or the soil
    // would push the machine harder than the machine pushes the soil.
    let mutable cutForceCap = infinityf
    let mutable lastSoilSample = struct (0uy, 0uy, 0uy)
    // Scenery: trees are static trunks; the shell draws them at ground level.
    let treePositions = ResizeArray<Vector3>(96)
    let treeHeights = ResizeArray<float32>(96)

    let surfaceHeight (x: float32) (z: float32) =
        match soilState with
        | Some state -> Soil.surfaceHeight state x z
        | None -> 0.0f

    // Bound ONCE: passing the let-bound function directly to Machine.Step
    // materialized a fresh closure every tick (24 B/tick — review finding).
    let surfaceHeightF: float32 -> float32 -> float32 = surfaceHeight

    do
        // Initial collision build: every tile, synchronously, before tick 0.
        match soilState with
        | Some state ->
            for tile in 0 .. state.TilesX * state.TilesZ - 1 do
                physics.SwapTileMesh(state, tile)

            Array.fill state.DirtyMesh 0 state.DirtyMesh.Length false

            // World boundary: the soil mesh simply ends at the map edge, and
            // a machine driven over it fell forever. Four tall static walls
            // just outside the volume keep machines, rocks and clumps in.
            let worldX = float32 state.Config.CellsX * state.Config.CellSize
            let worldZ = float32 state.Config.CellsZ * state.Config.CellSize
            let wall (center: Vector3) (size: Vector3) =
                Bepu.addStaticBox physics.Simulation center size |> ignore

            wall (Vector3(-2.0f, 20.0f, worldZ * 0.5f)) (Vector3(4.0f, 60.0f, worldZ + 8.0f))
            wall (Vector3(worldX + 2.0f, 20.0f, worldZ * 0.5f)) (Vector3(4.0f, 60.0f, worldZ + 8.0f))
            wall (Vector3(worldX * 0.5f, 20.0f, -2.0f)) (Vector3(worldX + 8.0f, 60.0f, 4.0f))
            wall (Vector3(worldX * 0.5f, 20.0f, worldZ + 2.0f)) (Vector3(worldX + 8.0f, 60.0f, 4.0f))
        | None -> ()

    /// Collision-mesh swaps allowed per tick once running. Each swap builds
    /// a fresh BVH for a 2048-triangle tile (~ms); one per tick keeps p99
    /// inside budget while a dig trail still refreshes within a few ticks.
    /// ponytail: swap-cost ceiling — if refresh latency ever bites, go to
    /// 16³ tiles or Tree.RefitAndRefine for height-only changes.
    static member val MeshSwapBudget = 1 with get

    member _.Physics = physics
    member _.Tick = tick
    member _.SoilState = soilState
    member _.Clumps = clumps
    member _.Machine = machine

    /// Spawn the excavator with its tracks resting at the surface under
    /// `position` (XZ).
    member this.SpawnMachine(position: Vector3) = this.SpawnMachineRig(Tuning.u17Rig, position)

    /// Swap the machine for another rig at the same spot and heading. The
    /// payload is deposited on the ground first so the ledger stays exact.
    member this.SwapMachine(rig: MachineRig) =
        match machine with
        | Some m ->
            let position = physics.Simulation.Bodies.[m.Chassis].Pose.Position
            let yaw = m.Yaw
            grains |> Option.iter (fun pool -> pool.BankAll())

            match soilState with
            | Some state ->
                for i in 0 .. MaterialCount - 1 do
                    if m.BucketLoad.[i] > 0.0 then
                        Soil.deposit state m.BucketTipPosition m.BucketLoad.[i] (Volume.materialOfByte (byte i))
                        m.BucketLoad.[i] <- 0.0
            | None -> ()

            m.Despawn()
            machine <- None
            this.SpawnMachineRig(rig, Vector3(position.X, 0.0f, position.Z), yaw)
        | None -> this.SpawnMachineRig(rig, Vector3(32.0f, 0.0f, 32.0f))

    member this.SpawnMachineRig(rig: MachineRig, position: Vector3) =
        this.SpawnMachineRig(rig, position, 0.0f)

    /// Spawn a rig at `position` (XZ) heading `yaw` radians about +Y.
    member this.SpawnMachineRig(rig: MachineRig, position: Vector3, yaw: float32) =
        let ground = surfaceHeight position.X position.Z
        let spawned = Machine(physics, rig, Vector3(position.X, ground + 0.01f, position.Z), yaw)
        machine <- Some spawned
        this.FitGrains()
        spawned

    /// Size the grains and their tool to the current rig.
    member private _.FitGrains() =
        match grains, machine with
        | Some pool, Some m ->
            pool.BankAll()
            pool.SetRadius(Tuning.GrainRadius * m.Rig.Scale)
            m.FillTools grainTools
        | _ -> ()

        Array.Clear grainForces
        Array.Clear grainMoments

    /// Loose soil at the bucket as colliding grains (true) or as ballistic
    /// packets only (false). Switching off banks every live grain.
    member this.GrainsEnabled
        with get () = grains.IsSome
        and set (enabled: bool) =
            match enabled, grains, soilState with
            | true, None, Some state ->
                grains <- Some(ActiveGrainPool(state, grainThreads.Value))
                this.FitGrains()
            | false, Some pool, _ ->
                pool.BankAll()
                grains <- None
                Array.Clear grainForces
                Array.Clear grainMoments
            | _ -> ()

    /// The live grain pool, when enabled.
    member _.Grains = grains

    /// Force the grains currently put on the bucket (N), as applied.
    member _.GrainForce = grainForces.[0]

    /// The same for any tool: 0 bucket, 1 undercarriage, 2 boom, 3 stick.
    member _.GrainForceOn(tool: int) = grainForces.[tool]

    /// Cut soil waiting on the blade (kg per material) — mass in flight.
    member _.SpillPending = spillPending

    /// Depth of the last cut below the local bench (m); 0 when not cutting.
    member _.CutDepth = lastCutDepth

    /// Share of the last bite the machine had the cutting force to shear
    /// (0..1). 1 means the cut was not force-limited; < 1 means the cylinders
    /// are against relief on soil.
    member _.CutGate = lastCutGate

    /// Cutting force the implement cylinders could deliver at the last cut (N).
    member _.CutAvailable = lastCutAvailable

    /// Weight of the loose spoil ahead of the lip at the last cut, per metre
    /// of blade width (N/m) — the FEE surcharge term.
    member _.CutSurcharge = lastCutSurcharge

    /// Events raised by the most recent Step; consume before stepping again.
    member _.Events: ResizeArray<GameEvent> = events

    /// Carve a sphere from the soil and spawn the removed mass as loose
    /// clumps above the cut (cap overflow deposits straight back instead).
    member _.CarveSphere(center: Vector3, radius: float32) =
        match soilState with
        | None -> 0.0
        | Some state ->
            let total = Soil.carveSphere state center radius carveScratch

            if total > 0.0 then
                events.Add DigStarted

                // Split each material's mass into clump-sized pieces.
                for materialIndex in 0 .. carveScratch.Length - 1 do
                    let mutable remaining = carveScratch.[materialIndex]

                    if remaining > 0.0 then
                        let material = Volume.materialOfByte (byte materialIndex)
                        let clumpMass = Tuning.SpillClumpKg

                        while remaining > 0.0 do
                            let mass = min remaining clumpMass
                            remaining <- remaining - mass

                            // The brush throws its spoil up and outward as
                            // a ring around the cut.
                            let angle = Rng.nextFloat32 &rng * System.MathF.Tau
                            let reach = 0.4f + Rng.nextFloat32 &rng * 0.6f
                            let outward = Vector3(System.MathF.Cos angle, 0.0f, System.MathF.Sin angle)

                            let clearY =
                                max (Soil.surfaceHeight state center.X center.Z) (center.Y + radius)

                            let position =
                                Vector3(center.X, clearY + 0.1f + Rng.nextFloat32 &rng * 0.3f, center.Z)
                                + outward * (radius * 0.5f)

                            // Thrown well clear (1.5–3 m): a trench swept
                            // with the brush must not backfill itself.
                            let velocity = outward * (3.0f + reach * 3.0f) + Vector3(0.0f, 3.0f, 0.0f)

                            if not (clumps.TrySpawn(position, velocity, mass, material)) then
                                // Cap overflow: bank it immediately, mass-neutral.
                                Soil.deposit state position mass material

            total

    /// Spawn one clump, banking the mass instead if the pool is full.
    member private _.SpawnClump(position: Vector3, velocity: Vector3, mass: float, material: SoilMaterial) =
        match soilState with
        | Some state ->
            if not (clumps.TrySpawn(position, velocity, mass, material)) then
                Soil.deposit state position mass material
        | None -> ()

    /// Spawn every whole grain the pool has queued, at positions from
    /// `place`. A full pool falls back to a flying packet, never to a loss.
    member inline private this.EmitGrains(pool: ActiveGrainPool, moisture: byte, velocity: Vector3, [<InlineIfLambda>] place: unit -> Vector3) =
        for materialIndex in 0 .. MaterialCount - 1 do
            let mutable mass = pool.TakeWhole materialIndex

            while mass > 0.0 do
                let at = place ()

                if not (pool.TrySpawn(at, velocity, mass, materialIndex, moisture)) then
                    this.SpawnClump(at, velocity, mass, Volume.materialOfByte (byte materialIndex))

                mass <- pool.TakeWhole materialIndex

    /// Break the loose terrain around a tool's breaking plates into grains, in
    /// place: the surface drops and grains fill exactly the space it left.
    /// Bank soil is never touched — that is the cutting model's job.
    ///
    /// `track` >= 0 looks at that one plate instead, and only at the end it is
    /// driving towards: a track parts and climbs a heap, so a layer is left
    /// for it to roll over.
    member private this.ActivateLoose(state: SoilState, m: Machine, pool: ActiveGrainPool, tool: GrainTool, track: int) =
        let config = state.Config
        let scale = m.Rig.Scale
        let velocity = (tool.EndPosition - tool.StartPosition) / Tuning.FixedDt
        let center = tool.EndPosition
        let lip = Vector3.Transform(Vector3.UnitZ, tool.EndOrientation)
        let lipFlat = Vector3(lip.X, 0.0f, lip.Z)

        let across =
            if lipFlat.LengthSquared() > 1e-4f then Vector3.Normalize lipFlat else Vector3.UnitZ

        let along = Vector3(-across.Z, 0.0f, across.X)

        // The shell's extent along the travel plane, and its underside.
        let mutable lowest = infinityf
        let mutable alongMin = infinityf
        let mutable alongMax = -infinityf
        let mutable acrossMin = infinityf
        let mutable acrossMax = -infinityf

        for plate in 0 .. tool.PlateCount - 1 do
            for corner in 0 .. (if (if track >= 0 then plate = track else tool.Breaks.[plate]) then 7 else -1) do
                let half = tool.Halves.[plate]

                let offset =
                    tool.Centers.[plate]
                    + Vector3(
                        (if corner &&& 1 = 0 then -half.X else half.X),
                        (if corner &&& 2 = 0 then -half.Y else half.Y),
                        (if corner &&& 4 = 0 then -half.Z else half.Z)
                    )

                let world = Vector3.Transform(offset, tool.EndOrientation)
                acrossMin <- min acrossMin (Vector3.Dot(world, across))
                acrossMax <- max acrossMax (Vector3.Dot(world, across))
                lowest <- min lowest (center.Y + world.Y)
                let reach = Vector3.Dot(world, along)
                alongMin <- min alongMin reach
                alongMax <- max alongMax reach

        // Reach further the way the bucket is going, so soil has broken up
        // before the steel gets there.
        let margin = Tuning.GrainActivationMargin * scale
        let leadMax = Tuning.GrainLeadMax * scale
        let lead = Math.Clamp(Vector3.Dot(velocity, along) * Tuning.GrainLeadSeconds, -leadMax, leadMax)
        let struct (alongMin, alongMax) =
            if track < 0 then
                struct (alongMin - margin + min lead 0.0f, alongMax + margin + max lead 0.0f)
            elif lead > 0.0f then
                struct (alongMax - 0.35f * scale, alongMax + 0.2f * scale)
            else
                struct (alongMin - 0.2f * scale, alongMin + 0.35f * scale)

        let acrossMin = acrossMin - margin * 0.5f
        let acrossMax = acrossMax + margin * 0.5f

        let span =
            MathF.Max(
                MathF.Max(MathF.Abs alongMin, MathF.Abs alongMax),
                MathF.Max(MathF.Abs acrossMin, MathF.Abs acrossMax)
            )
            * 1.42f
        let x0 = max 0 (int ((center.X - span) / config.CellSize))
        let x1 = min (config.CellsX - 1) (int ((center.X + span) / config.CellSize))
        let z0 = max 0 (int ((center.Z - span) / config.CellSize))
        let z1 = min (config.CellsZ - 1) (int ((center.Z + span) / config.CellSize))
        let target = lowest - 0.01f * scale
        let minSlice = Tuning.GrainMinSlice * scale

        let grainBulk =
            4.0f / 3.0f * MathF.PI * pool.Radius * pool.Radius * pool.Radius / Tuning.GrainPacking

        let mutable room = pool.Capacity - pool.Count
        let mutable lifted = 0

        for cz in z0..z1 do
            for cx in x0..x1 do
                let toColumn =
                    Vector3(
                        (float32 cx + 0.5f) * config.CellSize - center.X,
                        0.0f,
                        (float32 cz + 0.5f) * config.CellSize - center.Z
                    )

                let reach = Vector3.Dot(toColumn, along)

                if
                    lifted < liftedColumns.Length
                    && reach > alongMin
                    && reach < alongMax
                    && Vector3.Dot(toColumn, across) > acrossMin
                    && Vector3.Dot(toColumn, across) < acrossMax
                then
                    let height = state.Heights.[state.ColumnIndex(cx, cz)]

                    let excess =
                        if track < 0 then
                            if height - target > minSlice then
                                min (height - target) (Soil.looseDepth state cx cz)
                            else
                                0.0f
                        else
                            // Tracks clear down to a rollable layer on firm
                            // ground, however high the machine is riding.
                            Soil.looseDepth state cx cz - Tuning.GrainTrackLayer * scale

                    if excess > minSlice then
                        let slice = excess
                        let needed = int (slice * config.CellSize * config.CellSize / grainBulk) + 2

                        if slice > minSlice && needed <= room then
                            Array.fill carveScratch 0 MaterialCount 0.0

                            if Soil.takeLooseColumn state cx cz (height - slice) carveScratch > 0.0 then
                                room <- room - needed
                                liftedColumns.[lifted] <- state.ColumnIndex(cx, cz)
                                liftedSlices.[lifted] <- slice
                                Array.blit carveScratch 0 liftedMass (lifted * MaterialCount) MaterialCount
                                lifted <- lifted + 1

        if lifted > 0 then
            // All columns are down before any grain is placed, so each one is
            // placed against the final surface.
            pool.InvalidateGround()
            pool.Wake(center, span + config.CellSize)

            for entry in 0 .. lifted - 1 do
                let column = liftedColumns.[entry]
                let cx = column % config.CellsX
                let cz = column / config.CellsX
                let slice = liftedSlices.[entry]
                let struct (_, moisture) =
                    Soil.surfaceSample
                        state
                        ((float32 cx + 0.5f) * config.CellSize)
                        ((float32 cz + 0.5f) * config.CellSize)

                for i in 0 .. MaterialCount - 1 do
                    let mass = liftedMass.[entry * MaterialCount + i]

                    if mass > 0.0 then
                        pool.AddPending(
                            i,
                            mass,
                            Vector3((float32 cx + 0.5f) * config.CellSize, 0.0f, (float32 cz + 0.5f) * config.CellSize)
                        )

                this.EmitGrains(pool, moisture, Vector3.Zero, (fun () ->
                    // The smoothed surface spreads one column's height over
                    // its neighbours; spread the grains the same way.
                    let jitter () = Rng.nextFloat32 &rng - 0.5f
                    let x = (float32 cx + 0.5f + jitter () + jitter () * 0.5f) * config.CellSize
                    let z = (float32 cz + 0.5f + jitter () + jitter () * 0.5f) * config.CellSize
                    Vector3(x, pool.GroundHeight(x, z) + pool.Radius + Rng.nextFloat32 &rng * slice, z)))

    /// Grains lying in the bowl become payload: the load scalar carries their
    /// weight, frees their solver cost, and pours out again as grains.
    member private _.ScoopGrains(m: Machine, pool: ActiveGrainPool, held: bool) =
        let inverse = Quaternion.Conjugate grainTool.EndOrientation
        let carry = physics.Simulation.Bodies.[m.Bucket].Velocity.Linear
        let limit = if held then 1.0 else float m.Retention
        let room = limit * m.Rig.BucketVolumeM3 - m.LoadedVolume
        let inner = grainTool.BowlHalf - Vector3(pool.Radius)

        if room > 0.0 then
            let mutable left = room
            let mutable i = 0

            while i < pool.Count do
                let local = Vector3.Transform(pool.Position i - grainTool.EndPosition, inverse) - grainTool.BowlCenter

                if
                    MathF.Abs local.X < inner.X
                    && MathF.Abs local.Y < inner.Y
                    && MathF.Abs local.Z < inner.Z
                    && (pool.Velocity i - carry).LengthSquared() < 1.0f
                then
                    let materialIndex = int pool.Materials.[i]
                    let mass = pool.Masses.[i]
                    let volume = mass / float (Volume.looseDensity (Tuning.soil (Volume.materialOfByte pool.Materials.[i])) / 1.0f<kg/m^3>)

                    if volume <= left then
                        let taken = m.TryAbsorb(mass, materialIndex)

                        if taken = mass then
                            left <- left - volume
                            pool.RemoveAt i
                        else
                            // No room after all: hand it straight back.
                            m.TryAbsorb(-taken, materialIndex) |> ignore
                            i <- i + 1
                    else
                        i <- i + 1
                else
                    i <- i + 1

    /// The grain side of a tick, after the rigid bodies moved: sweep the
    /// bucket through the grains and read back what they push with.
    member private this.GrainTick(state: SoilState, pool: ActiveGrainPool) =
        match machine with
        | Some m ->
            m.MoveTools grainTools
            // Waking takes more than falling asleep did.
            let threshold = Tuning.GrainParkedSpeed * (if pool.Asleep then 3.0f else 1.0f)
            let mutable parked = MathF.Abs(m.TrackAxis 0) < 0.05f && MathF.Abs(m.TrackAxis 1) < 0.05f

            for t in 0 .. grainTools.Length - 1 do
                parked <- parked && grainTools.[t].Speed Tuning.FixedDt < threshold

            pool.Step(grainTools, grainTools.Length, parked, Tuning.FixedDt)

            if not pool.Asleep then
                this.ScoopGrains(m, pool, lastCutDepth > 0.0f)

                if not parked then
                    pool.Press(grainTools.[1], Tuning.GrainTrackLayer * m.Rig.Scale)

            for t in 0 .. grainTools.Length - 1 do
                // Any impulse at all keeps a BEPU body awake, so a sleeping
                // pile must let go of the machine — gently: dropping several
                // hundred newtons at once springs the arm and wakes
                // everything again.
                if pool.Asleep then
                    grainForces.[t] <- grainForces.[t] * 0.95f
                    grainMoments.[t] <- grainMoments.[t] * 0.95f
                else
                    let force = grainTools.[t].Impulse / Tuning.FixedDt
                    let moment = grainTools.[t].Moment / Tuning.FixedDt
                    grainForces.[t] <- Vector3.Lerp(grainForces.[t], force, Tuning.GrainForceSmoothing)
                    grainMoments.[t] <- Vector3.Lerp(grainMoments.[t], moment, Tuning.GrainForceSmoothing)

                let size = grainForces.[t].Length()

                if size > 1.0f then
                    // What the bucket must push back with is capped by the
                    // cylinders, like the cutting force; the undercarriage by
                    // what both tracks can drive; the arm by a plain ceiling.
                    let cap =
                        match t with
                        | 0 -> m.AvailableForceAt(grainTool.EndPosition, -grainForces.[t] / size)
                        | 1 -> m.Rig.TrackMaxForce * 2.0f
                        | _ -> Tuning.GrainArmForce * m.Rig.Scale * m.Rig.Scale

                    if Single.IsFinite cap && size > cap then
                        grainForces.[t] <- grainForces.[t] * (cap / size)
                        grainMoments.[t] <- grainMoments.[t] * (cap / size)

            if tick % int64 Tuning.GrainSettleInterval = 0L then
                // Around the bucket always; around the blade only while the
                // machine drives, or every pile it parked at would stay live.
                let mutable keep = 1
                grainKeep.[0] <- grainTool.EndPosition

                let driving = grainTools.[1].Speed Tuning.FixedDt > Tuning.GrainParkedSpeed

                if driving then
                    // Nothing turns back into rigid ground under the belly.
                    grainKeep.[keep] <- grainTools.[1].EndPosition
                    keep <- keep + 1

                if m.HasBlade && driving then
                    let scale = m.Rig.Scale
                    let under = grainTools.[1]

                    for z in -1..1 do
                        grainKeep.[keep] <-
                            under.EndPosition
                            + Vector3.Transform(Vector3(1.3f, 0.0f, 0.55f * float32 z) * scale, under.EndOrientation)

                        keep <- keep + 1

                pool.Settle(grainKeep, keep, Tuning.GrainKeepRadius * m.Rig.Scale) |> ignore
        | None ->
            pool.Step(grainTools, 0, true, Tuning.FixedDt)

    /// Turn pending spill into clumps at the blade: whole shovelfuls while
    /// cutting, everything that's left once the cut stops.
    member private this.FlushSpill(state: SoilState, pieceMass: float, everything: bool) =
        for materialIndex in 0 .. MaterialCount - 1 do
            let mutable pending = spillPending.[materialIndex]

            if pending > 0.0 then
                let material = Volume.materialOfByte (byte materialIndex)

                while pending >= pieceMass do
                    pending <- pending - pieceMass

                    // Spread along the lip and fan a little, so the spoil
                    // lands as a windrow ahead of the blade.
                    let across = (Rng.nextFloat32 &rng - 0.5f) * 2.0f

                    let scatter =
                        Vector3(
                            (Rng.nextFloat32 &rng - 0.5f) * 0.5f,
                            Rng.nextFloat32 &rng * 0.4f,
                            (Rng.nextFloat32 &rng - 0.5f) * 0.5f
                        )

                    this.SpawnClump(
                        spillPosition + spillSpread * across + Vector3(0.0f, Rng.nextFloat32 &rng * 0.15f, 0.0f),
                        spillVelocity + scatter,
                        pieceMass,
                        material
                    )

                if everything && pending > 0.0 then
                    // Sub-clump leftovers bank in the residual rather than
                    // vanishing (the only path that ever leaked mass).
                    if pending > 0.001 then
                        this.SpawnClump(spillPosition, spillVelocity, pending, material)
                    else
                        Soil.creditUnbanked state materialIndex pending

                    pending <- 0.0

                spillPending.[materialIndex] <- pending

    /// The dig system: bucket cutting edge vs the soil volume. Cut what the
    /// moving lip sweeps, absorb into the payload, resist via FEE, spill
    /// whatever the bowl can't hold at its tilt.
    member private this.DigTick() =
        match machine, soilState with
        | Some m, Some state ->
            let scale = m.Rig.Scale
            let edge = m.BucketTipPosition
            let edgeVelocity = m.CuttingEdgeVelocity
            let surface = Soil.surfaceHeight state edge.X edge.Z
            let horizontal = Vector3(edgeVelocity.X, 0.0f, edgeVelocity.Z)
            let moving = horizontal.LengthSquared() > 1e-4f
            let heading = if moving then Vector3.Normalize horizontal else Vector3.Zero

            // Cut depth is measured against the BENCH AHEAD of the edge,
            // not the pothole the edge just carved under itself — the face
            // being sheared is what resists (and what the teeth attack).
            let ahead = edge + heading * (0.3f * scale)

            let surfaceAhead =
                if moving then Soil.surfaceHeight state ahead.X ahead.Z else surface

            let depth = max surface surfaceAhead - edge.Y
            let speed = edgeVelocity.Length()
            let mutable targetForce = Vector3.Zero
            let bucketVolume = m.Rig.BucketVolumeM3
            let pieceMass = Tuning.SpillClumpKg * float (scale * scale)
            let cutting = depth > 0.02f && speed > Tuning.CutMinSpeed
            lastCutDepth <- if cutting then depth else 0.0f

            if cutting then
                // The soil being sheared: sampled in the bench, not in the
                // cell at the edge (which the last tick's cut emptied).
                let bench = if surfaceAhead > surface then ahead else edge

                let struct (matByte, compByte, moistByte) =
                    Soil.sampleBelow state bench.X edge.Y bench.Z

                let props = Tuning.soil (Volume.materialOfByte matByte)
                lastSoilSample <- struct (matByte, compByte, moistByte)

                let lip = m.LipAxis
                // How full the bowl is, by volume: the fill fraction that
                // controls both capture and the surcharge proxy.
                let fill =
                    if bucketVolume > 0.0 then
                        float32 (m.LoadedVolume / bucketVolume)
                    else
                        0.0f

                // --- force gate ---------------------------------------------
                // What the soil resists, and what the cylinders could push
                // along the cut direction at this pose. Removal is limited to
                // the ratio: a machine that cannot shear the full bite takes
                // part of it, and the cut force can never exceed what the
                // machine can actually deliver (Newton's third law — the soil
                // cannot push back harder than the tool pushes).
                //
                // Static capability only: gravity assist, momentum and the
                // anchorage of the tracks are not in this number. Phase 2B
                // replaces the linear share with a yield criterion.
                let cutDirection = Vector3.Normalize edgeVelocity

                let rake = m.BucketRake cutDirection

                // Surcharge: the weight of the loose spoil piled on the ground
                // just ahead of the lip, per metre of blade width. Replaces the
                // old `1 + 0.5·fill` multiplier with the published N_q term
                // driven by what is actually there.
                let surcharge =
                    if moving then
                        Soil.surchargeAhead state ahead.X ahead.Z (0.5f * scale) m.CutWidth
                    else
                        0.0f

                lastCutSurcharge <- surcharge

                let demand =
                    Fee.resistance
                        { Props = props
                          Rake = rake
                          Compaction = compByte
                          Moisture = moistByte
                          Surcharge = surcharge
                          MaxDepth = m.CutMaxDepth
                          Depth = depth
                          Width = m.CutWidth }

                let available =
                    if speed > 1.0e-4f then m.AvailableForceAt(edge, cutDirection) else 0.0f

                let gate =
                    if not (Single.IsFinite available) || demand <= available then
                        1.0f
                    elif available <= 0.0f then
                        0.0f
                    else
                        available / demand

                lastCutAvailable <- available
                lastCutGate <- gate
                cutForceCap <- if Single.IsFinite available then available else infinityf

                // Swept cut across the lip's width, limited by the gate.
                Array.fill carveScratch 0 MaterialCount 0.0
                let mutable removed = 0.0

                for i in 0 .. m.CutPoints - 1 do
                    let t =
                        if m.CutPoints = 1 then
                            0.0f
                        else
                            float32 i / float32 (m.CutPoints - 1) * 2.0f - 1.0f

                    removed <-
                        removed
                        + Soil.carveBowlFraction
                            state
                            (edge + lip * (t * m.CutSpan))
                            m.CutRadius
                            gate
                            carveScratch

                // Mouth gate: soil shears over the lip into the bowl only
                // when the open face leads the motion (a curl-through cut).
                // Otherwise the shell back-drags: the carve still churns
                // the ground, but everything berms at the edge instead of
                // teleporting into the payload.
                //
                // Capture is the share of the swept soil the mouth actually
                // swallows: zero at the lead threshold, one when the lip
                // faces straight into the cut, tapering as the bowl fills
                // (a heaped bowl sheds what it cannot hold). There is no
                // per-tick kilogram budget any more — the sweep sets the
                // rate, and volume sets the limit.
                let lead =
                    if speed > 1.0e-4f then
                        let along = Vector3.Dot(edgeVelocity, m.MouthDirection) / speed

                        Math.Clamp(
                            (along - Tuning.MouthLeadFraction) / (1.0f - Tuning.MouthLeadFraction),
                            0.0f,
                            1.0f
                        )
                    else
                        0.0f

                let capture = lead * MathF.Max(0.0f, 1.0f - fill)

                if removed > 0.0 then
                    events.Add DigStarted

                    // Un-captured carve gets PUSHED AHEAD of the cut (the
                    // blade's push-mound), not dropped back into it: loose
                    // clumps leave the blade displaced along its motion so
                    // berms build on uncut ground.
                    spillPosition <-
                        Vector3(edge.X, max surface (edge.Y + m.CutRadius) + 0.3f, edge.Z)
                        + heading * (0.5f * scale)

                    spillVelocity <- heading * System.MathF.Min(speed, 1.5f) + Vector3(0.0f, 0.3f, 0.0f)
                    spillSpread <- lip * m.CutSpan

                    for materialIndex in 0 .. MaterialCount - 1 do
                        if carveScratch.[materialIndex] > 0.0 then
                            let absorbed =
                                if capture > 0.0f then
                                    m.TryAbsorb(carveScratch.[materialIndex] * float capture, materialIndex)
                                else
                                    0.0

                            let spilled = carveScratch.[materialIndex] - absorbed

                            match grains with
                            | Some pool -> pool.AddPending(materialIndex, spilled, edge)
                            | None -> spillPending.[materialIndex] <- spillPending.[materialIndex] + spilled

                    match grains with
                    | Some pool ->
                        // Broken out right where the teeth sheared it, moving
                        // with them: the berm then forms by being pushed.
                        pool.InvalidateGround()
                        pool.Wake(edge, 0.8f * scale)

                        this.EmitGrains(pool, moistByte, edgeVelocity * 0.5f, (fun () ->
                            let side = (Rng.nextFloat32 &rng - 0.5f) * m.CutWidth
                            let forward = Rng.nextFloat32 &rng * 0.2f * scale
                            let at = edge + lip * side + heading * forward
                            let floor = MathF.Max(pool.GroundHeight(at.X, at.Z) + pool.Radius, at.Y)
                            Vector3(at.X, floor + Rng.nextFloat32 &rng * depth, at.Z)))
                    | None -> ()

                // Reaction opposing the cut: the soil's demand, clamped by
                // what the machine can deliver (see the gate above). The
                // surcharge of the heap a filling bucket pushes ahead is
                // already folded into `demand`.
                let magnitude = if Single.IsFinite available then min demand available else demand
                targetForce <- -cutDirection * magnitude

            this.FlushSpill(state, pieceMass, not cutting)
            feeForce <- Vector3.Lerp(feeForce, targetForce, Tuning.FeeSmoothing)

            // Clamp the SMOOTHED force as well: when the cylinders are pushed
            // against relief mid-stroke, the lagged force would otherwise keep
            // pushing past the machine's capability for a few ticks.
            if not cutting then
                cutForceCap <- infinityf

            let smoothed = feeForce.Length()

            if smoothed > cutForceCap then
                feeForce <-
                    if smoothed > 0.0f then
                        feeForce * (cutForceCap / smoothed)
                    else
                        Vector3.Zero

            if feeForce.LengthSquared() > 1.0f then
                let mutable bucketRef = physics.Simulation.Bodies.[m.Bucket]

                if not bucketRef.Awake then
                    bucketRef.Awake <- true

                bucketRef.ApplyImpulse(feeForce * Tuning.FixedDt, edge - bucketRef.Pose.Position)

            // Grains push back on the steel with their real contact forces.
            match grains with
            | Some pool ->
                for t in 0 .. grainTools.Length - 1 do
                    if grainForces.[t].LengthSquared() > 1.0f then
                        let mutable part = physics.Simulation.Bodies.[m.ToolBody t]

                        if not part.Awake && not pool.Asleep then
                            part.Awake <- true

                        part.ApplyLinearImpulse(grainForces.[t] * Tuning.FixedDt)
                        part.ApplyAngularImpulse(grainMoments.[t] * Tuning.FixedDt)
            | None -> ()

            let bucketBody = physics.Simulation.Bodies.[m.Bucket]

            // Loose soil the steel is about to meet breaks into grains.
            match grains with
            | Some pool when tick % int64 Tuning.GrainActivationInterval = 0L ->
                for t in 0 .. grainTools.Length - 1 do
                    if grainTools.[t].Speed Tuning.FixedDt > Tuning.GrainParkedSpeed then
                        this.ActivateLoose(state, m, pool, grainTools.[t], -1)

                // Tracks (plates 0 and 1 of the undercarriage) and the belly
                // between them: the rigid chassis is one box as wide as both,
                // so a ridge left standing there would lift it off its tracks.
                if MathF.Max(MathF.Abs(m.TrackAxis 0), MathF.Abs(m.TrackAxis 1)) > 0.05f then
                    for plate in 0..2 do
                        this.ActivateLoose(state, m, pool, grainTools.[1], plate)
            | _ -> ()

            // Packet model, or a grain pool with no room left: the shell
            // ploughs loose spoil. A berm or dumped pile is not a
            // wall. Whatever loose soil the bucket body overlaps is pushed
            // off ahead of its motion — so the bucket can sweep, grade and
            // backfill, and never jams against its own windrow.
            let bodyCenter = bucketBody.Pose.Position
            let ploughRadius = Tuning.PloughRadius * scale
            Array.fill carveScratch 0 MaterialCount 0.0
            let mutable ploughed = 0.0

            let packets =
                match grains with
                | Some pool -> pool.Count > pool.Capacity - 64
                | None -> true

            if packets then
                for i in -1..1 do
                    ploughed <-
                        ploughed
                        + Soil.ploughLoose
                            state
                            (bodyCenter + m.LipAxis * (float32 i * 0.2f * scale))
                            ploughRadius
                            carveScratch

            if ploughed > 0.0 then
                let push = Vector3(bucketBody.Velocity.Linear.X, 0.0f, bucketBody.Velocity.Linear.Z)

                let direction =
                    if push.LengthSquared() > 0.01f then
                        Vector3.Normalize push
                    else
                        let angle = Rng.nextFloat32 &rng * System.MathF.Tau
                        Vector3(System.MathF.Cos angle, 0.0f, System.MathF.Sin angle)

                for materialIndex in 0 .. MaterialCount - 1 do
                    let mutable left = carveScratch.[materialIndex]

                    while left > 0.0 do
                        let piece = min left Tuning.SpillClumpKg
                        left <- left - piece
                        let across = (Rng.nextFloat32 &rng - 0.5f) * 0.6f * scale

                        this.SpawnClump(
                            bodyCenter
                            + direction * (ploughRadius + 0.2f)
                            + m.LipAxis * across
                            + Vector3(0.0f, 0.1f + Rng.nextFloat32 &rng * 0.15f, 0.0f),
                            direction * (System.MathF.Min(push.Length(), 2.0f) + 0.6f)
                            + Vector3(0.0f, 0.5f, 0.0f),
                            piece,
                            Volume.materialOfByte (byte materialIndex)
                        )

            // Gravity empties the bowl: whatever it can't hold at its
            // current tilt runs out over the lip — unless the teeth are
            // below the bench, where the bank itself keeps the load in.
            match m.PourTick(depth > 0.02f) with
            | ValueSome(released, materialIndex) ->
                events.Add(SoilDumped(float32 released, byte materialIndex))

                // Dirt slides out with the bucket BODY's motion; the lip's
                // rotational velocity would catapult it skyward.
                let bodyVelocity = physics.Simulation.Bodies.[m.Bucket].Velocity.Linear

                let pourVelocity =
                    Vector3(bodyVelocity.X, System.MathF.Min(bodyVelocity.Y, 0.2f) - 0.4f, bodyVelocity.Z)

                // A curtain across the lip, not one lump: several small
                // packets spread over the bucket's width.
                let material = Volume.materialOfByte (byte materialIndex)
                let pieces = int (System.Math.Ceiling(released / Tuning.PourPieceKg)) |> max 1 |> min 8
                let piece = released / float pieces
                let lip = m.LipAxis
                let mutable left = released

                match grains with
                | Some pool ->
                    left <- 0.0
                    pool.AddPending(materialIndex, released, edge)

                    this.EmitGrains(pool, 0uy, pourVelocity, (fun () ->
                        let side = (Rng.nextFloat32 &rng - 0.5f) * (m.CutWidth - 2.0f * pool.Radius)
                        let drop = Rng.nextFloat32 &rng * 0.12f * scale
                        let out = (Rng.nextFloat32 &rng - 0.5f) * 0.12f * scale
                        edge + lip * side + Vector3.Cross(lip, Vector3.UnitY) * out - Vector3(0.0f, drop, 0.0f)))
                | None -> ()

                for pieceIndex in 1 .. (if left > 0.0 then pieces else 0) do
                    let mass = if pieceIndex = pieces then left else piece
                    left <- left - mass
                    let across = (Rng.nextFloat32 &rng - 0.5f) * 2.0f * m.CutSpan

                    let scatter =
                        Vector3(
                            (Rng.nextFloat32 &rng - 0.5f) * 0.35f,
                            (Rng.nextFloat32 &rng - 0.5f) * 0.3f,
                            (Rng.nextFloat32 &rng - 0.5f) * 0.35f
                        )

                    this.SpawnClump(
                        edge + lip * across + Vector3(0.0f, -0.05f - Rng.nextFloat32 &rng * 0.1f, 0.0f),
                        pourVelocity + scatter,
                        mass,
                        material
                    )
            | ValueNone -> ()

            m.RefreshLoadInertia()
        | _ -> ()

    /// Track passes squeeze loose soil toward bank density: same mass,
    /// less volume — ruts emerge from real deformation, no decals.
    member private _.CompactionTick(state: SoilState) =
        match machine with
        | Some m ->
            // Three contact points for the packet model; with grains, every
            // column under the belt, so a heap that is run over ends up as a
            // rut and not as three dents.
            let points = if grains.IsSome then 7 else 3

            for side in 0..1 do
              for trackPoint in 0 .. points - 1 do
                if System.MathF.Abs(m.TrackAxis side) > 0.15f then
                    let rear = m.TrackContactPointAt(side, 0)
                    let front = m.TrackContactPointAt(side, 2)
                    let part = float32 trackPoint / float32 (points - 1)
                    let point = Vector3.Lerp(rear, front, (if points = 3 then part else part * 1.3f - 0.15f))
                    let config = state.Config
                    let x = int (point.X / config.CellSize) |> max 0 |> min (config.CellsX - 1)
                    let z = int (point.Z / config.CellSize) |> max 0 |> min (config.CellsZ - 1)
                    // Only compact ground the track actually presses on.
                    if point.Y - state.Heights.[state.ColumnIndex(x, z)] < 0.35f then
                        let mutable y = config.CellsY - 1

                        while y >= 0 && state.Occupancy.[state.Index(x, y, z)] = 0uy do
                            y <- y - 1

                        if y >= 0 then
                            let index = state.Index(x, y, z)
                            let compOld = state.Compaction.[index]

                            if compOld < 255uy then
                                let matByte = state.Material.[index]
                                let occ = int state.Occupancy.[index]
                                let compNew = byte (min 255 (int compOld + 3))
                                let mpuOld = Volume.massPerOccUnit config matByte compOld
                                let mpuNew = Volume.massPerOccUnit config matByte compNew
                                let massOld = float occ * mpuOld
                                let occNew = int (massOld / mpuNew)
                                state.Compaction.[index] <- compNew
                                state.Occupancy.[index] <- byte (min 255 occNew)
                                // Quantization residual stays ledgered.
                                state.Unbanked.[int matByte] <-
                                    state.Unbanked.[int matByte]
                                    + (massOld - float (min 255 occNew) * mpuNew)

                                Volume.refreshColumnHeight state x z
                                state.MarkDirty(x, z)
        | None -> ()

    /// Seed buried rocks: kinematic (soil "holds" them) until exposed.
    member _.SeedRocks(count: int) =
        match soilState with
        | Some state ->
            let config = state.Config

            for _ in 1..count do
                let x = 4.0f + Rng.nextFloat32 &rng * (float32 config.CellsX * config.CellSize - 8.0f)
                let z = 4.0f + Rng.nextFloat32 &rng * (float32 config.CellsZ * config.CellSize - 8.0f)
                let radius = 0.2f + Rng.nextFloat32 &rng * 0.18f
                let surface = Soil.surfaceHeight state x z
                let y = surface - radius - 0.15f - Rng.nextFloat32 &rng * 0.6f

                if y > radius then
                    let handle =
                        Bepu.addKinematicSphere physics.Simulation (Vector3(x, y, z)) radius

                    rockHandles.Add handle
                    rockRadii.Add radius
                    rockExposed.Add false
        | None -> ()

    member _.Rocks = rockHandles

    /// Plant one tree: a static trunk the machine can't drive through.
    member _.AddTree(x: float32, z: float32, height: float32) =
        let ground = surfaceHeight x z
        // The trunk runs well below grade so it still blocks after the
        // ground beside it has been dug away.
        Bepu.addStaticCylinder physics.Simulation (Vector3(x, ground + height * 0.5f - 1.5f, z)) (0.05f * height) (height + 3.0f)
        |> ignore

        treePositions.Add(Vector3(x, ground, z))
        treeHeights.Add height

    member _.TreeCount = treePositions.Count

    /// Dress the job site: spruce on the open ground, loose boulders on
    /// the surface, the site cabin by the yard. No-op without a site.
    member this.SeedScenery() =
        match soilState with
        | Some state when state.Site.IsSome ->
            let site = state.Site.Value

            for _ in 1..260 do
                let x = 3.0f + Rng.nextFloat32 &rng * (site.WorldX - 6.0f)
                let z = 3.0f + Rng.nextFloat32 &rng * (site.WorldZ - 6.0f)
                let height = 3.2f + Rng.nextFloat32 &rng * 3.0f
                let struct (matByte, _) = Soil.surfaceSample state x z
                let material = Volume.materialOfByte matByte
                let mutable clear = treePositions.Count < 72

                for i in 0 .. treePositions.Count - 1 do
                    if Vector3.DistanceSquared(Vector3(x, treePositions.[i].Y, z), treePositions.[i]) < 6.5f then
                        clear <- false

                if
                    clear
                    && (material = Grass || material = Topsoil)
                    && Terrain.isOpenGround site x z
                    && surfaceHeight x z > state.WaterTableHeight + 0.4f
                then
                    this.AddTree(x, z, height)

            for _ in 1..26 do
                let x = 3.0f + Rng.nextFloat32 &rng * (site.WorldX - 6.0f)
                let z = 3.0f + Rng.nextFloat32 &rng * (site.WorldZ - 6.0f)
                let radius = 0.28f + Rng.nextFloat32 &rng * 0.34f

                if Terrain.isOpenGround site x z && rockHandles.Count < 120 then
                    this.AddRock(Vector3(x, surfaceHeight x z + radius * 0.8f, z), radius, true)

            // Site cabin: a 5 × 2.5 × 2.4 m box on the yard's north side.
            Bepu.addStaticBox
                physics.Simulation
                (Vector3(site.CabinX, site.PadHeight + 1.25f, site.CabinZ))
                (Vector3(5.0f, 2.5f, 2.4f))
            |> ignore
        | _ -> ()

    /// Expose rocks the digging uncovers (kinematic → dynamic) and raise
    /// RockStruck when the cutting edge slams one.
    member private _.RockTick(state: SoilState) =
        rockStruckCooldown <- max 0 (rockStruckCooldown - 1)

        // Exposure is amortized: a few rocks per tick, round-robin by tick.
        for i in 0 .. rockHandles.Count - 1 do
            if not rockExposed.[i] && (int (tick % 16L) = i % 16) then
                let bodyRef = physics.Simulation.Bodies.[rockHandles.[i]]
                let position = bodyRef.Pose.Position
                let surface = Soil.surfaceHeight state position.X position.Z

                // Convert only once the rock's center clears the remaining
                // floor: a dynamic body released below the one-sided surface
                // mesh falls out of the world.
                if surface < position.Y - rockRadii.[i] * 0.25f then
                    rockExposed.[i] <- true
                    let shape = BepuPhysics.Collidables.Sphere(rockRadii.[i])
                    let volume = 4.0f / 3.0f * System.MathF.PI * rockRadii.[i] ** 3.0f
                    let mutable inertia = shape.ComputeInertia(volume * 2600.0f)
                    // Kinematic→dynamic MUST go through SetLocalInertia: a
                    // direct LocalInertia write corrupts solver batches
                    // (AccessViolation in ScatterInertia, found the hard way).
                    physics.Simulation.Bodies.SetLocalInertia(rockHandles.[i], &inertia)
                    let mutable exposedRef = physics.Simulation.Bodies.[rockHandles.[i]]
                    exposedRef.Awake <- true

        match machine with
        | Some m when rockStruckCooldown = 0 ->
            let edge = m.BucketTipPosition
            let speed = m.CuttingEdgeVelocity.Length()

            if speed > 0.4f then
                for i in 0 .. rockHandles.Count - 1 do
                    let position = physics.Simulation.Bodies.[rockHandles.[i]].Pose.Position

                    if
                        rockStruckCooldown = 0
                        && Vector3.DistanceSquared(position, edge) < (rockRadii.[i] + 0.2f) ** 2.0f
                    then
                        events.Add RockStruck
                        rockStruckCooldown <- 30
        | _ -> ()

    /// Restore one rock from a save.
    member _.AddRock(position: Vector3, radius: float32, exposed: bool) =
        let handle = Bepu.addKinematicSphere physics.Simulation position radius
        rockHandles.Add handle
        rockRadii.Add radius
        rockExposed.Add exposed

        if exposed then
            let shape = BepuPhysics.Collidables.Sphere(radius)
            let volume = 4.0f / 3.0f * System.MathF.PI * radius ** 3.0f
            let mutable inertia = shape.ComputeInertia(volume * 2600.0f)
            physics.Simulation.Bodies.SetLocalInertia(handle, &inertia)

    /// Save policy (SPEC amendment): force-settle first — all airborne
    /// clumps and the bucket payload bank into the volume, so the ledger
    /// round-trips exactly and nothing in flight is lost.
    member this.Save(path: string) =
        match soilState with
        | None -> ()
        | Some state ->
            grains |> Option.iter (fun pool -> pool.BankAll())

            // Bank every live clump where it is.
            while clumps.Count > 0 do
                Soil.deposit state (clumps.Position 0) clumps.Masses.[0] (Volume.materialOfByte clumps.Materials.[0])
                clumps.RemoveAt 0

            // Soil still on the blade banks where it was cut.
            for i in 0 .. MaterialCount - 1 do
                if spillPending.[i] > 0.0 then
                    Soil.deposit state spillPosition spillPending.[i] (Volume.materialOfByte (byte i))
                    spillPending.[i] <- 0.0

            // Fold the payload out onto the ground under the bucket.
            match machine with
            | Some m ->
                for i in 0 .. MaterialCount - 1 do
                    if m.BucketLoad.[i] > 0.0 then
                        Soil.deposit state m.BucketTipPosition m.BucketLoad.[i] (Volume.materialOfByte (byte i))
                        m.BucketLoad.[i] <- 0.0
            | None -> ()

            use stream = System.IO.File.Create path
            use writer = new System.IO.BinaryWriter(stream)
            writer.Write "GRAV3"
            writer.Write state.Config.CellSize
            writer.Write state.Config.CellsX
            writer.Write state.Config.CellsY
            writer.Write state.Config.CellsZ

            let writeCompressed (data: byte[]) =
                use buffer = new System.IO.MemoryStream()

                do
                    use deflate =
                        new System.IO.Compression.DeflateStream(
                            buffer,
                            System.IO.Compression.CompressionLevel.Fastest,
                            true
                        )

                    deflate.Write(data, 0, data.Length)

                writer.Write(int buffer.Length)
                writer.Write(buffer.ToArray())

            writeCompressed state.Occupancy
            writeCompressed state.Material
            writeCompressed state.Compaction
            writeCompressed state.Moisture
            writer.Write state.WaterTableHeight

            for i in 0 .. MaterialCount - 1 do
                writer.Write state.Ledger.[i]
                writer.Write state.Unbanked.[i]

            match machine with
            | Some m ->
                writer.Write true
                writer.Write m.Rig.Spec.Name
                let position = physics.Simulation.Bodies.[m.Chassis].Pose.Position
                writer.Write position.X
                writer.Write position.Z
                writer.Write m.Yaw
            | None -> writer.Write false

            writer.Write rockHandles.Count

            for i in 0 .. rockHandles.Count - 1 do
                let position = physics.Simulation.Bodies.[rockHandles.[i]].Pose.Position
                writer.Write position.X
                writer.Write position.Y
                writer.Write position.Z
                writer.Write rockRadii.[i]
                writer.Write rockExposed.[i]

            writer.Write treePositions.Count

            for i in 0 .. treePositions.Count - 1 do
                writer.Write treePositions.[i].X
                writer.Write treePositions.[i].Z
                writer.Write treeHeights.[i]

            match state.Site with
            | ValueSome site ->
                writer.Write true

                for value in
                    [| site.WorldX; site.WorldZ; site.YardX; site.YardZ; site.PadHeight; site.PitMinX
                       site.PitMinZ; site.PitMaxX; site.PitMaxZ; site.PitDepth; site.CabinX; site.CabinZ |] do
                    writer.Write value
            | ValueNone -> writer.Write false

    /// Fill a Headless measurement snapshot for the experiment harness.
    /// Read-only: nothing here changes the simulation, and no allocation
    /// happens on the tick path (the sample object is caller-owned/reused).
    /// Linkage, hydraulic and tool measurements for one sample. Split from
    /// `CaptureTelemetry` only so each group stays a readable straight-line
    /// block: the field order mirrors the schema in Telemetry.columns.
    member private this.FillLinkageTelemetry(sample: TelemetrySample, m: Machine) =
        let rig = m.Rig

        sample.BoomAngle <- m.BoomAngle
        sample.StickAngle <- m.StickAngle
        sample.BucketAngle <- m.BucketAngle
        sample.SwingAngle <- m.SwingAngle
        sample.BoomRate <- m.JointRate 0
        sample.StickRate <- m.JointRate 1
        sample.BucketRate <- m.JointRate 2
        sample.SwingRate <- m.SwingRate

        // Load-pressure demand includes the FEE soil reaction, which is the
        // dominant digging load; BEPU contact forces are not visible to the
        // machine model and are therefore absent.
        let tip = m.BucketTipPosition
        let boom = m.CylinderState(0, feeForce, tip)
        let stick = m.CylinderState(1, feeForce, tip)
        let bucket = m.CylinderState(2, feeForce, tip)

        sample.BoomLength <- boom.Length
        sample.StickLength <- stick.Length
        sample.BucketLength <- bucket.Length
        sample.BoomArm <- boom.MomentArm
        sample.StickArm <- stick.MomentArm
        sample.BucketArm <- bucket.MomentArm
        sample.BoomForceCap <- boom.PistonForce
        sample.StickForceCap <- stick.PistonForce
        sample.BucketForceCap <- bucket.PistonForce
        sample.BoomPressure <- boom.Pressure
        sample.StickPressure <- stick.Pressure
        sample.BucketPressure <- bucket.Pressure
        sample.BoomTargetRate <- boom.TargetVelocity
        sample.StickTargetRate <- stick.TargetVelocity
        sample.BucketTargetRate <- bucket.TargetVelocity

        sample.FlowBoom <- boom.Flow
        sample.FlowStick <- stick.Flow
        sample.FlowBucket <- bucket.Flow
        sample.FlowSwing <- m.GrantedFlow Hydraulics.Swing
        sample.FlowTrackL <- m.GrantedFlow Hydraulics.TrackL
        sample.FlowTrackR <- m.GrantedFlow Hydraulics.TrackR
        sample.ScaleBoom <- m.GrantedScale Hydraulics.Boom
        sample.ScaleStick <- m.GrantedScale Hydraulics.Stick
        sample.ScaleBucket <- m.GrantedScale Hydraulics.Bucket
        sample.ScaleSwing <- m.GrantedScale Hydraulics.Swing

        // Σ p·Q over the implement cylinders. Swing and travel have no
        // pressure model, so they are deliberately excluded.
        sample.HydraulicPower <-
            boom.Pressure * boom.Flow + stick.Pressure * stick.Flow + bucket.Pressure * bucket.Flow

        sample.TotalFlow <-
            boom.Flow + stick.Flow + bucket.Flow + m.GrantedFlow Hydraulics.Swing

        let edge = tip

        sample.TipX <- edge.X
        sample.TipY <- edge.Y
        sample.TipZ <- edge.Z
        sample.TipSpeed <- m.CuttingEdgeVelocity.Length()
        sample.MouthUp <- m.MouthDirection.Y
        sample.Retention <- m.Retention

        sample.CutDepth <- lastCutDepth
        sample.CutResistance <- feeForce.Length()
        sample.CutAvailable <- lastCutAvailable
        sample.CutGate <- lastCutGate
        sample.CutSurcharge <- lastCutSurcharge

        let struct (matByte, compByte, moistByte) = lastSoilSample
        sample.SoilMaterial <- float32 matByte
        sample.SoilCompaction <- float32 compByte
        sample.SoilMoisture <- float32 moistByte

        sample.PayloadKg <- float32 m.BucketLoadKg
        sample.PayloadCapacityKg <- float32 m.PayloadCapacityKg
        sample.AirborneKg <- float32 clumps.TotalMass
        sample.SpillPendingKg <- float32 (Array.sum spillPending)
        sample.SurfaceAtTip <- surfaceHeight edge.X edge.Z

    /// Pose, track loading/slip and stability for one sample.
    member private this.FillTrackTelemetry(sample: TelemetrySample, m: Machine) =
        let rig = m.Rig
        let massChassis, massHouse, massBoom, massStick, massBucket = rig.Masses
        let chassisRef = physics.Simulation.Bodies.[m.Chassis]
        let pose = chassisRef.Pose
        let forward = Vector3.Transform(Vector3.UnitX, pose.Orientation)
        let forwardFlat = Vector3.Normalize(Vector3(forward.X, 0.0f, forward.Z))
        let lateral = Vector3.Cross(Vector3.UnitY, forwardFlat)

        sample.ChassisX <- pose.Position.X
        sample.ChassisY <- pose.Position.Y
        sample.ChassisZ <- pose.Position.Z
        sample.ChassisTilt <- m.ChassisTilt
        sample.ChassisSpeed <- chassisRef.Velocity.Linear.Length()
        sample.Yaw <- m.Yaw

        for point in 0..2 do
            let left = m.TrackContactPointAt(0, point)
            let right = m.TrackContactPointAt(1, point)
            // Positive = the measured point is below the soil surface.
            let sinkLeft = surfaceHeight left.X left.Z - left.Y
            let sinkRight = surfaceHeight right.X right.Z - right.Y

            match point with
            | 0 ->
                sample.SinkLeftRear <- sinkLeft
                sample.SinkRightRear <- sinkRight
                sample.DriveLeftRear <- m.TrackDriveForce(0, 0)
                sample.DriveRightRear <- m.TrackDriveForce(1, 0)
            | 1 ->
                sample.SinkLeftMid <- sinkLeft
                sample.SinkRightMid <- sinkRight
                sample.DriveLeftMid <- m.TrackDriveForce(0, 1)
                sample.DriveRightMid <- m.TrackDriveForce(1, 1)
            | _ ->
                sample.SinkLeftFront <- sinkLeft
                sample.SinkRightFront <- sinkRight
                sample.DriveLeftFront <- m.TrackDriveForce(0, 2)
                sample.DriveRightFront <- m.TrackDriveForce(1, 2)

        let chassisSpeed = Vector3.Dot(chassisRef.Velocity.Linear, forwardFlat)

        let leftTarget =
            m.DriveAxis Hydraulics.TrackL * rig.TrackMaxSpeed * m.GrantedScale Hydraulics.TrackL

        let rightTarget =
            m.DriveAxis Hydraulics.TrackR * rig.TrackMaxSpeed * m.GrantedScale Hydraulics.TrackR

        let target = 0.5f * (leftTarget + rightTarget)
        sample.TrackSpeed <- chassisSpeed
        sample.TrackTarget <- target

        sample.SlipRatio <-
            if MathF.Abs target > 0.05f then
                (target - chassisSpeed) / MathF.Abs target
            else
                0.0f

        sample.TrackSlipping <- if m.TrackSlipping then 1.0f else 0.0f

        // Static-equilibrium track load: machine weight split by the lateral
        // centre-of-mass offset over the contact gauge. An ESTIMATE — it
        // ignores dynamic transfer, and the real support is the chassis
        // contact response, not this number.
        let machineMass =
            massChassis + massHouse + massBoom + massStick + massBucket + float32 m.BucketLoadKg

        let mutable com = Vector3.Zero

        let addPart (handle: BepuPhysics.BodyHandle) (mass: float32) =
            com <- com + physics.Simulation.Bodies.[handle].Pose.Position * mass

        addPart m.Chassis massChassis
        addPart m.House massHouse
        addPart m.Boom massBoom
        addPart m.Stick massStick
        addPart m.Bucket (massBucket + float32 m.BucketLoadKg)
        com <- com / machineMass

        let gauge = 2.0f * 0.55f * rig.Scale

        let offset =
            Math.Clamp(Vector3.Dot(com - pose.Position, lateral) / gauge, -0.45f, 0.45f)

        let weight = machineMass * 9.81f
        // Loads sum to the machine weight by construction.
        sample.TrackLoadLeft <- weight * (0.5f - offset)
        sample.TrackLoadRight <- weight * (0.5f + offset)
        sample.TrackLoadEstimate <- 0.5f * weight

        sample.StallActive <- if m.StallActive then 1.0f else 0.0f
        sample.TipWarning <- if m.ChassisTilt > 0.38f then 1.0f else 0.0f

    /// Fill a headless measurement snapshot for the experiment harness.
    /// Read-only: nothing here changes the simulation, and no allocation
    /// happens on the tick path (the sample object is caller-owned/reused).
    member this.CaptureTelemetry(sample: TelemetrySample) =
        sample.Tick <- tick
        sample.Time <- float tick / float Tuning.TickRate
        sample.BodyCount <- float32 physics.AllBodyCount
        sample.ClumpCount <- float32 clumps.Count

        match grains with
        | Some pool ->
            sample.GrainCount <- float32 pool.Count
            sample.GrainKg <- float32 pool.TotalMass
            sample.GrainForce <- grainForces.[0].Length()
        | None ->
            sample.GrainCount <- 0.0f
            sample.GrainKg <- 0.0f
            sample.GrainForce <- 0.0f

        match machine with
        | Some m ->
            this.FillLinkageTelemetry(sample, m)
            this.FillTrackTelemetry(sample, m)
        | None -> ()

        match soilState with
        | None -> ()
        | Some state -> sample.LedgerKg <- float32 (Array.sum state.Ledger)

    member this.Step(input: InputFrame) : RenderState =
        events.Clear()

        match machine with
        | Some m ->
            m.Step(input, Tuning.FixedDt, surfaceHeightF)

            if m.StallActive then
                events.Add HydraulicStall

            // 0.38 rad ≈ 22°: genuinely sketchy for a tracked machine —
            // parking on ordinary hillsides (10–15°) is not a warning.
            if m.ChassisTilt > 0.38f then
                events.Add TipWarning

            if m.TrackSlipping then
                events.Add TrackSlip
        | None -> ()

        this.DigTick()

        // A cut the cylinders cannot shear is a hydraulic stall even while the
        // linkage is still creeping. Before force gating this event only fired
        // on a near-zero joint rate, which missed exactly the case that
        // matters: relief pressure, not the operator, setting the cut rate.
        if lastCutDepth > 0.02f && lastCutGate > 0.0f && lastCutGate < 0.75f then
            events.Add HydraulicStall

        physics.Step()

        match soilState with
        | Some state ->
            clumps.Step(state, Tuning.FixedDt)

            match grains with
            | Some pool -> this.GrainTick(state, pool)
            | None -> ()

            Soil.settleTick state wallFailures

            // Cohesive wedge failures tumble off the face as clumps — split
            // into shovelful-sized pieces (one 40+ kg body rendered as a
            // fist of floating lumps was the ugliest thing in the game).
            for failure in wallFailures do
                events.Add WallCollapsed

                let mutable remaining =
                    float failure.Units
                    * Volume.massPerOccUnit state.Config failure.MaterialByte failure.CompactionByte

                // The wedge leaves the face over the low side and falls
                // onto the trench floor as loose spoil.
                let size = state.Config.CellSize
                let high = Vector3((float32 failure.X + 0.5f) * size, 0.0f, (float32 failure.Z + 0.5f) * size)
                let low = Vector3((float32 failure.LowX + 0.5f) * size, 0.0f, (float32 failure.LowZ + 0.5f) * size)
                let outward = Vector3.Normalize(low - high)
                let top = state.Heights.[state.ColumnIndex(failure.X, failure.Z)]

                while remaining > 0.0 do
                    let piece = min remaining Tuning.SpillClumpKg
                    remaining <- remaining - piece

                    let jitter =
                        Vector3(
                            (Rng.nextFloat32 &rng - 0.5f) * size,
                            Rng.nextFloat32 &rng * 0.3f,
                            (Rng.nextFloat32 &rng - 0.5f) * size
                        )

                    this.SpawnClump(
                        Vector3(low.X, top + 0.05f, low.Z) + jitter,
                        outward * (0.3f + Rng.nextFloat32 &rng * 0.6f),
                        piece,
                        Volume.materialOfByte failure.MaterialByte
                    )

            wallFailures.Clear()
            moistureCursor <- Moisture.tick state state.WaterTableHeight moistureCursor
            this.CompactionTick state
            this.RockTick state
            physics.SwapDirtyTiles(state, World.MeshSwapBudget) |> ignore
        | None -> ()

        tick <- tick + 1L

        { Tick = tick
          BodyCount = physics.BodyCount }

    /// Copy the render-relevant clump state into a shell-owned snapshot.
    /// Preallocated arrays, no allocation: the shell keeps two of these and
    /// interpolates between them by handle.
    member _.SnapshotInto(snapshot: RenderSnapshot) =
        snapshot.Tick <- tick
        let count = min clumps.Count snapshot.Capacity
        snapshot.Count <- count

        for i in 0 .. count - 1 do
            snapshot.Handles.[i] <- clumps.Ids.[i]
            snapshot.X.[i] <- clumps.PositionsX.[i]
            snapshot.Y.[i] <- clumps.PositionsY.[i]
            snapshot.Z.[i] <- clumps.PositionsZ.[i]
            snapshot.VelocityX.[i] <- clumps.VelocitiesX.[i]
            snapshot.VelocityY.[i] <- clumps.VelocitiesY.[i]
            snapshot.VelocityZ.[i] <- clumps.VelocitiesZ.[i]
            snapshot.Materials.[i] <- clumps.Materials.[i]

            let props = Tuning.soil (Volume.materialOfByte clumps.Materials.[i])
            let volume = float32 clumps.Masses.[i] / Volume.looseDensity props

            snapshot.Radius.[i] <-
                System.MathF.Cbrt(volume * 3.0f / (4.0f * System.MathF.PI))
                |> max Clumps.MinRadius
                |> min Clumps.MaxRadius

        match grains with
        | Some pool ->
            if snapshot.GrainIds.Length < pool.Capacity then
                snapshot.GrainIds <- Array.zeroCreate pool.Capacity
                snapshot.GrainMaterials <- Array.zeroCreate pool.Capacity
                snapshot.GrainPositions <- Array.zeroCreate pool.Capacity
                snapshot.GrainPrevious <- Array.zeroCreate pool.Capacity

            snapshot.GrainCount <- pool.Count
            snapshot.GrainRadius <- pool.Radius

            for i in 0 .. pool.Count - 1 do
                snapshot.GrainIds.[i] <- pool.Ids.[i]
                snapshot.GrainMaterials.[i] <- pool.Materials.[i]
                snapshot.GrainPositions.[i] <- pool.Position i
                snapshot.GrainPrevious.[i] <- pool.PreviousPosition i
        | None -> snapshot.GrainCount <- 0

        match machine with
        | Some m -> m.FillSnapshot snapshot
        | None -> snapshot.MachinePartCount <- 0

        let rockCount = min rockHandles.Count snapshot.RockPositions.Length
        snapshot.RockCount <- rockCount

        for i in 0 .. rockCount - 1 do
            snapshot.RockPositions.[i] <- physics.Simulation.Bodies.[rockHandles.[i]].Pose.Position
            snapshot.RockRadii.[i] <- rockRadii.[i]

        // Trees ride the ground they stand on (dig beside one and it sinks
        // with the bank rather than hovering).
        let treeCount = min treePositions.Count snapshot.TreePositions.Length
        snapshot.TreeCount <- treeCount

        for i in 0 .. treeCount - 1 do
            let position = treePositions.[i]
            snapshot.TreePositions.[i] <- Vector3(position.X, surfaceHeight position.X position.Z, position.Z)
            snapshot.TreeHeights.[i] <- treeHeights.[i]

    interface System.IDisposable with
        member _.Dispose() =
            if grainThreads.IsValueCreated then
                grainThreads.Value.Dispose()

            (physics :> System.IDisposable).Dispose()

[<RequireQualifiedAccess>]
module Sim =
    /// Pinned thread count for same-machine determinism (never
    /// Environment.ProcessorCount directly — a replay on the same box must
    /// use the same count).
    let defaultThreadCount = 4

    let createWorld seed = new World(seed, defaultThreadCount, None)

    /// Standard soil test bed: 32×32 m at 0.25 m cells, 8 m tall, 2 m of soil.
    let defaultSoilConfig =
        { CellSize = 0.25f
          CellsX = 128
          CellsY = 32
          CellsZ = 128 }

    let createSoilWorld seed mat groundHeight =
        new World(seed, defaultThreadCount, Some(FlatSoil(defaultSoilConfig, mat, groundHeight)))

    /// The sandbox: 64×64 m rolling terrain — grass meadows, sand and
    /// gravel patches, wet lowlands over a water table, clay underneath.
    let sandboxSoilConfig =
        { CellSize = 0.25f
          CellsX = 256
          CellsY = 48
          CellsZ = 256 }

    let createTerrainWorld seed =
        new World(seed, defaultThreadCount, Some(TerrainSoil(sandboxSoilConfig, int seed, 3.2f, 1.6f)))

    /// Load a save written by World.Save. The arm respawns in its parked
    /// pose (poses of five constrained bodies aren't worth serializing);
    /// terrain, ledger, machine placement, and rocks round-trip exactly.
    let loadWorld (seed: uint64) (path: string) =
        use stream = System.IO.File.OpenRead path
        use reader = new System.IO.BinaryReader(stream)

        // GRAV2 saves predate heading, trees and the site layout.
        let version =
            match reader.ReadString() with
            | "GRAV3" -> 3
            | "GRAV2" -> 2
            | _ -> failwith "not a Gravemaskin save"

        let config =
            { CellSize = reader.ReadSingle()
              CellsX = reader.ReadInt32()
              CellsY = reader.ReadInt32()
              CellsZ = reader.ReadInt32() }

        let state = SoilState(config)

        let readCompressed (target: byte[]) =
            let length = reader.ReadInt32()
            let compressed = reader.ReadBytes length
            use buffer = new System.IO.MemoryStream(compressed)

            use deflate =
                new System.IO.Compression.DeflateStream(buffer, System.IO.Compression.CompressionMode.Decompress)

            let mutable offset = 0
            let mutable read = 1

            while read > 0 && offset < target.Length do
                read <- deflate.Read(target, offset, target.Length - offset)
                offset <- offset + read

        readCompressed state.Occupancy
        readCompressed state.Material
        readCompressed state.Compaction
        readCompressed state.Moisture
        state.WaterTableHeight <- reader.ReadSingle()

        for i in 0 .. MaterialCount - 1 do
            state.Ledger.[i] <- reader.ReadDouble()
            state.Unbanked.[i] <- reader.ReadDouble()

        for z in 0 .. config.CellsZ - 1 do
            for x in 0 .. config.CellsX - 1 do
                Volume.refreshColumnHeight state x z

        let world = new World(seed, defaultThreadCount, Some(PrebuiltSoil state))

        if reader.ReadBoolean() then
            let name = reader.ReadString()
            let x = reader.ReadSingle()
            let z = reader.ReadSingle()
            let yaw = if version >= 3 then reader.ReadSingle() else 0.0f

            world.SpawnMachineRig(Tuning.rigByName name, System.Numerics.Vector3(x, 0.0f, z), yaw)
            |> ignore

        let rockCount = reader.ReadInt32()

        for _ in 1..rockCount do
            let x = reader.ReadSingle()
            let y = reader.ReadSingle()
            let z = reader.ReadSingle()
            let radius = reader.ReadSingle()
            let exposed = reader.ReadBoolean()
            world.AddRock(System.Numerics.Vector3(x, y, z), radius, exposed)

        if version >= 3 then
            let treeCount = reader.ReadInt32()

            for _ in 1..treeCount do
                let x = reader.ReadSingle()
                let z = reader.ReadSingle()
                world.AddTree(x, z, reader.ReadSingle())

            if reader.ReadBoolean() then
                let read () = reader.ReadSingle()

                let site =
                    { WorldX = read ()
                      WorldZ = read ()
                      YardX = read ()
                      YardZ = read ()
                      PadHeight = read ()
                      PitMinX = read ()
                      PitMinZ = read ()
                      PitMaxX = read ()
                      PitMaxZ = read ()
                      PitDepth = read ()
                      CabinX = read ()
                      CabinZ = read () }

                state.Site <- ValueSome site

                Bepu.addStaticBox
                    world.Physics.Simulation
                    (System.Numerics.Vector3(site.CabinX, site.PadHeight + 1.25f, site.CabinZ))
                    (System.Numerics.Vector3(5.0f, 2.5f, 2.4f))
                |> ignore

        world
