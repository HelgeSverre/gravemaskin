namespace Gravemaskin

open System
open System.Collections.Generic
open System.Numerics
open BepuPhysics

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
    // Scenery: trees are kinematic trunks that can be uprooted into dynamic
    // bodies; props are physical cones, stakes, crates, barrels, and modular
    // destructible cabin panels.
    let treePositions = ResizeArray<Vector3>(96)
    let treeHeights = ResizeArray<float32>(96)
    let treeHandles = ResizeArray<BepuPhysics.BodyHandle>(96)
    let treeAnchored = ResizeArray<bool>(96)
    let treeBaseGround = ResizeArray<float32>(96)
    let propHandles = ResizeArray<BepuPhysics.BodyHandle>(64)
    let propSizes = ResizeArray<Vector3>(64)
    let propMasses = ResizeArray<float32>(64)
    let propColors = ResizeArray<Vector3>(64)
    let propKinds = ResizeArray<byte>(64)
    let propAnchored = ResizeArray<bool>(64)
    // Teardown-style fine-voxel destructible bodies + flying debris chips.
    let voxelBodies = ResizeArray<VoxelBody>(128)
    let voxelChips = ResizeArray<VoxelChip>(512)
    let mutable nextVoxelId = 1

    let allocVoxelId () =
        let id = nextVoxelId
        nextVoxelId <- nextVoxelId + 1
        id

    /// Closed once: a fresh closure per tick would break the zero-alloc gate.
    let allocVoxelIdF: unit -> int = allocVoxelId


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
    member _.SpawnMachineRig(rig: MachineRig, position: Vector3, yaw: float32) =
        let ground = surfaceHeight position.X position.Z
        let spawned = Machine(physics, rig, Vector3(position.X, ground + 0.01f, position.Z), yaw)
        machine <- Some spawned
        spawned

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

                            spillPending.[materialIndex] <-
                                spillPending.[materialIndex] + carveScratch.[materialIndex] - absorbed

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

            // The shell ploughs loose spoil: a berm or dumped pile is not a
            // wall. Whatever loose soil the bucket body overlaps is pushed
            // off ahead of its motion — so the bucket can sweep, grade and
            // backfill, and never jams against its own windrow.
            let bucketBody = physics.Simulation.Bodies.[m.Bucket]
            let bodyCenter = bucketBody.Pose.Position
            let ploughRadius = Tuning.PloughRadius * scale
            Array.fill carveScratch 0 MaterialCount 0.0
            let mutable ploughed = 0.0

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

                for pieceIndex in 1..pieces do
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
            for side in 0..1 do
              for trackPoint in 0..2 do
                if System.MathF.Abs(m.TrackAxis side) > 0.15f then
                    let point = m.TrackContactPointAt(side, trackPoint)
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

    /// Plant one tree: a kinematic trunk that blocks the machine until
    /// undermined by digging or struck hard enough to uproot.
    member _.AddTree(x: float32, z: float32, height: float32) =
        let ground = surfaceHeight x z
        let trunkLen = height * 0.7f
        let handle =
            Bepu.addKinematicCylinder
                physics.Simulation
                (Vector3(x, ground + trunkLen * 0.5f, z))
                (0.06f * height)
                trunkLen

        treePositions.Add(Vector3(x, ground, z))
        treeHeights.Add height
        treeHandles.Add handle
        treeAnchored.Add true
        treeBaseGround.Add ground

    member _.TreeCount = treePositions.Count

    /// Add one independent dynamic prop (cones, barrels).
    member _.AddDynamicProp(position: Vector3, size: Vector3, mass: float32, color: Vector3, kind: PropKind) =
        let h = Bepu.addDynamicBox physics.Simulation position size mass
        let mutable bodyRef = physics.Simulation.Bodies.[h]
        bodyRef.Awake <- false
        propHandles.Add h
        propSizes.Add size
        propMasses.Add mass
        propColors.Add color
        propKinds.Add(byte kind)
        propAnchored.Add false

    /// Register a Teardown-style VoxelBody and build its greedy BEPU Compound collider.
    member _.AddVoxelBody(body: VoxelBody) =
        if body.RebuildBody(physics.Simulation, physics.Pool, None, BodyVelocity()) then
            voxelBodies.Add body

    member _.VoxelBodies: IReadOnlyList<VoxelBody> = voxelBodies
    member _.RockCount = rockHandles.Count
    member _.RockPositionAt(i: int) = physics.Simulation.Bodies.[rockHandles.[i]].Pose.Position
    member _.RockExposedAt(i: int) = rockExposed.[i]

    /// Dress the job site: spruce on the open ground, seated boulders on the
    /// surface, Teardown-style fine-voxel structures (cabin, brick wall, crates,
    /// pit stakes), and knockable cones and barrels. No-op without a site.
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

                if
                    Terrain.isOpenGround site x z
                    && surfaceHeight x z > state.WaterTableHeight + 0.35f
                    && rockHandles.Count < 120
                then
                    this.AddRock(Vector3(x, surfaceHeight x z + radius * 0.15f, z), radius, false)

            // ---- 1. Teardown-style fine-voxel Site Cabin (~2,200 voxels @ 16 cm) ----
            let cx, cz, cy = site.CabinX, site.CabinZ, site.PadHeight
            let cabin = VoxelStructures.createCabin (allocVoxelId ()) (Vector3(cx, cy, cz))
            this.AddVoxelBody cabin

            // ---- 2. Brick retaining wall (480 voxels @ 15 cm) ----
            let wallOrigin = Vector3(cx + 4.2f, surfaceHeight (cx + 4.8f) (cz - 0.6f), cz - 0.75f)
            this.AddVoxelBody(VoxelStructures.createBrickWall (allocVoxelId ()) wallOrigin)

            // ---- 3. Hollow wooden shipping crates (~190 voxels each @ 12 cm) ----
            for (dx, dz) in [| -3.6f, 0.5f; -3.6f, -0.7f |] do
                let x, z = cx + dx, cz + dz
                this.AddVoxelBody(VoxelStructures.createCrate (allocVoxelId ()) (Vector3(x, surfaceHeight x z, z)))

            // ---- 4. Slender voxel pit stakes (11 voxels each @ 8.5 cm) ----
            let midX = (site.PitMinX + site.PitMaxX) * 0.5f
            let midZ = (site.PitMinZ + site.PitMaxZ) * 0.5f
            let stakePoints =
                [| site.PitMinX, site.PitMinZ
                   midX, site.PitMinZ
                   site.PitMaxX, site.PitMinZ
                   site.PitMaxX, midZ
                   site.PitMaxX, site.PitMaxZ
                   midX, site.PitMaxZ
                   site.PitMinX, site.PitMaxZ
                   site.PitMinX, midZ |]

            for sIdx in 0 .. stakePoints.Length - 1 do
                let sx, sz = stakePoints.[sIdx]
                this.AddVoxelBody(VoxelStructures.createStake (allocVoxelId ()) (10 + sIdx) (Vector3(sx, surfaceHeight sx sz, sz)))

            // ---- 5. Knockable traffic cones & steel barrels ----
            for (dx, dz) in [| 6.6f, -3.4f; 6.6f, 1.4f; 5.4f, -3.4f; 5.4f, 1.4f |] do
                let x = site.YardX + dx
                let z = site.YardZ + dz
                this.AddDynamicProp(Vector3(x, surfaceHeight x z + 0.27f, z), Vector3(0.34f, 0.54f, 0.34f), 5.0f, Vector3(0.95f, 0.33f, 0.04f), PropKind.Cone)

            for (dx, dz) in [| 3.2f, -0.6f; 3.2f, 0.2f; 3.8f, -0.2f |] do
                let x = cx + dx
                let z = cz + dz
                this.AddDynamicProp(Vector3(x, surfaceHeight x z + 0.44f, z), Vector3(0.56f, 0.88f, 0.56f), 32.0f, Vector3(0.20f, 0.38f, 0.52f), PropKind.Barrel)
        | _ -> ()

    /// Free a standing trunk from its roots (kinematic → dynamic).
    member private _.UprootTree(i: int, impulse: Vector3) =
        if treeAnchored.[i] then
            treeAnchored.[i] <- false
            let h = treeHeights.[i]
            let shape = BepuPhysics.Collidables.Cylinder(0.06f * h, h * 0.7f)
            let mutable inertia = shape.ComputeInertia(45.0f * h)
            physics.Simulation.Bodies.SetLocalInertia(treeHandles.[i], &inertia)
            let mutable bodyRef = physics.Simulation.Bodies.[treeHandles.[i]]
            bodyRef.Awake <- true

            if impulse.LengthSquared() > 1e-4f then
                bodyRef.ApplyLinearImpulse impulse

    /// Teardown-style voxel carving, connected-component splitting, impact
    /// fracture, debris chip simulation, and uprootable trees.
    member private this.PropTick(state: SoilState) =
        let dt = Tuning.FixedDt

        // 1. Step flying voxel debris chips (gravity + simple ground bounce).
        let mutable ci = 0

        while ci < voxelChips.Count do
            let c = voxelChips.[ci]
            let age = c.Age + dt

            if age > 5.5f then
                voxelChips.[ci] <- voxelChips.[voxelChips.Count - 1]
                voxelChips.RemoveAt(voxelChips.Count - 1)
            else
                let mutable vel = c.Velocity + Vector3(0.0f, -9.81f * dt, 0.0f)
                let mutable pos = c.Position + vel * dt
                let ground = Soil.surfaceHeight state pos.X pos.Z + c.Size * 0.5f

                if pos.Y < ground then
                    pos.Y <- ground
                    vel.Y <- -vel.Y * 0.25f
                    vel.X <- vel.X * 0.65f
                    vel.Z <- vel.Z * 0.65f

                voxelChips.[ci] <-
                    { Position = pos
                      Velocity = vel
                      Color = c.Color
                      Size = c.Size
                      Age = age }

                ci <- ci + 1

        let hasMachine, tipPos, tipVel, tipSpeed, bucketPos, chassisPos, chassisSpeed, mScale =
            match machine with
            | Some m ->
                let tv = m.CuttingEdgeVelocity
                let chRef = physics.Simulation.Bodies.[m.Chassis]
                let bkPos = physics.Simulation.Bodies.[m.Bucket].Pose.Position
                true, m.BucketTipPosition, tv, tv.Length(), bkPos, chRef.Pose.Position, chRef.Velocity.Linear.Length(), m.Rig.Scale
            | None -> false, Vector3.Zero, Vector3.Zero, 0.0f, Vector3.Zero, Vector3.Zero, 0.0f, 1.0f

        let mutable brokeAny = false
        let initialCount = voxelBodies.Count

        for i in 0 .. initialCount - 1 do
            let body = voxelBodies.[i]

            if body.HasBody && body.SolidCount > 0 then
                let bodyRef = physics.Simulation.Bodies.[body.BodyHandle]
                let pose = bodyRef.Pose
                let mutable needsSplit = false

                // Soil undermining check on anchored structures (amortized).
                if body.IsAnchored && (int (tick % 12L) = i % 12) then
                    let drop = if body.StructureTag >= 10 && body.StructureTag < 20 then 0.20f else 0.35f
                    if body.CheckSoilSupport(pose, surfaceHeightF, drop) then
                        needsSplit <- true

                // Bucket / chassis carving into fine voxels.
                if hasMachine then
                    let broadR = body.BoundingRadius + 1.2f * mScale

                    if Vector3.Distance(tipPos, pose.Position) < broadR || Vector3.Distance(bucketPos, pose.Position) < broadR then
                        if tipSpeed > 0.12f then
                            let carveR = 0.42f * mScale
                            let r1 = body.CarveWorldSphere(pose, tipPos, carveR, tipSpeed, tipVel, voxelChips, &rng)
                            let r2 = body.CarveWorldSphere(pose, bucketPos, carveR * 0.9f, tipSpeed, tipVel, voxelChips, &rng)

                            if r1 + r2 > 0 then
                                needsSplit <- true
                                brokeAny <- true

                    if chassisSpeed > 0.25f && Vector3.Distance(chassisPos, pose.Position) < body.BoundingRadius + 1.35f * mScale then
                        let r3 = body.CarveWorldSphere(pose, chassisPos, 0.70f * mScale, chassisSpeed * 1.4f, bodyRef.Velocity.Linear, voxelChips, &rng)

                        if r3 > 0 then
                            needsSplit <- true
                            brokeAny <- true

                // Secondary impact fracture when a falling dynamic chunk slams the ground!
                if not body.IsAnchored then
                    let curVy = bodyRef.Velocity.Linear.Y
                    let prevVy = body.LastVelocityY
                    body.LastVelocityY <- curVy

                    if prevVy < -2.4f && curVy > prevVy + 1.8f && body.SolidCount >= 8 then
                        let impactPt = pose.Position - Vector3(0.0f, body.BoundingRadius * 0.45f, 0.0f)
                        let r = body.CarveWorldSphere(pose, impactPt, 0.38f, 1.0f, Vector3(0.0f, 1.2f, 0.0f), voxelChips, &rng)

                        if r > 0 then
                            needsSplit <- true
                            brokeAny <- true

                if needsSplit then
                    if body.SolidCount <= 0 then
                        body.Dispose(physics.Simulation, physics.Pool)
                    elif voxelBodies.Count < 96 then
                        let children = body.SplitDisconnected(physics.Simulation, physics.Pool, allocVoxelIdF)

                        for c in children do
                            voxelBodies.Add c
                    else
                        body.RebuildBody(physics.Simulation, physics.Pool, Some pose, bodyRef.Velocity) |> ignore

        // Prune fully destroyed voxel bodies.
        let mutable vi = 0

        while vi < voxelBodies.Count do
            if not voxelBodies.[vi].HasBody || voxelBodies.[vi].SolidCount <= 0 then
                voxelBodies.[vi].Dispose(physics.Simulation, physics.Pool)
                voxelBodies.RemoveAt vi
            else
                vi <- vi + 1

        if brokeAny then
            events.Add RockStruck

        // Uprootable trees: undermined roots or hard slam from the bucket.
        for i in 0 .. treeHandles.Count - 1 do
            if treeAnchored.[i] && (int (tick % 8L) = i % 8) then
                let pos = treePositions.[i]
                let ground = Soil.surfaceHeight state pos.X pos.Z

                if treeBaseGround.[i] - ground > 0.45f then
                    this.UprootTree(i, Vector3(40.0f, 0.0f, 20.0f))
                elif hasMachine && tipSpeed > 0.85f then
                    let dx = tipPos.X - pos.X
                    let dz = tipPos.Z - pos.Z

                    if dx * dx + dz * dz < 0.75f * 0.75f && tipPos.Y > ground && tipPos.Y < ground + treeHeights.[i] * 0.6f then
                        let pushDir = Vector3.Normalize(Vector3(tipVel.X, 0.2f, tipVel.Z))
                        this.UprootTree(i, pushDir * (45.0f * treeHeights.[i] * 2.0f))
                        events.Add RockStruck

    /// Expose rocks the digging uncovers (kinematic → dynamic) and raise
    /// RockStruck when the cutting edge slams one.
    member private _.RockTick(state: SoilState) =
        rockStruckCooldown <- max 0 (rockStruckCooldown - 1)

        let exposeRock (i: int) =
            if not rockExposed.[i] then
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
                    exposeRock i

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
                        // Striking a surface-seated boulder knocks it free.
                        let surface = Soil.surfaceHeight state position.X position.Z
                        if position.Y >= surface then
                            exposeRock i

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
            this.PropTick state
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

        match machine with
        | Some m -> m.FillSnapshot snapshot
        | None -> snapshot.MachinePartCount <- 0

        let rockCount = min rockHandles.Count snapshot.RockPositions.Length
        snapshot.RockCount <- rockCount

        for i in 0 .. rockCount - 1 do
            snapshot.RockPositions.[i] <- physics.Simulation.Bodies.[rockHandles.[i]].Pose.Position
            snapshot.RockRadii.[i] <- rockRadii.[i]

        // Trees: anchored trees ride the ground; uprooted trees follow their
        // dynamic BEPU body pose (position = trunk root, orientation = tilt).
        let treeCount = min treePositions.Count snapshot.TreePositions.Length
        snapshot.TreeCount <- treeCount

        for i in 0 .. treeCount - 1 do
            let height = treeHeights.[i]
            snapshot.TreeHeights.[i] <- height

            if treeAnchored.[i] then
                let position = treePositions.[i]
                snapshot.TreePositions.[i] <- Vector3(position.X, surfaceHeight position.X position.Z, position.Z)
                snapshot.TreeOrientations.[i] <- Quaternion.Identity
            else
                let pose = physics.Simulation.Bodies.[treeHandles.[i]].Pose
                let rootOffset = Vector3.Transform(Vector3(0.0f, -height * 0.35f, 0.0f), pose.Orientation)
                snapshot.TreePositions.[i] <- pose.Position + rootOffset
                snapshot.TreeOrientations.[i] <- pose.Orientation

        // Destructible/physical world props (cones, barrels).
        let propCount = min propHandles.Count snapshot.PropPositions.Length
        snapshot.PropCount <- propCount

        for i in 0 .. propCount - 1 do
            let pose = physics.Simulation.Bodies.[propHandles.[i]].Pose
            snapshot.PropPositions.[i] <- pose.Position
            snapshot.PropOrientations.[i] <- pose.Orientation
            snapshot.PropSizes.[i] <- propSizes.[i]
            snapshot.PropColors.[i] <- propColors.[i]
            snapshot.PropKinds.[i] <- propKinds.[i]
            snapshot.PropAnchored.[i] <- propAnchored.[i]

        // Teardown-style VoxelBody poses for smooth render interpolation.
        let vCount = min voxelBodies.Count snapshot.VoxelBodyIds.Length
        snapshot.VoxelBodyCount <- vCount

        for i in 0 .. vCount - 1 do
            let b = voxelBodies.[i]
            let pose = physics.Simulation.Bodies.[b.BodyHandle].Pose
            snapshot.VoxelBodyIds.[i] <- b.Id
            snapshot.VoxelBodyPositions.[i] <- pose.Position
            snapshot.VoxelBodyOrientations.[i] <- pose.Orientation

        // Flying voxel debris chips.
        let cCount = min voxelChips.Count snapshot.ChipPositions.Length
        snapshot.ChipCount <- cCount

        for i in 0 .. cCount - 1 do
            let c = voxelChips.[i]
            snapshot.ChipPositions.[i] <- c.Position
            snapshot.ChipColors.[i] <- c.Color
            snapshot.ChipSizes.[i] <- c.Size

    interface System.IDisposable with
        member _.Dispose() = (physics :> System.IDisposable).Dispose()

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
