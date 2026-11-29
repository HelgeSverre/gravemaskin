module Gravemaskin.Tests.DigTests

open System
open System.Numerics
open Xunit
open Gravemaskin

let private inp b s bk sw =
    { InputFrame.empty with
        Boom = b
        Stick = s
        Bucket = bk
        Swing = sw }

let private digWorld (mat: SoilMaterial) =
    let world = TestKit.soilWorld mat
    let machine = world.SpawnMachine(Vector3(8.0f, 0.0f, 8.0f))
    TestKit.stepAll 60 InputFrame.empty world |> ignore
    world, machine

[<Fact>]
[<Trait("Category", "Integration")>]
let ``full dig-swing-dump cycle: payload fills, pours out, mass conserved`` () =
    let world, machine = digWorld Topsoil
    use _ = world
    let state = world.SoilState.Value

    // Chaotic scripted digs shift a few cm between code versions; probe the
    // whole reach region, not one point.
    let regionMin () =
        let mutable lowest = infinityf

        for x in 38..52 do
            for z in 26..38 do
                lowest <- min lowest state.Heights.[state.ColumnIndex(x, z)]

        lowest

    let startSurface = regionMin ()

    // The real dig stroke (script validated interactively; the assertions
    // are the contract): boom down with the bucket OPEN so the teeth bite,
    // crowd the bench, then curl through the face — the mouth gate only
    // fills while soil shears over the lip into the bowl, and the tilted
    // shell only retains once the mouth passes horizontal.
    TestKit.stepAll 90 (inp -1.0f 0.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 120 (inp 0.0f -1.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 180 (inp 0.0f -0.5f -1.0f 0.0f) world |> ignore

    Assert.True(machine.BucketLoadKg > 20.0, $"bucket should fill while digging: {machine.BucketLoadKg} kg")

    let dugSurface = regionMin ()
    Assert.True(dugSurface < startSurface - 0.12f, $"a hole should form: {startSurface} -> {dugSurface}")

    // Lift clear of the trench (the bucket cannot swing through its
    // walls), swing away, open the bucket, let everything settle.
    TestKit.stepAll 200 (inp 1.0f 0.0f -0.3f 0.0f) world |> ignore
    TestKit.stepAll 100 (inp 0.0f 0.0f 0.0f 1.0f) world |> ignore
    let loadBeforeDump = machine.BucketLoadKg
    TestKit.stepAll 250 (inp 0.0f 0.0f 1.0f 0.0f) world |> ignore
    Assert.True(machine.BucketLoadKg < loadBeforeDump * 0.1, $"bucket should pour out: {machine.BucketLoadKg} kg left")

    TestKit.stepAll 300 InputFrame.empty world |> ignore
    let error = TestKit.conservationError world
    Assert.True(error < 1e-6, $"end-to-end conservation including the load scalar: {error}")

[<Fact>]
let ``payload makes the bucket heavier for the hydraulics`` () =
    let world, machine = digWorld Topsoil
    use _ = world
    // Dig until loaded: bite, crowd the bench, curl through to fill.
    TestKit.stepAll 90 (inp -1.0f 0.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 120 (inp 0.0f -1.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 180 (inp 0.0f -0.5f -1.0f 0.0f) world |> ignore
    Assert.True(machine.BucketLoadKg > 20.0)
    // The inertia refresh must have pushed the payload into the body.
    let inertia = world.Physics.Simulation.Bodies.[machine.Bucket].LocalInertia
    let effectiveMass = 1.0f / inertia.InverseMass
    Assert.True(effectiveMass > 60.0f, $"bucket body should weigh bucket+payload: {effectiveMass} kg")

[<Fact>]
let ``the machine jacks its own front up on the arm (emergent self-lift)`` () =
    // Crowd the stick into rigid ground: the crowd force exceeds the
    // machine's front-weight leverage, so the chassis rotates up on the arm.
    // No special-case code — force caps and gravity.
    let world = Sim.createWorld TestKit.defaultSeed
    use _ = world
    let machine = world.SpawnMachine(Vector3.Zero)
    TestKit.stepAll 60 InputFrame.empty world |> ignore
    TestKit.stepAll 250 (inp 0.0f -1.0f 0.0f 0.0f) world |> ignore
    Assert.True(machine.ChassisTilt > 0.25f, $"stick-crowd should lift the front: tilt {machine.ChassisTilt}")

[<Fact>]
let ``deep wet sand stalls the stick while the swing keeps moving`` () =
    // FEE resistance in a deep cohesive cut exceeds the stick's torque cap;
    // swing is on its own circuit and keeps its speed — the flow model and
    // force caps interacting, per the MVP gate.
    let world, machine = digWorld WetSand
    use _ = world
    // Bury the edge deep with the bucket OPEN (teeth pointing down bite;
    // a pre-curled shell just rides the surface).
    TestKit.stepAll 220 (inp -1.0f 0.0f 0.0f 0.0f) world |> ignore

    let mutable stallSeen = false
    let tipBefore = machine.BucketTipPosition

    for _ in 1..300 do
        // Crowd + curl together (the real dig stroke): the curl keeps the
        // tilted shell's edge engaged while the stick drives the cut.
        world.Step(inp 0.0f -1.0f -0.6f 0.3f) |> ignore

        if world.Events.Contains HydraulicStall then
            stallSeen <- true

    Assert.True(stallSeen, "deep cohesive cut should stall a cylinder at some point")

    // The cut pins the BUCKET: 5 s of full crowd in free air sweeps the
    // teeth ~2 m; in the cut they barely creep. (Measured at the teeth, not
    // the stick joint: with spoil staying in the hole the machine jacks its
    // front up over the anchored bucket, which turns the joint without the
    // edge going anywhere.)
    let tipMoved = Vector3.Distance(machine.BucketTipPosition, tipBefore)
    Assert.True(tipMoved < 1.0f, $"the teeth should be pinned by the cut: moved {tipMoved} m")

    // Flow independence (not mechanical — a buried arm really does anchor
    // the swing): the saturated dig circuit never starves the swing's own.
    Assert.Equal(1.0f, machine.GrantedScale Hydraulics.Swing)

[<Fact>]
let ``digging under the machine's own tracks drops it onto the new surface`` () =
    let world, machine = digWorld Topsoil
    use _ = world
    let chassisRef = world.Physics.Simulation.Bodies.[machine.Chassis]
    let before = chassisRef.Pose.Position

    // Carve the ground out from under the tracks — wide enough that the
    // chassis corners can't bridge the hole (they really do otherwise).
    for tick in 0..149 do
        if tick % 5 = 0 then
            let y = 1.9f - float32 tick * 0.004f
            world.CarveSphere(Vector3(before.X - 0.5f, y, before.Z), 1.2f) |> ignore
            world.CarveSphere(Vector3(before.X + 0.5f, y, before.Z), 1.2f) |> ignore

        world.Step InputFrame.empty |> ignore

    TestKit.stepAll 200 InputFrame.empty world |> ignore
    let after = chassisRef.Pose.Position
    let surface = Soil.surfaceHeight world.SoilState.Value after.X after.Z

    Assert.True(after.Y < before.Y - 0.1f, $"machine should sink into its own excavation: {before.Y} -> {after.Y}")
    Assert.True(after.Y > surface - 0.5f, $"but never fall through: y {after.Y} vs surface {surface}")
    Assert.True(TestKit.conservationError world < 1e-6)

/// The gameplay pipeline end to end: machine + soil + FEE + payload +
/// compaction + rocks, hashed. This is the determinism claim's real gate —
/// pose-only and soil-only sessions each miss half the system.
let private runMachineDigSession (ticks: int) =
    let world = TestKit.soilWorld Topsoil
    let machine = world.SpawnMachine(Vector3(8.0f, 0.0f, 8.0f))
    world.SeedRocks 6
    use _ = world
    ignore machine

    for tick in 0 .. ticks - 1 do
        let frame =
            match (tick / 90) % 5 with
            | 0 -> inp 0.0f 0.0f -1.0f 0.0f
            | 1 -> inp -1.0f 0.0f -0.4f 0.0f
            | 2 -> inp 0.0f -1.0f -0.6f 0.0f
            | 3 -> inp 1.0f 0.0f 1.0f 0.6f
            | _ ->
                { inp 0.0f 0.0f 0.0f 0.0f with
                    LeftTrack = 1.0f
                    RightTrack = -0.5f }

        world.Step { frame with Sequence = int64 tick } |> ignore

    struct (world.Physics.HashBodyPoses(), TestKit.hashSoil world)

[<Fact>]
let ``1k machine-digging ticks: poses AND soil bit-identical across runs`` () =
    let struct (poses1, soil1) = runMachineDigSession 1_000
    let struct (poses2, soil2) = runMachineDigSession 1_000
    Assert.Equal(poses1, poses2)
    Assert.Equal(soil1, soil2)

[<Fact>]
[<Trait("Category", "Integration")>]
let ``10k machine-digging ticks: poses AND soil bit-identical across runs`` () =
    let struct (poses1, soil1) = runMachineDigSession 10_000
    let struct (poses2, soil2) = runMachineDigSession 10_000
    Assert.Equal(poses1, poses2)
    Assert.Equal(soil1, soil2)

[<Fact>]
let ``digging a loaded world still allocates nothing`` () =
    let world, _ = digWorld Topsoil
    use _ = world
    TestKit.stepAll 60 (inp 0.0f 0.0f -1.0f 0.0f) world |> ignore
    TestKit.stepAll 300 (inp -0.5f -0.5f -0.5f 0.2f) world |> ignore
    GC.Collect()
    GC.WaitForPendingFinalizers()
    GC.Collect()
    let gen0 = GC.CollectionCount 0
    // CollectionCount alone lets sub-budget leaks hide for years (review
    // finding: a 24 B/tick closure passed every gate). Measure actual bytes.
    let bytesBefore = GC.GetAllocatedBytesForCurrentThread()

    for tick in 0..599 do
        let phase = (tick / 100) % 4

        let frame =
            match phase with
            | 0 -> inp 0.0f -1.0f -0.6f 0.0f
            | 1 -> inp 1.0f 0.0f -0.3f 0.0f
            | 2 -> inp 0.0f 0.0f 1.0f 0.5f
            | _ -> inp -1.0f 0.5f 0.0f -0.5f

        world.Step frame |> ignore

    let allocated = GC.GetAllocatedBytesForCurrentThread() - bytesBefore
    Assert.Equal(gen0, GC.CollectionCount 0)

    // Byte-exact gate only in Release: Debug F# codegen allocates closures
    // the optimizer removes. `just perf` runs this in Release.
    if TestKit.isReleaseBuild then
        Assert.True(allocated < 2048L, $"steady-state digging allocated {allocated} bytes over 600 ticks")

[<Fact>]
let ``a curled bucket physically cradles a clump-sized body`` () =
    // The open-plate compound at work: drop a ball into a deep-curled
    // bucket held off the ground — it must stay in the bucket, not roll out.
    let world = Sim.createWorld TestKit.defaultSeed
    use _ = world
    let machine = world.SpawnMachine(Vector3.Zero)
    TestKit.stepAll 60 InputFrame.empty world |> ignore
    // Raise the boom, then curl deep.
    TestKit.stepAll 180 (inp 1.0f 0.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 240 (inp 0.0f 0.0f -1.0f 0.0f) world |> ignore
    Assert.True(machine.BucketAngle < -1.5f, $"bucket should be curled: {machine.BucketAngle}")

    // Spawn inside the cavity (the compound's COM sits in it), with a
    // nudge toward the opening's interior — a vertical drop from above can
    // glance off a plate edge and miss.
    let bucketRef = world.Physics.Simulation.Bodies.[machine.Bucket]

    let dropPoint =
        bucketRef.Pose.Position
        + Vector3.Transform(Vector3(-0.05f, 0.08f, 0.0f), bucketRef.Pose.Orientation)

    let ball = Bepu.addDynamicSphere world.Physics.Simulation dropPoint 0.09f 8.0f
    TestKit.stepAll 300 (inp 0.0f 0.0f 0.0f 0.0f) world |> ignore

    let ballPosition = world.Physics.Simulation.Bodies.[ball].Pose.Position
    let bucketCenter = world.Physics.Simulation.Bodies.[machine.Bucket].Pose.Position
    let distance = Vector3.Distance(ballPosition, bucketCenter)
    Assert.True(distance < 0.55f, $"the ball should rest IN the bucket: {distance} m from center")
    Assert.True(ballPosition.Y > 0.5f, $"held aloft, not on the ground: y {ballPosition.Y}")

[<Fact>]
let ``a dumped pile can be dug up again`` () =
    // Dumped soil is ordinary (loose) ground: the same cut that digs the
    // bank reloads the bucket from the pile.
    let world, machine = digWorld Topsoil
    use _ = world
    // Fill by digging (bite, crowd, curl through — the real stroke), dump
    // nearby to make a loose pile, then re-scoop it.
    TestKit.stepAll 90 (inp -1.0f 0.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 120 (inp 0.0f -1.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 180 (inp 0.0f -0.5f -1.0f 0.0f) world |> ignore
    Assert.True(machine.BucketLoadKg > 20.0)
    TestKit.stepAll 200 (inp 1.0f 0.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 280 (inp 0.0f 0.0f 1.0f 0.0f) world |> ignore
    let afterDump = machine.BucketLoadKg
    Assert.True(afterDump < 5.0, $"dumped: {afterDump} kg left")

    // Bring the bucket down into the spill and curl: the same validated
    // stroke that dug the bank, aimed at the loose spoil. (A bespoke
    // open-loop descent hovered above the hole once the payload mass — and
    // so the resting pose — shifted by a few kilograms.)
    TestKit.stepAll 90 (inp -1.0f 0.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 120 (inp 0.0f -1.0f 0.0f 0.0f) world |> ignore
    TestKit.stepAll 180 (inp 0.0f -0.5f -1.0f 0.0f) world |> ignore

    Assert.True(
        machine.BucketLoadKg > afterDump + 5.0,
        $"re-scooping the pile should refill the payload: {machine.BucketLoadKg} kg"
    )
    Assert.True(TestKit.conservationError world < 1e-6)

[<Fact>]
let ``the cut is force-gated in clay and free in topsoil`` () =
    // Phase 2A: removal is limited by what the cylinders can shear. Clay's
    // demand exceeds the relief-derived capability during the stroke, so the
    // gate must bind; topsoil's does not.
    let stroke (material: SoilMaterial) =
        let world = TestKit.soilWorld material
        use _ = world
        let machine = world.SpawnMachine(Vector3(8.0f, 0.0f, 8.0f))
        let sample = TelemetrySample()
        let mutable cutting = 0
        let mutable limited = 0
        let mutable overshoot = 0.0

        let run (ticks: int) (frame: InputFrame) =
            for _ in 1..ticks do
                world.Step frame |> ignore
                world.CaptureTelemetry sample

                if sample.CutDepth > 0.02f then
                    cutting <- cutting + 1

                    if sample.CutGate < 0.99f then
                        limited <- limited + 1

                    overshoot <- max overshoot (float sample.CutResistance - float sample.CutAvailable)

        run 90 (inp -1.0f 0.0f 0.0f 0.0f)
        run 120 (inp 0.0f -1.0f 0.0f 0.0f)
        run 180 (inp 0.0f -0.5f -1.0f 0.0f)

        struct (float limited / float (max cutting 1), machine.BucketLoadKg, overshoot)

    let struct (clayLimited, clayLoad, clayOvershoot) = stroke Clay
    let struct (soilLimited, soilLoad, soilOvershoot) = stroke Topsoil

    Assert.True(clayLimited > 0.2, $"clay cut should be force-limited: {clayLimited} of the stroke")
    Assert.True(soilLimited < 0.2, $"topsoil cut should be nearly free: {soilLimited} of the stroke")

    // Newton's third law, as an invariant: the reaction applied to the bucket
    // never exceeds what the cylinders can deliver (1 N of float tolerance).
    Assert.True(clayOvershoot <= 1.0, $"soil reaction exceeded capability by {clayOvershoot} N")
    Assert.True(soilOvershoot <= 1.0, $"soil reaction exceeded capability by {soilOvershoot} N")

    // Cutting less per bite does not stop the bucket filling over a stroke.
    Assert.True(clayLoad > 20.0, $"clay bucket should still fill: {clayLoad} kg")
    Assert.True(soilLoad > 20.0, $"topsoil bucket should fill: {soilLoad} kg")

    // Known limitation, measured and NOT asserted as fixed: gating the
    // removed volume does not gate tool PENETRATION. The teeth are not
    // colliders, so the arm can still sink into soil it cannot shear; only
    // the rate of removal responds to force. Blocking the tool needs a
    // cutting-edge contact (see docs/physics-fidelity.md, Phase 2A).
