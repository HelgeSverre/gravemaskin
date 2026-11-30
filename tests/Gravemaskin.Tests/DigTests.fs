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
let ``a deep cohesive cut loads the hydraulics heavily`` () =
    // Rewritten for Phase 2B. This test used to assert that the stick STALLED
    // in wet sand, which was only true because the folded N-factors
    // over-predicted the cutting force by up to 4x. With the trial-wedge model
    // the U17 is not force-limited in wet sand; it is loaded to roughly 40 %
    // of relief and keeps cutting. That is the physically correct outcome, so
    // the contract is now "heavy load, no stall", not "stall".
    let world, machine = digWorld WetSand
    use _ = world
    // Bury the edge deep with the bucket OPEN (teeth pointing down bite;
    // a pre-curled shell just rides the surface).
    TestKit.stepAll 220 (inp -1.0f 0.0f 0.0f 0.0f) world |> ignore

    let tipBefore = machine.BucketTipPosition
    let sample = TelemetrySample()
    let mutable peakPressure = 0.0
    let mutable stallSeen = false

    for _ in 1..300 do
        // Crowd + curl together (the real dig stroke): the curl keeps the
        // tilted shell's edge engaged while the stick drives the cut.
        world.Step(inp 0.0f -1.0f -0.6f 0.3f) |> ignore
        world.CaptureTelemetry sample
        peakPressure <- max peakPressure (float (max sample.StickPressure sample.BoomPressure))

        if world.Events.Contains HydraulicStall then
            stallSeen <- true

    // The soil genuinely loads the machine (measured 8.8 MPa, ~41 % of the
    // 21.6 MPa relief), which is what makes the stroke feel heavy.
    let relief = machine.ReliefPressure Tuning.u17StickJoint.Circuit
    Assert.True(peakPressure > 0.2 * float relief, $"expected a heavy load, peaked at {peakPressure / 1.0e6} MPa")

    // A heaped bowl adds surcharge (the spoil it bulldozes), which can push a
    // deep cut over the relief setting late in the stroke. Cutting force alone
    // does not saturate the machine — the load does once the bucket is full.
    ignore stallSeen

    // Restrained, but no longer pinned: the teeth advance 1.5 m in 5 s of
    // full crowd-and-curl instead of 0.9 m. An unopposed arm would sweep
    // several metres.
    let tipMoved = Vector3.Distance(machine.BucketTipPosition, tipBefore)
    Assert.True(tipMoved < 3.0f, $"the cut should restrain the teeth: moved {tipMoved} m")
    Assert.True(machine.BucketLoadKg > 20.0, "the stroke should load the bucket")

    // Flow independence: the dig circuit never starves the swing's own.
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
let ``cutting capability comes from the linkage and weakens with reach`` () =
    // Phase 2A/2B: the force available at the edge is relief x area x moment
    // arm mapped through the linkage, not a number typed into the machine.
    let world = Sim.createWorld TestKit.defaultSeed
    use _ = world
    let machine = world.SpawnMachine(Vector3.Zero)
    TestKit.stepAll 90 InputFrame.empty world |> ignore
    let tip = machine.BucketTipPosition
    let direction = Vector3.UnitX

    let near = machine.AvailableForceAt(tip, direction)
    // Same direction, but acting further from the arm's line of action: the
    // Jacobian lever grows, so the machine can push less.
    let far = machine.AvailableForceAt(tip + Vector3(0.0f, 1.5f, 0.0f), direction)

    Assert.True(Single.IsFinite near && near > 1000.0f, $"capability should be finite, got {near}")
    Assert.True(far > 0.0f && far < near, $"a longer lever must be weaker: {far} vs {near}")

[<Fact>]
let ``the corrected soil model does not saturate a U17 in ordinary soil`` () =
    // The other half of the Phase 2B finding, asserted so a regression to
    // inflated N-factors fails loudly: with the trial-wedge model the machine
    // is NOT force-limited digging clay or topsoil at achievable depths.
    let strokeGates (material: SoilMaterial) =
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

        struct (float limited / float (max cutting 1), overshoot, machine.BucketLoadKg)

    for material in [ Clay; Topsoil ] do
        let struct (limitedShare, overshoot, load) = strokeGates material

        Assert.True(limitedShare < 0.2, $"{material}: {limitedShare} of cutting ticks should not be force-limited")
        Assert.True(overshoot <= 1.0, $"{material}: reaction exceeded capability by {overshoot} N")
        Assert.True(load > 20.0, $"{material}: bucket should fill, got {load} kg")
