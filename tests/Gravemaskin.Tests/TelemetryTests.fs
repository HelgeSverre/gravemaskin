module Gravemaskin.Tests.TelemetryTests

open System
open System.Numerics
open Xunit
open Gravemaskin

let private machineWorld () =
    let world = Sim.createWorld TestKit.defaultSeed
    let machine = world.SpawnMachine(Vector3.Zero)
    TestKit.stepAll 90 InputFrame.empty world |> ignore
    world, machine

[<Fact>]
let ``telemetry capture works on a world without soil`` () =
    let world, machine = machineWorld ()
    use _ = world
    let sample = TelemetrySample()
    world.CaptureTelemetry sample

    Assert.Equal(world.Tick, sample.Tick)
    Assert.True(abs (sample.BoomAngle - machine.BoomAngle) < 1e-5f, $"boom angle {sample.BoomAngle}")
    Assert.True(sample.TipSpeed >= 0.0f)
    Assert.True(Single.IsFinite sample.TipY)

[<Fact>]
let ``derived cylinder state matches the linkage geometry`` () =
    let world, machine = machineWorld ()
    use _ = world

    for index in 0..2 do
        let state = machine.CylinderState index
        let joint = machine.Joint index
        let expectedLength =
            MathF.Sqrt(
                joint.Ra * joint.Ra + joint.Rb * joint.Rb
                - 2.0f * joint.Ra * joint.Rb * MathF.Cos(state.Angle + joint.AngleOffset)
            )

        Assert.True(abs (state.Length - expectedLength) < 1e-5f, $"joint {index} length")
        Assert.True(state.MomentArm >= 0.03f, $"joint {index} arm {state.MomentArm}")
        Assert.True(state.Pressure >= 0.0f, $"joint {index} pressure {state.Pressure}")
        Assert.True(Single.IsFinite state.Pressure, $"joint {index} pressure must be finite")
        Assert.True(state.CapPressure > 1.0e6f, $"joint {index} relief {state.CapPressure}")

[<Fact>]
let ``static load pressure stays below relief for an unloaded arm`` () =
    let world, machine = machineWorld ()
    use _ = world

    for index in 0..2 do
        let state = machine.CylinderState index

        Assert.True(
            state.Pressure < state.CapPressure,
            $"joint {index} demands {state.Pressure} Pa against {state.CapPressure} Pa relief"
        )

[<Fact>]
let ``capturing telemetry does not perturb the simulation`` () =
    // The measurement channel must be strictly read-only: a replay with and
    // without capture has to reach the same poses.
    let run (capture: bool) =
        let world = Sim.createWorld TestKit.defaultSeed
        use _ = world
        world.SpawnMachine(Vector3.Zero) |> ignore
        let sample = TelemetrySample()

        for tick in 0..239 do
            if capture then world.CaptureTelemetry sample
            world.Step(TestKit.scriptedInput tick) |> ignore

        world.Physics.HashBodyPoses()

    Assert.Equal(run false, run true)

[<Fact>]
let ``telemetry hash is identical across two identical runs`` () =
    let hash () =
        let world = Sim.createWorld TestKit.defaultSeed
        use _ = world
        world.SpawnMachine(Vector3.Zero) |> ignore
        let sample = TelemetrySample()
        let mutable hash = 14695981039346656037UL

        for tick in 0..239 do
            world.Step(TestKit.scriptedInput tick) |> ignore
            world.CaptureTelemetry sample
            Telemetry.hash sample &hash

        hash

    Assert.Equal(hash (), hash ())

[<Fact>]
let ``track load estimate divides the machine weight between the tracks`` () =
    let world, _ = machineWorld ()
    use _ = world
    let sample = TelemetrySample()
    world.CaptureTelemetry sample

    let rig = Tuning.u17Rig
    let massChassis, massHouse, massBoom, massStick, massBucket = rig.Masses
    let weight = (massChassis + massHouse + massBoom + massStick + massBucket) * 9.81f
    let sum = sample.TrackLoadLeft + sample.TrackLoadRight

    Assert.True(abs (sum - weight) < weight * 0.02f, $"left + right = {sum} N, weight = {weight} N")

[<Fact>]
let ``grass and clay are recorded as distinct soil materials at the cut`` () =
    // The dig path must report the material it is actually shearing, not a
    // default: dig clay and check the sampled byte.
    let world = TestKit.soilWorld Clay
    use _ = world
    let machine = world.SpawnMachine(Vector3(8.0f, 0.0f, 8.0f))
    let sample = TelemetrySample()

    for tick in 0..90 do
        world.Step({ InputFrame.empty with Boom = -1.0f }) |> ignore

    for tick in 91..220 do
        world.Step({ InputFrame.empty with Stick = -1.0f }) |> ignore

    world.CaptureTelemetry sample

    Assert.True(machine.BucketTipPosition.Y < 2.0f, "the teeth should be below the surface")
    Assert.Equal(4.0f, sample.SoilMaterial) // Clay = 4
