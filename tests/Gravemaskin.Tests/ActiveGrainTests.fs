namespace Gravemaskin.Tests

open System
open System.Diagnostics
open System.Numerics
open Xunit
open Xunit.Abstractions
open Gravemaskin

/// Loose soil as colliding grains (issue #1). First the solver alone — no
/// machine, no BEPU — then the whole loop with a bucket pushing a ridge.
type ActiveGrainTests(output: ITestOutputHelper) =

    let dt = Tuning.FixedDt
    let noTool = GrainTool(1)
    let bed material = ActiveGrainPool(Soil.create TestKit.smallSoilConfig material 2.0f)
    let indexOf material = int (Volume.byteOfMaterial material)

    /// Block of whole grains resting on the bed.
    let fillBlock (pool: ActiveGrainPool) material (center: Vector3) nx ny nz =
        let step = pool.Radius * 2.02f
        let mutable rng = Rng.create 7UL

        for y in 0 .. ny - 1 do
            for z in 0 .. nz - 1 do
                for x in 0 .. nx - 1 do
                    let jitterX = (Rng.nextFloat32 &rng - 0.5f) * 0.006f
                    let jitterZ = (Rng.nextFloat32 &rng - 0.5f) * 0.006f

                    let at =
                        center
                        + Vector3(
                            (float32 x - float32 (nx - 1) * 0.5f) * step + jitterX,
                            pool.Radius + float32 y * step,
                            (float32 z - float32 (nz - 1) * 0.5f) * step + jitterZ
                        )

                    let index = indexOf material
                    Assert.True(pool.TrySpawn(at, Vector3.Zero, pool.GrainMass index, index, 0uy))

    /// Slope (rise per run) of a heap, from its mass distribution: a cone of
    /// height h and radius R has its mass at mean height h/4 and mean radius
    /// R/2, so h/R = 2·height/radius. One stray crumb can't move it.
    let coneSlope (pool: ActiveGrainPool) (cx: float32) (cz: float32) =
        let mutable height = 0.0
        let mutable reach = 0.0

        for i in 0 .. pool.Count - 1 do
            let at = pool.Position i
            height <- height + float (at.Y - 2.0f)
            reach <- reach + Math.Sqrt(float ((at.X - cx) * (at.X - cx) + (at.Z - cz) * (at.Z - cz)))

        float32 (2.0 * height / reach)

    /// Pour a stream from above and let the heap come to rest.
    let pour material =
        let pool = bed Clay
        let index = indexOf material
        let mutable rng = Rng.create 11UL

        for tick in 0..699 do
            if tick < 400 then
                for _ in 1..4 do
                    let angle = Rng.nextFloat32 &rng * MathF.Tau
                    let reach = MathF.Sqrt(Rng.nextFloat32 &rng) * 0.14f
                    let top = 2.9f + Rng.nextFloat32 &rng * 0.12f
                    let at = Vector3(8.0f + MathF.Cos angle * reach, top, 8.0f + MathF.Sin angle * reach)
                    pool.TrySpawn(at, Vector3(0.0f, -1.0f, 0.0f), pool.GrainMass index, index, 0uy) |> ignore

            pool.Step(noTool, false, false, dt)

        pool

    /// A flat blade square to +X, its face `x` metres into the bed.
    let blade () =
        let tool = GrainTool 1
        tool.PlateCount <- 1
        tool.Halves.[0] <- Vector3(0.03f, 0.25f, 0.5f)
        tool.Reach <- 0.6f
        tool

    let moveBlade (tool: GrainTool) (fromX: float32) (toX: float32) =
        tool.StartPosition <- Vector3(fromX, 2.26f, 8.0f)
        tool.EndPosition <- Vector3(toX, 2.26f, 8.0f)

    let grainWorld material =
        let world = TestKit.soilWorld material
        let machine = world.SpawnMachine(Vector3(9.0f, 0.0f, 8.0f))
        world.GrainsEnabled <- true
        world, machine

    [<Fact>]
    member _.``poured heaps stand at each soil's repose slope and stop``() =
        for material in [ DrySand; Topsoil; Gravel; Clay ] do
            let pool = pour material
            let slope = coneSlope pool 8.0f 8.0f
            let expected = Settle.reposeSlope (Tuning.soil material)
            let fastest = Seq.max (seq { for i in 0 .. pool.Count - 1 -> pool.Velocity(i).Length() })
            output.WriteLine $"{material}: slope {slope:F2}, repose {expected:F2}, fastest grain {fastest:F3} m/s"
            Assert.InRange(slope, expected * 0.85f, expected * 1.15f)
            // No marbles: nothing is still rolling off the pile.
            Assert.True(fastest < 0.05f, $"{material} still moves at {fastest} m/s")

    [<Fact>]
    member _.``a blade gathers a berm, feels it, and lets no grain through``() =
        let pool = bed Clay
        // A loose strip about 9 cm deep and 2.4 m long, dropped at random: a
        // neat lattice would slide off as one slab.
        let index = indexOf Topsoil
        let mutable rng = Rng.create 3UL

        for i in 0..1299 do
            let at =
                Vector3(
                    6.75f + Rng.nextFloat32 &rng * 2.4f,
                    2.05f + float32 i * 0.0004f,
                    7.4f + Rng.nextFloat32 &rng * 1.2f
                )

            pool.TrySpawn(at, Vector3.Zero, pool.GrainMass index, index, 0uy) |> ignore

        for _ in 1..60 do
            pool.Step(noTool, false, false, dt)

        let tool = blade ()
        let mutable x = 6.6f
        let mutable early = 0.0f
        let mutable late = 0.0f
        let mutable through = 0

        for tick in 0..149 do
            let next = x + 0.8f * dt
            moveBlade tool x next
            x <- next
            pool.Step(tool, true, false, dt)

            // Soil may trickle in behind around the ends; none may cross the
            // steel itself.
            for i in 0 .. pool.Count - 1 do
                let before = pool.PreviousPosition i
                let after = pool.Position i

                if
                    before.X > tool.StartPosition.X
                    && after.X < tool.EndPosition.X
                    && MathF.Abs(after.Z - 8.0f) < 0.45f
                    && after.Y < 2.48f
                then
                    through <- through + 1

            let force = -pool.ToolImpulse.X / dt
            // First contact is at about tick 10; compare light against loaded.
            if tick >= 10 && tick < 30 then early <- early + force / 20.0f
            if tick >= 130 then late <- late + force / 20.0f

        let mutable tallest = 0.0f

        for i in 0 .. pool.Count - 1 do
            tallest <- max tallest (pool.Position(i).Y - 2.0f)

        Assert.Equal(0, through)
        output.WriteLine $"force {early:F0} -> {late:F0} N, berm {tallest:F2} m"
        Assert.True(late > early * 1.5f, $"berm force did not grow: {early} -> {late} N")
        Assert.True(tallest > 0.12f, $"no berm: {tallest} m (strip was 0.09 m)")

        // Back off: the load goes with it.
        for _ in 1..40 do
            let next = x - 0.8f * dt
            moveBlade tool x next
            x <- next
            pool.Step(tool, true, false, dt)

        Assert.True(pool.ToolImpulse.Length() / dt < late * 0.02f)

    [<Fact>]
    member _.``the solver is deterministic and allocates nothing``() =
        let run () =
            let pool = bed Clay
            fillBlock pool Gravel (Vector3(8.0f, 2.0f, 8.0f)) 12 5 12
            let tool = blade ()
            let mutable x = 7.4f

            let step () =
                let next = x + 0.6f * dt
                moveBlade tool x next
                x <- next
                pool.Step(tool, true, false, dt)

            for _ in 1..60 do
                step ()

            let before = GC.GetAllocatedBytesForCurrentThread()

            for _ in 1..60 do
                step ()

            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before)
            pool.Hash()

        Assert.Equal(run (), run ())

    [<Fact>]
    member _.``2000 grains being pushed stay inside the solver budget``() =
        let pool = bed Clay
        fillBlock pool Topsoil (Vector3(8.0f, 2.0f, 8.0f)) 20 5 20
        let tool = blade ()
        let times = ResizeArray<float>()
        let mutable x = 7.2f

        for tick in 0..399 do
            let next = x + 0.6f * dt
            moveBlade tool x next
            x <- next
            let started = Stopwatch.GetTimestamp()
            pool.Step(tool, true, false, dt)

            if tick >= 100 then
                times.Add(Stopwatch.GetElapsedTime(started).TotalMilliseconds)

        times.Sort()
        let median = times.[times.Count / 2]
        output.WriteLine $"median {median:F2} ms, p95 {times.[times.Count * 95 / 100]:F2} ms"
        // Target is 2 ms on the reference machine; CI hosts are slower and
        // shared, and Debug is only a sanity bound.
        Assert.True(median < (if TestKit.isReleaseBuild then 5.0 else 40.0), $"{median} ms")

    [<Fact>]
    member _.``the bucket pushes a ridge ahead instead of throwing it``() =
        let world, machine = grainWorld Clay
        use world = world
        let mutable peakForce = 0.0f
        let mutable highest = 0.0f
        let mutable thrown = 0
        let mutable worst = 0.0
        let mutable berm = 0.0

        TestKit.pushRidge world Topsoil (fun tick ->
            let pool = world.Grains.Value
            thrown <- max thrown world.Clumps.Count

            if tick > 600 && tick < 820 then
                peakForce <- max peakForce (world.GrainForce.Length())

                for i in 0 .. pool.Count - 1 do
                    highest <- max highest (pool.Position(i).Y - 2.0f)

            if tick = 819 then
                let bucket = world.Physics.Simulation.Bodies.[machine.Bucket].Pose.Position

                for i in 0 .. pool.Count - 1 do
                    let offset = pool.Position i - bucket

                    if offset.X > 0.2f && offset.X < 1.2f && MathF.Abs offset.Z < 0.6f then
                        berm <- berm + pool.Masses.[i]

            if tick % 100 = 0 then
                worst <- max worst (TestKit.conservationError world))

        output.WriteLine $"berm {berm:F0} kg, peak force {peakForce:F0} N, highest {highest:F2} m, error {worst:E1}"
        Assert.True(berm > 60.0, $"only {berm} kg ahead of the bucket")
        Assert.True(peakForce > 500.0f)
        // The ridge is 0.36 m high; a berm may double it, a throw clears it.
        Assert.True(highest < 0.9f, $"soil flew to {highest} m")
        Assert.Equal(0, thrown)
        Assert.True(worst < 1e-6, $"mass error {worst}")

    [<Fact>]
    member _.``a machine parked against a pile goes to sleep``() =
        let world, _ = grainWorld Clay
        use world = world
        TestKit.pushRidge world DrySand ignore
        TestKit.stepAll 600 InputFrame.empty world |> ignore
        Assert.True world.Grains.Value.Asleep
        Assert.Equal(0, world.Physics.BodyCount)

    [<Fact>]
    member _.``pushing is bit-identical across runs``() =
        let run () =
            let world, _ = grainWorld Clay
            use world = world
            TestKit.pushRidge world Topsoil ignore
            struct (world.Physics.HashBodyPoses(), TestKit.hashSoil world)

        Assert.Equal(run (), run ())

    [<Fact>]
    [<Trait("Category", "Integration")>]
    member _.``4k digging ticks with grains are bit-identical and lose no mass``() =
        let run () =
            let world, _ = grainWorld Topsoil
            use world = world

            for tick in 0..3_999 do
                world.Step(TestKit.scriptedInput tick) |> ignore

            Assert.True(TestKit.conservationError world < 1e-6)
            struct (world.Physics.HashBodyPoses(), TestKit.hashSoil world)

        Assert.Equal(run (), run ())

    [<Fact>]
    member _.``a full pool falls back to packets and drops no mass``() =
        let world, machine = grainWorld Topsoil
        use world = world
        let pool = world.Grains.Value
        let state = world.SoilState.Value
        let index = indexOf Topsoil

        // Fill the pool to the brim, crediting the ledger for the new soil.
        while pool.TrySpawn(Vector3(3.0f + float32 (pool.Count % 50) * 0.07f, 2.1f + float32 (pool.Count / 2500) * 0.07f, 3.0f + float32 (pool.Count / 50 % 50) * 0.07f), Vector3.Zero, pool.GrainMass index, index, 0uy) do
            state.Ledger.[index] <- state.Ledger.[index] + pool.GrainMass index

        let mutable packets = 0

        for tick in 0..449 do
            let input =
                if tick < 60 then InputFrame.empty
                elif tick < 150 then { InputFrame.empty with Boom = -1.0f }
                else { InputFrame.empty with Stick = -1.0f }

            world.Step input |> ignore
            packets <- max packets world.Clumps.Count
            Assert.True(pool.Count <= pool.Capacity)

        Assert.True(packets > 0)
        Assert.True(TestKit.conservationError world < 1e-6)

    [<Fact>]
    member _.``saving, swapping rigs and switching off all bank live grains``() =
        let live () =
            let world, _ = grainWorld Clay
            TestKit.stepAll 60 InputFrame.empty world |> ignore
            for z in 27..36 do
                for x in 45..50 do
                    Soil.injectLoose world.SoilState.Value (Vector3(float32 x * 0.25f, 0.0f, float32 z * 0.25f)) 20.0 Topsoil

            for _ in 1..90 do
                world.Step { InputFrame.empty with Boom = -1.0f } |> ignore

            Assert.True(world.Grains.Value.Count > 50)
            world

        use swapped = live ()
        swapped.SwapMachine Tuning.cat320Rig |> ignore
        Assert.Equal(0, swapped.Grains.Value.Count)
        Assert.True(swapped.Grains.Value.Radius > Tuning.GrainRadius)
        Assert.True(TestKit.conservationError swapped < 1e-6)

        use disabled = live ()
        disabled.GrainsEnabled <- false
        Assert.True(TestKit.conservationError disabled < 1e-6)

        use saved = live ()
        let path = IO.Path.GetTempFileName()

        try
            saved.Save path
            use loaded = Sim.loadWorld TestKit.defaultSeed path
            Assert.True(TestKit.conservationError loaded < 1e-6)
        finally
            IO.File.Delete path

    [<Fact>]
    member _.``a full dig cycle fills the bucket and pours grains out``() =
        let world, machine = grainWorld Topsoil
        use world = world
        let mutable peak = 0.0
        let mutable poured = 0

        for tick in 0..1299 do
            let input =
                if tick < 60 then InputFrame.empty
                elif tick < 150 then { InputFrame.empty with Boom = -1.0f }
                elif tick < 270 then { InputFrame.empty with Stick = -1.0f }
                elif tick < 450 then { InputFrame.empty with Stick = -0.5f; Bucket = -1.0f }
                elif tick < 650 then { InputFrame.empty with Boom = 1.0f; Bucket = -0.3f }
                elif tick < 750 then { InputFrame.empty with Swing = 1.0f }
                elif tick < 1000 then { InputFrame.empty with Bucket = 1.0f }
                else InputFrame.empty

            world.Step input |> ignore
            peak <- max peak machine.BucketLoadKg

            if tick > 750 then
                poured <- max poured world.Grains.Value.Count

        output.WriteLine $"peak load {peak:F1} kg, left {machine.BucketLoadKg:F1} kg, grains {poured}"
        Assert.True(peak > 20.0)
        Assert.True(machine.BucketLoadKg < peak * 0.1)
        Assert.True(poured > 50)
        Assert.True(TestKit.conservationError world < 1e-6)
