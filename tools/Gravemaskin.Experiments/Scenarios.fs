namespace Gravemaskin.Experiments

open System
open System.Collections.Generic
open System.Numerics
open Gravemaskin

/// One check's outcome. `Verdict` is "pass", "fail" or "info" — info records
/// a number for the baseline without asserting a target, typically because no
/// trustworthy reference exists yet.
type CheckResult =
    { Name: string
      Expected: string
      Measured: string
      Verdict: string }

type Scenario =
    { Name: string
      /// One sentence: which physical phenomenon this scenario exposes.
      Purpose: string
      /// Assumptions, provenance and known limitations.
      Notes: string
      Seed: uint64
      Create: unit -> World
      Spawn: World -> Machine
      Ticks: int
      /// Pure function of the tick index, so replays are bit-identical.
      Input: int -> InputFrame
      /// Optional per-tick external forcing (a ramped tip load, say).
      Force: (World -> Machine -> int -> unit) option
      /// Extra recorded columns beyond the core telemetry schema.
      ExtraColumns: (string * (TelemetrySample -> float)) list
      SampleEvery: int
      Plots: PlotSpec list
      /// Judged from the recorded samples and the final world.
      Evaluate: (World -> Machine -> Dictionary<string, float[]> -> CheckResult list) option }

[<RequireQualifiedAccess>]
module Columns =
    let get (columns: Dictionary<string, float[]>) (name: string) =
        match columns.TryGetValue name with
        | true, values -> values
        | _ -> [||]

    let peak (columns: Dictionary<string, float[]>) (name: string) =
        let values = get columns name
        if values.Length = 0 then 0.0 else Array.max values

    let trough (columns: Dictionary<string, float[]>) (name: string) =
        let values = get columns name
        if values.Length = 0 then 0.0 else Array.min values

    let last (columns: Dictionary<string, float[]>) (name: string) =
        let values = get columns name
        if values.Length = 0 then 0.0 else values.[values.Length - 1]

    let first (columns: Dictionary<string, float[]>) (name: string) =
        let values = get columns name
        if values.Length = 0 then 0.0 else values.[0]

    /// Share of samples (where `gate` exceeds `gateThreshold`) whose `name`
    /// is below `valueThreshold`. Used for "how often is the cut limited".
    let shareBelow (columns: Dictionary<string, float[]>) (name: string) (gate: string) (gateThreshold: float) (valueThreshold: float) =
        let values = get columns name
        let gates = get columns gate
        let mutable total = 0
        let mutable below = 0

        for i in 0 .. values.Length - 1 do
            if i < gates.Length && gates.[i] > gateThreshold then
                total <- total + 1

                if values.[i] < valueThreshold then
                    below <- below + 1

        if total = 0 then 0.0 else float below / float total

    /// Mean of `name` over samples whose `tick` column is at least `minTick`.
    let meanAfter (columns: Dictionary<string, float[]>) (name: string) (minTick: float) =
        let values = get columns name
        let ticks = get columns "tick"
        let mutable total = 0.0
        let mutable count = 0

        for i in 0 .. values.Length - 1 do
            if i < ticks.Length && ticks.[i] >= minTick then
                total <- total + values.[i]
                count <- count + 1

        if count = 0 then 0.0 else total / float count

    let meanWhere (columns: Dictionary<string, float[]>) (name: string) (gate: string) (threshold: float) =
        let values = get columns name
        let gates = get columns gate
        let mutable total = 0.0
        let mutable count = 0

        for i in 0 .. values.Length - 1 do
            if i < gates.Length && abs gates.[i] > threshold then
                total <- total + values.[i]
                count <- count + 1

        if count = 0 then 0.0 else total / float count

[<RequireQualifiedAccess>]
module Scenarios =

    /// Same small soil bed the integration tests use: 16 × 16 m, 0.25 m
    /// cells, 2 m of soil. Keeps every scenario inside a few seconds.
    let soilConfig =
        { CellSize = 0.25f
          CellsX = 64
          CellsY = 32
          CellsZ = 64 }

    let private rig = Tuning.u17Rig
    let private empty = InputFrame.empty

    let private input boom stick bucket swing left right =
        { empty with
            Boom = boom
            Stick = stick
            Bucket = bucket
            Swing = swing
            LeftTrack = left
            RightTrack = right }

    let private slabWorld seed = new World(seed, Sim.defaultThreadCount, None)

    let private soilWorld seed (material: SoilMaterial) =
        new World(seed, Sim.defaultThreadCount, Some(FlatSoil(soilConfig, material, 2.0f)))

    let private spawnSlab (world: World) = world.SpawnMachine(Vector3.Zero)

    let private spawnSoil (world: World) = world.SpawnMachine(Vector3(8.0f, 0.0f, 8.0f))

    /// The dig stroke validated interactively in DigTests: bite with the
    /// bucket open, crowd the bench, then curl through the face.
    let private digStroke (tick: int) =
        if tick < 60 then
            empty
        elif tick < 150 then
            input -1.0f 0.0f 0.0f 0.0f 0.0f 0.0f
        elif tick < 270 then
            input 0.0f -1.0f 0.0f 0.0f 0.0f 0.0f
        elif tick < 450 then
            input 0.0f -0.5f -1.0f 0.0f 0.0f 0.0f
        else
            empty

    let private format (value: float) = value.ToString("G4")

    let private pass name expected measured ok =
        { Name = name
          Expected = expected
          Measured = measured
          Verdict = (if ok then "pass" else "fail") }

    let private info name expected measured =
        { Name = name
          Expected = expected
          Measured = measured
          Verdict = "info" }

    /// Relief pressure (Pa) for one cylinder joint of the default rig.
    let private relief (joint: CylinderJoint) =
        snd rig.Spec.Circuits.[min joint.Circuit (rig.Spec.Circuits.Length - 1)] * 1.0e6f

    /// Recompute the whole-world mass ledger and compare it with the sum of
    /// the live representations (terrain + unbanked + packets + payload +
    /// blade spill). Slow by design: called once per scenario.
    let conservationError (world: World) =
        match world.SoilState with
        | None -> 0.0
        | Some state ->
            let totals = Soil.massTotals state
            world.Clumps.AddMassTotals totals
            world.Grains |> Option.iter (fun pool -> pool.AddMassTotals totals)

            match world.Machine with
            | Some machine ->
                for i in 0 .. MaterialCount - 1 do
                    totals.[i] <- totals.[i] + machine.BucketLoad.[i]
            | None -> ()

            for i in 0 .. MaterialCount - 1 do
                totals.[i] <- totals.[i] + world.SpillPending.[i]

            let mutable worst = 0.0

            for i in 0 .. totals.Length - 1 do
                let expected = state.Ledger.[i]

                if expected > 0.0 then
                    worst <- max worst (abs (totals.[i] - expected) / expected)
                else
                    worst <- max worst (abs totals.[i])

            worst

    /// Probe the lowest column height inside a square region — a hole-depth
    /// measurement that does not depend on one exact column.
    let lowestSurface (state: SoilState) (x0: int) (x1: int) (z0: int) (z1: int) =
        let mutable lowest = infinityf

        for z in z0..z1 do
            for x in x0..x1 do
                if x >= 0 && z >= 0 && x < state.Config.CellsX && z < state.Config.CellsZ then
                    lowest <- min lowest state.Heights.[state.ColumnIndex(x, z)]

        lowest

    // ---------------------------------------------------------------------
    // Machine and hydraulics
    // ---------------------------------------------------------------------

    let boomLift () : Scenario =
        { Name = "machine.boom-lift"
          Purpose = "The boom cylinder raises the arm and holds it against gravity."
          Notes =
            "Rigid slab, no soil. The arm starts sagged onto its motors, then the \
             boom lever is held for 6 s. The measured joint rate is compared with \
             the motor target the model itself commanded, so a mismatch is motor \
             tracking error rather than a physics difference."
          Seed = 12345UL
          Create = (fun () -> slabWorld 12345UL)
          Spawn = spawnSlab
          Ticks = 420
          Input = (fun tick -> if tick >= 60 then input 1.0f 0.0f 0.0f 0.0f 0.0f 0.0f else empty)
          Force = None
          ExtraColumns = []
          SampleEvery = 1
          Plots =
            [ PlotSpec.ofTime "Boom joint angle" "rad" [ "boom_angle" ]
              PlotSpec.ofTime "Boom cylinder length" "m" [ "boom_len" ]
              PlotSpec.ofTime "Boom rate: measured vs commanded motor target" "rad/s" [ "boom_rate"; "boom_wtarget" ]
              PlotSpec.ofTime "Boom load pressure" "Pa" [ "boom_p" ] ]
          Evaluate =
            Some(fun _ _ columns ->
                let angle0 = Columns.first columns "boom_angle"
                let angle1 = Columns.last columns "boom_angle"
                let rate = Columns.meanWhere columns "boom_rate" "boom_wtarget" 0.1
                let target = Columns.meanWhere columns "boom_wtarget" "boom_wtarget" 0.1
                let peakPressure = Columns.peak columns "boom_p"
                let peakRate = Columns.peak columns "boom_rate"

                [ pass
                      "boom rises"
                      "peak rate > 0.15 rad/s"
                      $"{format peakRate} rad/s"
                      (peakRate > 0.15)
                  pass
                      "boom angle increases"
                      "> +0.3 rad over 6 s"
                      $"{format angle0} -> {format angle1} rad"
                      (angle1 - angle0 > 0.3)
                  pass
                      "motor tracks the commanded rate"
                      "mean within 35% of target"
                      $"{format rate} vs {format target} rad/s"
                      (abs target > 0.0 && abs (rate - target) < 0.35 * abs target)
                  pass
                      "implied pressure stays within relief"
                      $"<= {format (float (relief rig.BoomJoint))} Pa"
                      $"{format peakPressure} Pa"
                      (peakPressure <= float (relief rig.BoomJoint) * 1.02) ]) }

    let singleFunction () : Scenario =
        { Name = "hydraulics.single-function"
          Purpose = "One function alone on a circuit receives the full pump flow."
          Notes =
            "Bucket curl only, no load. Checks that the flow-sharing grant is 1.0 and \
             that the commanded angular rate equals Q/A/arm at the measured pose."
          Seed = 12345UL
          Create = (fun () -> slabWorld 12345UL)
          Spawn = spawnSlab
          Ticks = 300
          Input = (fun tick -> if tick >= 60 then input 0.0f 0.0f -1.0f 0.0f 0.0f 0.0f else empty)
          Force = None
          ExtraColumns = []
          SampleEvery = 1
          Plots =
            [ PlotSpec.ofTime "Bucket curl: rate vs command" "rad/s" [ "bucket_rate"; "bucket_wtarget" ]
              PlotSpec.ofTime "Granted flow scale" "0..1" [ "scale_bucket" ] ]
          Evaluate =
            Some(fun _ _ columns ->
                let scale = Columns.meanWhere columns "scale_bucket" "bucket_wtarget" 0.1
                let rate = Columns.meanWhere columns "bucket_rate" "bucket_wtarget" 0.1
                let target = Columns.meanWhere columns "bucket_wtarget" "bucket_wtarget" 0.1

                [ pass "full flow granted" "scale = 1" $"{format scale}" (scale > 0.98)
                  pass
                      "joint tracks commanded rate"
                      "within 35%"
                      $"{format rate} vs {format target} rad/s"
                      (abs target > 0.0 && abs (rate - target) < 0.35 * abs target) ]) }

    let flowSharing () : Scenario =
        { Name = "hydraulics.flow-sharing"
          Purpose = "Two functions on one pump circuit halve each other's speed."
          Notes =
            "Boom and bucket share circuit 0 on the U17 rig; the stick is on circuit 1. \
             All three levers go to full at once. The allocation model divides circuit \
             flow by total demand, so boom and bucket must drop to about one half while \
             the stick keeps its full grant."
          Seed = 12345UL
          Create = (fun () -> slabWorld 12345UL)
          Spawn = spawnSlab
          Ticks = 360
          Input = (fun tick -> if tick >= 60 then input 1.0f 1.0f -1.0f 0.0f 0.0f 0.0f else empty)
          Force = None
          ExtraColumns = []
          SampleEvery = 1
          Plots =
            [ PlotSpec.ofTime "Flow-sharing grants under a three-function move" "0..1" [ "scale_boom"; "scale_stick"; "scale_bucket" ]
              PlotSpec.ofTime "Granted implement flow" "m³/s" [ "flow_boom"; "flow_stick"; "flow_bucket" ] ]
          Evaluate =
            Some(fun _ _ columns ->
                // Gate on TIME, not on the commanded rate: a function that has
                // reached its stroke limit has a zero target and would drop
                // out of a rate-gated average, hiding the sharing result.
                let boomScale = Columns.meanAfter columns "scale_boom" 100.0
                let stickScale = Columns.meanAfter columns "scale_stick" 100.0
                let bucketScale = Columns.meanAfter columns "scale_bucket" 100.0

                let circuitFlow =
                    Columns.meanAfter columns "flow_boom" 100.0
                    + Columns.meanAfter columns "flow_bucket" 100.0

                let supply = 17.3 / 60000.0

                [ pass
                      "shared functions are throttled"
                      "boom and bucket scales ≈ 0.5"
                      $"boom {format boomScale}, bucket {format bucketScale}"
                      (boomScale < 0.6 && bucketScale < 0.6)
                  pass
                      "unshared function keeps full grant"
                      "stick scale ≈ 1"
                      $"{format stickScale}"
                      (stickScale > 0.95)
                  pass
                      "shared circuit does not exceed pump flow"
                      $"<= {format supply} m³/s"
                      $"{format circuitFlow} m³/s"
                      (circuitFlow <= supply * 1.02) ]) }

    /// Downward tip load, N: zero until the arm is settled and lifting, then a
    /// linear ramp. Shared by the forcing hook and the recorded column so the
    /// figure and the physics cannot disagree.
    let private liftLoad (tick: int) =
        if tick < 180 then 0.0f else min 60000.0f (200.0f * float32 (tick - 180))

    let liftCapacity () : Scenario =
        { Name = "machine.lift-capacity"
          Purpose = "Static lifting capacity: the arm can only lift what the relief pressure allows at that reach."
          Notes =
            "Boom up from the settled pose while a downward load at the cutting edge ramps \
             at 200 N/tick (12 kN/s). The tip height rises, then stops rising once the \
             required tip force exceeds boom torque ÷ tip moment arm. The plateau load is \
             the measured capacity at this geometry — not a spec value."
          Seed = 12345UL
          Create = (fun () -> slabWorld 12345UL)
          Spawn = spawnSlab
          Ticks = 780
          Input = (fun tick -> if tick >= 60 then input 1.0f 0.0f 0.0f 0.0f 0.0f 0.0f else empty)
          Force =
            Some(
                fun world machine tick ->
                    let load = liftLoad tick

                    if load > 0.0f then
                        let tip = machine.BucketTipPosition
                        let mutable bucketRef = world.Physics.Simulation.Bodies.[machine.Bucket]

                        if not bucketRef.Awake then
                            bucketRef.Awake <- true

                        bucketRef.ApplyImpulse(
                            Vector3(0.0f, -load * Tuning.FixedDt, 0.0f),
                            tip - bucketRef.Pose.Position
                        )
            )
          ExtraColumns = [ "lift_n", (fun s -> float (liftLoad (int s.Tick))) ]
          SampleEvery = 1
          Plots =
            [ { Title = "Lifting capacity: tip height against applied tip load"
                YLabel = "tip height (m)"
                Series = [ "tip_y" ]
                XColumn = "lift_n"
                ReferenceLine = None }
              PlotSpec.ofTime "Boom load pressure during the load ramp" "Pa" [ "boom_p" ] ]
          Evaluate =
            Some(fun _ _ columns ->
                let tip0 = Columns.first columns "tip_y"
                let tipBefore = Columns.trough columns "tip_y"
                let tipEnd = Columns.last columns "tip_y"
                let appliedLoad = Columns.peak columns "lift_n"
                let peakTip = Columns.peak columns "tip_y"

                // Static lift capacity at this geometry: the load the arm had
                // when it stopped gaining height.
                let tipSeries = Columns.get columns "tip_y"
                let loadSeries = Columns.get columns "lift_n"
                let mutable peakIndex = 0

                for i in 0 .. tipSeries.Length - 1 do
                    if tipSeries.[i] > tipSeries.[peakIndex] then
                        peakIndex <- i

                let capacity =
                    if peakIndex < loadSeries.Length then loadSeries.[peakIndex] else nan

                [ pass
                      "arm lifts before the load builds"
                      "peak tip height > start + 0.2 m"
                      $"{format tip0} -> peak {format peakTip} -> {format tipEnd} m"
                      (Columns.peak columns "tip_y" > tip0 + 0.2)
                  info
                      "measured capacity (static, this pose)"
                      "tip load at the highest tip position"
                      $"{format capacity} N"
                  pass
                      "the ramp exceeds capacity"
                      "capacity < final applied load"
                      $"{format capacity} < {format appliedLoad} N"
                      (capacity < appliedLoad)
                  info "relief pressure" "boom circuit" $"{format (float (relief rig.BoomJoint))} Pa" ]) }

    // ---------------------------------------------------------------------
    // Soil
    // ---------------------------------------------------------------------

    let private digScenario (name: string) (material: SoilMaterial) (ticks: int) (swing: bool) : Scenario =
        { Name = name
          Purpose =
            if swing then
              "Complete dig–lift–swing–dump cycle against a real soil volume."
            else
              "Digging stroke in a single soil material: resistance, fill and hole formation."
          Notes =
            "Same stroke the DigTests integration contract uses. The soil bed is 2 m deep, \
             0.25 m cells. Resistance is the smoothed FEE force; payload is the ledgered \
             bucket load scalar."
          Seed = 777UL
          Create = (fun () -> soilWorld 777UL material)
          Spawn = spawnSoil
          Ticks = ticks
          Input =
            (fun tick ->
                if not swing then
                    digStroke tick
                elif tick < 450 then
                    digStroke tick
                elif tick < 650 then
                    input 1.0f 0.0f -0.3f 0.0f 0.0f 0.0f
                elif tick < 750 then
                    input 0.0f 0.0f 0.0f 1.0f 0.0f 0.0f
                elif tick < 1000 then
                    input 0.0f 0.0f 1.0f 0.0f 0.0f 0.0f
                else
                    empty)
          Force = None
          ExtraColumns = []
          SampleEvery = 2
          Plots =
            [ PlotSpec.ofTime "Cutting depth below the bench" "m" [ "cut_depth" ]
              PlotSpec.ofTime "Cutting force: capability vs applied reaction" "N" [ "cut_available"; "cut_force" ]
              PlotSpec.ofTime "Share of the bite the machine can shear" "0..1" [ "cut_gate" ]
              PlotSpec.ofTime "Spoil surcharge ahead of the lip" "N/m" [ "cut_surcharge" ]
              PlotSpec.ofTime "Payload absorbed into the bucket" "kg" [ "payload_kg" ]
              PlotSpec.ofTime "Tip height against local surface height" "m" [ "tip_y"; "surface_tip" ]
              PlotSpec.ofTime "Track slip while digging" "ratio" [ "slip"; "slipping" ] ]
          Evaluate =
            Some(fun world machine columns ->
                let payloadPeak = Columns.peak columns "payload_kg"
                let resistancePeak = Columns.peak columns "cut_force"
                let tailPayload = Columns.last columns "payload_kg"
                let peakDepth = Columns.peak columns "cut_depth"
                let gateMean = Columns.meanWhere columns "cut_gate" "cut_depth" 0.02

                let limitedShare =
                    Columns.shareBelow columns "cut_gate" "cut_depth" 0.02 0.99

                let limitedPercent = format (limitedShare * 100.0) + " percent"
                let error = conservationError world

                // The reaction must never exceed what the cylinders can push:
                // the clamp is exact, so anything above a newton is a bug.
                let force = Columns.get columns "cut_force"
                let available = Columns.get columns "cut_available"
                let mutable overshoot = 0.0

                for i in 0 .. force.Length - 1 do
                    if i < available.Length && available.[i] > 0.0 then
                        overshoot <- max overshoot (force.[i] - available.[i])

                let hole =
                    match world.SoilState with
                    | Some state -> float (lowestSurface state 34 54 26 40)
                    | None -> 0.0

                let baseChecks =
                    [ pass
                          "bucket fills"
                          "> 20 kg"
                          $"{format payloadPeak} kg"
                          (payloadPeak > 20.0)
                      pass
                          "soil resists the cut"
                          "peak FEE force > 0"
                          $"{format resistancePeak} N"
                          (resistancePeak > 1.0)
                      pass
                          "mass is conserved end-to-end"
                          "< 1e-6 relative"
                          $"{error:E2}"
                          (error < 1e-6)
                      pass
                          "soil reaction never exceeds available cutting force"
                          "<= 1 N overshoot"
                          $"{format overshoot} N"
                          (overshoot <= 1.0)
                      info "lowest column in probe region" "start was 2.0 m" $"{format hole} m"
                      info "mean force gate while cutting" "1 = unrestricted" $"{format gateMean}" ]

                // Phase 2B: with the trial-wedge model the U17 is not
                // force-limited in any of these materials at achievable
                // depths — that is a finding, so it is asserted (a regression
                // to inflated N-factors would fail here).
                let loadRatio =
                    let force = Columns.get columns "cut_force"
                    let available = Columns.get columns "cut_available"
                    let mutable worst = 0.0

                    for i in 0 .. force.Length - 1 do
                        if i < available.Length && available.[i] > 1.0 && force.[i] > 0.0 then
                            worst <- max worst (force.[i] / available.[i])

                    worst

                let materialChecks =
                    [ pass
                          "the machine is not force-limited here"
                          "< 20% of cutting ticks gated"
                          limitedPercent
                          (limitedShare < 0.2)
                      info "peak reaction / capability" "1.0 would mean saturated" $"{format loadRatio}" ]

                let baseChecks = baseChecks @ materialChecks

                if swing then
                    baseChecks
                    @ [ pass
                            "bucket pours out"
                            "tail payload < 10% of peak"
                            $"{format tailPayload} / {format payloadPeak} kg"
                            (tailPayload < payloadPeak * 0.1) ]
                else
                    baseChecks) }

    let digCycle () = digScenario "soil.dig-cycle-topsoil" Topsoil 900 false
    let digClay () = digScenario "soil.dig-cycle-clay" Clay 900 false
    let fullCycle () = digScenario "system.dig-swing-dump" Topsoil 1400 true

    /// Issue #1: the bucket's back pushes a loose ridge, backs off, parks.
    /// Run with the packet model and with colliding grains.
    let private pushBerm (name: string) (material: SoilMaterial) (withGrains: bool) : Scenario =
        // The sample object can't see the world, so the forcing hook (which
        // forces nothing here) measures into these before each step.
        let mutable bermKg = 0.0
        let mutable sideKg = 0.0
        let mutable highest = 0.0

        let measure (world: World) (machine: Machine) (tick: int) =
            let state = world.SoilState.Value
            let cell = state.Config.CellSize

            if tick = 540 then
                let density = float (Volume.looseDensity (Tuning.soil material) / 1.0f<kg/m^3>)

                for z in 27..36 do
                    for x in 51..54 do
                        let at = Vector3((float32 x + 0.5f) * cell, 0.0f, (float32 z + 0.5f) * cell)
                        Soil.injectLoose state at (0.36 * 0.0625 * density) material

            if tick % 5 = 0 then
                let bucket = world.Physics.Simulation.Bodies.[machine.Bucket].Pose.Position
                let density = float (Volume.looseDensity (Tuning.soil material) / 1.0f<kg/m^3>)
                bermKg <- 0.0
                sideKg <- 0.0
                highest <- 0.0

                // Ahead of the bucket within its width, and beside/behind it.
                let count (at: Vector3) (kg: float) =
                    let dx = at.X - bucket.X
                    let dz = MathF.Abs(at.Z - bucket.Z)

                    if dx > 0.2f && dx < 1.0f && dz < 0.4f then bermKg <- bermKg + kg
                    elif dx > -1.0f && dx <= 0.2f && dz >= 0.35f && dz < 1.0f then sideKg <- sideKg + kg

                for z in 0 .. state.Config.CellsZ - 1 do
                    for x in 0 .. state.Config.CellsX - 1 do
                        let depth = Soil.looseDepth state x z

                        if depth > 0.0f then
                            let at = Vector3((float32 x + 0.5f) * cell, 0.0f, (float32 z + 0.5f) * cell)
                            count at (float (depth * cell * cell) * density)

                for i in 0 .. world.Clumps.Count - 1 do
                    count (world.Clumps.Position i) world.Clumps.Masses.[i]
                    highest <- max highest (float (world.Clumps.Position(i).Y - 2.0f))

                match world.Grains with
                | Some pool ->
                    for i in 0 .. pool.Count - 1 do
                        count (pool.Position i) pool.Masses.[i]
                        highest <- max highest (float (pool.Position(i).Y - 2.0f))
                | None -> ()

        { Name = name
          Purpose = "The back of the bucket pushes a loose ridge: does the soil gather, spill and push back?"
          Notes =
            "A 0.36 m ridge of loose soil on a clay bank. The bucket is set down with its back \
             upright, driven about 2 m at a constant height, backed off and parked. Berm = soil \
             0.2-1.0 m ahead within 0.8 m of width; side = soil beside and behind the bucket."
          Seed = 777UL
          Create = (fun () -> soilWorld 777UL Clay)
          Spawn =
            (fun world ->
                let machine = world.SpawnMachine(Vector3(9.0f, 0.0f, 8.0f))
                world.GrainsEnabled <- withGrains
                machine)
          Ticks = 1200
          Input =
            (fun tick ->
                if tick < 60 then empty
                elif tick < 200 then input 1.0f 0.0f 0.0f 0.0f 0.0f 0.0f
                elif tick < 400 then input 0.0f -1.0f 0.0f 0.0f 0.0f 0.0f
                elif tick < 522 then input -0.4f 0.0f 0.0f 0.0f 0.0f 0.0f
                elif tick < 580 then empty
                elif tick < 820 then input 0.0f 0.0f 0.0f 0.0f 0.8f 0.8f
                elif tick < 850 then empty
                elif tick < 970 then input 0.0f 0.0f 0.0f 0.0f -0.8f -0.8f
                else empty)
          Force = Some measure
          ExtraColumns =
            [ "berm_kg", (fun _ -> bermKg)
              "side_kg", (fun _ -> sideKg)
              "highest_m", (fun _ -> highest) ]
          SampleEvery = 5
          Plots =
            [ PlotSpec.ofTime "Soil gathered ahead and spilled aside" "kg" [ "berm_kg"; "side_kg" ]
              PlotSpec.ofTime "Force of the soil on the bucket" "N" [ "grain_force" ]
              PlotSpec.ofTime "Highest loose soil above the bank" "m" [ "highest_m" ]
              PlotSpec.ofTime "Live grains" "count" [ "grains" ] ]
          Evaluate =
            Some(fun world _ columns ->
                let error = conservationError world
                let ticks = Columns.get columns "tick"

                let during (name: string) (from: float) (until: float) =
                    Columns.get columns name
                    |> Array.mapi (fun i value -> ticks.[i], value)
                    |> Array.filter (fun (tick, _) -> tick >= from && tick < until)
                    |> Array.map snd

                let berm = during "berm_kg" 700.0 820.0 |> Array.max
                let side = during "side_kg" 700.0 820.0 |> Array.max
                let peakForce = during "grain_force" 580.0 820.0 |> Array.max
                let parked = during "grain_force" 1150.0 1200.0 |> Array.max
                let top = during "highest_m" 600.0 820.0 |> Array.max

                [ pass "mass is conserved" "< 1e-6 relative" $"{error:E2}" (error < 1e-6)
                  info "peak berm ahead of the bucket" "kg" $"{format berm} kg"
                  info "peak soil beside the bucket" "kg" $"{format side} kg"
                  info "peak force on the bucket" "N" $"{format peakForce} N"
                  info "highest flying or piled soil" "ridge is 0.36 m" $"{format top} m" ]
                @ (if withGrains then
                       [ pass "the berm pushes back" "> 500 N" $"{format peakForce} N" (peakForce > 500.0)
                         pass "nothing is thrown" "< 0.9 m" $"{format top} m" (top < 0.9)
                         pass
                             "the load fades after backing off"
                             "< 25% of peak"
                             $"{format parked} N"
                             (parked < peakForce * 0.25) ]
                   else
                       [])) }

    let pushPackets () = pushBerm "soil.push-berm-packets" Topsoil false
    let pushTopsoil () = pushBerm "soil.push-berm-topsoil" Topsoil true
    let pushSand () = pushBerm "soil.push-berm-sand" DrySand true
    let pushClay () = pushBerm "soil.push-berm-clay" Clay true

    // ---------------------------------------------------------------------
    // Tracks
    // ---------------------------------------------------------------------

    let drawbar () : Scenario =
        { Name = "tracks.drawbar"
          Purpose = "Track drive accelerates the machine and settles at the commanded speed."
          Notes =
            "Rigid slab: contact friction and the drive servo are the only longitudinal \
             forces. Both levers full forward. The command is a velocity servo with a \
             force cap of TrackMaxForce per side, so steady state should sit at the \
             commanded speed with total drive force ≈ 0."
          Seed = 4242UL
          Create = (fun () -> slabWorld 4242UL)
          Spawn = spawnSlab
          Ticks = 360
          Input = (fun tick -> if tick >= 30 then input 0.0f 0.0f 0.0f 0.0f 1.0f 1.0f else empty)
          Force = None
          ExtraColumns = []
          SampleEvery = 1
          Plots =
            [ PlotSpec.ofTime "Chassis speed against commanded track speed" "m/s" [ "track_speed"; "track_target" ]
              PlotSpec.ofTime "Drive force per contact point" "N" [ "drive_l_mid"; "drive_r_mid" ] ]
          Evaluate =
            Some(fun _ _ columns ->
                let speed = Columns.meanWhere columns "track_speed" "track_target" 0.5
                let target = Columns.meanWhere columns "track_target" "track_target" 0.5
                let peakDrive =
                    max (Columns.peak columns "drive_l_mid") (Columns.peak columns "drive_r_mid")

                [ pass
                      "machine reaches commanded speed"
                      "within 10%"
                      $"{format speed} vs {format target} m/s"
                      (target > 0.5 && abs (speed - target) < 0.1 * target)
                  pass
                      "drive force respects the per-point cap"
                      $"<= {format (float rig.TrackMaxForce / 3.0)} N"
                      $"{format peakDrive} N"
                      (peakDrive <= float rig.TrackMaxForce / 3.0 * 1.05) ]) }

    let pivot () : Scenario =
        { Name = "tracks.pivot-turn"
          Purpose = "Counter-rotating tracks yaw the machine about its own centre."
          Notes =
            "Left track forward, right track reverse, rigid slab. Checks the sign and \
             magnitude of the resulting yaw; no turning-resistance model exists yet, so \
             the rate is set by the lateral damping term alone."
          Seed = 4242UL
          Create = (fun () -> slabWorld 4242UL)
          Spawn = spawnSlab
          Ticks = 420
          Input = (fun tick -> if tick >= 30 then input 0.0f 0.0f 0.0f 0.0f 1.0f -1.0f else empty)
          Force = None
          ExtraColumns = []
          SampleEvery = 1
          Plots = [ PlotSpec.ofTime "Yaw during a pivot turn" "rad" [ "yaw" ] ]
          Evaluate =
            Some(fun _ _ columns ->
                let yaw0 = Columns.first columns "yaw"
                let yaw1 = Columns.last columns "yaw"

                [ pass
                      "machine yaws"
                      "|Δyaw| > 0.3 rad"
                      $"{format (yaw1 - yaw0)} rad"
                      (abs (yaw1 - yaw0) > 0.3) ]) }

    // ---------------------------------------------------------------------
    // Performance
    // ---------------------------------------------------------------------

    let performance () : Scenario =
        { Name = "perf.tick-budget"
          Purpose = "Per-tick cost and allocation of the full sandbox world while digging."
          Notes =
            "The shipped 64 × 64 m sandbox terrain (256 × 48 × 256 cells), seeded scenery \
             off, machine digging with the standard stroke. Reported timings are the mean, \
             p95 and maximum of individual ticks on the current machine — a baseline for \
             before/after comparison, not a platform guarantee."
          Seed = 99UL
          Create = (fun () -> Sim.createTerrainWorld 99UL)
          Spawn = (fun world -> world.SpawnMachine(Vector3(32.0f, 0.0f, 32.0f)))
          Ticks = 600
          Input = (fun tick -> if tick < 450 then digStroke tick else input 0.0f 0.0f 0.0f 0.0f 0.0f 0.0f)
          Force = None
          ExtraColumns = []
          SampleEvery = 10
          Plots = [ PlotSpec.ofTime "Payload during the measured run" "kg" [ "payload_kg" ] ]
          Evaluate =
            Some(fun world _ _ ->
                let clumps = world.Clumps.Count

                [ info
                      "body count"
                      "BEPU bodies at end (all sets)"
                      $"{world.Physics.AllBodyCount}"
                  info "awake bodies" "active set count" $"{world.Physics.BodyCount}"
                  info "live soil packets" "cap is 3000" $"{clumps}" ]) }

    /// Every world scenario, in run order. Determinism is checked by Program:
    /// the dig cycle is run twice and the telemetry hashes compared.
    let all () : Scenario list =
        [ boomLift ()
          singleFunction ()
          flowSharing ()
          liftCapacity ()
          digCycle ()
          digClay ()
          fullCycle ()
          drawbar ()
          pivot ()
          performance ()
          pushPackets ()
          pushTopsoil ()
          pushSand ()
          pushClay () ]

    let determinismPair () = digCycle ()

    let find (name: string) =
        all () |> List.tryFind (fun scenario -> scenario.Name = name)
