module Gravemaskin.Tests.FeeTests

open System
open Xunit
open Gravemaskin

/// Published closed-form trial-wedge factor (Reece/McKyes, as given by Holz et
/// al. ISARC 2013 eq. 2 with a level surface), minimised over the failure
/// angle. Deliberately transcribed here rather than shared with the simulator
/// or the tool, so the comparison is independent of both.
module private ClosedForm =

    let private deg (d: float32) = d * MathF.PI / 180.0f

    let private nGamma (rake: float32) (phi: float32) (delta: float32) (beta: float32) =
        let denominator = 2.0f * MathF.Sin(rake + delta + phi + beta)

        if MathF.Abs denominator < 1.0e-4f then
            infinityf
        else
            (1.0f / MathF.Tan beta + 1.0f / MathF.Tan rake) * MathF.Sin(beta + phi) / denominator

    /// N_gamma for a material at a rake in degrees.
    let gammaFactor (props: SoilProperties) (rakeDegrees: float32) =
        let rake = deg rakeDegrees
        let phi = props.FrictionAngle
        let delta = Tuning.ToolSoilFrictionRatio * phi
        let mutable best = infinityf

        for i in 1..600 do
            let beta = deg 4.0f + deg 82.0f * float32 i / 600.0f
            let value = nGamma rake phi delta beta

            if not (Single.IsNaN value || Single.IsInfinity value) && value > 0.0f && value < best then
                best <- value

        best

/// Phase 2B: the cutting model is a trial wedge solved numerically. These tests
/// pin down the physics it must satisfy independently of any one formula —
/// dimensions, monotonicity, and agreement with the published closed-form
/// N-factor for cohesionless soil.
[<Fact>]
let ``cohesionless cutting force matches the published N factor`` () =
    // The closed form and the numerical wedge share no code path. For sand and
    // gravel (c = 0) the total force IS the gravity term, so N_gamma must
    // agree — this is the cross-implementation check for the derivation.
    for material in [ DrySand; Gravel ] do
        let props = Tuning.soil material
        let gamma = float32 props.BankDensity * 9.81f

        for rakeDeg in [ 40.0f; 50.0f; 60.0f ] do
            let rake = rakeDeg * MathF.PI / 180.0f
            let depth = 0.25f
            let model = Fee.cuttingForcePerWidth props rake depth
            let ng = ClosedForm.gammaFactor props rakeDeg
            // No ½: the published N_gamma carries the wedge-area factor.
            let closed = gamma * depth * depth * ng
            let error = abs (model - closed) / closed
            let percent = (error * 100.0f).ToString "0.0"

            Assert.True(
                error < 0.02f,
                $"{material} rake {rakeDeg}: model {model} N/m vs closed {closed} N/m, {percent} percent"
            )

[<Fact>]
let ``cutting force scales linearly with blade width`` () =
    let props = Tuning.soil Clay
    let cut width =
        Fee.resistance
            { Props = props
              Rake = 0.8f
              Compaction = 255uy
              Moisture = 0uy
              Surcharge = 0.0f
              MaxDepth = 0.6f
              Depth = 0.3f
              Width = width }

    let wide = cut 1.0f
    let narrow = cut 0.5f
    Assert.True(abs (wide - 2.0f * narrow) < 1.0e-3f * max wide 1.0f, $"{wide} vs 2 × {narrow}")

[<Fact>]
let ``the gravity term is quadratic in depth`` () =
    let props = Tuning.soil DrySand
    let rake = 0.8f
    let shallow = Fee.cuttingForcePerWidth props rake 0.1f
    let deep = Fee.cuttingForcePerWidth props rake 0.2f
    // F = ½·γ·d²·Nγ, so doubling the bite quadruples the force.
    Assert.True(abs (deep / shallow - 4.0f) < 0.08f, $"ratio {deep / shallow} for a pure gravity term")

[<Fact>]
let ``the cohesion term is linear in depth`` () =
    // Isolate cohesion by switching the unit weight off.
    let props = Tuning.soil Clay
    let c = float32 (props.Cohesion / 1.0f<kPa>) * 1000.0f
    let rake = 0.8f
    let shallow = Fee.forcePerWidth props.FrictionAngle 0.0f c 0.0f rake 0.1f
    let deep = Fee.forcePerWidth props.FrictionAngle 0.0f c 0.0f rake 0.2f
    Assert.True(abs (deep / shallow - 2.0f) < 0.08f, $"ratio {deep / shallow} for a pure cohesion term")

[<Fact>]
let ``harder and more cohesive soil resists more`` () =
    let sand = Tuning.soil DrySand
    let clay = Tuning.soil Clay
    let gravel = Tuning.soil Gravel
    let rake = 0.8f

    Assert.True(
        Fee.cuttingForcePerWidth gravel rake 0.3f > Fee.cuttingForcePerWidth sand rake 0.3f,
        "gravel (φ 44°) should resist more than dry sand (φ 39°)"
    )

    Assert.True(
        Fee.cuttingForcePerWidth clay rake 0.3f > 0.0f
        && Fee.cuttingForcePerWidth clay rake 0.3f > Fee.cuttingForcePerWidth sand rake 0.3f * 0.5f,
        "cohesion must contribute"
    )

[<Fact>]
let ``a steeper blade resists more`` () =
    let props = Tuning.soil DrySand
    let shallow = Fee.cuttingForcePerWidth props (30.0f * MathF.PI / 180.0f) 0.3f
    let steep = Fee.cuttingForcePerWidth props (65.0f * MathF.PI / 180.0f) 0.3f
    Assert.True(steep > shallow * 1.1f, $"steep {steep} vs shallow {shallow} N/m")

[<Fact>]
let ``loose soil cuts more easily than bank`` () =
    // The only difference is density, so this also checks that the old
    // compaction multiplier is gone rather than double-counted.
    let props = Tuning.soil Gravel
    let cut compaction =
        Fee.resistance
            { Props = props
              Rake = 0.8f
              Compaction = compaction
              Moisture = 0uy
              Surcharge = 0.0f
              MaxDepth = 0.6f
              Depth = 0.3f
              Width = 0.6f }

    let bank = cut 255uy
    let loose = cut 0uy
    Assert.True(loose < bank * 0.95f, $"loose {loose} N vs bank {bank} N")

[<Fact>]
let ``nothing is removed or resisted at zero depth`` () =
    let props = Tuning.soil Topsoil
    Assert.Equal(0.0f, Fee.cuttingForcePerWidth props 0.8f 0.0f)
    let belowSurface =
        Fee.resistance
            { Props = props
              Rake = 0.8f
              Compaction = 255uy
              Moisture = 0uy
              Surcharge = 0.0f
              MaxDepth = 0.6f
              Depth = -0.1f
              Width = 0.6f }

    Assert.Equal(0.0f, belowSurface)

[<Fact>]
let ``the rake is clamped into the model's valid range`` () =
    let props = Tuning.soil DrySand
    let degenerate = Fee.cuttingForcePerWidth props 0.0f 0.3f
    let minimum = Fee.cuttingForcePerWidth props (Tuning.FeeRakeMinDeg * MathF.PI / 180.0f) 0.3f
    Assert.True(Single.IsFinite degenerate && degenerate > 0.0f)
    Assert.Equal(minimum, degenerate)

[<Fact>]
let ``cutting force is bounded across every material and rake`` () =
    for material in [ Topsoil; DrySand; WetSand; Gravel; Clay; Grass ] do
        let props = Tuning.soil material

        for rakeDeg in 0.0f .. 5.0f .. 95.0f do
            let force =
                Fee.cuttingForcePerWidth props (rakeDeg * MathF.PI / 180.0f) 0.5f

            Assert.True(Single.IsFinite force, $"{material} rake {rakeDeg} was not finite")
            Assert.InRange(force, 0.0f, 100_000.0f)

[<Fact>]
let ``spoil piled ahead of the blade adds surcharge resistance`` () =
    // Phase 2D: the last tuned coefficient in the cutting path (a
    // `1 + 0.5·fill` multiplier) is replaced by the published N_q term,
    // driven by the weight of the loose soil actually in front of the lip.
    let props = Tuning.soil DrySand
    let rake = 0.8f
    let depth = 0.3f
    let clean = Fee.cuttingForcePerWidth props rake depth

    let withBerm =
        Fee.forcePerWidth props.FrictionAngle (float32 props.BankDensity * 9.81f) 0.0f 400.0f rake depth

    Assert.True(withBerm > clean, $"a berm must add resistance: {withBerm} vs {clean} N/m")
    // N_q is O(1) for sand, so a 400 N/m surcharge cannot triple the force.
    Assert.InRange(withBerm / clean, 1.02f, 3.0f)

[<Fact>]
let ``no spoil ahead means no surcharge term`` () =
    let props = Tuning.soil Topsoil
    let rake = 0.8f
    let depth = 0.25f

    let cohesion = float32 (props.Cohesion / 1.0f<kPa>) * 1000.0f

    let withZero =
        Fee.forcePerWidth
            props.FrictionAngle
            (float32 props.BankDensity * 9.81f)
            cohesion
            0.0f
            rake
            depth

    Assert.Equal(Fee.cuttingForcePerWidth props rake depth, withZero)

[<Fact>]
let ``surcharge resistance grows with the pile`` () =
    let props = Tuning.soil Gravel
    let rake = 0.7f
    let depth = 0.25f

    let force (q: float32) =
        Fee.forcePerWidth props.FrictionAngle (float32 props.BankDensity * 9.81f) 0.0f q rake depth

    Assert.True(force 800.0f > force 300.0f, "a heavier berm must resist more")
    Assert.True(force 300.0f > force 0.0f)
