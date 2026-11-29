namespace Gravemaskin.Experiments

open System
open Gravemaskin

/// Reference models used ONLY to judge the simulator. Nothing here is called
/// by the sim; every quantity carries its provenance so a figure cannot be
/// mistaken for a measurement.
///
/// Provenance codes used throughout the harness:
///   S = manufacturer spec sheet
///   L = published literature (equation or table)
///   A = analytical/exact for the model as written
///   E = estimated parameter (stated assumption)
///   G = gameplay-tuned constant
[<RequireQualifiedAccess>]
module Reference =

    let deg (d: float32) = d * MathF.PI / 180.0f

    /// Tool–soil friction angle. Steel on soil is usually taken as roughly
    /// two thirds of the internal friction angle; no machine-specific value
    /// was available. Shared with the simulator through Tuning so the
    /// comparison isolates the geometry, not the assumption. (E)
    let toolSoilFriction (props: SoilProperties) =
        Tuning.ToolSoilFrictionRatio * props.FrictionAngle

    /// Failure-plane angle that minimises a trial-wedge factor, over the
    /// physically admissible range. (L: method of trial wedges, McKyes 1985)
    let private optimalBeta (factor: float32 -> float32) =
        let mutable best = infinityf
        let mutable bestBeta = deg 45.0f

        for i in 1..400 do
            let beta = deg 8.0f + (deg 80.0f) * float32 i / 400.0f
            let value = factor beta

            if not (Single.IsNaN value || Single.IsInfinity value) && value > 0.0f && value < best then
                best <- value
                bestBeta <- beta

        struct (best, bestBeta)

    /// Reece/McKyes N-factors for a wide blade on level ground, from the
    /// trial-wedge equilibrium closed forms given by Holz et al. (ISARC 2013),
    /// eq. (2) with soil slope α = 0:
    ///
    ///   N_γ = (cot β + cot ρ)·sin(β + φ) / (2·sin(ρ + δ + φ + β))
    ///   N_c = cos φ / (sin ρ · sin(ρ + δ + φ + β))
    ///
    /// where ρ is the rake angle measured from the horizontal ground, φ the
    /// internal friction angle and δ the tool–soil friction angle. The
    /// surcharge (N_q) and adhesion (N_a) factors are NOT implemented here:
    /// the current sim models surcharge as a fill-ratio multiplier and has no
    /// adhesion term, so comparing them would be comparing to nothing.
    ///
    /// Singularity: when ρ + δ + φ + β ≥ π the trial wedge has no static
    /// equilibrium and the closed form diverges. Those β are rejected rather
    /// than clamped; a production model needs the published fallback.
    let private gammaFactor (rake: float32) (phi: float32) (delta: float32) (beta: float32) =
        let denom = 2.0f * MathF.Sin(rake + delta + phi + beta)

        if MathF.Abs denom < 1.0e-4f then
            infinityf
        else
            (1.0f / MathF.Tan beta + 1.0f / MathF.Tan rake) * MathF.Sin(beta + phi) / denom

    let private cohesionFactor (rake: float32) (phi: float32) (delta: float32) (beta: float32) =
        let denom = MathF.Sin rake * MathF.Sin(rake + delta + phi + beta)

        if MathF.Abs denom < 1.0e-4f then
            infinityf
        else
            MathF.Cos phi / denom

    /// (N_γ, N_c, β at which each was minimised). (L)
    let mckyes (props: SoilProperties) (rakeDegrees: float32) =
        let rake = deg rakeDegrees
        let phi = props.FrictionAngle
        let delta = toolSoilFriction props
        let struct (ng, betag) = optimalBeta (gammaFactor rake phi delta)
        let struct (nc, betac) = optimalBeta (cohesionFactor rake phi delta)
        struct (ng, nc, struct (betag, betac))

    /// Reference cutting resistance per unit width (N/m):
    ///   F/w = γ·d²·N_γ + c·d·N_c
    ///
    /// Note there is NO ½ in front of the gravity term: the published N_γ
    /// already carries the wedge-area factor (its closed form has a 2 in the
    /// denominator). An earlier version of this file applied an extra ½ and
    /// therefore read every published force at half its value.
    let cuttingForcePerWidth (props: SoilProperties) (rakeDegrees: float32) (depth: float32) =
        let struct (ng, nc, _) = mckyes props rakeDegrees
        let gamma = float32 props.BankDensity * 9.81f
        let c = float32 (props.Cohesion / 1.0f<kPa>) * 1000.0f
        gamma * depth * depth * ng + c * depth * nc

    /// Hydraulic cylinder force at relief for a given active area (N). (A)
    let cylinderForce (pressure: float32) (area: float32) = pressure * area

    /// Ground pressure implied by the spec sheet: machine weight divided by
    /// the contact area the sheet's number implies. Used to recover the
    /// missing track geometry (length on ground × shoe width), not as a
    /// prediction. (S inverse)
    let impliedContactArea (spec: MachineSpec) =
        let mass = float32 (spec.OperatingMass / 1.0f<kg>)
        let pressure = float32 (spec.GroundPressure / 1.0f<kPa>)
        mass * 9.81f / (pressure * 1000.0f)

    /// Angle of repose of a loose heap, ignoring the sim's cohesion bonus. (A)
    let reposeAngle (props: SoilProperties) = MathF.Atan(MathF.Tan props.FrictionAngle)

    /// Critical vertical height a cohesive face can stand: h ≈ 4c/γ. (L: Taylor)
    let criticalCohesiveHeight (props: SoilProperties) =
        let c = float32 (props.Cohesion / 1.0f<kPa>) * 1000.0f

        if c <= 0.0f then
            0.0f
        else
            4.0f * c / (float32 props.BankDensity * 9.81f)
