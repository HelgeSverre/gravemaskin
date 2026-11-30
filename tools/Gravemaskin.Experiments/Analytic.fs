namespace Gravemaskin.Experiments

open System
open System.Globalization
open System.IO
open System.Text
open Gravemaskin

/// Experiments that need no simulation: the model's own equations evaluated
/// over a parameter sweep, against the published reference forms. These are
/// the cheapest and strongest checks we can run, because both sides are
/// closed-form and the difference is purely the model.
[<RequireQualifiedAccess>]
module Analytic =

    let private invariant = CultureInfo.InvariantCulture
    let private materials = [ Topsoil; DrySand; WetSand; Gravel; Clay; Grass ]

    let private materialName (material: SoilMaterial) =
        match material with
        | Topsoil -> "topsoil"
        | DrySand -> "dry-sand"
        | WetSand -> "wet-sand"
        | Gravel -> "gravel"
        | Clay -> "clay"
        | Grass -> "grass"

    /// Write a long-format CSV: one row per sample, one column per series.
    let private writeCsv (path: string) (header: string[]) (rows: float[][]) =
        let builder = StringBuilder()
        builder.Append(String.Join(",", header)).Append('\n') |> ignore

        for row in rows do
            builder
                .Append(String.Join(",", row |> Array.map (fun value -> value.ToString("0.######", invariant))))
                .Append('\n')
            |> ignore

        File.WriteAllText(path, builder.ToString())

    let private plot
        (path: string)
        (title: string)
        (yLabel: string)
        (xLabel: string)
        (xValues: float[])
        (series: (string * float[]) list)
        =
        let columns = System.Collections.Generic.Dictionary<string, float[]>()
        columns.[xLabel] <- xValues

        for name, values in series do
            columns.[name] <- values

        Plots.render
            path
            { Title = title
              YLabel = yLabel
              Series = series |> List.map fst
              XColumn = xLabel
              ReferenceLine = None }
            columns
            xValues
        |> ignore

    /// Cutting resistance against depth, model versus published N-factors.
    /// The sim curve is `Fee.resistanceAt` at bank compaction, dry, unit
    /// width — exactly what the tick path computes, with the width and
    /// compaction multipliers factored out. The reference curve is the
    /// trial-wedge closed form with δ = ⅔φ (estimated) at two rake angles.
    let private cutResistance (outDir: string) =
        let directory = Path.Combine(outDir, "analytic", "cut-resistance")
        Directory.CreateDirectory directory |> ignore

        let depths = Array.init 61 (fun i -> float (i) * 0.01) // 0 … 0.60 m
        let mutable rows = 0

        for material in materials do
            let props = Tuning.soil material
            let name = materialName material

            // The shipped model at bank density, dry, unit width.
            let sim =
                depths
                |> Array.map (fun d -> float (Fee.cuttingForcePerWidth props 0.785f (float32 d)))

            // The published closed form (Reece/McKyes via Holz eq. 2) at the
            // same rake — independent of the numerical derivation.
            let closed =
                depths
                |> Array.map (fun d -> float (Reference.cuttingForcePerWidth props 45.0f (float32 d)))

            // The folded model this replaced (N_gamma 6, N_c 5), quoted from
            // the pre-2B code, for the before/after figure.
            let gamma = float32 props.BankDensity * 9.81f
            let cohesion = float32 (props.Cohesion / 1.0f<kPa>) * 1000.0f

            let folded =
                depths
                |> Array.map (fun d ->
                    float (0.5f * gamma * float32 d * float32 d * 6.0f + cohesion * float32 d * 5.0f))

            let ratio = Array.map2 (fun a b -> if b > 0.0 then a / b else nan) sim closed

            let csv = Path.Combine(directory, name + ".csv")

            writeCsv
                csv
                [| "depth"; "model_N_per_m"; "closed_form_N_per_m"; "folded_model_N_per_m"; "ratio_model_closed" |]
                (Array.init depths.Length (fun i -> [| depths.[i]; sim.[i]; closed.[i]; folded.[i]; ratio.[i] |]))

            plot
                (Path.Combine(directory, name + ".svg"))
                $"Cutting resistance per metre of blade — {name}"
                "N/m"
                "depth"
                depths
                [ "model_N_per_m", sim; "closed_form_N_per_m", closed; "folded_model_N_per_m", folded ]

            rows <- rows + depths.Length

        rows

    /// N-factor table: the published closed forms next to the shipped model's
    /// effective factors at a 0.3 m bite. For cohesionless soil the two N_gamma
    /// columns must agree — that is the cross-implementation check.
    let private nFactors (outDir: string) =
        let directory = Path.Combine(outDir, "analytic", "n-factors")
        Directory.CreateDirectory directory |> ignore

        let rows =
            [ for material in materials do
                  let props = Tuning.soil material

                  for rake in [ 45.0f; 60.0f; 70.0f ] do
                      let struct (ng, nc, struct (betag, betac)) = Reference.mckyes props rake
                      // The shipped model's effective factors at a 0.3 m bite,
                      // decomposed by evaluating it with and without cohesion.
                      let gamma = float32 props.BankDensity * 9.81f
                      let cohesion = float32 (props.Cohesion / 1.0f<kPa>) * 1000.0f
                      let depth = 0.3f
                      let rho = rake * MathF.PI / 180.0f
                      let phi = props.FrictionAngle

                      let modelGamma =
                          if gamma > 0.0f then
                              // N_gamma multiplies γ·d²: the closed form already
                              // carries the wedge-area factor, so there is no ½.
                              Fee.forcePerWidth phi gamma 0.0f 0.0f rho depth / (gamma * depth * depth)
                          else
                              0.0f

                      let modelCohesion =
                          if cohesion > 0.0f then
                              Fee.forcePerWidth phi 0.0f cohesion 0.0f rho depth / (cohesion * depth)
                          else
                              0.0f

                      yield
                          [| float (Volume.byteOfMaterial material)
                             float phi * 180.0 / Math.PI
                             float props.Cohesion
                             float rake
                             float ng
                             float nc
                             float betag * 180.0 / Math.PI
                             float betac * 180.0 / Math.PI
                             float modelGamma
                             float modelCohesion |] ]

        writeCsv
            (Path.Combine(directory, "n-factors.csv"))
            [| "material"; "phi_deg"; "cohesion_kpa"; "rake_deg"
               "n_gamma_ref"; "n_c_ref"; "beta_gamma_deg"; "beta_c_deg"
               "n_gamma_model"; "n_c_model" |]
            (Array.ofList rows)

        List.length rows

    /// Repose slope and cohesive stand-up height: the two soil failure
    /// numbers the settling pass actually uses.
    let private failureLimits (outDir: string) =
        let directory = Path.Combine(outDir, "analytic", "failure-limits")
        Directory.CreateDirectory directory |> ignore

        let rows =
            [ for material in materials do
                  let props = Tuning.soil material
                  let simSlope = Settle.reposeSlope props
                  let refSlope = MathF.Tan(Reference.reposeAngle props)

                  yield
                      [| float (Volume.byteOfMaterial material)
                         float props.FrictionAngle * 180.0 / Math.PI
                         float props.Cohesion
                         float (MathF.Atan refSlope) * 180.0 / Math.PI
                         float (MathF.Atan simSlope) * 180.0 / Math.PI
                         float (Settle.criticalHeight props)
                         float (Reference.criticalCohesiveHeight props) |] ]

        writeCsv
            (Path.Combine(directory, "failure-limits.csv"))
            [| "material"; "phi_deg"; "cohesion_kpa"; "repose_deg_reference"; "repose_deg_sim_model"
               "critical_height_sim_m"; "critical_height_4c_over_gamma_m" |]
            (Array.ofList rows)

        List.length rows

    /// Nominal ground pressure from the spec sheet, inverted to the contact
    /// area it implies. The rig carries no shoe width or track length, so this
    /// is the only tracking of that number the harness can do until Phase 4
    /// adds the geometry.
    let private groundPressure (outDir: string) =
        let directory = Path.Combine(outDir, "analytic", "ground-pressure")
        Directory.CreateDirectory directory |> ignore

        let rigs = [ Tuning.u17Rig; Tuning.tb216Rig; Tuning.cat320Rig ]

        let rows =
            [ for rig in rigs do
                  let spec = rig.Spec
                  let weight = float32 spec.OperatingMass * 9.81f
                  let area = Reference.impliedContactArea spec

                  yield
                      [| weight |> float
                         float spec.GroundPressure
                         float area
                         float rig.Scale |] ]

        writeCsv
            (Path.Combine(directory, "ground-pressure.csv"))
            [| "weight_n"; "spec_kpa"; "implied_contact_area_m2"; "rig_scale" |]
            (Array.ofList rows)

        List.length rows

    /// (experiment name, rows written).
    let run (outDir: string) =
        [ "analytic/cut-resistance", cutResistance outDir
          "analytic/n-factors", nFactors outDir
          "analytic/failure-limits", failureLimits outDir
          "analytic/ground-pressure", groundPressure outDir ]
