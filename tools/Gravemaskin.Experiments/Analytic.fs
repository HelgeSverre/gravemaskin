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

            let sim =
                depths
                |> Array.map (fun d -> float (Fee.resistanceAt 0.6f props 255uy 0uy (float32 d) 1.0f))

            let ref45 =
                depths
                |> Array.map (fun d -> float (Reference.cuttingForcePerWidth props 45.0f (float32 d)))

            let ref90 =
                depths
                |> Array.map (fun d -> float (Reference.cuttingForcePerWidth props 90.0f (float32 d)))

            let ratio = Array.map2 (fun s r -> if r > 0.0 then s / r else nan) sim ref45

            let csv = Path.Combine(directory, name + ".csv")

            writeCsv
                csv
                [| "depth"; "sim_N_per_m"; "ref_rake45_N_per_m"; "ref_rake90_N_per_m"; "ratio_sim_ref45" |]
                (Array.init depths.Length (fun i -> [| depths.[i]; sim.[i]; ref45.[i]; ref90.[i]; ratio.[i] |]))

            plot
                (Path.Combine(directory, name + ".svg"))
                $"Cutting resistance per metre of blade — {name}"
                "N/m"
                "depth"
                depths
                [ "sim_N_per_m", sim; "ref_rake45_N_per_m", ref45; "ref_rake90_N_per_m", ref90 ]

            rows <- rows + depths.Length

        rows

    /// N-factor table: what the published closed forms give for each material
    /// at two rake angles, next to the two folded constants the sim uses.
    let private nFactors (outDir: string) =
        let directory = Path.Combine(outDir, "analytic", "n-factors")
        Directory.CreateDirectory directory |> ignore

        let rows =
            [ for material in materials do
                  let props = Tuning.soil material

                  for rake in [ 45.0f; 60.0f; 75.0f; 90.0f ] do
                      let struct (ng, nc, struct (betag, betac)) = Reference.mckyes props rake
                      let simNg = Tuning.FeeGammaFactor
                      let simNc = Tuning.FeeCohesionFactor

                      yield
                          [| float (Volume.byteOfMaterial material)
                             float props.FrictionAngle * 180.0 / Math.PI
                             float props.Cohesion
                             float rake
                             float ng
                             float nc
                             float betag * 180.0 / Math.PI
                             float betac * 180.0 / Math.PI
                             float simNg
                             float simNc |] ]

        writeCsv
            (Path.Combine(directory, "n-factors.csv"))
            [| "material"; "phi_deg"; "cohesion_kpa"; "rake_deg"
               "n_gamma_ref"; "n_c_ref"; "beta_gamma_deg"; "beta_c_deg"
               "n_gamma_sim"; "n_c_sim" |]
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
