module Gravemaskin.Experiments.Program

open System
open System.Diagnostics
open System.Runtime.InteropServices
open System.Globalization
open System.IO
open System.Text
open Gravemaskin
open Gravemaskin.Experiments

let private hasFlag (name: string) (args: string[]) = args |> Array.contains name

let private argValue (name: string) (args: string[]) =
    args
    |> Array.tryFindIndex ((=) name)
    |> Option.bind (fun index -> if index + 1 < args.Length then Some args.[index + 1] else None)

let private mark (verdict: string) =
    match verdict with
    | "pass" -> "pass"
    | "fail" -> "FAIL"
    | _ -> "info"

let private printScenario (result: RunResult) =
    let passed = result.Checks |> List.filter (fun c -> c.Verdict = "pass") |> List.length

    let failed = result.Checks |> List.filter (fun c -> c.Verdict = "fail") |> List.length

    printfn ""
    printfn "  %s" result.Name
    printfn "    %d samples, hash 0x%016x" result.Samples result.Hash

    printfn
        "    tick %.3f ms median / %.3f ms p95 / %.3f ms max, %.0f B median alloc"
        result.Stats.MedianMs
        result.Stats.P95Ms
        result.Stats.MaxMs
        result.Stats.MedianAllocBytes

    for check in result.Checks do
        printfn "      [%-4s] %s — %s (expected %s)" (mark check.Verdict) check.Name check.Measured check.Expected

    printfn "    %d passed, %d failed" passed failed

let private manifest (outDir: string) (args: string[]) =
    let rig = Tuning.u17Rig

    let builder = StringBuilder()
    builder.Append("{\n") |> ignore
    builder.Append("  \"generated\": ").Append(Json.str (DateTime.UtcNow.ToString("o"))) |> ignore
    builder.Append(",\n  \"framework\": ").Append(Json.str (Environment.Version.ToString())) |> ignore
    builder.Append(",\n  \"os\": ").Append(Json.str (Environment.OSVersion.ToString())) |> ignore
    builder.Append(",\n  \"architecture\": ").Append(Json.str (RuntimeInformation.ProcessArchitecture.ToString())) |> ignore
    let commit = Environment.GetEnvironmentVariable "GIT_COMMIT" |> Option.ofObj |> Option.defaultValue "unversioned"
    builder.Append(",\n  \"gitCommit\": ").Append(Json.str commit) |> ignore
    builder.Append(",\n  \"tickRate\": ").Append(Tuning.TickRate) |> ignore
    builder.Append(",\n  \"solver\": {\"velocityIterations\": ").Append(Tuning.SolverVelocityIterations) |> ignore
    builder.Append(", \"substeps\": ").Append(Tuning.SolverSubsteps) |> ignore
    builder.Append("},\n  \"threadCount\": ").Append(Sim.defaultThreadCount) |> ignore
    builder.Append(",\n  \"rig\": {") |> ignore
    builder.Append("\"name\": ").Append(Json.str rig.Spec.Name) |> ignore
    builder.Append(", \"operatingMass\": ").Append(float rig.Spec.OperatingMass) |> ignore
    builder.Append(", \"circuits\": [") |> ignore

    rig.Spec.Circuits
    |> Array.iteri (fun index (flow, relief) ->
        if index > 0 then
            builder.Append(", ") |> ignore

        builder.Append("{\"flowLpm\": ").Append(Json.num (float flow)) |> ignore
        builder.Append(", \"reliefMpa\": ").Append(Json.num (float relief)).Append('}') |> ignore)

    builder.Append("], \"bucketBreakoutKn\": ").Append(float rig.Spec.BucketBreakout) |> ignore
    builder.Append(", \"groundPressureKpa\": ").Append(float rig.Spec.GroundPressure) |> ignore
    builder.Append(", \"bucketCapacityKg\": ").Append(Json.num rig.BucketCapacityKg) |> ignore
    builder.Append("}\n}\n") |> ignore

    let path = Path.Combine(outDir, "manifest.json")
    File.WriteAllText(path, builder.ToString())
    path

[<EntryPoint>]
let main args =
    let outDir = argValue "--out" args |> Option.defaultValue "experiments/out"
    let only = argValue "--only" args
    let quick = hasFlag "--quick" args
    Directory.CreateDirectory outDir |> ignore

    if hasFlag "--list" args then
        printfn "Scenarios:"
        Scenarios.all () |> List.iter (fun s -> printfn "  %-28s %s" s.Name s.Purpose)
        0
    else
        printfn "Gravemaskin physics experiments → %s" outDir

        let analytic =
            if hasFlag "--no-analytic" args then
                []
            else
                let results = Analytic.run outDir
                printfn ""
                printfn "Analytic sweeps:"

                for name, rows in results do
                    printfn "  %-32s %d rows" name rows

                results

        let scenarios =
            Scenarios.all ()
            |> List.filter (fun scenario -> not (quick && scenario.Name = "perf.tick-budget"))
            |> List.filter (fun scenario ->
                match only with
                | Some fragment -> scenario.Name.Contains(fragment, StringComparison.OrdinalIgnoreCase)
                | None -> true)

        if scenarios.IsEmpty then
            eprintfn "No scenario matched --only %A" only
            2
        else
            let results = scenarios |> List.map (Runner.run outDir)

            // Determinism: the same scenario twice must produce the same
            // telemetry hash. Run on the dig cycle because it touches every
            // subsystem that could diverge (soil RNG, clump physics, contact
            // ordering with the multithreaded dispatcher).
            let determinism =
                if hasFlag "--no-determinism" args then
                    None
                else
                    let scenario = Scenarios.determinismPair ()
                    let first = Runner.run (Path.Combine(outDir, "determinism-a")) scenario
                    let second = Runner.run (Path.Combine(outDir, "determinism-b")) scenario

                    Some(first, second, first.Hash = second.Hash)

            printfn ""

            for result in results do
                printScenario result

            match determinism with
            | Some(first, second, equal) ->
                printfn ""
                printfn "  system.determinism"

                printfn
                    "      [%-4s] identical telemetry across two runs — %s vs %s"
                    (if equal then "pass" else "FAIL")
                    (sprintf "0x%016x" first.Hash)
                    (sprintf "0x%016x" second.Hash)

                printfn
                    "      [info] tick %.3f / %.3f ms median, %.0f / %.0f B median alloc"
                    first.Stats.MedianMs
                    second.Stats.MedianMs
                    first.Stats.MedianAllocBytes
                    second.Stats.MedianAllocBytes
            | None -> ()

            let manifestPath = manifest outDir args
            printfn ""
            printfn "  manifest: %s" manifestPath

            let index = StringBuilder()
            index.Append("{\n  \"generated\": ").Append(Json.str (DateTime.UtcNow.ToString("o"))) |> ignore
            index.Append(",\n  \"scenarios\": [") |> ignore

            results
            |> List.iteri (fun position result ->
                if position > 0 then
                    index.Append(',') |> ignore

                let failed = result.Checks |> List.filter (fun c -> c.Verdict = "fail") |> List.length

                index.Append("\n    {\"name\": ").Append(Json.str result.Name) |> ignore
                index.Append(", \"samples\": ").Append(result.Samples) |> ignore
                index.Append(", \"hash\": ").Append(Json.str (sprintf "0x%016x" result.Hash)) |> ignore
                index.Append(", \"failed\": ").Append(failed) |> ignore
                index.Append(", \"stepMs\": {\"median\": ").Append(Json.num result.Stats.MedianMs) |> ignore
                index.Append(", \"p95\": ").Append(Json.num result.Stats.P95Ms) |> ignore
                index.Append(", \"max\": ").Append(Json.num result.Stats.MaxMs) |> ignore
                index.Append("}, \"allocBytes\": {\"median\": ").Append(Json.num result.Stats.MedianAllocBytes) |> ignore
                index.Append(", \"max\": ").Append(Json.num result.Stats.MaxAllocBytes).Append("}}") |> ignore)

            index.Append("\n  ],\n  \"determinism\": ") |> ignore

            match determinism with
            | Some(first, second, equal) ->
                index.Append("{\"equal\": ").Append(if equal then "true" else "false") |> ignore
                index.Append(", \"hashA\": ").Append(Json.str (sprintf "0x%016x" first.Hash)) |> ignore
                index.Append(", \"hashB\": ").Append(Json.str (sprintf "0x%016x" second.Hash)).Append('}') |> ignore
            | None -> index.Append("null") |> ignore

            index.Append(",\n  \"analytic\": [") |> ignore

            analytic
            |> List.iteri (fun position (name, rows) ->
                if position > 0 then
                    index.Append(',') |> ignore

                index.Append("\n    {\"name\": ").Append(Json.str name) |> ignore
                index.Append(", \"rows\": ").Append(rows).Append('}') |> ignore)

            index.Append("\n  ]\n}\n") |> ignore
            File.WriteAllText(Path.Combine(outDir, "summary.json"), index.ToString())

            let failed =
                (results |> List.sumBy (fun r -> r.Checks |> List.filter (fun c -> c.Verdict = "fail") |> List.length))
                + match determinism with
                  | Some(_, _, false) -> 1
                  | _ -> 0

            printfn ""

            if failed = 0 then
                printfn "  All checks passed."
                0
            else
                printfn "  %d check(s) failed — see the scenario summaries above." failed
                1
