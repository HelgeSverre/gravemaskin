namespace Gravemaskin.Experiments

open System
open System.Collections.Generic
open System.Diagnostics
open System.Globalization
open System.IO
open System.Text
open Gravemaskin

/// Minimal JSON emission. The harness writes its own summary files; keeping
/// the writer here avoids pulling a serializer into the tool for a dozen
/// numbers and a list of strings.
[<RequireQualifiedAccess>]
module Json =

    let str (value: string) =
        let builder = StringBuilder(value.Length + 2)
        builder.Append('"') |> ignore

        for character in value do
            match character with
            | '"' -> builder.Append("\\\"") |> ignore
            | '\\' -> builder.Append("\\\\") |> ignore
            | '\n' -> builder.Append("\\n") |> ignore
            | '\r' -> builder.Append("\\r") |> ignore
            | '\t' -> builder.Append("\\t") |> ignore
            | c when c < ' ' -> builder.Append("\\u").Append(int c |> sprintf "%04x") |> ignore
            | c -> builder.Append(c) |> ignore

        builder.Append('"') |> ignore
        builder.ToString()

    let num (value: float) =
        if Double.IsNaN value || Double.IsInfinity value then
            "null"
        else
            value.ToString("0.######", CultureInfo.InvariantCulture)

/// Measured per-tick cost. Wall-clock on the machine that ran it; the point is
/// relative comparison across code versions on the same box.
type StepStats =
    { MeanMs: float
      MedianMs: float
      P95Ms: float
      MaxMs: float
      MedianAllocBytes: float
      MaxAllocBytes: float }

type RunResult =
    { Name: string
      Checks: CheckResult list
      /// FNV-1a over every recorded telemetry column, tick by tick.
      Hash: uint64
      Samples: int
      Stats: StepStats }

[<RequireQualifiedAccess>]
module Runner =

    let private invariant = CultureInfo.InvariantCulture

    let private percentile (sorted: float[]) (fraction: float) =
        if sorted.Length = 0 then
            0.0
        else
            let index =
                Math.Clamp(int (Math.Round(fraction * float (sorted.Length - 1))), 0, sorted.Length - 1)

            sorted.[index]

    let private stats (samples: ResizeArray<float>) (allocations: ResizeArray<float>) =
        let times = samples.ToArray() |> Array.sort
        let allocs = allocations.ToArray() |> Array.sort

        if times.Length = 0 then
            { MeanMs = 0.0
              MedianMs = 0.0
              P95Ms = 0.0
              MaxMs = 0.0
              MedianAllocBytes = 0.0
              MaxAllocBytes = 0.0 }
        else
            { MeanMs = Array.sum times / float times.Length
              MedianMs = percentile times 0.5
              P95Ms = percentile times 0.95
              MaxMs = times.[times.Length - 1]
              MedianAllocBytes = percentile allocs 0.5
              MaxAllocBytes = (if allocs.Length = 0 then 0.0 else allocs.[allocs.Length - 1]) }

    /// One simulation pass: run every tick, sample, evaluate checks. No file
    /// I/O, so a scenario can be repeated to separate signal from host noise.
    let private simulate (scenario: Scenario) =
        use world = scenario.Create()
        let machine = scenario.Spawn world
        let sample = TelemetrySample()

        let schema = Telemetry.columns @ scenario.ExtraColumns
        let series =
            schema |> List.map (fun (name, _) -> name, ResizeArray<float>(scenario.Ticks + 1))

        let mutable hash = 14695981039346656037UL
        let mutable sampled = 0
        let tickTimes = ResizeArray<float>(scenario.Ticks)
        let tickAllocations = ResizeArray<float>(scenario.Ticks)

        for tick in 0 .. scenario.Ticks - 1 do
            match scenario.Force with
            | Some force -> force world machine tick
            | None -> ()

            let allocBefore = GC.GetAllocatedBytesForCurrentThread()
            let started = Stopwatch.GetTimestamp()
            world.Step(scenario.Input tick) |> ignore
            let elapsed = Stopwatch.GetTimestamp() - started
            let allocAfter = GC.GetAllocatedBytesForCurrentThread()

            // The first ticks pay for JIT, BEPU pool growth and collision
            // structure construction; they are warmup, not steady state.
            if tick >= 30 then
                tickTimes.Add(float elapsed * 1000.0 / float Stopwatch.Frequency)
                tickAllocations.Add(float (allocAfter - allocBefore))

            if tick % scenario.SampleEvery = 0 || tick = scenario.Ticks - 1 then
                world.CaptureTelemetry sample
                Telemetry.hash sample &hash
                sampled <- sampled + 1

                for (_, getter), (_, values) in List.zip schema series do
                    values.Add(getter sample)

        let columns = Dictionary<string, float[]>()

        for name, values in series do
            columns.[name] <- values.ToArray()

        let checks =
            match scenario.Evaluate with
            | Some evaluate -> evaluate world machine columns
            | None -> []

        {| Columns = columns
           Samples = sampled
           Hash = hash
           Stats = stats tickTimes tickAllocations
           Checks = checks |}

    /// Run one scenario headless and write its CSV, figures and summary.
    ///
    /// Scenarios whose name starts with "perf" are repeated and the least
    /// contended repetition is reported: a single wall-clock pass on a busy
    /// laptop moves by 2x, which would make every before/after claim junk.
    let run (outDir: string) (scenario: Scenario) : RunResult =
        let repetitions =
            if scenario.Name.StartsWith("perf", StringComparison.Ordinal) then 3 else 1

        let first = simulate scenario
        let mutable best = first

        for _ in 2 .. repetitions do
            let next = simulate scenario

            if next.Stats.MedianMs < best.Stats.MedianMs then
                best <- next

        let directory = Path.Combine(outDir, scenario.Name)
        Directory.CreateDirectory directory |> ignore
        let columns = first.Columns
        let sampled = first.Samples
        let schema = Telemetry.columns @ scenario.ExtraColumns

        // CSV: one row per sampled tick, columns in schema order.
        let csvPath = Path.Combine(directory, "samples.csv")

        do
            use writer = new StreamWriter(csvPath, false, UTF8Encoding(false))
            writer.Write(String.Join(",", schema |> List.map fst))

            for i in 0 .. sampled - 1 do
                writer.Write('\n')

                let mutable first = true

                for name, _ in schema do
                    if not first then
                        writer.Write(',')

                    first <- false
                    writer.Write(columns.[name].[i].ToString("0.######", invariant))

            writer.Write('\n')

        // Figures.
        let plotDir = Path.Combine(directory, "plots")
        Directory.CreateDirectory plotDir |> ignore
        scenario.Plots
        |> List.iteri (fun index plot ->
            let label = plot.Title.Split(':').[0].Trim().Replace(" ", "-")
            let fileName = sprintf "%02d-%s.svg" (index + 1) label

            // Honour the plot's own X column: a capacity curve is drawn
            // against load, not time.
            let xValues =
                match columns.TryGetValue plot.XColumn with
                | true, values -> values
                | _ -> columns.["t"]

            Plots.render (Path.Combine(plotDir, fileName)) plot columns xValues |> ignore)

        let checks = best.Checks
        let runStats = best.Stats

        let summary = StringBuilder()
        summary.Append("{\n  \"name\": ").Append(Json.str scenario.Name) |> ignore
        summary.Append(",\n  \"purpose\": ").Append(Json.str scenario.Purpose) |> ignore
        summary.Append(",\n  \"notes\": ").Append(Json.str scenario.Notes) |> ignore
        summary.Append(",\n  \"seed\": ").Append(scenario.Seed) |> ignore
        summary.Append(",\n  \"ticks\": ").Append(scenario.Ticks) |> ignore
        let timingRepetitions = if repetitions > 1 then repetitions else 1
        summary.Append(",\n  \"timingRepetitions\": ").Append(timingRepetitions) |> ignore
        summary.Append(",\n  \"sampleEvery\": ").Append(scenario.SampleEvery) |> ignore
        summary.Append(",\n  \"samples\": ").Append(sampled) |> ignore
        summary.Append(",\n  \"telemetryHash\": ").Append(Json.str (sprintf "0x%016x" first.Hash)) |> ignore
        summary.Append(",\n  \"stepMs\": {") |> ignore
        summary.Append("\"mean\": ").Append(Json.num runStats.MeanMs) |> ignore
        summary.Append(", \"median\": ").Append(Json.num runStats.MedianMs) |> ignore
        summary.Append(", \"p95\": ").Append(Json.num runStats.P95Ms) |> ignore
        summary.Append(", \"max\": ").Append(Json.num runStats.MaxMs) |> ignore
        summary.Append("},\n  \"allocBytes\": {") |> ignore
        summary.Append("\"median\": ").Append(Json.num runStats.MedianAllocBytes) |> ignore
        summary.Append(", \"max\": ").Append(Json.num runStats.MaxAllocBytes) |> ignore
        summary.Append("},\n  \"checks\": [") |> ignore

        checks
        |> List.iteri (fun index check ->
            if index > 0 then
                summary.Append(',') |> ignore

            summary.Append("\n    {\"name\": ").Append(Json.str check.Name) |> ignore
            summary.Append(", \"expected\": ").Append(Json.str check.Expected) |> ignore
            summary.Append(", \"measured\": ").Append(Json.str check.Measured) |> ignore
            summary.Append(", \"verdict\": ").Append(Json.str check.Verdict).Append('}') |> ignore)

        summary.Append("\n  ]\n}\n") |> ignore
        File.WriteAllText(Path.Combine(directory, "summary.json"), summary.ToString())

        { Name = scenario.Name
          Checks = checks
          Hash = first.Hash
          Samples = sampled
          Stats = runStats }
