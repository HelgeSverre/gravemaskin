namespace Gravemaskin.Experiments

open System
open System.Globalization
open System.IO
open System.Text

/// One figure: a set of CSV columns drawn against a shared X column.
type PlotSpec =
    { Title: string
      YLabel: string
      /// CSV column names to draw. Missing columns are skipped loudly.
      Series: string list
      /// X column; defaults to time in seconds.
      XColumn: string
      /// Optional horizontal reference line (drawn dashed, labelled).
      ReferenceLine: (float * string) option }

[<RequireQualifiedAccess>]
module PlotSpec =
    let ofTime (title: string) (yLabel: string) (series: string list) =
        { Title = title
          YLabel = yLabel
          Series = series
          XColumn = "t"
          ReferenceLine = None }

/// A dependency-free SVG line plot. Deliberately plain: the point of these
/// figures is to read numbers off, not to look good.
[<RequireQualifiedAccess>]
module Plots =

    let private palette =
        [| "#1a6bb5"; "#c0392b"; "#1e8449"; "#8e44ad"; "#d68910"; "#16697a"; "#7b241c"; "#4a7c59" |]

    let private invariant (value: float) =
        value.ToString("0.######", CultureInfo.InvariantCulture)

    let private nice (value: float) =
        let magnitude = 10.0 ** Math.Floor(Math.Log10(max (abs value) 1e-12))
        let scaled = value / magnitude
        let step = if scaled < 1.5 then 1.0 elif scaled < 3.0 then 2.0 elif scaled < 7.0 then 5.0 else 10.0
        step * magnitude

    let private escape (text: string) =
        text.Replace("&", "&amp;").Replace("<", "&lt;").Replace(">", "&gt;")

    /// Render `series` from parallel column arrays. `columns` maps a name to
    /// its values; every series must have the same length as the X column.
    let render
        (path: string)
        (spec: PlotSpec)
        (columns: System.Collections.Generic.Dictionary<string, float[]>)
        (xValues: float[])
        =
        let width, height = 960.0, 540.0
        let left, right, top, bottom = 78.0, 22.0, 52.0, 62.0
        let plotWidth = width - left - right
        let plotHeight = height - top - bottom

        let drawn =
            spec.Series
            |> List.choose (fun name ->
                match columns.TryGetValue name with
                | true, values when values.Length = xValues.Length -> Some(name, values)
                | _ -> None)

        let mutable xMin = infinity
        let mutable xMax = -infinity
        let mutable yMin = infinity
        let mutable yMax = -infinity

        for x in xValues do
            xMin <- min xMin x
            xMax <- max xMax x

        for _, values in drawn do
            for y in values do
                if not (Double.IsNaN y || Double.IsInfinity y) then
                    yMin <- min yMin y
                    yMax <- max yMax y

        match spec.ReferenceLine with
        | Some(v, _) ->
            yMin <- min yMin v
            yMax <- max yMax v
        | None -> ()

        if xMax <= xMin then
            xMax <- xMin + 1.0

        if yMax <= yMin then
            let pad = max 1.0 (abs yMax * 0.1)
            yMin <- yMin - pad
            yMax <- yMax + pad

        // Pad the Y range so the extremes are not on the frame.
        let yPad = (yMax - yMin) * 0.06
        yMin <- yMin - yPad
        yMax <- yMax + yPad

        let sx (x: float) = left + (x - xMin) / (xMax - xMin) * plotWidth
        let sy (y: float) = top + plotHeight - (y - yMin) / (yMax - yMin) * plotHeight

        let sb = StringBuilder()
        let line (text: string) = sb.AppendLine text |> ignore

        line "<?xml version=\"1.0\" encoding=\"utf-8\"?>"

        line
            $"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{int width}\" height=\"{int height}\" viewBox=\"0 0 {int width} {int height}\" font-family=\"-apple-system, Helvetica, Arial, sans-serif\">"

        line "<rect width=\"100%\" height=\"100%\" fill=\"#ffffff\"/>"
        line $"<text x=\"{left}\" y=\"28\" font-size=\"17\" font-weight=\"600\" fill=\"#111\">{escape spec.Title}</text>"
        line $"<text x=\"{left}\" y=\"{top + plotHeight + 40.0}\" font-size=\"13\" fill=\"#333\">{escape spec.XColumn}</text>"

        line
            $"<text x=\"18\" y=\"{top + plotHeight / 2.0}\" font-size=\"13\" fill=\"#333\" transform=\"rotate(-90 18 {top + plotHeight / 2.0})\" text-anchor=\"middle\">{escape spec.YLabel}</text>"

        // Frame + grid.
        line
            $"<rect x=\"{left}\" y=\"{top}\" width=\"{plotWidth}\" height=\"{plotHeight}\" fill=\"none\" stroke=\"#bbb\" stroke-width=\"1\"/>"

        let yStep = nice ((yMax - yMin) / 6.0)
        let mutable y = Math.Ceiling(yMin / yStep) * yStep

        while y <= yMax + yStep * 0.001 do
            let py = sy y
            line $"<line x1=\"{left}\" y1=\"{py}\" x2=\"{left + plotWidth}\" y2=\"{py}\" stroke=\"#eee\" stroke-width=\"1\"/>"

            line
                $"<text x=\"{left - 8.0}\" y=\"{py + 4.0}\" text-anchor=\"end\" font-size=\"11\" fill=\"#555\">{invariant y}</text>"

            y <- y + yStep

        let xStep = nice ((xMax - xMin) / 8.0)
        let mutable x = Math.Ceiling(xMin / xStep) * xStep

        while x <= xMax + xStep * 0.001 do
            let px = sx x
            line $"<line x1=\"{px}\" y1=\"{top}\" x2=\"{px}\" y2=\"{top + plotHeight}\" stroke=\"#f2f2f2\" stroke-width=\"1\"/>"

            line
                $"<text x=\"{px}\" y=\"{top + plotHeight + 18.0}\" text-anchor=\"middle\" font-size=\"11\" fill=\"#555\">{invariant x}</text>"

            x <- x + xStep

        // Reference line.
        match spec.ReferenceLine with
        | Some(value, label) ->
            let py = sy value

            line
                $"<line x1=\"{left}\" y1=\"{py}\" x2=\"{left + plotWidth}\" y2=\"{py}\" stroke=\"#999\" stroke-width=\"1.2\" stroke-dasharray=\"6 4\"/>"

            line $"<text x=\"{left + plotWidth - 6.0}\" y=\"{py - 6.0}\" text-anchor=\"end\" font-size=\"11\" fill=\"#666\">{escape label}</text>"
        | None -> ()

        // Series.
        drawn
        |> List.iteri (fun index (_, values) ->
            let color = palette.[index % palette.Length]
            let path = StringBuilder()

            for i in 0 .. values.Length - 1 do
                let value = values.[i]

                if not (Double.IsNaN value || Double.IsInfinity value) then
                    let px, py = sx xValues.[i], sy value
                    path.Append(if path.Length = 0 then "M " else " L ") |> ignore
                    path.Append($"%.2f{px} %.2f{py}") |> ignore

            line
                $"<path d=\"{path.ToString()}\" fill=\"none\" stroke=\"{color}\" stroke-width=\"1.8\" stroke-linejoin=\"round\"/>")

        drawn
        |> List.iteri (fun index (name, _) ->
            let cy = 20.0 + float index * 16.0
            let cx = left + plotWidth - 150.0
            let color = palette.[index % palette.Length]
            line $"<rect x=\"{cx}\" y=\"{cy - 8.0}\" width=\"10\" height=\"3\" fill=\"{color}\"/>"
            line $"<text x=\"{cx + 15.0}\" y=\"{cy - 4.0}\" font-size=\"11\" fill=\"#333\">{escape name}</text>")

        line "</svg>"

        File.WriteAllText(path, sb.ToString())

        drawn.Length
