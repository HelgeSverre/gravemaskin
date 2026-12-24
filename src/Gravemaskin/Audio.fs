namespace Gravemaskin.Shell

open System
open System.IO
open System.Reflection
open Silk.NET.OpenAL
open Gravemaskin
open Gravemaskin.ProcGen

/// Event-driven audio: two looping beds (engine, hydraulics) modulated by
/// machine state, one-shots for events, plus the Bagger 288 MIDI theme when
/// operating the Bagger 293. If OpenAL init fails the game plays on silently.
type AudioSystem(volume: float32) =
    let context = new AudioContext()
    let al = AL.GetApi()

    let upload (sound: AudioSynth.Sound) =
        let buffer = al.GenBuffer()
        al.BufferData(buffer, BufferFormat.Mono16, sound.Samples, sound.SampleRate)
        buffer

    let loadEmbeddedMidi (logicalName: string) : byte[] option =
        let asm = Assembly.GetExecutingAssembly()
        use stream = asm.GetManifestResourceStream(logicalName)

        if isNull stream then
            let fallback = Path.Combine(AppContext.BaseDirectory, "Assets", logicalName)
            if File.Exists fallback then Some(File.ReadAllBytes fallback) else None
        else
            use ms = new MemoryStream()
            stream.CopyTo ms
            Some(ms.ToArray())

    let engineBuffer = upload (AudioSynth.engineLoop ())
    let hydraulicBuffer = upload (AudioSynth.hydraulicLoop ())
    let squealBuffer = upload (AudioSynth.reliefSqueal ())
    let pourBuffer = upload (AudioSynth.soilPour ())
    let clankBuffer = upload (AudioSynth.clank ())
    let beepBuffer = upload (AudioSynth.warningBeep ())

    let baggerMusicBuffer =
        loadEmbeddedMidi "bagger288.mid"
        |> Option.map (fun bytes -> upload (BaggerSynth.renderMidi bytes))

    let engineSource = al.GenSource()
    let hydraulicSource = al.GenSource()
    let baggerMusicSource = baggerMusicBuffer |> Option.map (fun _ -> al.GenSource())
    let oneShots = Array.init 8 (fun _ -> al.GenSource())
    let mutable oneShotIndex = 0
    let mutable squealCooldown = 0.0f
    let mutable beepCooldown = 0.0f
    let mutable pourCooldown = 0.0f
    let mutable impactCooldown = 0.0f
    let mutable impactPitchIdx = 0
    let mutable baggerMusicGain = 0.0f
    let mutable baggerMusicPlaying = false

    do
        al.SetSourceProperty(engineSource, SourceBoolean.Looping, true)
        al.SetSourceProperty(engineSource, SourceInteger.Buffer, int engineBuffer)
        al.SetSourceProperty(engineSource, SourceFloat.Gain, 0.5f * volume)
        al.SourcePlay engineSource
        al.SetSourceProperty(hydraulicSource, SourceBoolean.Looping, true)
        al.SetSourceProperty(hydraulicSource, SourceInteger.Buffer, int hydraulicBuffer)
        al.SetSourceProperty(hydraulicSource, SourceFloat.Gain, 0.0f)
        al.SourcePlay hydraulicSource

        match baggerMusicSource, baggerMusicBuffer with
        | Some src, Some buf ->
            al.SetSourceProperty(src, SourceBoolean.Looping, true)
            al.SetSourceProperty(src, SourceInteger.Buffer, int buf)
            al.SetSourceProperty(src, SourceFloat.Gain, 0.0f)
        | _ -> ()

    let playOneShotPitched buffer gain pitch =
        let source = oneShots.[oneShotIndex]
        oneShotIndex <- (oneShotIndex + 1) % oneShots.Length
        al.SourceStop source
        al.SetSourceProperty(source, SourceInteger.Buffer, int buffer)
        al.SetSourceProperty(source, SourceFloat.Pitch, pitch)
        al.SetSourceProperty(source, SourceFloat.Gain, gain * volume)
        al.SourcePlay source

    let playOneShot buffer gain = playOneShotPitched buffer gain 1.0f

    /// Per-frame: engine pitch follows demand, whine follows flow.
    member _.Update(machine: Machine option, events: ResizeArray<GameEvent>, dt: float32) =
        squealCooldown <- max 0.0f (squealCooldown - dt)
        beepCooldown <- max 0.0f (beepCooldown - dt)
        pourCooldown <- max 0.0f (pourCooldown - dt)
        impactCooldown <- max 0.0f (impactCooldown - dt)

        let isBagger =
            match machine with
            | Some m -> m.Rig.IsBucketWheel
            | None -> false

        match baggerMusicSource with
        | Some src ->
            let targetGain = if isBagger then 0.88f * volume else 0.0f
            let rate = if isBagger then 1.2f else 1.4f

            if baggerMusicGain < targetGain then
                baggerMusicGain <- min targetGain (baggerMusicGain + rate * dt)
            elif baggerMusicGain > targetGain then
                baggerMusicGain <- max targetGain (baggerMusicGain - rate * dt)

            if baggerMusicGain > 0.001f then
                if not baggerMusicPlaying then
                    al.SourcePlay src
                    baggerMusicPlaying <- true

                al.SetSourceProperty(src, SourceFloat.Gain, baggerMusicGain)
            elif baggerMusicPlaying then
                al.SetSourceProperty(src, SourceFloat.Gain, 0.0f)
                al.SourceStop src
                baggerMusicPlaying <- false
        | None -> ()

        // Duck the diesel drone while the Bagger 288 theme is playing so the music cuts through clearly.
        let engineGain = (if isBagger then 0.22f else 0.50f) * volume
        al.SetSourceProperty(engineSource, SourceFloat.Gain, engineGain)

        match machine with
        | Some m ->
            // Demand proxy: sum of granted scales weighted per function.
            let mutable demand = 0.0f

            for i in 0 .. Hydraulics.FunctionCount - 1 do
                demand <- demand + (1.0f - m.GrantedScale i) * 0.5f

            let working = if m.StallActive then 1.0f else demand
            al.SetSourceProperty(engineSource, SourceFloat.Pitch, 0.9f + working * 0.35f)
            al.SetSourceProperty(hydraulicSource, SourceFloat.Gain, MathF.Min(demand * 0.8f, 0.6f) * volume)
        | None -> ()

        for event in events do
            match event with
            | HydraulicStall when squealCooldown = 0.0f ->
                squealCooldown <- 0.8f
                playOneShot squealBuffer 0.5f
            | SoilDumped _ when pourCooldown = 0.0f ->
                pourCooldown <- 0.35f
                playOneShot pourBuffer 0.6f
            | RockStruck when impactCooldown = 0.0f ->
                impactCooldown <- 0.09f
                // Slight pitch variation so continuous demolition sounds gritty, not robotic.
                let pitches = [| 0.86f; 1.02f; 0.92f; 1.08f; 0.80f |]
                let p = pitches.[impactPitchIdx % pitches.Length]
                impactPitchIdx <- impactPitchIdx + 1
                playOneShotPitched clankBuffer 0.85f p
            | TipWarning when beepCooldown = 0.0f ->
                beepCooldown <- 2.5f
                playOneShot beepBuffer 0.45f
            | _ -> ()

    interface IDisposable with
        member _.Dispose() =
            al.SourceStop engineSource
            al.SourceStop hydraulicSource

            match baggerMusicSource with
            | Some src ->
                al.SourceStop src
                al.DeleteSource src
            | None -> ()

            for source in oneShots do
                al.SourceStop source
                al.DeleteSource source

            al.DeleteSource engineSource
            al.DeleteSource hydraulicSource

            for buffer in [| engineBuffer; hydraulicBuffer; squealBuffer; pourBuffer; clankBuffer; beepBuffer |] do
                al.DeleteBuffer buffer

            match baggerMusicBuffer with
            | Some buf -> al.DeleteBuffer buf
            | None -> ()

            (context :> IDisposable).Dispose()
