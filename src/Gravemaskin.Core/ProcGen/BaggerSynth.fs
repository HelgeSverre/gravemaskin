namespace Gravemaskin.ProcGen

open System

/// Dedicated MIDI parser and 90s German-techno / Dutch-gabber synthesizer
/// for the Bagger 293 Easter-egg soundtrack (bagger288.mid).
/// Kept isolated from AudioSynth so general excavator SFX stays minimal.
[<RequireQualifiedAccess>]
module BaggerSynth =

    [<Literal>]
    let private Rate = 22050

    let private rng = Random 288
    let private noiseAt = Array.init Rate (fun _ -> float32 (rng.NextDouble() * 2.0 - 1.0))

    type private MidiNote =
        { Channel: int
          Note: int
          Velocity: float32
          StartTick: int
          EndTick: int }

    let private readU16BE (data: byte[]) (pos: int) =
        (int data.[pos] <<< 8) ||| int data.[pos + 1]

    let private readU32BE (data: byte[]) (pos: int) =
        (int data.[pos] <<< 24)
        ||| (int data.[pos + 1] <<< 16)
        ||| (int data.[pos + 2] <<< 8)
        ||| int data.[pos + 3]

    let private readVlq (data: byte[]) (pos: int) =
        let mutable v = 0
        let mutable p = pos
        let mutable cont = true

        while cont && p < data.Length do
            let b = int data.[p]
            p <- p + 1
            v <- (v <<< 7) ||| (b &&& 0x7F)
            cont <- (b &&& 0x80) <> 0

        v, p

    /// Parse a Standard MIDI File (Format 0 or 1, with full multi-tempo map)
    /// and render it through a custom gabber / German-techno synth engine:
    /// - Ch 0: 7-voice wide-detune gabber supersaw lead with smooth portamento glide
    /// - Ch 1: Punchy German-techno offbeat saw-sub bass
    /// - Ch 2: Eurodance arpeggio & distorted gabber riff
    /// - Ch 9: Hard-clipped sustained 909 gabber kick (36), techno kick (35), rave snare (38), 909 hats (42/46)
    let renderMidi (data: byte[]) : AudioSynth.Sound =
        if data.Length < 14
           || data.[0] <> byte 'M'
           || data.[1] <> byte 'T'
           || data.[2] <> byte 'h'
           || data.[3] <> byte 'd' then
            { Samples = Array.zeroCreate<int16> 1; SampleRate = Rate }
        else
            let headerLen = readU32BE data 4
            let trackCount = readU16BE data 10
            let tpq = max 1 (readU16BE data 12)
            let mutable pos = 8 + headerLen
            let tempoEvents = ResizeArray<int * int>()
            let mutable maxTick = 0
            let notes = ResizeArray<MidiNote>()

            for _ in 0 .. trackCount - 1 do
                if pos + 8 <= data.Length
                   && data.[pos] = byte 'M'
                   && data.[pos + 1] = byte 'T'
                   && data.[pos + 2] = byte 'r'
                   && data.[pos + 3] = byte 'k' then
                    let trkLen = readU32BE data (pos + 4)
                    let trkEnd = min data.Length (pos + 8 + trkLen)
                    let mutable p = pos + 8
                    let mutable tick = 0
                    let mutable runningStatus = 0
                    let active = Array.create (16 * 128) (-1, 0.0f)

                    while p < trkEnd do
                        let dt, p1 = readVlq data p
                        p <- p1
                        tick <- tick + dt

                        if p < trkEnd then
                            let mutable status = int data.[p]

                            if status >= 0x80 then
                                p <- p + 1

                                if status < 0xF0 then
                                    runningStatus <- status
                            else
                                status <- runningStatus

                            if status = 0xFF && p < trkEnd then
                                let metaType = int data.[p]
                                p <- p + 1
                                let metaLen, p2 = readVlq data p
                                p <- p2

                                if metaType = 0x51 && metaLen = 3 && p + 3 <= trkEnd then
                                    let us =
                                        (int data.[p] <<< 16)
                                        ||| (int data.[p + 1] <<< 8)
                                        ||| int data.[p + 2]

                                    tempoEvents.Add(tick, us)
                                elif metaType = 0x2F then
                                    maxTick <- max maxTick tick

                                p <- min trkEnd (p + metaLen)
                            elif status = 0xF0 || status = 0xF7 then
                                let sysLen, p2 = readVlq data p
                                p <- min trkEnd (p2 + sysLen)
                            else
                                let msgType = status &&& 0xF0
                                let ch = status &&& 0x0F

                                match msgType with
                                | 0x80
                                | 0x90 when p + 2 <= trkEnd ->
                                    let note = int data.[p] &&& 0x7F
                                    let vel = int data.[p + 1] &&& 0x7F
                                    p <- p + 2
                                    let key = ch * 128 + note
                                    let prevStart, prevVel = active.[key]

                                    if msgType = 0x90 && vel > 0 then
                                        if prevStart >= 0 && tick > prevStart then
                                            notes.Add
                                                { Channel = ch
                                                  Note = note
                                                  Velocity = prevVel
                                                  StartTick = prevStart
                                                  EndTick = tick }

                                        active.[key] <- (tick, float32 vel / 127.0f)
                                    else if prevStart >= 0 && tick > prevStart then
                                        notes.Add
                                            { Channel = ch
                                              Note = note
                                              Velocity = prevVel
                                              StartTick = prevStart
                                              EndTick = tick }

                                        active.[key] <- (-1, 0.0f)
                                | 0xA0
                                | 0xB0
                                | 0xE0 -> p <- min trkEnd (p + 2)
                                | 0xC0
                                | 0xD0 -> p <- min trkEnd (p + 1)
                                | _ -> p <- trkEnd

                    maxTick <- max maxTick tick
                    pos <- trkEnd

            if tempoEvents.Count = 0 then
                tempoEvents.Add(0, 600000)

            tempoEvents.Sort(fun (t1, _) (t2, _) -> compare t1 t2)

            // Piecewise tempo-map integration: converts any MIDI tick to exact seconds across tempo changes.
            let tickToSec (targetTick: int) =
                let mutable sec = 0.0
                let mutable prevTick = 0
                let mutable prevUs = snd tempoEvents.[0]
                let mutable i = 0

                while i < tempoEvents.Count && fst tempoEvents.[i] < targetTick do
                    let evTick, evUs = tempoEvents.[i]

                    if evTick > prevTick then
                        sec <- sec + float (evTick - prevTick) * (float prevUs / 1_000_000.0) / float tpq
                        prevTick <- evTick

                    prevUs <- evUs
                    i <- i + 1

                if targetTick > prevTick then
                    sec <- sec + float (targetTick - prevTick) * (float prevUs / 1_000_000.0) / float tpq

                sec

            let totalSec = max 0.5 (tickToSec maxTick)
            let sampleCount = int (Math.Round(totalSec * float Rate))
            // Separate mix buses for kick-driven sidechain pumping, tempo-synced lead delay, and snare reverb!
            let leadBus = Array.zeroCreate<float32> sampleCount
            let bodyBus = Array.zeroCreate<float32> sampleCount
            let drumBus = Array.zeroCreate<float32> sampleCount
            let snareBus = Array.zeroCreate<float32> sampleCount
            let kickEnv = Array.zeroCreate<float32> sampleCount
            let rateF = float32 Rate
            let twoPi = 2.0f * MathF.PI

            notes.Sort(fun a b -> compare a.StartTick b.StartTick)
            let mutable prevLeadFreq = 0.0f
            let mutable prevLeadEndSec = -10.0

            for n in notes do
                let startSec = tickToSec n.StartTick
                let endSec = tickToSec n.EndTick

                if n.Channel = 9 then
                    let drumDur =
                        match n.Note with
                        | 36 -> 0.275 // Sustained wall-of-sound Dutch gabber kick (matches 300ms 200-BPM grid!)
                        | 35 -> 0.19  // Tighter German techno build kick
                        | 38 | 40 -> 0.18
                        | 46 -> 0.13
                        | _ -> 0.045

                    let i0 = max 0 (int (startSec * float Rate))
                    let i1 = min (sampleCount - 1) (int ((startSec + drumDur) * float Rate))
                    let gain =
                        n.Velocity
                        * (match n.Note with
                           | 36 -> 0.62f
                           | 35 -> 0.46f
                           | 38 | 40 -> 0.36f
                           | 46 -> 0.17f
                           | _ -> 0.12f)

                    let mutable prevN = 0.0f
                    let mutable hp = 0.0f
                    let mutable kickPhase = 0.0f
                    let mutable lp = 0.0f

                    for i in i0 .. i1 do
                        let t = float32 (i - i0) / rateF
                        let rawN = noiseAt.[(i * 7 + n.Note * 31) % Rate]
                        hp <- 0.72f * (hp + rawN - prevN)
                        prevN <- rawN

                        let sample =
                            match n.Note with
                            | 36 ->
                                let f = 54.0f + 305.0f * MathF.Exp(-t * 58.0f)
                                kickPhase <- (kickPhase + f / rateF) % 1.0f
                                let core = MathF.Sin(twoPi * kickPhase)
                                let tok = MathF.Sin(twoPi * 740.0f * t) * MathF.Exp(-t * 95.0f) * 0.55f
                                let click = rawN * MathF.Exp(-t * 260.0f) * 0.35f
                                let env =
                                    if t < 0.225f then 1.0f - 0.18f * (t / 0.225f)
                                    else 0.82f * MathF.Exp(-(t - 0.225f) * 55.0f)
                                let pre = (core * 1.15f + tok + click) * 5.8f
                                let clipped = Math.Clamp(pre + 0.22f * pre * pre, -1.0f, 1.0f)
                                lp <- lp + 0.38f * (clipped - lp)
                                // Sidechain ducking trigger (peaks immediately, recovers in ~120 ms)
                                let sc = MathF.Exp(-t * 14.0f)
                                if sc > kickEnv.[i] then kickEnv.[i] <- sc
                                lp * env
                            | 35 ->
                                let f = 48.0f + 145.0f * MathF.Exp(-t * 48.0f)
                                kickPhase <- (kickPhase + f / rateF) % 1.0f
                                let body = MathF.Sin(twoPi * kickPhase) * MathF.Exp(-t * 14.0f)
                                let click = rawN * MathF.Exp(-t * 240.0f) * 0.25f
                                let sc = 0.75f * MathF.Exp(-t * 16.0f)
                                if sc > kickEnv.[i] then kickEnv.[i] <- sc
                                MathF.Tanh((body + click) * 1.7f)
                            | 38 | 40 ->
                                let body = MathF.Sin(twoPi * 205.0f * t) * MathF.Exp(-t * 26.0f) * 0.45f
                                let snap = hp * MathF.Exp(-t * 16.0f) * 0.95f
                                MathF.Tanh((body + snap) * 1.45f)
                            | 46 ->
                                hp * MathF.Exp(-t * 20.0f)
                            | _ ->
                                hp * MathF.Exp(-t * 78.0f)

                        let v = sample * gain
                        if n.Note = 38 || n.Note = 40 then
                            snareBus.[i] <- snareBus.[i] + v
                        else
                            drumBus.[i] <- drumBus.[i] + v
                else
                    let relSec =
                        if n.Channel = 0 then 0.05
                        elif n.Channel = 3 then 0.18
                        elif n.Channel = 1 then 0.032
                        else 0.028

                    let i0 = max 0 (int (startSec * float Rate))
                    let i1 = min (sampleCount - 1) (int ((endSec + relSec) * float Rate))
                    let dur = max 0.01f (float32 (endSec - startSec))
                    let targetFreq = 440.0f * MathF.Pow(2.0f, float32 (n.Note - 69) / 12.0f)

                    let startFreq, glideSec =
                        if n.Channel = 0
                           && prevLeadFreq > 0.0f
                           && (startSec - prevLeadEndSec) <= 0.16
                           && MathF.Abs(targetFreq - prevLeadFreq) > 1.0f then
                            let ratio = max (targetFreq / prevLeadFreq) (prevLeadFreq / targetFreq)
                            if ratio <= 1.55f then prevLeadFreq, 0.034f else targetFreq, 0.0f
                        else
                            targetFreq, 0.0f

                    if n.Channel = 0 then
                        prevLeadFreq <- targetFreq
                        prevLeadEndSec <- endSec

                    let gain =
                        n.Velocity
                        * (if n.Channel = 0 then 0.46f
                           elif n.Channel = 1 then 0.40f
                           elif n.Channel = 3 then 0.095f
                           else 0.16f)

                    let mutable lp = 0.0f
                    let mutable ph0 = 0.0f
                    let mutable ph1 = 0.14f
                    let mutable ph2 = 0.29f
                    let mutable ph3 = 0.43f
                    let mutable ph4 = 0.58f
                    let mutable ph5 = 0.72f
                    let mutable ph6 = 0.87f

                    for i in i0 .. i1 do
                        let t = float32 (i - i0) / rateF
                        let att =
                            MathF.Min(
                                1.0f,
                                t
                                / (if n.Channel = 3 then 0.075f
                                   elif n.Channel = 0 then 0.004f
                                   else 0.005f)
                            )

                        let env =
                            if t <= dur then
                                let decay =
                                    if n.Channel = 0 then 0.82f + 0.18f * MathF.Exp(-t * 10.0f)
                                    elif n.Channel = 3 then 1.0f
                                    elif n.Channel = 1 then MathF.Exp(-t * 4.8f)
                                    else MathF.Exp(-t * 8.5f)
                                att * decay
                            else
                                let rt = t - dur
                                let tailRate = if n.Channel = 3 then 14.0f elif n.Channel = 0 then 44.0f else 54.0f
                                let tail = MathF.Exp(-rt * tailRate)
                                let sustainAtEnd =
                                    if n.Channel = 0 then 0.82f + 0.18f * MathF.Exp(-dur * 10.0f)
                                    elif n.Channel = 3 then 1.0f
                                    elif n.Channel = 1 then MathF.Exp(-dur * 4.8f)
                                    else MathF.Exp(-dur * 8.5f)
                                sustainAtEnd * tail

                        let freqNow =
                            if glideSec > 0.0f && t < glideSec then
                                let u = t / glideSec
                                startFreq + (targetFreq - startFreq) * u
                            else
                                targetFreq

                        let raw, lpAlpha =
                            if n.Channel = 0 then
                                // 7-voice wide-detune Gabber / Hoover Supersaw (-36c .. +36c) + gritty drive
                                let dtF = freqNow / rateF
                                ph0 <- (ph0 + dtF * 0.979f) % 1.0f
                                ph1 <- (ph1 + dtF * 0.987f) % 1.0f
                                ph2 <- (ph2 + dtF * 0.994f) % 1.0f
                                ph3 <- (ph3 + dtF) % 1.0f
                                ph4 <- (ph4 + dtF * 1.006f) % 1.0f
                                ph5 <- (ph5 + dtF * 1.013f) % 1.0f
                                ph6 <- (ph6 + dtF * 1.021f) % 1.0f
                                let saw =
                                    ((2.0f * ph0 - 1.0f)
                                     + (2.0f * ph1 - 1.0f)
                                     + (2.0f * ph2 - 1.0f)
                                     + (2.0f * ph3 - 1.0f)
                                     + (2.0f * ph4 - 1.0f)
                                     + (2.0f * ph5 - 1.0f)
                                     + (2.0f * ph6 - 1.0f))
                                    / 7.0f
                                let driven = MathF.Tanh(saw * 1.95f)
                                let cutoff = 0.48f + 0.44f * MathF.Exp(-t * 14.0f)
                                driven, cutoff
                            elif n.Channel = 1 then
                                let dtF = freqNow / rateF
                                ph0 <- (ph0 + dtF) % 1.0f
                                ph1 <- (ph1 + dtF * 1.007f) % 1.0f
                                let saw = 0.5f * ((2.0f * ph0 - 1.0f) + (2.0f * ph1 - 1.0f))
                                let sub = MathF.Sin(twoPi * ph0)
                                let cutoff = 0.22f + 0.24f * MathF.Exp(-t * 16.0f)
                                MathF.Tanh((0.52f * sub + 0.48f * saw) * 1.35f), cutoff
                            elif n.Channel = 3 then
                                // Warm Eurodance string/saw chord pad (fills out the drumless intro & verse!)
                                let dtF = freqNow / rateF
                                ph0 <- (ph0 + dtF * 0.994f) % 1.0f
                                ph1 <- (ph1 + dtF * 1.006f) % 1.0f
                                let saw = 0.5f * ((2.0f * ph0 - 1.0f) + (2.0f * ph1 - 1.0f))
                                (0.65f * saw + 0.35f * MathF.Sin(twoPi * ph0)), 0.14f
                            else
                                let dtF = freqNow / rateF
                                ph0 <- (ph0 + dtF * 0.992f) % 1.0f
                                ph1 <- (ph1 + dtF * 1.008f) % 1.0f
                                let saw = 0.5f * ((2.0f * ph0 - 1.0f) + (2.0f * ph1 - 1.0f))
                                MathF.Tanh(saw * 1.5f), 0.30f

                        lp <- lp + lpAlpha * (raw - lp)
                        let v = lp * env * gain

                        if n.Channel = 0 then
                            leadBus.[i] <- leadBus.[i] + v
                        else
                            bodyBus.[i] <- bodyBus.[i] + v

            // ---- Post-processing: tempo-synced 300ms rave delay on lead + gated room reverb on snare + kick sidechain! ----
            let delaySamples = int (0.300f * rateF) // exact 8th note at 100 BPM / quarter note at 200 BPM!
            let delayBuf = Array.zeroCreate<float32> delaySamples
            let mutable dIdx = 0
            let mutable dLp = 0.0f

            // 3-tap gated room diffuser for the 909 snare (23ms, 37ms, 53ms)
            let rev1 = Array.zeroCreate<float32> (int (0.023f * rateF))
            let rev2 = Array.zeroCreate<float32> (int (0.037f * rateF))
            let rev3 = Array.zeroCreate<float32> (int (0.053f * rateF))
            let mutable r1, r2, r3 = 0, 0, 0

            let mix = Array.zeroCreate<float32> sampleCount

            for i in 0 .. sampleCount - 1 do
                // Tempo-synced warm feedback delay on supersaw vocal lead
                let dryLead = leadBus.[i]
                let echo = delayBuf.[dIdx]
                dLp <- dLp + 0.35f * (echo - dLp)
                delayBuf.[dIdx] <- dryLead + dLp * 0.34f
                dIdx <- (dIdx + 1) % delaySamples
                let wetLead = dryLead + dLp * 0.22f

                // Short rave room tail on snare
                let drySnare = snareBus.[i]
                let t1 = rev1.[r1]
                let t2 = rev2.[r2]
                let t3 = rev3.[r3]
                rev1.[r1] <- drySnare + t1 * 0.42f
                rev2.[r2] <- drySnare + t2 * 0.38f
                rev3.[r3] <- drySnare + t3 * 0.34f
                r1 <- (r1 + 1) % rev1.Length
                r2 <- (r2 + 1) % rev2.Length
                r3 <- (r3 + 1) % rev3.Length
                let wetSnare = drySnare + (t1 + t2 + t3) * 0.14f

                // Kick-driven sidechain ducking on bass/arp/pad (pumps ~38% on every 200-BPM gabber kick!)
                let duck = 1.0f - 0.38f * kickEnv.[i]
                mix.[i] <- drumBus.[i] + wetSnare + wetLead + bodyBus.[i] * duck

            let mutable peak = 0.001f

            for i in 0 .. sampleCount - 1 do
                let a = MathF.Abs mix.[i]

                if a > peak then
                    peak <- a

            let norm = MathF.Min(4.5f, 0.92f / peak)
            let samples = Array.zeroCreate<int16> sampleCount

            for i in 0 .. sampleCount - 1 do
                let v = MathF.Tanh(mix.[i] * norm * 1.75f)
                samples.[i] <- int16 (Math.Clamp(v, -1.0f, 1.0f) * 31500.0f)

            { Samples = samples; SampleRate = Rate }
