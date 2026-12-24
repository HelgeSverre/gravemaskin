namespace Gravemaskin.Shell

open System
open System.Numerics
open Gravemaskin

/// A scripted stage: its soil, where the machine stands, what the operator
/// does and where the camera is. For comparing soil models and for recording;
/// everything is a function of the world, so a scene replays identically.
type Scene =
    { Soil: SoilSetup
      SpawnAt: Vector3
      Drive: World -> InputFrame
      Camera: World -> struct (Vector3 * Vector3) }

[<RequireQualifiedAccess>]
module Scenes =

    let private flat =
        { CellSize = 0.25f
          CellsX = 128
          CellsY = 32
          CellsZ = 96 }

    let private empty = InputFrame.empty

    /// Heap loose soil on the flat stage, `height` metres of it per column.
    let private heap (world: World) (x0, x1) (z0, z1) (height: float) (material: SoilMaterial) =
        let state = world.SoilState.Value
        let area = float (flat.CellSize * flat.CellSize)
        let density = float (Volume.looseDensity (Tuning.soil material) / 1.0f<kg/m^3>)

        for z in z0..z1 do
            for x in x0..x1 do
                let at = Vector3((float32 x + 0.5f) * flat.CellSize, 0.0f, (float32 z + 0.5f) * flat.CellSize)
                Soil.injectLoose state at (height * area * density) material

    let private bucketAt (world: World) =
        match world.Machine with
        | Some m -> world.Physics.Simulation.Bodies.[m.Bucket].Pose.Position
        | None -> Vector3.Zero

    /// Backfilling: lower the curled bucket to the ground and drive its back
    /// through a loose ridge, then back off and leave the berm standing.
    let private push (material: SoilMaterial) =
        // Smoothed camera target: the arm's shake shouldn't shake the shot.
        let mutable target = Vector3.Zero
        let bank = if material = Clay then Topsoil else Clay

        { Soil = FlatSoil(flat, bank, 2.0f)
          // Both machine and bucket stay inside one collision tile (8–16 m):
          // chassis edges can snag on tile seams.
          SpawnAt = Vector3(9.0f, 0.0f, 12.0f)
          Drive =
            (fun world ->
                let tick = world.Tick

                if tick = 540L then
                    heap world (51, 54) (43, 52) 0.36 material

                let drive speed =
                    { empty with
                        LeftTrack = speed
                        RightTrack = speed }

                // Tuck the stick in until the bucket's back stands upright,
                // then set it down just clear of the ground.
                if tick < 60L then empty
                elif tick < 200L then { empty with Boom = 1.0f }
                elif tick < 400L then { empty with Stick = -1.0f }
                elif tick < 522L then { empty with Boom = -0.4f }
                elif tick < 580L then empty
                elif tick < 1000L then drive 0.8f
                elif tick < 1030L then empty
                elif tick < 1170L then drive -0.8f
                else empty)
          Camera =
            (fun world ->
                let wanted = bucketAt world + Vector3(0.45f, -0.1f, 0.0f)

                target <-
                    if target = Vector3.Zero then wanted else Vector3.Lerp(target, wanted, 0.06f)

                struct (target + Vector3(2.3f, 1.15f, 2.0f), target)) }

    /// One full cycle: bite, crowd, curl, lift, swing, and pour the load out
    /// onto the ground beside the hole. `close` keeps the camera at the teeth.
    let private dig (material: SoilMaterial) (close: bool) =
        let mutable distance = 1.0f
        let mutable target = Vector3.Zero

        { Soil = FlatSoil(flat, material, 2.0f)
          SpawnAt = Vector3(8.0f, 0.0f, 12.0f)
          Drive =
            (fun world ->
                let tick = world.Tick

                if tick < 60L then empty
                elif tick < 150L then { empty with Boom = -1.0f }
                elif tick < 270L then { empty with Stick = -1.0f }
                elif tick < 450L then { empty with Stick = -0.5f; Bucket = -1.0f }
                elif tick < 640L then { empty with Boom = 1.0f; Bucket = -0.3f }
                elif tick < 740L then { empty with Swing = -1.0f }
                elif tick < 760L then empty
                elif tick < 1000L then { empty with Bucket = 1.0f }
                else empty)
          Camera =
            (fun world ->
                let bucket = bucketAt world
                let wanted = Vector3(bucket.X, 2.0f + (bucket.Y - 2.0f) * 0.4f, bucket.Z)

                target <-
                    if target = Vector3.Zero then wanted
                    else Vector3.Lerp(target, wanted, (if close then 0.12f else 0.05f))

                if close then
                    // Pull back as the bucket lifts, so the pour stays in shot.
                    let wantedDistance = 1.0f + MathF.Max(bucket.Y - 2.5f, 0.0f) * 0.75f
                    distance <- distance + (wantedDistance - distance) * 0.05f
                    struct (target + Vector3(0.75f, 0.85f, 1.55f) * distance, target)
                else
                    struct (target + Vector3(2.6f, 1.6f, 2.4f), target)) }

    let byName (name: string) =
        match name with
        | "dig" -> dig Topsoil false
        | "dig-close" -> dig Topsoil true
        | "push-sand" -> push DrySand
        | "push-clay" -> push Clay
        | "push" -> push Topsoil
        | other -> failwith $"unknown scene '{other}' (push, push-sand, push-clay, dig, dig-close)"
