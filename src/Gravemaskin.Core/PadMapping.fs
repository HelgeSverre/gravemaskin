namespace Gravemaskin

open System

/// Everything the shell reads off a physical pad, with no Silk.NET types in it.
/// Face buttons are POSITIONAL — bottom, right, left, top — so an Xbox A and a
/// PlayStation Cross are the same field and the shell only changes the glyph it
/// prints. Zero value is "nothing pressed".
[<Struct>]
type PadState =
    { LeftX: float32
      LeftY: float32
      RightX: float32
      RightY: float32
      /// 0…1, at rest 0.
      LeftTrigger: float32
      RightTrigger: float32
      LeftBumper: bool
      RightBumper: bool
      FaceBottom: bool
      FaceRight: bool
      FaceLeft: bool
      FaceTop: bool
      DpadUp: bool
      DpadDown: bool
      DpadLeft: bool
      DpadRight: bool
      Start: bool
      Back: bool
      LeftStickClick: bool
      RightStickClick: bool }

[<RequireQualifiedAccess>]
module PadState =
    let empty: PadState =
        { LeftX = 0.0f
          LeftY = 0.0f
          RightX = 0.0f
          RightY = 0.0f
          LeftTrigger = 0.0f
          RightTrigger = 0.0f
          LeftBumper = false
          RightBumper = false
          FaceBottom = false
          FaceRight = false
          FaceLeft = false
          FaceTop = false
          DpadUp = false
          DpadDown = false
          DpadLeft = false
          DpadRight = false
          Start = false
          Back = false
          LeftStickClick = false
          RightStickClick = false }

/// Menu/camera buttons, as a state rather than an event. The shell edge-latches
/// them, because a held button must not toggle something sixty times a second.
[<Struct>]
type PadActions =
    { Menu: bool
      Help: bool
      CameraMode: bool
      ResetCamera: bool
      PatternToggle: bool }

/// Gamepad → InputFrame. The sign conventions here are the same contract the
/// keyboard maps to, and they are asserted in PadMappingTests:
///
///   Swing  positive = anticlockwise seen from above (operator's left)
///   Stick  positive = arm out
///   Boom   positive = boom up
///   Bucket positive = dump
///
/// Sticks follow GLFW/SDL: X positive right, Y positive DOWN. Triggers run
/// 0…1; a bumper is a digital full reverse on its own side.
[<RequireQualifiedAccess>]
module PadMapping =

    /// Radial deadzone with rescaling: inside the zone the stick reads zero,
    /// and the remaining travel is stretched back to the full 0…1 range so
    /// there is no step at the edge of the zone.
    let private stick (x: float32) (y: float32) (deadzone: float32) =
        let magnitude = MathF.Sqrt(x * x + y * y)

        if magnitude <= deadzone || magnitude < 1.0e-6f then
            struct (0.0f, 0.0f)
        else
            let scale = (magnitude - deadzone) / ((1.0f - deadzone) * magnitude)
            struct (x * scale, y * scale)

    let private clamp (value: float32) = Math.Clamp(value, -1.0f, 1.0f)

    let toFrame (pattern: ControlPattern) (deadzone: float32) (pad: PadState) : InputFrame =
        let deadzone = Math.Clamp(deadzone, 0.0f, 0.5f)
        let struct (leftX, leftY) = stick pad.LeftX pad.LeftY deadzone
        let struct (rightX, rightY) = stick pad.RightX pad.RightY deadzone

        // ISO: left stick = swing + arm, right stick = bucket + boom.
        // SAE: the two Y axes swap (the levers do).
        let stickY, boomY =
            match pattern with
            | ControlPattern.Sae -> rightY, leftY
            | _ -> leftY, rightY

        { InputFrame.empty with
            Swing = clamp -leftX
            Stick = clamp -stickY
            Boom = clamp boomY
            Bucket = clamp rightX
            LeftTrack = clamp (pad.LeftTrigger - (if pad.LeftBumper then 1.0f else 0.0f))
            RightTrack = clamp (pad.RightTrigger - (if pad.RightBumper then 1.0f else 0.0f)) }

    let actions (pad: PadState) : PadActions =
        { Menu = pad.FaceTop
          Help = pad.Back
          CameraMode = pad.LeftStickClick
          ResetCamera = pad.RightStickClick
          PatternToggle = pad.DpadUp }

    /// Right-stick camera orbit for camera mode: (yaw, pitch) radians for this
    /// frame. Pitch is positive up, matching the mouse drag.
    let cameraDelta (deadzone: float32) (pad: PadState) (elapsed: float32) =
        let struct (x, y) = stick pad.RightX pad.RightY (Math.Clamp(deadzone, 0.0f, 0.5f))
        struct (-x * elapsed * 2.2f, -y * elapsed * 1.6f)
