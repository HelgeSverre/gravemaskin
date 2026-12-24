namespace Gravemaskin.Shell

open System
open System.Collections.Generic
open System.Numerics
open Gravemaskin
open Silk.NET.Input

/// Edge-triggered pad buttons for one frame. Returned from `Poll` so the caller
/// decides what a press means; held buttons never repeat.
[<Struct>]
type PadEvents =
    { ResetCamera: bool
      /// -1 / 0 / +1: the menu cursor moved this frame.
      Navigate: int
      Confirm: bool
      Cancel: bool }

/// The shell's view of one gamepad: which device, what it reports, what its
/// buttons mean this frame, and whether the right stick is driving the camera.
///
/// These facts are only meaningful together — camera mode without a pad is a
/// lie, and a button action without a pad is noise — so they live in one object
/// instead of as loose mutables threaded through the frame loop. The *value*
/// the pad reports is still `PadState`, a flat struct record: the fields are
/// its shape, and naming them is what keeps the sign conventions testable.
type PadSession() =
    let cameraToggle = Latch()
    let resetCameraToggle = Latch()
    let confirmToggle = Latch()
    let cancelToggle = Latch()
    let mutable lastNav = 0

    let mutable state = PadState.empty
    let mutable actions = PadMapping.unmapped
    let mutable name = ""
    let mutable connected = false
    let mutable cameraMode = false

    /// Latest raw reading (zeroes when disconnected).
    member _.State = state
    /// Semantic buttons for this frame (all false when disconnected).
    member _.Actions = actions
    /// Device name, as the platform reports it. Empty when disconnected.
    member _.Name = name
    member _.IsConnected = connected
    /// L3 toggle: the right stick orbits the camera instead of the implement.
    member _.CameraMode = cameraMode

    /// X position (0…1) for a thumbstick, or zero when the backend reports
    /// fewer axes than expected.
    static member private Thumbstick(pad: IGamepad, index: int) =
        if index < pad.Thumbsticks.Count then
            let value = pad.Thumbsticks.[index]
            Vector2(value.X, value.Y)
        else
            Vector2.Zero

    static member private Trigger(pad: IGamepad, index: int) =
        if index < pad.Triggers.Count then
            PadMapping.normalizeTrigger pad.Triggers.[index].Position
        else
            0.0f

    static member private Pressed(pad: IGamepad, button: ButtonName) =
        let index = int button
        index < pad.Buttons.Count && pad.Buttons.[index].Pressed

    /// Positional face buttons: Xbox A/B/X/Y are also PS Cross/Circle/Square/
    /// Triangle, so one set of fields serves both consoles.
    static member private Read(pad: IGamepad) : PadState =
        let left = PadSession.Thumbstick(pad, 0)
        let right = PadSession.Thumbstick(pad, 1)

        { LeftX = left.X
          LeftY = left.Y
          RightX = right.X
          RightY = right.Y
          LeftTrigger = PadSession.Trigger(pad, 0)
          RightTrigger = PadSession.Trigger(pad, 1)
          LeftBumper = PadSession.Pressed(pad, ButtonName.LeftBumper)
          RightBumper = PadSession.Pressed(pad, ButtonName.RightBumper)
          FaceBottom = PadSession.Pressed(pad, ButtonName.A)
          FaceRight = PadSession.Pressed(pad, ButtonName.B)
          FaceLeft = PadSession.Pressed(pad, ButtonName.X)
          FaceTop = PadSession.Pressed(pad, ButtonName.Y)
          DpadUp = PadSession.Pressed(pad, ButtonName.DPadUp)
          DpadDown = PadSession.Pressed(pad, ButtonName.DPadDown)
          DpadLeft = PadSession.Pressed(pad, ButtonName.DPadLeft)
          DpadRight = PadSession.Pressed(pad, ButtonName.DPadRight)
          Start = PadSession.Pressed(pad, ButtonName.Start)
          Back = PadSession.Pressed(pad, ButtonName.Back)
          LeftStickClick = PadSession.Pressed(pad, ButtonName.LeftStick)
          RightStickClick = PadSession.Pressed(pad, ButtonName.RightStick) }

    /// Read the first connected pad for this frame. Silk.NET's `IInputContext.Gamepads`
    /// always has `Count = 16` (the fixed GLFW slot array — `IsConnectedWrapper`
    /// only filters `GetEnumerator`, not `Count` or `Item`), so we must scan for
    /// `pad.IsConnected` rather than checking `gamepads.Count > 0`.
    member this.Poll(gamepads: IReadOnlyList<IGamepad>) : PadEvents =
        let mutable active: IGamepad = null
        let mutable i = 0

        while isNull active && i < gamepads.Count do
            let candidate = gamepads.[i]
            if candidate.IsConnected then
                active <- candidate
            i <- i + 1

        if not (isNull active) then
            name <- active.Name
            state <- PadSession.Read active
            actions <- PadMapping.actions state
            connected <- true
        else
            name <- ""
            state <- PadState.empty
            actions <- PadMapping.unmapped
            connected <- false
            cameraMode <- false

        // Consumed every frame, connected or not, so a button held through a
        // disconnect cannot fire a stale edge when the pad comes back.
        if cameraToggle.Rising actions.CameraMode then
            cameraMode <- not cameraMode

        let nav =
            if state.DpadDown then 1
            elif state.DpadUp then -1
            else 0

        let navEvent = if nav <> 0 && nav <> lastNav then nav else 0
        lastNav <- nav

        { ResetCamera = resetCameraToggle.Rising actions.ResetCamera
          Navigate = navEvent
          Confirm = confirmToggle.Rising(state.FaceBottom || state.Start)
          Cancel = cancelToggle.Rising actions.Cancel }
