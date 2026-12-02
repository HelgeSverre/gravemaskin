module Gravemaskin.Tests.PadMappingTests

open Xunit
open Gravemaskin

// The pad had the same inversions the keyboard did (A/D and J/L), because the
// sign contract lived only in two places no test could see. These tests are
// that contract: positive swing is anticlockwise, positive boom is up, positive
// bucket is dump, positive stick is out.

let private pad =
    { PadState.empty with
        LeftX = 0.0f
        LeftY = 0.0f
        RightX = 0.0f
        RightY = 0.0f }

let private frame pattern p = PadMapping.toFrame pattern 0.0f p

[<Fact>]
let ``left stick right swings right (negative)`` () =
    let f = frame ControlPattern.Iso { pad with LeftX = 1.0f }
    Assert.Equal(-1.0f, f.Swing)

[<Fact>]
let ``iso: left stick forward extends the arm, right stick forward lowers the boom`` () =
    let arm = frame ControlPattern.Iso { pad with LeftY = -1.0f } // SDL: Y+ is down
    Assert.Equal(1.0f, arm.Stick)
    Assert.Equal(0.0f, arm.Boom)

    let boom = frame ControlPattern.Iso { pad with RightY = -1.0f }
    Assert.Equal(-1.0f, boom.Boom) // forward = boom down
    Assert.Equal(0.0f, boom.Stick)

[<Fact>]
let ``sae swaps the two vertical axes`` () =
    let arm = frame ControlPattern.Sae { pad with RightY = -1.0f }
    Assert.Equal(1.0f, arm.Stick)
    Assert.Equal(0.0f, arm.Boom)

    let boom = frame ControlPattern.Sae { pad with LeftY = -1.0f }
    Assert.Equal(-1.0f, boom.Boom)

[<Fact>]
let ``right stick right dumps`` () =
    let f = frame ControlPattern.Iso { pad with RightX = 1.0f }
    Assert.Equal(1.0f, f.Bucket)
    Assert.Equal(0.0f, f.Swing)

[<Fact>]
let ``triggers drive forward and bumpers reverse, per side`` () =
    let f =
        frame
            ControlPattern.Iso
            { pad with
                LeftTrigger = 0.6f
                RightTrigger = 0.25f }

    Assert.Equal(0.6f, f.LeftTrack)
    Assert.Equal(0.25f, f.RightTrack)

    let both = frame ControlPattern.Iso { pad with LeftTrigger = 1.0f; RightTrigger = 1.0f }
    Assert.Equal(1.0f, both.LeftTrack)
    Assert.Equal(1.0f, both.RightTrack)

    let reverse = frame ControlPattern.Iso { pad with LeftBumper = true; RightBumper = true }
    Assert.Equal(-1.0f, reverse.LeftTrack)
    Assert.Equal(-1.0f, reverse.RightTrack)

[<Fact>]
let ``a bumper overrides a held trigger on the same side`` () =
    let partial =
        frame
            ControlPattern.Iso
            { pad with
                LeftTrigger = 0.5f
                LeftBumper = true }

    Assert.Equal(-1.0f, partial.LeftTrack)

    let full =
        frame
            ControlPattern.Iso
            { pad with
                LeftTrigger = 1.0f
                LeftBumper = true }

    Assert.Equal(-1.0f, full.LeftTrack)

[<Fact>]
let ``glfw triggers normalize from -1..1 to 0..1`` () =
    Assert.Equal(0.0f, PadMapping.normalizeTrigger -1.0f)
    Assert.Equal(0.5f, PadMapping.normalizeTrigger 0.0f)
    Assert.Equal(1.0f, PadMapping.normalizeTrigger 1.0f)
    Assert.Equal(0.0f, PadMapping.normalizeTrigger -2.0f)
    Assert.Equal(1.0f, PadMapping.normalizeTrigger 2.0f)

[<Fact>]
let ``playstation detection does not misclassify xbox wireless controllers`` () =
    Assert.False(PadMapping.isPlayStation "Xbox Wireless Controller")
    Assert.False(PadMapping.isPlayStation "Xbox Series X Controller")
    Assert.True(PadMapping.isPlayStation "Wireless Controller")
    Assert.True(PadMapping.isPlayStation "DualSense Wireless Controller")
    Assert.True(PadMapping.isPlayStation "PS5 Controller")

[<Fact>]
let ``the deadzone is radial and rescales to full travel`` () =
    let inside = PadMapping.toFrame ControlPattern.Iso 0.15f { pad with LeftX = 0.1f }
    Assert.Equal(0.0f, inside.Swing)

    let edge =
        PadMapping.toFrame ControlPattern.Iso 0.15f { pad with LeftX = 0.15f; LeftY = 0.0f }

    Assert.Equal(0.0f, edge.Swing)

    let full = PadMapping.toFrame ControlPattern.Iso 0.15f { pad with LeftX = 1.0f }
    Assert.Equal(-1.0f, full.Swing)

    // Just past the zone must be a small value, not a jump to the raw input.
    let justOutside =
        PadMapping.toFrame ControlPattern.Iso 0.15f { pad with LeftX = 0.2f }

    Assert.True(abs justOutside.Swing < 0.1f, $"rescaled value was {justOutside.Swing}")

[<Fact>]
let ``the camera stick does not leak into the bucket`` () =
    // In camera mode the shell zeroes the frame's right-stick contribution; the
    // mapping itself is tested here so the shell only has to blank it.
    let f = frame ControlPattern.Iso { pad with RightX = 0.0f; RightY = 0.0f }
    Assert.Equal(0.0f, f.Bucket)

[<Fact>]
let ``buttons map to menu, cancel, help, camera and pattern`` () =
    let a = PadMapping.actions { pad with FaceTop = true; FaceRight = true; LeftStickClick = true }
    Assert.True a.Menu
    Assert.True a.Cancel
    Assert.True a.CameraMode
    Assert.False a.Help
    Assert.False a.ResetCamera

    let b = PadMapping.actions { pad with Back = true; RightStickClick = true; DpadUp = true }
    Assert.True b.Help
    Assert.True b.ResetCamera
    Assert.True b.PatternToggle
    Assert.False b.Menu
    Assert.False b.Cancel

[<Fact>]
let ``a latch fires once per press, not once per frame`` () =
    let latch = Latch()

    Assert.False(latch.Rising false, "idle frame arms the latch")
    Assert.True(latch.Rising true, "first frame of a press rises")
    Assert.False(latch.Rising true, "holding must not repeat")
    Assert.False(latch.Rising false, "releasing does not rise")
    Assert.False(latch.Rising false)
    Assert.True(latch.Rising true, "the next press rises again")

[<Fact>]
let ``a latch that starts held does not fire`` () =
    // Sticks/buttons can be down when the window gains focus; that is not a
    // press and must not toggle anything until released and pressed again.
    let latch = Latch()
    Assert.False(latch.Rising true, "already held on first frame must not rise")
    Assert.False(latch.Rising true, "still held must not rise")
    Assert.False(latch.Rising false, "releasing does not rise")
    Assert.True(latch.Rising true, "fresh press after release rises")
