namespace Gravemaskin

open System

/// One actuator's state as the motor model currently sees it. Every field is
/// derived, never stored: `Machine.CylinderState` recomputes from the joint
/// angle, the lagged input, the granted flow and the last capped motor
/// command, so telemetry cannot drift from what was actually applied.
///
/// `Pressure` is a STATIC load-pressure demand — the gravity plus payload
/// torque divided by moment arm and area — not a simulated fluid state. The
/// quasistatic model has no pressure dynamics: when demand exceeds the relief
/// pressure the motor stalls, but nothing accumulates or oscillates. When
/// Phase 3 lands a lumped-parameter model this field becomes a real chamber
/// pressure and the experiment harness needs no change.
[<Struct>]
type CylinderState =
    { /// Joint angle (rad), as measured by the twist between bodies.
      Angle: float32
      /// Cylinder length (m) at this angle.
      Length: float32
      /// Perpendicular moment arm from pivot to the cylinder line of action
      /// (m), clamped by Linkage.momentArm.
      MomentArm: float32
      /// Shaped + lagged input axis (-1..1), before clamping into the stops.
      Axis: float32
      /// Joint direction actually commanded (+1 = positive joint angle).
      Direction: float32
      /// Granted flow (m³/s) after circuit sharing.
      Flow: float32
      /// Motor velocity target (rad/s) handed to BEPU.
      TargetVelocity: float32
      /// Motor torque ceiling (N·m) handed to BEPU — relief × area × arm.
      Cap: float32
      /// Cylinder force implied by the cap at this pose (N).
      PistonForce: float32
      /// STATIC load pressure demand (Pa): |gravity + payload torque| ÷
      /// moment arm ÷ active area. Not a fluid state; exceeds CapPressure
      /// exactly when the joint is stalled.
      Pressure: float32
      /// Relief pressure (Pa) of the supplying circuit.
      CapPressure: float32
      /// True when the commanded joint direction extends the cylinder
      /// (piston side). Retraction acts on the annulus and is weaker.
      Extending: bool }

/// A headless measurement snapshot. One instance is allocated per scenario run
/// and overwritten every sampled tick, so sampling costs no allocation.
///
/// This is deliberately separate from RenderSnapshot: rendering interpolates,
/// experiments must not. Units are SI throughout; angles are radians.
type TelemetrySample() =
    // --- time -------------------------------------------------------------
    member val Tick = 0L with get, set
    member val Time = 0.0 with get, set

    // --- linkage ----------------------------------------------------------
    member val BoomAngle = 0.0f with get, set
    member val StickAngle = 0.0f with get, set
    member val BucketAngle = 0.0f with get, set
    member val SwingAngle = 0.0f with get, set
    member val BoomRate = 0.0f with get, set
    member val StickRate = 0.0f with get, set
    member val BucketRate = 0.0f with get, set
    member val SwingRate = 0.0f with get, set

    // --- cylinders (boom, stick, bucket) ----------------------------------
    member val BoomLength = 0.0f with get, set
    member val StickLength = 0.0f with get, set
    member val BucketLength = 0.0f with get, set
    member val BoomArm = 0.0f with get, set
    member val StickArm = 0.0f with get, set
    member val BucketArm = 0.0f with get, set
    member val BoomForceCap = 0.0f with get, set
    member val StickForceCap = 0.0f with get, set
    member val BucketForceCap = 0.0f with get, set
    member val BoomPressure = 0.0f with get, set
    member val StickPressure = 0.0f with get, set
    member val BucketPressure = 0.0f with get, set
    member val BoomTargetRate = 0.0f with get, set
    member val StickTargetRate = 0.0f with get, set
    member val BucketTargetRate = 0.0f with get, set

    // --- pump / circuit ---------------------------------------------------
    /// Granted flow (m³/s) per function: boom, stick, bucket, swing, trackL,
    /// trackR.
    member val FlowBoom = 0.0f with get, set
    member val FlowStick = 0.0f with get, set
    member val FlowBucket = 0.0f with get, set
    member val FlowSwing = 0.0f with get, set
    member val FlowTrackL = 0.0f with get, set
    member val FlowTrackR = 0.0f with get, set
    /// Flow-sharing scale per function (1 = full speed, <1 = oversubscribed).
    member val ScaleBoom = 0.0f with get, set
    member val ScaleStick = 0.0f with get, set
    member val ScaleBucket = 0.0f with get, set
    member val ScaleSwing = 0.0f with get, set
    /// Implied hydraulic power (W) = Σ p·Q over the three implement cylinders.
    /// Swing and tracks are excluded: no pressure is modelled for them.
    member val HydraulicPower = 0.0f with get, set
    /// Sum of granted implement flow (m³/s).
    member val TotalFlow = 0.0f with get, set

    // --- tool -------------------------------------------------------------
    member val TipX = 0.0f with get, set
    member val TipY = 0.0f with get, set
    member val TipZ = 0.0f with get, set
    member val TipSpeed = 0.0f with get, set
    /// Mouth outward-normal Y: 1 = mouth up (holds), -1 = mouth down (pours).
    member val MouthUp = 0.0f with get, set
    member val Retention = 0.0f with get, set

    // --- soil interaction -------------------------------------------------
    /// Cutting depth below the local bench (m) that drove this tick's FEE.
    member val CutDepth = 0.0f with get, set
    /// Magnitude of the smoothed FEE resistance applied to the bucket (N).
    member val CutResistance = 0.0f with get, set
    /// Cutting force the implement cylinders could deliver at this pose (N),
    /// from relief × area × moment arm through the linkage Jacobian. Infinity
    /// when the cut direction has no lever on any joint.
    member val CutAvailable = 0.0f with get, set
    /// Share of the bite actually taken (0..1): available ÷ demand, clamped.
    member val CutGate = 0.0f with get, set
    /// Weight of loose spoil ahead of the lip (N/m) — the FEE surcharge term.
    member val CutSurcharge = 0.0f with get, set
    /// Material byte / compaction / moisture sampled at the cutting face.
    member val SoilMaterial = 0.0f with get, set
    member val SoilCompaction = 0.0f with get, set
    member val SoilMoisture = 0.0f with get, set
    /// Surface height (m) directly under the tip — hole depth probe.
    member val SurfaceAtTip = 0.0f with get, set

    // --- payload / mass ledger -------------------------------------------
    member val PayloadKg = 0.0f with get, set
    member val PayloadCapacityKg = 1.0f with get, set
    /// Loose packets in flight (kg) — mass that is neither bank nor payload.
    member val AirborneKg = 0.0f with get, set
    /// Cut soil riding the blade, waiting to leave as clumps (kg).
    member val SpillPendingKg = 0.0f with get, set
    /// Σ ledger over materials (kg): constant unless mass is injected.
    member val LedgerKg = 0.0f with get, set

    // --- machine pose / stability ----------------------------------------
    member val ChassisX = 0.0f with get, set
    member val ChassisY = 0.0f with get, set
    member val ChassisZ = 0.0f with get, set
    member val ChassisTilt = 0.0f with get, set
    member val ChassisSpeed = 0.0f with get, set
    member val Yaw = 0.0f with get, set

    // --- tracks -----------------------------------------------------------
    /// Geometric penetration of each contact point below the soil surface
    /// (m). Positive = point is under the surface. This is NOT Bekker
    /// sinkage: the ground is a rigid mesh and carries the load by contact.
    member val SinkLeftRear = 0.0f with get, set
    member val SinkLeftMid = 0.0f with get, set
    member val SinkLeftFront = 0.0f with get, set
    member val SinkRightRear = 0.0f with get, set
    member val SinkRightMid = 0.0f with get, set
    member val SinkRightFront = 0.0f with get, set
    /// Drive impulse actually applied this tick, per contact point (N).
    member val DriveLeftRear = 0.0f with get, set
    member val DriveLeftMid = 0.0f with get, set
    member val DriveLeftFront = 0.0f with get, set
    member val DriveRightRear = 0.0f with get, set
    member val DriveRightMid = 0.0f with get, set
    member val DriveRightFront = 0.0f with get, set
    /// Chassis longitudinal speed (m/s), signed along the tracks.
    member val TrackSpeed = 0.0f with get, set
    /// Commanded track speed after flow sharing (m/s), signed.
    member val TrackTarget = 0.0f with get, set
    member val SlipRatio = 0.0f with get, set
    member val TrackSlipping = 0.0f with get, set
    /// Static-equilibrium estimate of the load on one track (N): total
    /// machine weight split by the lateral centre-of-mass offset. Valid on
    /// level ground at rest; ignores dynamic transfer and contact redundancy.
    member val TrackLoadEstimate = 0.0f with get, set
    member val TrackLoadLeft = 0.0f with get, set
    member val TrackLoadRight = 0.0f with get, set

    // --- events / diagnostics --------------------------------------------
    member val StallActive = 0.0f with get, set
    member val TipWarning = 0.0f with get, set
    member val BodyCount = 0.0f with get, set
    /// Number of live rigid bodies the payload is being carried by (0 for
    /// the current packet model — packets are not bodies).
    member val ClumpCount = 0.0f with get, set
    /// Colliding grains around the bucket: how many, their mass (kg) and the
    /// force they put on the bucket (N). Zero with grains disabled.
    member val GrainCount = 0.0f with get, set
    member val GrainKg = 0.0f with get, set
    member val GrainForce = 0.0f with get, set

/// Column schema for CSV export and plotting. One list drives both, so the
/// file on disk and every figure label stay in agreement.
[<RequireQualifiedAccess>]
module Telemetry =

    /// (column name, getter). `t` is seconds; use it as the default X axis.
    let columns: (string * (TelemetrySample -> float)) list =
        [ "t", (fun s -> float s.Time)
          "tick", (fun s -> float s.Tick)
          // linkage
          "boom_angle", (fun s -> float s.BoomAngle)
          "stick_angle", (fun s -> float s.StickAngle)
          "bucket_angle", (fun s -> float s.BucketAngle)
          "swing_angle", (fun s -> float s.SwingAngle)
          "boom_rate", (fun s -> float s.BoomRate)
          "stick_rate", (fun s -> float s.StickRate)
          "bucket_rate", (fun s -> float s.BucketRate)
          "swing_rate", (fun s -> float s.SwingRate)
          // cylinders
          "boom_len", (fun s -> float s.BoomLength)
          "stick_len", (fun s -> float s.StickLength)
          "bucket_len", (fun s -> float s.BucketLength)
          "boom_arm", (fun s -> float s.BoomArm)
          "stick_arm", (fun s -> float s.StickArm)
          "bucket_arm", (fun s -> float s.BucketArm)
          "boom_fcap", (fun s -> float s.BoomForceCap)
          "stick_fcap", (fun s -> float s.StickForceCap)
          "bucket_fcap", (fun s -> float s.BucketForceCap)
          "boom_p", (fun s -> float s.BoomPressure)
          "stick_p", (fun s -> float s.StickPressure)
          "bucket_p", (fun s -> float s.BucketPressure)
          "boom_wtarget", (fun s -> float s.BoomTargetRate)
          "stick_wtarget", (fun s -> float s.StickTargetRate)
          "bucket_wtarget", (fun s -> float s.BucketTargetRate)
          "pwr_hyd", (fun s -> float s.HydraulicPower)
          "q_total", (fun s -> float s.TotalFlow)
          "flow_boom", (fun s -> float s.FlowBoom)
          "flow_stick", (fun s -> float s.FlowStick)
          "flow_bucket", (fun s -> float s.FlowBucket)
          "flow_swing", (fun s -> float s.FlowSwing)
          "flow_track_l", (fun s -> float s.FlowTrackL)
          "flow_track_r", (fun s -> float s.FlowTrackR)
          "scale_boom", (fun s -> float s.ScaleBoom)
          "scale_stick", (fun s -> float s.ScaleStick)
          "scale_bucket", (fun s -> float s.ScaleBucket)
          "scale_swing", (fun s -> float s.ScaleSwing)
          // tool
          "tip_x", (fun s -> float s.TipX)
          "tip_y", (fun s -> float s.TipY)
          "tip_z", (fun s -> float s.TipZ)
          "tip_speed", (fun s -> float s.TipSpeed)
          "mouth_up", (fun s -> float s.MouthUp)
          "retention", (fun s -> float s.Retention)
          // soil interaction
          "cut_depth", (fun s -> float s.CutDepth)
          "cut_force", (fun s -> float s.CutResistance)
          "cut_available", (fun s -> float s.CutAvailable)
          "cut_gate", (fun s -> float s.CutGate)
          "cut_surcharge", (fun s -> float s.CutSurcharge)
          "soil_mat", (fun s -> float s.SoilMaterial)
          "soil_comp", (fun s -> float s.SoilCompaction)
          "soil_moist", (fun s -> float s.SoilMoisture)
          "surface_tip", (fun s -> float s.SurfaceAtTip)
          // payload / mass
          "payload_kg", (fun s -> float s.PayloadKg)
          "payload_cap_kg", (fun s -> float s.PayloadCapacityKg)
          "airborne_kg", (fun s -> float s.AirborneKg)
          "spill_kg", (fun s -> float s.SpillPendingKg)
          "ledger_kg", (fun s -> float s.LedgerKg)
          // pose
          "chassis_y", (fun s -> float s.ChassisY)
          "tilt", (fun s -> float s.ChassisTilt)
          "speed", (fun s -> float s.ChassisSpeed)
          "yaw", (fun s -> float s.Yaw)
          // tracks
          "sink_l_rear", (fun s -> float s.SinkLeftRear)
          "sink_l_mid", (fun s -> float s.SinkLeftMid)
          "sink_l_front", (fun s -> float s.SinkLeftFront)
          "sink_r_rear", (fun s -> float s.SinkRightRear)
          "sink_r_mid", (fun s -> float s.SinkRightMid)
          "sink_r_front", (fun s -> float s.SinkRightFront)
          "drive_l_rear", (fun s -> float s.DriveLeftRear)
          "drive_l_mid", (fun s -> float s.DriveLeftMid)
          "drive_l_front", (fun s -> float s.DriveLeftFront)
          "drive_r_rear", (fun s -> float s.DriveRightRear)
          "drive_r_mid", (fun s -> float s.DriveRightMid)
          "drive_r_front", (fun s -> float s.DriveRightFront)
          "track_speed", (fun s -> float s.TrackSpeed)
          "track_target", (fun s -> float s.TrackTarget)
          "slip", (fun s -> float s.SlipRatio)
          "slipping", (fun s -> float s.TrackSlipping)
          "track_load_n", (fun s -> float s.TrackLoadEstimate)
          "track_load_l", (fun s -> float s.TrackLoadLeft)
          "track_load_r", (fun s -> float s.TrackLoadRight)
          // diagnostics
          "stall", (fun s -> float s.StallActive)
          "tip_warning", (fun s -> float s.TipWarning)
          "bodies", (fun s -> float s.BodyCount)
          "packets", (fun s -> float s.ClumpCount)
          "grains", (fun s -> float s.GrainCount)
          "grain_kg", (fun s -> float s.GrainKg)
          "grain_force", (fun s -> float s.GrainForce) ]

    /// FNV-1a over every numeric column. Two runs of a scenario must agree
    /// bit-for-bit when the fixed-rate determinism promise holds.
    let hash (sample: TelemetrySample) (sink: byref<uint64>) =
        for _, getter in columns do
            let bits = BitConverter.SingleToUInt32Bits(float32 (getter sample))
            sink <- (sink ^^^ uint64 bits) * 1099511628211UL
