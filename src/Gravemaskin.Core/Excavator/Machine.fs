namespace Gravemaskin

open System
open System.Numerics
open BepuPhysics
open BepuPhysics.Constraints

/// The excavator rig: five rigid bodies (chassis, house, boom, stick,
/// bucket) joined by hinges whose AngularAxisMotors are retuned every tick
/// from the hydraulic model. Nothing is animated — stalls, sag, self-lift,
/// and tipping all emerge from force caps and gravity.
type Machine(physics: Physics, rig: MachineRig, origin: Vector3, yaw: float32) =
    let simulation = physics.Simulation
    let scale = rig.Scale
    let massChassis, massHouse, massBoom, massStick, massBucket = rig.Masses

    // ---- assembly (spawned with the arm horizontal along +X; it sags onto
    // its motors at startup, which reads as the machine "waking up").
    // All layout offsets are the U17 reference × rig.Scale. ----
    let chassisCenter = origin + Vector3(0.0f, 0.45f, 0.0f) * scale
    let houseCenter = origin + Vector3(-0.15f, 0.85f, 0.0f) * scale
    let swingPivot = origin + Vector3(0.05f, 0.55f, 0.0f) * scale
    let boomPivot = origin + Vector3(0.45f, 0.75f, 0.0f) * scale
    let boomCenter = boomPivot + Vector3(0.95f, 0.0f, 0.0f) * scale
    let stickPivot = boomPivot + Vector3(1.9f, 0.0f, 0.0f) * scale
    let stickCenter = stickPivot + Vector3(0.55f, 0.0f, 0.0f) * scale
    let bucketPivot = stickPivot + Vector3(1.1f, 0.0f, 0.0f) * scale
    let bucketCenter = bucketPivot + Vector3(0.30f, 0.0f, 0.0f) * scale

    let chassis =
        Bepu.addDynamicBox simulation chassisCenter (Vector3(1.7f, 0.5f, 1.4f) * scale) massChassis

    let house =
        Bepu.addDynamicBox simulation houseCenter (Vector3(1.25f, 0.7f, 0.95f) * scale) massHouse

    let boom =
        Bepu.addDynamicBox simulation boomCenter (Vector3(1.9f, 0.18f, 0.15f) * scale) massBoom

    let stick =
        Bepu.addDynamicBox simulation stickCenter (Vector3(1.1f, 0.14f, 0.12f) * scale) massStick

    // Open-plate compound bucket: bottom + back + two sides, opening toward
    // +X/+Y in bucket-local space — clumps physically rest in a curled
    // bucket and pour out of a dumped one. The computed cutting edge still
    // extends ~0.15 m beyond the plates: the edge point carves/measures,
    // the plates collide.
    let bucketSize = Vector3(0.5f, 0.4f, 0.6f) * scale

    let bucket =
        Bepu.addDynamicOpenBucket simulation physics.Pool bucketCenter bucketSize massBucket

    // Every constraint is tracked so a machine can be despawned cleanly.
    let constraintHandles = ResizeArray<ConstraintHandle>(16)

    // Machine parts don't self-collide (collision group; RagdollDemo pattern).
    do
        for handle in [| chassis; house; boom; stick; bucket |] do
            physics.SetCollisionGroup(handle, 1)

    let swingMotor =
        constraintHandles.Add(
            Bepu.addHinge simulation chassis house Vector3.UnitY (swingPivot - chassisCenter) (swingPivot - houseCenter)
        )

        Bepu.addAngularMotor simulation chassis house Vector3.UnitY

    let boomMotor =
        constraintHandles.Add(
            Bepu.addHinge simulation house boom Vector3.UnitZ (boomPivot - houseCenter) (boomPivot - boomCenter)
        )

        constraintHandles.Add(
            Bepu.addTwistLimit simulation house boom rig.BoomJoint.MinAngle rig.BoomJoint.MaxAngle
        )

        Bepu.addAngularMotor simulation house boom Vector3.UnitZ

    let stickMotor =
        constraintHandles.Add(
            Bepu.addHinge simulation boom stick Vector3.UnitZ (stickPivot - boomCenter) (stickPivot - stickCenter)
        )

        constraintHandles.Add(
            Bepu.addTwistLimit simulation boom stick rig.StickJoint.MinAngle rig.StickJoint.MaxAngle
        )

        Bepu.addAngularMotor simulation boom stick Vector3.UnitZ

    let bucketMotor =
        constraintHandles.Add(
            Bepu.addHinge simulation stick bucket Vector3.UnitZ (bucketPivot - stickCenter) (bucketPivot - bucketCenter)
        )

        constraintHandles.Add(
            Bepu.addTwistLimit simulation stick bucket rig.BucketJoint.MinAngle rig.BucketJoint.MaxAngle
        )

        Bepu.addAngularMotor simulation stick bucket Vector3.UnitZ

    // Heading: everything above assembles along +X at identity (the
    // constraints' local frames depend on it), then the finished rig is
    // turned about the spawn point as one piece.
    do
        if yaw <> 0.0f then
            let rotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, yaw)

            for handle in [| chassis; house; boom; stick; bucket |] do
                let mutable bodyRef = simulation.Bodies.[handle]
                bodyRef.Pose.Position <- origin + Vector3.Transform(bodyRef.Pose.Position - origin, rotation)
                bodyRef.Pose.Orientation <- rotation

    // Blade cut geometry, derived from the rig's size: the bowl radius
    // grows by √scale, the lip linearly, so a wide bucket cuts at several
    // overlapping points along its lip instead of one fat sphere.
    let cutRadius = Tuning.CutRadius * MathF.Sqrt scale
    let cutWidth = Tuning.CutWidth * scale

    let cutPoints =
        if cutWidth * 0.5f <= cutRadius * 1.05f then
            1
        else
            int (MathF.Ceiling(cutWidth / (2.0f * cutRadius)))

    /// Lateral offset of the outermost cut centers from the lip's middle.
    let cutSpan = if cutPoints = 1 then 0.0f else cutWidth * 0.5f - cutRadius

    let trackPointX =
        [| -Tuning.TrackPointSpacing; 0.0f; Tuning.TrackPointSpacing |]

    let mutable trackSlipping = false
    // Drive force actually applied at each contact point this tick (N), in
    // contact order: side 0 rear/mid/front then side 1. Telemetry only.
    let trackDriveForce = Array.zeroCreate<float32> 6

    // ---- per-tick state (all preallocated; the tick path allocates nothing) ----
    let laggedAxes = Array.zeroCreate<float32> Hydraulics.FunctionCount
    // boom, stick, bucket, swing, trackL, trackR — clamped to the spec's
    // circuit count (the Cat 320 has one big pump; the U17 has three).
    let circuitOf =
        let clamp c = min c (rig.Spec.Circuits.Length - 1)
        [| clamp rig.BoomJoint.Circuit; clamp rig.StickJoint.Circuit; clamp rig.BucketJoint.Circuit; clamp 2; clamp 0; clamp 1 |]

    let qMax =
        [| rig.BoomJoint.QMax
           rig.StickJoint.QMax
           rig.BucketJoint.QMax
           rig.SwingQMax
           rig.TrackQMax
           rig.TrackQMax |]

    let grantedFlow = Array.zeroCreate<float32> Hydraulics.FunctionCount
    let grantedScale = Array.zeroCreate<float32> Hydraulics.FunctionCount
    let circuitDemand = Array.zeroCreate<float32> Hydraulics.CircuitCount
    // Change-guard: last applied velocity/cap per motor so idle machines
    // stop touching the solver and can sleep. Two flat arrays, not tuples —
    // tuples are heap objects and this is the tick path.
    let lastVelocity = Array.create 4 0.0f
    let lastCap = Array.create 4 -1.0f
    // Payload (kg per material) + inertia change-guard.
    let bucketLoad = Array.zeroCreate<float> MaterialCount
    let mutable lastInertiaMass = 0.0f

    let joints = [| rig.BoomJoint; rig.StickJoint; rig.BucketJoint |]

    let motors = [| boomMotor; stickMotor; bucketMotor |]
    let motorAxes = [| Vector3.UnitZ; Vector3.UnitZ; Vector3.UnitZ |]

    /// Twist of the child body relative to its parent about a (shared local)
    /// hinge axis. Assembled at identity, so rest angle = 0 everywhere.
    let jointAngle (parent: BodyHandle) (child: BodyHandle) (axis: Vector3) =
        let qa = simulation.Bodies.[parent].Pose.Orientation
        let qb = simulation.Bodies.[child].Pose.Orientation
        let rel = Quaternion.Multiply(Quaternion.Conjugate qa, qb)
        let proj = Vector3.Dot(Vector3(rel.X, rel.Y, rel.Z), axis)
        let angle = 2.0f * MathF.Atan2(proj, rel.W)

        if angle > MathF.PI then angle - 2.0f * MathF.PI
        elif angle < -MathF.PI then angle + 2.0f * MathF.PI
        else angle

    let jointParents = [| house; boom; stick |]
    let jointChildren = [| boom; stick; bucket |]
    let partsScratch = [| chassis; house; boom; stick; bucket |]

    let retune (motorIndex: int) (motor: ConstraintHandle) (axis: Vector3) (velocity: float32) (cap: float32) =
        if MathF.Abs(lastVelocity.[motorIndex] - velocity) > 0.001f
           || MathF.Abs(lastCap.[motorIndex] - cap) > 1.0f then
            lastVelocity.[motorIndex] <- velocity
            lastCap.[motorIndex] <- cap

            Bepu.retuneAngularMotor
                simulation
                motor
                axis
                { TargetVelocity = velocity
                  MaxForce = cap }

    new(physics: Physics, rig: MachineRig, origin: Vector3) = Machine(physics, rig, origin, 0.0f)

    member _.Chassis = chassis
    member _.House = house
    member _.Boom = boom
    member _.Stick = stick
    member _.Bucket = bucket
    member _.BoomAngle = jointAngle house boom Vector3.UnitZ
    member _.StickAngle = jointAngle boom stick Vector3.UnitZ
    member _.BucketAngle = jointAngle stick bucket Vector3.UnitZ
    member _.SwingAngle = jointAngle chassis house Vector3.UnitY

    /// Chassis roll+pitch magnitude in radians (0 = level). Tipping shows up
    /// here without any special-case code.
    member _.ChassisTilt =
        let up = Vector3.Transform(Vector3.UnitY, simulation.Bodies.[chassis].Pose.Orientation)
        MathF.Acos(Math.Clamp(Vector3.Dot(up, Vector3.UnitY), -1.0f, 1.0f))

    member _.Rig = rig

    /// Chassis heading about world Y (rad), as passed to the constructor.
    member _.Yaw =
        let forward = Vector3.Transform(Vector3.UnitX, simulation.Bodies.[chassis].Pose.Orientation)
        MathF.Atan2(-forward.Z, forward.X)

    /// World direction along the cutting lip (the bucket's width axis).
    member _.LipAxis =
        Vector3.Transform(Vector3.UnitZ, simulation.Bodies.[bucket].Pose.Orientation)

    member _.CutRadius = cutRadius
    member _.CutWidth = cutWidth
    member _.CutPoints = cutPoints
    member _.CutSpan = cutSpan
    member _.CutMaxDepth = Tuning.CutMaxDepth * MathF.Sqrt scale

    /// True while a driven track is spinning well ahead of (or behind) the
    /// ground it is on — traction lost.
    member _.TrackSlipping = trackSlipping

    member _.BucketTipPosition =
        let bucketRef = simulation.Bodies.[bucket]

        // The cutting edge is the TEETH: they protrude past the mouth lip
        // (local −X side), so they reach below the surface while the shell
        // still rests on it — the carve then removes the support and the
        // bucket sinks in. A probe inside the shell footprint can never
        // start a cut against rigid terrain collision.
        let tipLocal =
            Vector3.Transform(
                Vector3(-(rig.BucketTipRadius - 0.25f * scale), -0.2f * scale, 0.0f),
                Quaternion.CreateFromAxisAngle(Vector3.UnitZ, Tuning.BucketTilt)
            )

        bucketRef.Pose.Position + Vector3.Transform(tipLocal, bucketRef.Pose.Orientation)

    /// Rake angle (rad) of the bucket's bottom plate relative to the cutting
    /// direction, measured in the vertical plane: 0 = plate parallel to the
    /// travel, π/2 = plate square to it (a dozer blade). This is the `ρ` of
    /// the trial-wedge model, so it is clamped into the range where that
    /// model is valid.
    member this.BucketRake(cutDirection: Vector3) =
        let face =
            Vector3.Normalize(
                Vector3.Transform(Vector3.UnitX, simulation.Bodies.[bucket].Pose.Orientation)
            )

        let travel = cutDirection - Vector3.UnitY * Vector3.Dot(cutDirection, Vector3.UnitY)

        if travel.LengthSquared() < 1.0e-6f then
            Tuning.FeeRakeMaxDeg * MathF.PI / 180.0f
        else
            let travel = Vector3.Normalize travel
            let along = MathF.Abs(Vector3.Dot(face, travel))
            let rise = MathF.Abs(Vector3.Dot(face, Vector3.UnitY))
            let rake = MathF.Atan2(rise, along)

            Math.Clamp(
                rake,
                Tuning.FeeRakeMinDeg * MathF.PI / 180.0f,
                Tuning.FeeRakeMaxDeg * MathF.PI / 180.0f
            )

    /// Describe the machine's soil-facing steel to the grain solver:
    /// 0 bucket (the five plates of the rigid-body compound, plus the lip and
    /// teeth ahead of them, in the shell's tilted frame), 1 undercarriage
    /// (tracks, belly, dozer blade), 2 boom, 3 stick. Sizes follow the drawn
    /// model. Call once per rig; `MoveTools` then follows the poses.
    member this.FillTools(tools: GrainTool[]) =
        let plate (tool: GrainTool) (offset: Vector3) (extent: Vector3) =
            tool.Centers.[tool.PlateCount] <- offset
            tool.Halves.[tool.PlateCount] <- extent * 0.5f
            tool.PlateCount <- tool.PlateCount + 1

        for tool in tools do
            tool.PlateCount <- 0
            Array.Clear tool.Belts
            Array.Clear tool.Breaks
            Array.Clear tool.Presses

        // ---- bucket ----
        let bucketTool = tools.[0]
        let thickness = bucketSize.Y * 0.15f
        let size = bucketSize
        // BuildDynamicCompound recenters its children on the mass center;
        // weights as in Bepu.addDynamicOpenBucket.
        let bottom = Vector3(0.0f, -(size.Y - thickness) * 0.5f, 0.0f)
        let back = Vector3((size.X - thickness) * 0.5f, 0.0f, 0.0f)
        let top = Vector3(size.X * 0.15f, (size.Y - thickness) * 0.5f, 0.0f)
        let side = Vector3(0.0f, 0.0f, (size.Z - thickness) * 0.5f)
        let center = bottom * 0.32f + back * 0.24f + top * 0.2f
        plate bucketTool (bottom - center) (Vector3(size.X, thickness, size.Z))
        plate bucketTool (back - center) (Vector3(thickness, size.Y, size.Z))
        plate bucketTool (top - center) (Vector3(size.X * 0.7f, thickness, size.Z))
        plate bucketTool (-side - center) (Vector3(size.X, size.Y, thickness))
        plate bucketTool (side - center) (Vector3(size.X, size.Y, thickness))
        plate bucketTool (Vector3(-0.33f, -0.19f, 0.0f) * scale) (Vector3(0.16f, 0.04f, 0.6f) * scale)
        bucketTool.BowlCenter <- -center
        bucketTool.BowlHalf <- size * 0.5f - Vector3(0.0f, thickness, thickness)
        bucketTool.YieldMass <- Tuning.GrainYieldMass * scale * scale * scale

        for p in 0..4 do
            bucketTool.Breaks.[p] <- true

        // ---- undercarriage ----
        let under = tools.[1]

        for z in [| -0.55f; 0.55f |] do
            under.Presses.[under.PlateCount] <- true
            plate under (Vector3(0.0f, -0.08f, z) * scale) (Vector3(1.8f, 0.34f, 0.32f) * scale)

        plate under (Vector3(0.0f, -0.04f, 0.0f) * scale) (Vector3(0.95f, 0.2f, 0.78f) * scale)

        if this.HasBlade then
            under.Breaks.[under.PlateCount] <- true
            // The wear edge rides just clear of the ground the tracks stand on.
            plate under (Vector3(1.18f, -0.11f, 0.0f) * scale) (Vector3(0.07f, 0.26f, 1.36f) * scale)

        under.YieldMass <- 0.6f * (massChassis + massHouse)

        // ---- arm: boxes stepping along the gooseneck, then the stick ----
        let boomTool = tools.[2]

        for struct (atX, atY, long, tall) in
            [| struct (-0.8f, 0.02f, 0.4f, 0.2f)
               struct (-0.45f, 0.15f, 0.36f, 0.24f)
               struct (-0.1f, 0.26f, 0.4f, 0.26f)
               struct (0.25f, 0.2f, 0.36f, 0.26f)
               struct (0.6f, 0.09f, 0.4f, 0.2f)
               struct (0.88f, 0.0f, 0.24f, 0.17f) |] do
            plate boomTool (Vector3(atX, atY, 0.0f) * scale) (Vector3(long, tall, 0.17f) * scale)

        boomTool.YieldMass <- massBoom + massStick
        let stickTool = tools.[3]
        plate stickTool (Vector3(0.0f, 0.01f, 0.0f) * scale) (Vector3(1.25f, 0.17f, 0.14f) * scale)
        stickTool.Breaks.[0] <- true
        stickTool.YieldMass <- massStick + massBucket
        boomTool.Breaks.[4] <- true
        boomTool.Breaks.[5] <- true

        for tool in tools do
            tool.Reach <- 0.0f

            for p in 0 .. tool.PlateCount - 1 do
                tool.Reach <- MathF.Max(tool.Reach, tool.Centers.[p].Length() + tool.Halves.[p].Length())

        this.MoveTools tools

        for tool in tools do
            tool.StartPosition <- tool.EndPosition
            tool.StartOrientation <- tool.EndOrientation

    /// Minis carry a dozer blade; the 22-tonner doesn't.
    member _.HasBlade = scale < 1.5f

    /// Body behind each entry of the tool set.
    member _.ToolBody(index: int) =
        match index with
        | 0 -> bucket
        | 1 -> chassis
        | 2 -> boom
        | _ -> stick

    /// Advance the tools to the bodies' current poses.
    member this.MoveTools(tools: GrainTool[]) =
        for t in 0 .. tools.Length - 1 do
            let tool = tools.[t]
            let pose = simulation.Bodies.[this.ToolBody t].Pose
            tool.StartPosition <- tool.EndPosition
            tool.StartOrientation <- tool.EndOrientation
            tool.EndPosition <- pose.Position

            tool.EndOrientation <-
                if t = 0 then
                    Quaternion.Normalize(
                        pose.Orientation * Quaternion.CreateFromAxisAngle(Vector3.UnitZ, Tuning.BucketTilt)
                    )
                else
                    pose.Orientation

        // The belts run at the commanded track speed, whatever the ground does.
        for side in 0..1 do
            let track = if side = 0 then Hydraulics.TrackL else Hydraulics.TrackR
            tools.[1].Belts.[side] <- laggedAxes.[track] * rig.TrackMaxSpeed * grantedScale.[track]

    /// Outward normal of the bucket's open face (local −X, tilted with the
    /// shell). Soil only shears over the lip INTO the bowl when this leads
    /// the edge's motion.
    member _.MouthDirection =
        let bucketRef = simulation.Bodies.[bucket]

        let mouthLocal =
            Vector3.Transform(
                -Vector3.UnitX,
                Quaternion.CreateFromAxisAngle(Vector3.UnitZ, Tuning.BucketTilt)
            )

        Vector3.Transform(mouthLocal, bucketRef.Pose.Orientation)

    /// Lagged drive axis for a track side (0 = left, 1 = right).
    member _.TrackAxis(side: int) =
        laggedAxes.[if side = 0 then Hydraulics.TrackL else Hydraulics.TrackR]

    /// World-space point under a track: `point` 0..2 = rear, middle, front.
    member _.TrackContactPointAt(side: int, point: int) =
        let pose = simulation.Bodies.[chassis].Pose

        let offsetLocal =
            Vector3(trackPointX.[point], -0.25f, (if side = 0 then -0.55f else 0.55f)) * scale

        pose.Position + Vector3.Transform(offsetLocal, pose.Orientation)

    /// World-space point under a track's centerline.
    member this.TrackContactPoint(side: int) = this.TrackContactPointAt(side, 1)

    /// Granted flow scale for a function this tick (1 = full speed): the
    /// flow-sharing observable, surfaced for tests and the HUD.
    member _.GrantedScale(functionIndex: int) = grantedScale.[functionIndex]

    /// Granted flow (m³/s) after circuit sharing, for experiments.
    member _.GrantedFlow(functionIndex: int) = grantedFlow.[functionIndex]

    /// Shaped, lagged input axis (-1..1) for a function, after deadband and
    /// the response curve: what the valve is actually doing this tick.
    member _.DriveAxis(functionIndex: int) = laggedAxes.[functionIndex]

    /// Relief pressure (Pa) of the circuit feeding a function.
    member _.ReliefPressure(circuitIndex: int) =
        snd rig.Spec.Circuits.[min circuitIndex (rig.Spec.Circuits.Length - 1)] * 1.0e6f

    /// Cylinder joint definition by index (0 = boom, 1 = stick, 2 = bucket).
    member _.Joint(index: int) = joints.[index]

    /// Drive force applied at a track contact point this tick (N), signed
    /// along the chassis: side 0 = left, 1 = right; point 0 = rear, 1 = mid,
    /// 2 = front. Read-only diagnostics for the experiment harness.
    member _.TrackDriveForce(side: int, point: int) = trackDriveForce.[side * 3 + point]

    /// Joint rate (rad/s) of a link relative to its parent about local Z.
    member _.JointRate(index: int) =
        let parentRef = simulation.Bodies.[jointParents.[index]]
        let childRef = simulation.Bodies.[jointChildren.[index]]
        let axisWorld = Vector3.Transform(motorAxes.[index], parentRef.Pose.Orientation)
        Vector3.Dot(childRef.Velocity.Angular - parentRef.Velocity.Angular, axisWorld)

    /// Housing yaw rate (rad/s) about world +Y.
    member _.SwingRate =
        let chassisRef = simulation.Bodies.[chassis]
        let houseRef = simulation.Bodies.[house]

        Vector3.Dot(
            houseRef.Velocity.Angular - chassisRef.Velocity.Angular,
            Vector3.Transform(Vector3.UnitY, chassisRef.Pose.Orientation)
        )

    /// Hinge-axis direction (world) for a joint.
    member _.JointAxis(index: int) =
        Vector3.Transform(Vector3.UnitZ, simulation.Bodies.[jointParents.[index]].Pose.Orientation)

    /// Pivot position (world) for a joint, from the child link's pose and the
    /// local offset baked into the assembly layout.
    member this.JointPivot(index: int) =
        let childPose = simulation.Bodies.[jointChildren.[index]].Pose

        let pivotOffset =
            match index with
            | 0 -> Vector3(-0.95f * scale, 0.0f, 0.0f)
            | 1 -> Vector3(-0.55f * scale, 0.0f, 0.0f)
            | _ -> Vector3(-0.30f * scale, 0.0f, 0.0f)

        childPose.Position + Vector3.Transform(pivotOffset, childPose.Orientation)

    /// Largest force the implement cylinders can apply at `point` along
    /// `direction` (N), from relief pressure × area × moment arm mapped
    /// through the linkage Jacobian.
    ///
    /// For a serial chain, the edge force F produces τ_i = (r_i × F)·axis_i at
    /// joint i, so a joint with lever gain `a_i = (r_i × direction)·axis_i`
    /// needs `F·a_i` of torque. The weakest joint sets the limit.
    ///
    /// Static capability only: gravity, inertia, track anchorage and the
    /// bucket's contact with the ground are not included. A joint already at
    /// its stroke limit contributes zero in the blocked direction.
    member this.AvailableForceAt(point: Vector3, direction: Vector3) : float32 =
        let mutable available = infinityf

        for index in 0..2 do
            let axis = this.JointAxis index
            let gain = Vector3.Dot(Vector3.Cross(point - this.JointPivot index, direction), axis)

            // A direction with no lever on this joint says nothing about it.
            if MathF.Abs gain > 1.0e-4f then
                let joint = joints.[index]
                let angle = jointAngle jointParents.[index] jointChildren.[index] motorAxes.[index]
                let sign = if gain > 0.0f then 1.0f else -1.0f

                let atLimit =
                    (angle >= joint.MaxAngle && sign > 0.0f)
                    || (angle <= joint.MinAngle && sign < 0.0f)

                // A joint locked against its stop cannot rotate into the cut,
                // so it contributes no power — the stop carries the reaction
                // and the rest of the chain still pushes. Skip it rather than
                // treating it as a zero-capacity member (that would report a
                // fully curled bucket as unable to push at all).
                if not atLimit then
                    let cap = Linkage.torqueCap joint angle sign (this.ReliefPressure joint.Circuit)
                    available <- min available (cap / MathF.Abs gain)

        available

    /// Gravity moment (N·m) about a joint's hinge axis, from the links and
    /// payload below it. Static only: no inertia, no soil, no friction. This is
    /// the load the cylinder must hold, and it is what an implement pump sees
    /// as load pressure (load sensing) before dynamics are added.
    member this.GravityTorque(index: int) =
        let axis = this.JointAxis index
        let pivot = this.JointPivot index
        let payload = float32 (Array.sum bucketLoad)

        let mutable torque = 0.0f

        let accumulate (handle: BepuPhysics.BodyHandle) (mass: float32) =
            if mass > 0.0f then
                let bodyPose = simulation.Bodies.[handle].Pose
                let lever = bodyPose.Position - pivot
                let force = Vector3(0.0f, -mass * 9.81f, 0.0f)
                torque <- torque + Vector3.Dot(Vector3.Cross(lever, force), axis)

        match index with
        | 0 ->
            accumulate boom massBoom
            accumulate stick massStick
            accumulate bucket (massBucket + payload)
        | 1 ->
            accumulate stick massStick
            accumulate bucket (massBucket + payload)
        | _ -> accumulate bucket (massBucket + payload)

        torque

    /// The applied state of one cylinder, derived from the pose and the
    /// command this tick. `Pressure` is the STATIC load pressure demand
    /// (gravity + payload torque ÷ arm ÷ area), not a simulated fluid state;
    /// when it exceeds `CapPressure` the joint stalls. Inertia, seal friction
    /// and hose dynamics are absent until Phase 3.
    member this.CylinderState(index: int) : CylinderState =
        this.CylinderState(index, Vector3.Zero, Vector3.Zero)

    /// As `CylinderState`, with an external force (the FEE soil reaction, say)
    /// applied at a world point, included in the load-pressure demand. Contact
    /// forces from the rigid-body solver are not visible here.
    member this.CylinderState(index: int, extraForce: Vector3, extraPoint: Vector3) : CylinderState =
        let joint = joints.[index]
        let angle = jointAngle jointParents.[index] jointChildren.[index] motorAxes.[index]
        let axis = laggedAxes.[index]
        let mutable direction = MathF.Sign axis |> float32

        if (angle >= joint.MaxAngle && direction > 0.0f)
           || (angle <= joint.MinAngle && direction < 0.0f) then
            direction <- 0.0f

        let relief = this.ReliefPressure joint.Circuit

        let cap =
            if direction = 0.0f then
                max (Linkage.torqueCap joint angle 1.0f relief) (Linkage.torqueCap joint angle -1.0f relief)
            else
                Linkage.torqueCap joint angle direction relief

        let arm = Linkage.momentArm joint angle
        let extending = (direction > 0.0f) = joint.ExtendPositive

        // With the lever home the holding cap is the stronger side (the
        // piston chamber, since piston area > annulus), so the implied
        // pressure must be referred to that same area or the derived number
        // would exceed relief with nothing to explain it.
        let area =
            if direction = 0.0f || extending then
                Linkage.pistonArea joint
            else
                Linkage.annulusArea joint

        let force = cap / arm

        let external =
            if extraForce = Vector3.Zero then
                0.0f
            else
                Vector3.Dot(
                    Vector3.Cross(extraPoint - this.JointPivot index, extraForce),
                    this.JointAxis index
                )

        let demand = MathF.Abs(this.GravityTorque index + external) / arm / area

        { Angle = angle
          Length =
            MathF.Sqrt(
                joint.Ra * joint.Ra + joint.Rb * joint.Rb
                - 2.0f * joint.Ra * joint.Rb * MathF.Cos(angle + joint.AngleOffset)
            )
          MomentArm = arm
          Axis = axis
          Direction = direction
          Flow = grantedFlow.[index]
          TargetVelocity = lastVelocity.[index]
          Cap = cap
          PistonForce = force
          Pressure = demand
          CapPressure = relief
          Extending = extending }

    /// Pump circuit a function draws from (clamped to the rig's pump count).
    member _.CircuitOf(functionIndex: int) = circuitOf.[functionIndex]

    /// Payload in the bucket, kg per material (the load scalar: resting soil
    /// converts to bucket mass ASAP — it costs no clump budget and routes
    /// weight into COM, tipping, and hydraulic load exactly as it should).
    member _.BucketLoad = bucketLoad

    member _.BucketLoadKg = Array.sum bucketLoad

    /// Loose density (kg/m³) of one material, unit-stripped for arithmetic.
    static member private LooseDensity(materialIndex: int) =
        let props = Tuning.soil (Volume.materialOfByte (byte materialIndex))
        float (Volume.looseDensity props / 1.0f<kg/m^3>)

    /// Payload volume (m³) at each material's loose density. The bucket's
    /// real limit is volume, not mass: the same bowl holds more sand than
    /// topsoil, and that falls out of the densities rather than a tuned
    /// kilogram figure.
    member this.LoadedVolume =
        let mutable total = 0.0

        for i in 0 .. MaterialCount - 1 do
            if bucketLoad.[i] > 0.0 then
                total <- total + bucketLoad.[i] / Machine.LooseDensity i

        total

    /// The material that dominates the payload (0 when empty).
    member _.DominantMaterialIndex =
        let mutable best = 0

        for i in 1 .. MaterialCount - 1 do
            if bucketLoad.[i] > bucketLoad.[best] then
                best <- i

        best

    /// Mass a full bowl holds of the material it is carrying: the bowl's
    /// volume at that material's loose density.
    member this.PayloadCapacityKg =
        rig.BucketVolumeM3 * Machine.LooseDensity this.DominantMaterialIndex

    /// Absorb up to the remaining capacity; returns what was taken (kg).
    /// Negative mass gives load back (a revert), bounded by what's loaded —
    /// the old early-return on a full bucket silently dropped reverts and
    /// double-counted the mass.
    member this.TryAbsorb(mass: float, materialIndex: int) =
        if mass < 0.0 then
            let returned = min -mass bucketLoad.[materialIndex]
            bucketLoad.[materialIndex] <- bucketLoad.[materialIndex] - returned
            -returned
        else
            let space = max 0.0 (rig.BucketVolumeM3 - this.LoadedVolume)

            if space <= 0.0 then
                0.0
            else
                let taken = min mass (space * Machine.LooseDensity materialIndex)
                bucketLoad.[materialIndex] <- bucketLoad.[materialIndex] + taken
                taken

    /// Fraction of a full load the bowl can hold at its current world
    /// tilt: 1 with the mouth up, 0 once it faces down past PourEmptyTilt.
    member this.Retention =
        Math.Clamp(
            (this.MouthDirection.Y - Tuning.PourEmptyTilt)
            / (Tuning.PourFullTilt - Tuning.PourEmptyTilt),
            0.0f,
            1.0f
        )

    /// Spill one tick's worth of whatever the bowl can no longer hold at
    /// its tilt. `held` = the teeth are in the ground, where the bank keeps
    /// the load in. Returns (kg, materialIndex) released, or ValueNone.
    member this.PourTick(held: bool) =
        if held then
            ValueNone
        else
            let loaded = this.LoadedVolume

            if loaded <= 1.0e-9 then
                ValueNone
            else
                let retention = this.Retention
                let excessVolume = loaded - float retention * rig.BucketVolumeM3

                if excessVolume <= 1.0e-9 then
                    ValueNone
                else
                    // Release the heaviest material first (close enough to pouring).
                    let mutable best = 0

                    for i in 1 .. MaterialCount - 1 do
                        if bucketLoad.[i] > bucketLoad.[best] then
                            best <- i

                    // A tipping bowl dribbles; an upended one dumps.
                    let rate = rig.DumpRatePerTick * float (0.3f + 0.7f * (1.0f - retention))

                    let excess =
                        excessVolume * Machine.LooseDensity best

                    let released = min (min rate excess) bucketLoad.[best]
                    bucketLoad.[best] <- bucketLoad.[best] - released
                    ValueSome(struct (released, best))

    /// Push the payload mass into the bucket body's inertia (change-guarded).
    member _.RefreshLoadInertia() =
        let total = float32 (Array.sum bucketLoad)

        if MathF.Abs(total - lastInertiaMass) > 4.0f then
            lastInertiaMass <- total
            let shape = BepuPhysics.Collidables.Box(bucketSize.X, bucketSize.Y, bucketSize.Z)
            let mutable inertia = shape.ComputeInertia(massBucket + total)
            simulation.Bodies.SetLocalInertia(bucket, &inertia)
            let mutable bucketRef = simulation.Bodies.[bucket]

            if not bucketRef.Awake then
                bucketRef.Awake <- true

    /// World-space velocity of the cutting edge.
    member this.CuttingEdgeVelocity =
        let bucketRef = simulation.Bodies.[bucket]
        let offset = this.BucketTipPosition - bucketRef.Pose.Position
        bucketRef.Velocity.Linear + Vector3.Cross(bucketRef.Velocity.Angular, offset)

    /// True when some cylinder is commanded hard but barely moving — the
    /// relief-valve squeal observable.
    member _.StallActive =
        let mutable stalled = false

        for i in 0..2 do
            if MathF.Abs laggedAxes.[i] > 0.4f then
                let parentRef = simulation.Bodies.[jointParents.[i]]
                let childRef = simulation.Bodies.[jointChildren.[i]]

                let axisWorld = Vector3.Transform(motorAxes.[i], parentRef.Pose.Orientation)

                let relative =
                    Vector3.Dot(childRef.Velocity.Angular - parentRef.Velocity.Angular, axisWorld)

                let angle = jointAngle jointParents.[i] jointChildren.[i] motorAxes.[i]
                let joint = joints.[i]

                let atLimit =
                    (angle >= joint.MaxAngle - 0.05f && laggedAxes.[i] > 0.0f)
                    || (angle <= joint.MinAngle + 0.05f && laggedAxes.[i] < 0.0f)

                if not atLimit && MathF.Abs relative < 0.03f then
                    stalled <- true

        stalled

    /// Drive the machine one tick. Axes in `input` are raw -1..1; shaping
    /// (deadband → curve → valve lag) happens here so replays stay identical.
    member this.Step(input: InputFrame, dt: float32, surfaceHeight: float32 -> float32 -> float32) =
        let spec = rig.Spec
        ignore spec

        // 1. Shape inputs.
        laggedAxes.[Hydraulics.Boom] <-
            Hydraulics.lag laggedAxes.[Hydraulics.Boom] (Hydraulics.shapeAxis input.Boom) dt

        laggedAxes.[Hydraulics.Stick] <-
            Hydraulics.lag laggedAxes.[Hydraulics.Stick] (Hydraulics.shapeAxis input.Stick) dt

        laggedAxes.[Hydraulics.Bucket] <-
            Hydraulics.lag laggedAxes.[Hydraulics.Bucket] (Hydraulics.shapeAxis input.Bucket) dt

        laggedAxes.[Hydraulics.Swing] <-
            Hydraulics.lag laggedAxes.[Hydraulics.Swing] (Hydraulics.shapeAxis input.Swing) dt

        // A resting machine goes to sleep; a lever must wake it (BEPU does
        // not wake a body for a motor-target change, so a sleeping machine
        // ignored the arm and swing entirely).
        if
            MathF.Abs input.Boom > 0.02f
            || MathF.Abs input.Stick > 0.02f
            || MathF.Abs input.Bucket > 0.02f
            || MathF.Abs input.Swing > 0.02f
        then
            let mutable chassisWake = physics.Simulation.Bodies.[chassis]

            if not chassisWake.Awake then
                chassisWake.Awake <- true

        laggedAxes.[Hydraulics.TrackL] <-
            Hydraulics.lag laggedAxes.[Hydraulics.TrackL] (Hydraulics.shapeAxis input.LeftTrack) dt

        laggedAxes.[Hydraulics.TrackR] <-
            Hydraulics.lag laggedAxes.[Hydraulics.TrackR] (Hydraulics.shapeAxis input.RightTrack) dt

        // 2. Flow sharing across circuits.
        Hydraulics.allocate rig.Spec laggedAxes circuitOf qMax grantedFlow grantedScale circuitDemand

        // 3. Cylinder joints → motor commands.
        let relief circuit =
            snd rig.Spec.Circuits.[min circuit (rig.Spec.Circuits.Length - 1)] * 1.0e6f

        for i in 0..2 do
            let joint = joints.[i]
            let axis = laggedAxes.[i]
            let angle = jointAngle jointParents.[i] jointChildren.[i] motorAxes.[i]
            let mutable direction = MathF.Sign axis |> float32

            // Don't command into the stops; the stops themselves are hard
            // TwistLimit constraints (a cylinder bottoming out is a
            // structural stop — external force can't bend a joint past it).
            if (angle >= joint.MaxAngle && direction > 0.0f)
               || (angle <= joint.MinAngle && direction < 0.0f) then
                direction <- 0.0f

            let velocity =
                if direction = 0.0f then
                    0.0f
                else
                    direction
                    * Linkage.angularVelocity joint angle grantedFlow.[i] direction

            // Holding (axis 0): check valves hold whichever chamber the
            // load presses on, so the holding cap is the STRONGER of the
            // two (using the extend chamber unconditionally under-held some
            // joints and over-held others — review finding).
            let cap =
                if direction = 0.0f then
                    max
                        (Linkage.torqueCap joint angle 1.0f (relief joint.Circuit))
                        (Linkage.torqueCap joint angle -1.0f (relief joint.Circuit))
                else
                    Linkage.torqueCap joint angle direction (relief joint.Circuit)

            retune i motors.[i] motorAxes.[i] velocity cap

        // 4. Swing (plain motor with its own relief-ish cap + brake).
        let swingAxis = laggedAxes.[Hydraulics.Swing]

        retune
            3
            swingMotor
            Vector3.UnitY
            (swingAxis * rig.SwingMaxVel * grantedScale.[Hydraulics.Swing])
            rig.SwingTorque

        // 5. Tracks: velocity-servo tractive impulses at three ground
        // contact points per track (Phase 0 verdict: BEPU has no conveyor
        // surface velocity, so drive is applied in Step, capped at the
        // tractive limit). Each point carries a third of the track's gain
        // and force cap and only works while it is on the ground, so a
        // machine jacked up on its arm loses the traction it lifted.
        let mutable chassisRef = simulation.Bodies.[chassis]
        let pose = chassisRef.Pose
        let forward = Vector3.Transform(Vector3.UnitX, pose.Orientation)
        let up = Vector3.Transform(Vector3.UnitY, pose.Orientation)
        let forwardFlat = Vector3.Normalize(Vector3(forward.X, 0.0f, forward.Z))
        let lateral = Vector3.Cross(Vector3.UnitY, forwardFlat)
        trackSlipping <- false
        Array.fill trackDriveForce 0 6 0.0f

        // On its side or roof the tracks have nothing to push against.
        if up.Y > 0.5f then
            for side in 0..1 do
                let axisIndex = if side = 0 then Hydraulics.TrackL else Hydraulics.TrackR
                let axis = laggedAxes.[axisIndex]
                // The valve lag decays forever; below this the lever is home.
                let driving = MathF.Abs axis > 0.02f

                // Lever home = travel brakes on: the same servo, target 0.
                // It never WAKES the machine (an idle rig must sleep).
                if driving || chassisRef.Awake then
                    let target =
                        if driving then
                            axis * rig.TrackMaxSpeed * grantedScale.[axisIndex]
                        else
                            0.0f

                    for point in 0..2 do
                        let offsetLocal =
                            Vector3(trackPointX.[point], -0.25f, (if side = 0 then -0.55f else 0.55f))
                            * scale

                        let offsetWorld = Vector3.Transform(offsetLocal, pose.Orientation)
                        let contact = pose.Position + offsetWorld
                        let ground = surfaceHeight contact.X contact.Z

                        // Only drive where that stretch of track is on the ground.
                        if contact.Y - ground < 0.35f * scale then
                            if driving && not chassisRef.Awake then
                                chassisRef.Awake <- true

                            let pointVelocity =
                                chassisRef.Velocity.Linear
                                + Vector3.Cross(chassisRef.Velocity.Angular, offsetWorld)

                            // Along the track itself, so the push follows
                            // the slope the machine is standing on.
                            let currentSpeed = Vector3.Dot(pointVelocity, forward)
                            let pointCap = rig.TrackMaxForce / 3.0f

                            let force =
                                Math.Clamp((target - currentSpeed) * rig.TrackGain / 3.0f, -pointCap, pointCap)

                            if driving && MathF.Abs(target - currentSpeed) > 0.6f * rig.TrackMaxSpeed then
                                trackSlipping <- true

                            chassisRef.ApplyImpulse(forward * (force * dt), offsetWorld)
                            trackDriveForce.[side * 3 + point] <- force

                            // Lateral slip damping at the same point. Capped at HALF
                            // the tractive limit: this models skid resistance, and
                            // at full strength it locked rotation — a pivot turn IS
                            // deliberate lateral skidding at both tracks.
                            let lateralSpeed = Vector3.Dot(pointVelocity, lateral)

                            let lateralForce =
                                Math.Clamp(-lateralSpeed * rig.TrackGain / 3.0f, -pointCap * 0.5f, pointCap * 0.5f)

                            chassisRef.ApplyImpulse(lateral * (lateralForce * dt), offsetWorld)

    /// Remove every constraint and body this machine owns. Callers must
    /// fold the payload back into the world FIRST (mass ledger).
    member _.Despawn() =
        for handle in constraintHandles do
            simulation.Solver.Remove handle

        for motor in motors do
            simulation.Solver.Remove motor

        simulation.Solver.Remove swingMotor

        for body in partsScratch do
            physics.SetCollisionGroup(body, 0)
            simulation.Bodies.Remove body

    /// Write the five part poses into the snapshot.
    member this.FillSnapshot(snapshot: RenderSnapshot) =
        let parts = partsScratch
        snapshot.MachinePartCount <- parts.Length
        snapshot.MachineScale <- scale
        snapshot.MachineName <- rig.Spec.Name
        snapshot.PayloadKg <- float32 (Array.sum bucketLoad)
        // Dominant material colors the heap and sets the reported capacity,
        // so the HUD fraction means "how full is this bowl", not "how close
        // to a hardcoded kilogram figure".
        snapshot.PayloadMaterial <- byte this.DominantMaterialIndex
        snapshot.PayloadCapacityKg <- float32 this.PayloadCapacityKg

        for i in 0 .. parts.Length - 1 do
            let bodyRef = simulation.Bodies.[parts.[i]]
            snapshot.MachinePositions.[i] <- bodyRef.Pose.Position
            snapshot.MachineOrientations.[i] <- bodyRef.Pose.Orientation
