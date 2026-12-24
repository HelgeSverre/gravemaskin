namespace Gravemaskin

/// Every gameplay/physical constant, with rationale. Numbers come from the
/// research digest in docs/research/ (spec sheets and the Servin/agxTerrain
/// soil literature); change them here, never inline.
[<RequireQualifiedAccess>]
module Tuning =

    /// Fixed simulation rate. The whole game is built around this being
    /// constant; render interpolates between ticks.
    [<Literal>]
    let TickRate = 60

    let FixedDt = 1.0f / float32 TickRate

    /// BEPU solver: 8 velocity iterations × 4 substeps. Substepping is what
    /// keeps a 20:1 mass-ratio linkage stiff without cranking spring
    /// frequencies past stability (~half the substepped rate ≈ 120 Hz).
    let SolverVelocityIterations = 8
    let SolverSubsteps = 4

    /// Soil material table — Servin et al. values. FrictionAngle is radians;
    /// it is also the angle of repose used by the settling CA.
    let private deg d = d * System.MathF.PI / 180.0f

    let soil material =
        match material with
        | Gravel ->
            { BankDensity = 1800.0f<kg/m^3>
              Cohesion = 0.0f<kPa>
              FrictionAngle = deg 44.0f
              Swell = 0.15f }
        | DrySand ->
            { BankDensity = 1600.0f<kg/m^3>
              Cohesion = 0.0f<kPa>
              FrictionAngle = deg 39.0f
              Swell = 0.12f }
        | WetSand ->
            { BankDensity = 1900.0f<kg/m^3>
              Cohesion = 8.7f<kPa>
              FrictionAngle = deg 33.0f
              Swell = 0.12f }
        | Topsoil ->
            { BankDensity = 1400.0f<kg/m^3>
              Cohesion = 2.1f<kPa>
              FrictionAngle = deg 40.0f
              Swell = 0.25f }
        | Clay ->
            { BankDensity = 1750.0f<kg/m^3>
              Cohesion = 4.8f<kPa>
              FrictionAngle = deg 21.0f
              Swell = 0.30f }
        | Grass ->
            // Turf: topsoil bound by roots — noticeably more cohesive than
            // bare topsoil, a bit lighter, swells the most when torn up.
            { BankDensity = 1350.0f<kg/m^3>
              Cohesion = 6.5f<kPa>
              FrictionAngle = deg 38.0f
              Swell = 0.30f }

    /// Kubota U17-class mini excavator. First playable machine: small forces
    /// are solver-friendly, and 15.2 kN breakout against 17 kN of weight
    /// makes the machine visibly rock while digging.
    let u17 =
        { Name = "U17"
          OperatingMass = 1730.0f<kg>
          // Three hard-assigned circuits (L/min, MPa): P1/P2 piston pumps for
          // boom/stick/travel, P3 gear pump for swing/blade/aux. Flow sharing
          // within a circuit is what makes two-function moves slow down.
          Circuits = [| 17.3f, 21.6f; 17.3f, 21.6f; 10.4f, 18.6f |]
          BucketBreakout = 15.2f<kN>
          ArmCrowd = 8.5f<kN>
          SwingRpm = 9.1f
          TravelKmhLowHigh = 2.25f, 4.25f
          GroundPressure = 25.5f<kPa>
          DigDepth = 2.31f<m>
          Reach = 3.84f<m> }

    /// Cat 320-class 22-tonne excavator. Frozen now so MachineSpec stays
    /// honest about being data; playable in Phase 7.
    let cat320 =
        { Name = "Cat 320"
          OperatingMass = 21700.0f<kg>
          Circuits = [| 429.0f, 35.0f |]
          BucketBreakout = 150.0f<kN>
          ArmCrowd = 106.0f<kN>
          SwingRpm = 11.25f
          TravelKmhLowHigh = 3.2f, 5.5f
          GroundPressure = 40.0f<kPa>
          DigDepth = 6.72f<m>
          Reach = 9.86f<m> }

    /// U17 linkage joints. Anchor geometry is estimated from machine
    /// proportions; bores are chosen so the PUBLISHED breakout forces emerge
    /// from pressure × area × moment arm (verified by test, never hardcoded):
    /// bucket ≈ 15.8 kN at the tip (spec 15.2), stick crowd ≈ 9.3 kN
    /// (spec 8.5), boom torque ≈ 22 kN·m.
    let u17BoomJoint =
        { Ra = 0.35f
          Rb = 0.90f
          AngleOffset = 1.4f
          Bore = 0.065f
          Rod = 0.035f
          ExtendPositive = true
          MinAngle = -0.5f
          MaxAngle = 1.15f
          Circuit = 0
          QMax = 17.3f }

    let u17StickJoint =
        { Ra = 0.75f
          Rb = 0.28f
          AngleOffset = 2.6f
          Bore = 0.060f
          Rod = 0.032f
          ExtendPositive = false // extend crowds the stick in (negative θ)
          MinAngle = -2.3f
          MaxAngle = 0.25f
          Circuit = 1
          QMax = 17.3f }

    let u17BucketJoint =
        { Ra = 0.35f
          Rb = 0.22f
          AngleOffset = 2.0f
          Bore = 0.055f
          Rod = 0.030f
          ExtendPositive = false // extend curls the bucket in (negative θ)
          MinAngle = -2.4f
          MaxAngle = 0.35f
          Circuit = 0
          QMax = 17.3f }

    /// Swing drive: 9.1 rpm ≈ 0.95 rad/s, small machine ≈ 2.5 kN·m at its
    /// own (lower) relief. Swing brake = holding cap when idle.
    let u17SwingTorque = 2500.0f
    let u17SwingMaxVel = 0.95f
    let u17SwingQMax = 10.4f

    /// Track drive: velocity-servo per side. Cap ≈ half the machine's real
    /// drawbar pull (mini drawbar ≈ 0.8× weight ⇒ ~13.5 kN total).
    let u17TrackMaxForce = 7000.0f
    let u17TrackMaxSpeed = 1.18f // 4.25 km/h high range
    let u17TrackQMax = 8.0f
    /// Proportional gain: force ramps in over ~a few tenths of m/s of slip.
    let u17TrackGain = 20000.0f

    /// Component masses (kg): 860 undercarriage, 550 house+counterweight,
    /// 180 boom, 90 stick, 50 bucket = 1730 total (spec operating mass).
    let u17Masses = {| Chassis = 860.0f; House = 550.0f; Boom = 180.0f; Stick = 90.0f; Bucket = 50.0f |}

    /// Reference radii for validation: bucket pivot → cutting edge, and
    /// max reach used in stall tests.
    let u17BucketTipRadius = 0.7f

    /// Complete machine rigs. The U17 is the assembly-layout reference
    /// (Scale 1); the Cat 320 is ~2.4× the linear size with its own spec-
    /// sheet joints (two 120 mm boom cylinders folded into one equivalent
    /// bore; 35 MPa relief).
    let u17Rig =
        { Spec = u17
          BoomJoint = u17BoomJoint
          StickJoint = u17StickJoint
          BucketJoint = u17BucketJoint
          SwingTorque = u17SwingTorque
          SwingMaxVel = u17SwingMaxVel
          SwingQMax = u17SwingQMax
          TrackMaxForce = u17TrackMaxForce
          TrackMaxSpeed = u17TrackMaxSpeed
          TrackQMax = u17TrackQMax
          TrackGain = u17TrackGain
          Masses = 860.0f, 550.0f, 180.0f, 90.0f, 50.0f
          Scale = 1.0f
          BucketTipRadius = 0.7f
          // Published U17 bucket: 0.04 m³.
          BucketVolumeM3 = 0.04
          DumpRatePerTick = 1.2 }

    let cat320Rig =
        { Spec = cat320
          BoomJoint =
            { Ra = 0.9f
              Rb = 2.3f
              AngleOffset = 1.4f
              Bore = 0.170f // two 120 mm cylinders, equivalent single bore
              Rod = 0.085f
              ExtendPositive = true
              MinAngle = -0.5f
              MaxAngle = 1.15f
              Circuit = 0
              QMax = 214.0f }
          StickJoint =
            { Ra = 1.9f
              Rb = 0.72f
              AngleOffset = 2.6f
              Bore = 0.140f
              Rod = 0.075f
              ExtendPositive = false
              MinAngle = -2.3f
              MaxAngle = 0.25f
              Circuit = 0
              QMax = 214.0f }
          BucketJoint =
            { Ra = 0.95f
              Rb = 0.58f
              AngleOffset = 2.0f
              Bore = 0.120f
              Rod = 0.060f
              ExtendPositive = false
              MinAngle = -2.4f
              MaxAngle = 0.35f
              Circuit = 0
              QMax = 160.0f }
          SwingTorque = 82000.0f
          SwingMaxVel = 1.18f // 11.25 rpm
          SwingQMax = 120.0f
          TrackMaxForce = 100000.0f // drawbar 205 kN across both tracks-ish
          TrackMaxSpeed = 1.53f // 5.5 km/h
          TrackQMax = 100.0f
          TrackGain = 250000.0f
          Masses = 9770.0f, 7980.0f, 1900.0f, 1110.0f, 940.0f
          Scale = 2.4f
          BucketTipRadius = 1.5f
          // Published Cat 320 bucket: 1.19 m³.
          BucketVolumeM3 = 1.19
          DumpRatePerTick = 25.0 }

    /// Takeuchi TB216: 1,795 kg, 16.2 kN bucket breakout, 2.39 m dig depth.
    /// Bucket volume is inherited from the U17 layout (same class; no
    /// published figure in the source digest) — unlike GroundPressure, which
    /// is a spec value and must not be inherited.
    /// Same class as the U17 reference layout; the bucket bore is scaled so
    /// the published breakout emerges (16.2/15.2 ⇒ bore ×1.033).
    let tb216Rig =
        { u17Rig with
            Spec =
                { u17 with
                    Name = "TB216"
                    OperatingMass = 1795.0f<kg>
                    BucketBreakout = 16.2f<kN>
                    DigDepth = 2.39f<m>
                    Reach = 4.0f<m> }
            BucketJoint = { u17BucketJoint with Bore = 0.0568f }
            Masses = 900.0f, 555.0f, 190.0f, 95.0f, 55.0f }

    let rigByName (name: string) =
        if name.Contains "320" then cat320Rig
        elif name.Contains "U17" || name.Contains "u17" then u17Rig
        else tb216Rig

    /// Trial-wedge cutting model (Excavator/Fee.fs).
    ///
    /// Tool–soil friction as a fraction of the internal friction angle:
    /// steel on soil is commonly taken as about two thirds. (E — no
    /// machine-specific measurement exists.)
    let ToolSoilFrictionRatio = 0.667f
    /// Rake range passed to the wedge solution. Below the minimum the blade
    /// lies almost flat in the soil and the wedge term diverges; above the
    /// maximum the force triangle approaches its singularity and the
    /// published fallback needs tuned constants we do not have. Inside this
    /// range the closed forms and the numerical derivation agree. (L/E)
    let FeeRakeMinDeg = 25.0f
    let FeeRakeMaxDeg = 70.0f
    /// Failure-plane angle search range (from horizontal). (L)
    let FeeBetaMinDeg = 3.0f
    let FeeBetaMaxDeg = 84.0f
    /// Low-pass on the dig resistance (per-tick lerp) so force never pops
    /// crossing cell boundaries.
    let FeeSmoothing = 0.25f
    /// Cutting geometry for the U17-class bucket (Scale 1): blade width and
    /// the cut bowl's radius under the edge. Bigger rigs scale the width
    /// linearly and the bowl by √scale, cutting at several points along
    /// the lip (see Machine.CutPoints).
    let CutWidth = 0.6f
    let CutRadius = 0.34f  // kerf wider than the shell: teeth + side cutters clear the shell's own footprint
    /// Deepest bite the U17 bucket takes (m); scales by √rig scale.
    let CutMaxDepth = 0.6f
    /// Un-captured cut soil leaves the blade as shovelful clumps of this
    /// mass (kg, × scale²) rather than one clump per tick.
    let SpillClumpKg = 3.0

    /// Radius (m, × scale) of the bucket shell's loose-soil plough.
    let PloughRadius = 0.3f

    /// A pour leaves the lip as packets of at most this mass (kg).
    let PourPieceKg = 1.5

    // ---- active grains (Soil/ActiveGrains.fs) ----
    // The loose soil around the bucket. Sizes are for Scale 1 and grow with
    // the rig, so a bigger bucket pushes bigger clods, not more of them.

    /// Live grain cap: about 15 heaped U17 buckets.
    [<Literal>]
    let GrainCapacity = 32768

    /// Grain radius (m, × scale). About 2100 of these fill a U17 bucket.
    let GrainRadius = 0.014f

    /// Steel plates a grain can remember touching: all tools together.
    let GrainPlateSlots = 20

    /// Grains solved on one thread below this many moving ones.
    let GrainParallelThreshold = 800
    /// Ticks between memory re-sorts.
    let GrainReorderInterval = 8
    /// Ticks at rest before a tile of grains freezes.
    let GrainFreezeTicks = 24

    /// Solid share of a loose heap: turns a grain's sphere into the bulk soil
    /// it stands for. (L: random loose packing of spheres is 0.55–0.64.)
    let GrainPacking = 0.6f

    /// Substeps per tick; each is one soft solve plus one relaxation sweep.
    let GrainSubsteps = 3
    /// Soft contact stiffness (Hz) and damping ratio. The stiffness must stay
    /// at or below a quarter of the substep rate (45 Hz here).
    let GrainContactHertz = 40.0f
    let GrainContactDamping = 8.0f

    /// Contact candidates stored per grain, and how much further than
    /// touching (in radii) they are collected.
    let GrainContactsPerGrain = 10
    let GrainContactMargin = 0.4f

    /// Fastest that overlapping grains ease apart (m/s).
    let GrainSeparationSpeed = 1.0f
    let GrainMaxSpeed = 8.0f

    /// Grain–grain friction as a share of tan φ. Grains can't rotate, which
    /// already makes a heap stronger than its contacts; this share is fitted
    /// so poured heaps stand near `Settle.reposeSlope`. (G — see
    /// ActiveGrainTests.)
    let GrainFrictionShare = 0.3f

    /// Share of a soil's bank cohesion that survives being dug up, and how
    /// far (in contact distances) grains still hold on to each other. (G)
    let GrainCohesionShare = 0.05f
    let GrainCohesionGap = 0.12f
    /// Grain radius the cohesion share was fitted at (m).
    let GrainCohesionRadius = 0.03f

    /// Grain–steel friction as a share of internal friction: the same
    /// two-thirds rule the cutting model uses.
    let GrainSteelFriction = ToolSoilFrictionRatio

    /// At rest: slower than this (m/s) for this many ticks.
    let GrainRestSpeed = 0.05f
    let GrainRestTicks = 20

    /// Loose soil within this distance of the shell breaks into grains, and
    /// grains further than `GrainKeepRadius` from the bucket may settle
    /// (m, × scale). The gap between the two is the anti-flicker hysteresis.
    let GrainActivationMargin = 0.2f
    let GrainKeepRadius = 1.05f

    /// Extra reach the way the bucket travels: seconds of travel, capped (m,
    /// × scale). A pushed pile fails along a wedge about twice as long as it
    /// is high; soil in that wedge has to be free to move, or the grains are
    /// crushed against rigid terrain.
    let GrainLeadSeconds = 1.0f
    let GrainLeadMax = 0.4f

    /// Thinnest slice of loose soil worth lifting (m, × scale): thinner is
    /// left as grading behind the bucket.
    let GrainMinSlice = 0.025f

    /// Ticks between activation passes and between settling passes. Both edit
    /// terrain, and every edited tile costs a collision-mesh rebuild.
    let GrainActivationInterval = 3
    let GrainSettleInterval = 8

    /// Mass the bucket yields with against grains (kg, × scale³): roughly what
    /// the arm of a U17 weighs at the bucket. See `GrainTool.YieldMass`. (E)
    let GrainYieldMass = 80.0f
    /// Most the grains may push on the boom or stick (N, × scale²). (G)
    let GrainArmForce = 6000.0f
    /// Low-pass on the grains' push on the bucket (per-tick lerp).
    let GrainForceSmoothing = 0.5f

    /// Loose soil a track leaves in front of itself to roll over (m, × scale).
    let GrainTrackLayer = 0.05f

    /// Bucket motion below this (m/s) counts as parked.
    let GrainParkedSpeed = 0.03f
    /// Minimum edge speed (m/s) that counts as cutting.
    let CutMinSpeed = 0.12f

    /// Bucket shell tilt (rad, about local Z): the bowl sits rotated so the
    /// mouth faces down-and-forward at rest — shared by the collision
    /// compound, the cutting-edge frame, and the renderer.
    let BucketTilt = 0.785f

    /// Mouth-gate: the cutting edge only FILLS the bucket when the mouth
    /// leads the motion by at least this fraction of edge speed (soil shears
    /// over the lip into the bowl). Below it, the bucket back-drags:
    /// carved soil churns around the shell instead of being captured.
    let MouthLeadFraction = 0.15f

    /// Dump release rate (kg per tick) once the bucket opens — ~1 s to
    /// empty the U17's 70 kg, which reads as a pour instead of a dump-valve.
    let DumpRatePerTick = 1.2
    /// Load retention by the mouth's world tilt (Y of its outward normal):
    /// at/above PourFullTilt (mouth ≥ ~17° above horizontal) the bowl holds
    /// a full load; at/below PourEmptyTilt it holds nothing. In between the
    /// excess spills over the lip — gravity, not a joint angle, decides.
    let PourFullTilt = 0.30f
    let PourEmptyTilt = -0.20f

    /// Track ground contact: three points along each track (fractions of
    /// the U17 half-length, × scale). Drive, brake and compaction act at
    /// each, so a machine with its nose in the air has less traction.
    let TrackPointSpacing = 0.6f

    /// Input shaping (applied inside the sim for determinism):
    /// deadband → power curve → first-order valve lag.
    let InputDeadband = 0.10f
    /// x^1.7 gives fine control near center without killing top speed.
    let InputCurveExponent = 1.7f
    /// Real pilot-valve response is ~100 ms; feathering falls out of this.
    let ValveLagSeconds = 0.1f<s>
