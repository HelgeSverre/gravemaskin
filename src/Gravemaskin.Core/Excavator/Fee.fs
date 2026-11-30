namespace Gravemaskin

open System
open System.Numerics

/// Soil cutting resistance from a flat-ground trial wedge (Reece 1964;
/// McKyes 1985; used for buckets by Shen & Kushwaha 1998 and Holz et al.
/// ISARC 2013).
///
///     F = γ·d²·N_γ + c·d·N_c + Q·N_q   per metre of blade width
///
/// The N-factors are not the folded constants of the first implementation.
/// They are obtained by solving the static equilibrium of the failure wedge
/// numerically and minimising the required blade force over the failure-plane
/// angle β. The derivation is independent of the published closed forms, and
/// for cohesionless soil it reproduces Reece/McKyes N_γ to within 1 %
/// (`FeeTests`). Cohesion acts over the actual failure-plane length d/sin β,
/// which the closed-form N_c does not do — that convention difference is
/// deliberate and is the physically correct one.
///
/// Assumptions, all of which bound where this is valid:
///  - 2D plane-strain wedge, flat ground. The bucket is sliced into parallel
///    planes (Holz's method); this module handles one slice.
///  - Wide-blade assumption: the tool's side walls suppress lateral flow.
///    Buckets qualify; a narrow tine would not.
///  - Blade velocity parallel to the slice plane (the paper's stated
///    limitation). The rake is taken from the actual tool pose, so the model
///    sees a plausible geometry, but it is not a slicing-plane decomposition.
///  - No surcharge (N_q) and no soil–tool adhesion (N_a): neither has a
///    measured parameter set here. The surcharge of the heap ahead of a
///    filling bucket is a separate, clearly-labelled multiplier in Tuning.
[<RequireQualifiedAccess>]
module Fee =

    let private deg (d: float32) = d * MathF.PI / 180.0f

    /// Unit-width blade force for one trial wedge, in newtons per metre of
    /// width, or ValueNone when the wedge has no admissible equilibrium
    /// (negative normal forces, or a singular force triangle).
    let private wedge
        (beta: float32)
        (cotRho: float32)
        (cosRho: float32)
        (sinRho: float32)
        (tanPhi: float32)
        (tanDelta: float32)
        (gamma: float32)
        (depth: float32)
        (cohesion: float32)
        (surcharge: float32)
        =
        let sinB = MathF.Sin beta

        if sinB < 1.0e-4f then
            ValueNone
        else
            let cosB = MathF.Cos beta
            let cotB = cosB / sinB
            // Wedge area and the failure-plane length (cohesion acts on the
            // plane, not on the depth).
            let area = 0.5f * depth * depth * (cotB + cotRho)
            let failureLength = depth / sinB
            let weight = gamma * area
            let cohesionForce = cohesion * failureLength

            // Unit vectors in the 2D vertical plane:
            //   e   up the failure plane, nR its normal out of the soil
            //   f   up-and-back along the blade face, nb its normal into soil
            let ex, ey = cosB, sinB
            let nRx, nRy = -sinB, cosB
            let fx, fy = -cosRho, sinRho
            let nbx, nby = sinRho, cosRho

            // Resultant directions: normal minus friction along the surface.
            let rx = nRx - tanPhi * ex
            let ry = nRy - tanPhi * ey
            let px = nbx - tanDelta * fx
            let py = nby - tanDelta * fy

            // ΣF = Np·R + Nb·P − W − C·e − (0, Q) = 0, where Q is the weight
            // of the material piled on the failure wedge, per unit width.
            let bx = -cohesionForce * ex
            let by = -weight - cohesionForce * ey - surcharge

            let det = rx * py - px * ry

            if MathF.Abs det < 1.0e-6f then
                ValueNone
            else
                let np = (-bx * py - px * -by) / det
                let nb = (rx * -by - -bx * ry) / det

                if np <= 0.0f || nb <= 0.0f then
                    ValueNone
                else
                    // |P|: the blade force, including its friction component.
                    ValueSome(nb * MathF.Sqrt(1.0f + tanDelta * tanDelta))

    /// Force per metre of width (N/m), minimised over the failure angle, for
    /// explicit material parameters: internal friction `phi` (rad), unit
    /// weight `gamma` (N/m³), `cohesion` (Pa) and `surcharge` (N/m — the
    /// weight of the material piled ahead, per unit width). `rho` is the rake
    /// measured from the direction of travel (π/2 = a blade square to the cut,
    /// 0 = a plate lying in the soil). Exposed because the analytic sweeps need
    /// to separate the terms; gameplay reaches it through `resistance`.
    let forcePerWidth
        (phi: float32)
        (gamma: float32)
        (cohesion: float32)
        (surcharge: float32)
        (rho: float32)
        (depth: float32)
        =
        if depth <= 0.0f then
            0.0f
        else
            let rho = Math.Clamp(rho, deg Tuning.FeeRakeMinDeg, deg Tuning.FeeRakeMaxDeg)
            let delta = Tuning.ToolSoilFrictionRatio * phi
            let cotRho = 1.0f / MathF.Tan rho
            let cosRho = MathF.Cos rho
            let sinRho = MathF.Sin rho
            let tanPhi = MathF.Tan phi
            let tanDelta = MathF.Tan delta

            let evaluate (beta: float32) =
                wedge beta cotRho cosRho sinRho tanPhi tanDelta gamma depth cohesion surcharge

            // Coarse scan for the failure angle, then refine around the best
            // sample. β* is smooth in depth and material, so this converges
            // well inside the model's own accuracy.
            let mutable best = infinityf
            let mutable bestBeta = deg 45.0f
            let lo = deg Tuning.FeeBetaMinDeg
            let hi = deg Tuning.FeeBetaMaxDeg
            let coarse = 24

            for i in 0..coarse do
                let beta = lo + (hi - lo) * float32 i / float32 coarse

                match evaluate beta with
                | ValueSome force when force < best ->
                    best <- force
                    bestBeta <- beta
                | _ -> ()

            if Single.IsInfinity best then
                // No admissible wedge: the tool is beyond this model's range.
                // Bail out with zero rather than inventing a force; the
                // machine still meets the terrain through contact.
                0.0f
            else
                let span = (hi - lo) / float32 coarse

                for i in 0..8 do
                    let beta = bestBeta + span * (float32 i / 4.0f - 1.0f)

                    if beta >= lo && beta <= hi then
                        match evaluate beta with
                        | ValueSome force when force < best -> best <- force
                        | _ -> ()

                best

    /// Cutting resistance per metre of width (N/m) at bank density, dry —
    /// the form the analytic sweeps compare against published N-factors.
    let cuttingForcePerWidth (props: SoilProperties) (rake: float32) (depth: float32) =
        let gamma = float32 props.BankDensity * 9.81f
        let cohesion = float32 (props.Cohesion / 1.0f<kPa>) * 1000.0f
        forcePerWidth props.FrictionAngle gamma cohesion 0.0f rake depth

    /// Resistance (N) for a bite of `depth` and `width` in the given material
    /// at its current compaction and moisture. `maxDepth` is the deepest bite
    /// the bucket geometry can take (beyond it the shell rides, not the edge).
    ///
    /// Density comes from compaction, so loose soil cuts more easily because
    /// it is lighter — no separate multiplier. Cohesion comes from moisture
    /// (capillary bridges in sand, weakening in clay).
    let resistance
        (props: SoilProperties)
        (rake: float32)
        (compaction: byte)
        (moisture: byte)
        (surcharge: float32)
        (maxDepth: float32)
        (depth: float32)
        (width: float32)
        =
        let d = Math.Clamp(depth, 0.0f, maxDepth)

        if d <= 0.0f || width <= 0.0f then
            0.0f
        else
            let gamma = Volume.density props compaction * 9.81f
            let cohesion = Moisture.effectiveCohesion props moisture * 1000.0f
            forcePerWidth props.FrictionAngle gamma cohesion surcharge rake d * width
