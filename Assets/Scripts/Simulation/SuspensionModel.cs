// SuspensionModel.cs — Pure C#, no UnityEngine. Four-corner baseline sprung-mass suspension model.
// Coordinate / Sign Conventions:
//   - Chassis +X forward, +Y driver's left, +Z upward (right-handed body frame).
//   - Positive suspension stroke = compression (s > 0); negative stroke = extension/droop (s < 0).
//   - Positive stroke velocity = compression (sDot > 0); negative = rebound (sDot < 0).
//   - Positive suspension force = upward force exerted on the sprung chassis (+Z).
//   - Equal and opposite downward force acts through the massless wheel assembly onto the road,
//     giving unilateral nonnegative tyre normal load Fz = max(0, TotalForce).
using System;

namespace F1Sim.Simulation
{
    public class SuspensionCorner
    {
        // ── Configuration Parameters ───────────────────────────────────────
        public float SpringRate;         // N/m (wheel rate)
        public float DamperBump;         // N*s/m (compression velocity >= 0)
        public float DamperRebound;      // N*s/m (extension velocity < 0)
        public float MaxCompression;     // m (positive compression limit from static ride height)
        public float MaxDroop;           // m (positive magnitude of max extension below static)
        public float BumpStopStart;      // m (compression threshold where progressive bump stop engages)
        public float BumpStopStiffness;  // N/m^2 (quadratic progressive bump-stop coefficient)
        public float StaticDeflection;   // m (static pre-compression δ0 = F_static / SpringRate)

        // ── Runtime State Outputs ──────────────────────────────────────────
        public float GroundHeight;       // m (sampled 3D road elevation under wheel, + upward)
        public float RawStroke;          // m (unclamped corner compression = groundZ - zCorner)
        public float Stroke;             // m (clamped within [-MaxDroop, MaxCompression])
        public float StrokeVelocity;     // m/s (+ = compressing, - = extending)
        public float SpringForce;        // N (upward on chassis >= 0)
        public float DamperForce;        // N (signed upward on chassis during bump, downward during rebound)
        public float BumpStopForce;      // N (upward progressive force >= 0)
        public float ArbForce;           // N (signed equal-and-opposite axle ARB force; + pushes chassis UP)
        public float RawCornerForce;     // N (SpringForce + DamperForce + BumpStopForce prior to ARB)
        public float TotalForce;         // N (unilateral road-to-chassis normal reaction >= 0)

        public bool IsBumpStopActive => RawStroke > BumpStopStart;
        public bool IsDroopLimited   => RawStroke < -MaxDroop;

        /// <summary>
        /// Configures spring, damper, travel limits, bump stop, and computes static design deflection
        /// required to support staticLoadN at zero displacement (s = 0).
        /// </summary>
        public void Configure(
            float springRate,
            float damperBump,
            float damperRebound,
            float maxCompression,
            float maxDroop,
            float bumpStopStart,
            float bumpStopStiffness,
            float staticLoadN)
        {
            SpringRate        = MathF.Max(springRate, 1f);
            DamperBump        = MathF.Max(damperBump, 0f);
            DamperRebound     = MathF.Max(damperRebound, 0f);
            MaxCompression    = MathF.Max(maxCompression, 0.001f);
            MaxDroop          = MathF.Max(maxDroop, 0.001f);
            BumpStopStart     = Math.Clamp(bumpStopStart, 0f, MaxCompression);
            BumpStopStiffness = MathF.Max(bumpStopStiffness, 0f);
            StaticDeflection  = MathF.Max(staticLoadN, 0f) / SpringRate;
            Reset();
        }

        /// <summary>
        /// Resets corner to static design equilibrium (stroke = 0, strokeVelocity = 0).
        /// </summary>
        public void Reset()
        {
            GroundHeight   = 0f;
            RawStroke      = 0f;
            Stroke         = 0f;
            StrokeVelocity = 0f;
            SpringForce    = SpringRate * StaticDeflection;
            DamperForce    = 0f;
            BumpStopForce  = 0f;
            ArbForce       = 0f;
            RawCornerForce = SpringForce;
            TotalForce     = MathF.Max(0f, SpringForce);
        }

        /// <summary>
        /// Evaluates spring, damper, bump-stop, and unilateral road normal force from corner height
        /// (zCorner > 0 lifts chassis up), corner vertical velocity vzCorner, and local 3D ground
        /// surface elevation (groundZ > 0 raises road / compresses wheel) and vertical road velocity groundVz.
        /// Massless wheel + rigid vertical road contact implies zero road force once unloaded
        /// past free spring length (StaticDeflection + RawStroke <= 0).
        /// </summary>
        public float Evaluate(float cornerZ, float cornerVz, float groundZ = 0f, float groundVz = 0f)
        {
            GroundHeight   = groundZ;
            RawStroke      = groundZ - cornerZ;
            Stroke         = Math.Clamp(RawStroke, -MaxDroop, MaxCompression);
            StrokeVelocity = groundVz - cornerVz;
            ArbForce       = 0f;

            float springCompression = StaticDeflection + RawStroke;
            if (springCompression <= 0f)
            {
                // Tyre separated beyond free spring length: no ground contact force can act through massless wheel
                SpringForce    = 0f;
                BumpStopForce  = 0f;
                DamperForce    = 0f;
                RawCornerForce = 0f;
                TotalForce     = 0f;
                return 0f;
            }

            SpringForce = SpringRate * springCompression;

            BumpStopForce = 0f;
            if (RawStroke > BumpStopStart)
            {
                float pen = RawStroke - BumpStopStart;
                BumpStopForce = BumpStopStiffness * pen * pen;
                if (RawStroke > MaxCompression)
                {
                    float over = RawStroke - MaxCompression;
                    BumpStopForce += SpringRate * 10f * over;
                }
            }

            float c = StrokeVelocity >= 0f ? DamperBump : DamperRebound;
            DamperForce = c * StrokeVelocity;

            RawCornerForce = SpringForce + DamperForce + BumpStopForce;
            TotalForce     = MathF.Max(0f, RawCornerForce);
            return TotalForce;
        }

        internal void ApplyArbForce(float arbForce)
        {
            ArbForce   = arbForce;
            TotalForce = MathF.Max(0f, RawCornerForce + arbForce);
        }
    }

    public static class AntiRollBar
    {
        /// <summary>
        /// Computes and applies equal-and-opposite ARB vertical forces on an axle's left and right corners.
        /// Sign convention: left.Stroke > right.Stroke => ArbForce > 0 on left (upward on chassis),
        /// -ArbForce on right. Bounded by available unilateral ground support so airborne wheels
        /// never pull tension from the road or inject net vertical heave force.
        /// </summary>
        public static void ApplyAxle(SuspensionCorner left, SuspensionCorner right, float arbStiffness)
        {
            if (arbStiffness <= 0f)
            {
                left.ApplyArbForce(0f);
                right.ApplyArbForce(0f);
                return;
            }

            float arbReq = arbStiffness * (left.Stroke - right.Stroke);
            float arbApplied = arbReq;

            // Unilateral contact complementarity with series spring-ARB hub equilibrium:
            // If left corner lifts off ground (RawCornerForce + arbReq < 0), massless left hub floats up to
            // force equilibrium kL*(d0 + s_hub) + ka*(s_hub - s_R) = 0, leaving cL = 0 and conservative
            // C0-continuous transfer arbApplied = -(kL*ka/(kL+ka)) * max(0, d0 + s_R) onto grounded right side.
            if (left.RawCornerForce + arbReq < 0f)
            {
                float dR = MathF.Max(0f, right.StaticDeflection + right.Stroke);
                float kSeriesL = (left.SpringRate * arbStiffness) / MathF.Max(left.SpringRate + arbStiffness, 1f);
                float arbLiftL = -kSeriesL * dR;
                arbApplied = MathF.Max(arbReq, arbLiftL);
                if (right.RawCornerForce - arbApplied < 0f)
                    arbApplied = MathF.Min(0f, right.RawCornerForce);
            }
            else if (right.RawCornerForce - arbReq < 0f)
            {
                float dL = MathF.Max(0f, left.StaticDeflection + left.Stroke);
                float kSeriesR = (right.SpringRate * arbStiffness) / MathF.Max(right.SpringRate + arbStiffness, 1f);
                float arbLiftR = +kSeriesR * dL;
                arbApplied = MathF.Min(arbReq, arbLiftR);
                if (left.RawCornerForce + arbApplied < 0f)
                    arbApplied = MathF.Max(0f, -left.RawCornerForce);
            }

            left.ApplyArbForce(+arbApplied);
            right.ApplyArbForce(-arbApplied);
        }
    }
}
