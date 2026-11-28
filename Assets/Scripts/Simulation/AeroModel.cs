// AeroModel.cs — Pure C#, no UnityEngine. Corner / Straight aero modes with blend.
using System;

namespace F1Sim.Simulation
{
    public enum AeroMode { Corner, Straight }

    public class AeroState
    {
        public AeroMode CurrentMode = AeroMode.Corner;
        public float    BlendFactor = 0f; // 0 = Corner, 1 = Straight
        public float    ClA;              // effective total ClA after blend
        public float    CdA;              // effective CdA after blend
        public float    ClAFront;         // effective front axle ClA
        public float    ClARear;          // effective rear axle ClA

        public void Reset()
        {
            CurrentMode = AeroMode.Corner;
            BlendFactor = 0f;
            ClA = 0f;
            CdA = 0f;
            ClAFront = 0f;
            ClARear = 0f;
        }
    }

    public static class AeroModel
    {
        /// Advance aero blend, compute dynamic pressure, drag, and per-axle downforce.
        /// Returns (downforceFront N, downforceRear N, drag N).
        public static (float downF, float downR, float drag) Step(
            CarParams p, AeroState s, float vx, float dt)
        {
            // Blend toward target mode
            float target = s.CurrentMode == AeroMode.Straight ? 1f : 0f;
            float blendRate = 1f / MathF.Max(p.aeroBlendTime, 0.001f);
            s.BlendFactor += (target - s.BlendFactor) * MathF.Min(1f, blendRate * dt);
            s.BlendFactor  = Math.Clamp(s.BlendFactor, 0f, 1f);

            // Interpolate aero drag:
            // Corner mode: high drag (p.aeroCornerCdA ~ 1.15)
            // Straight mode (DRS open): ~50% drag reduction (p.aeroStraightCdA ~ 0.58)
            s.CdA = p.aeroCornerCdA + (p.aeroStraightCdA - p.aeroCornerCdA) * s.BlendFactor;

            // Axle-specific downforce:
            // In Corner mode (DRS closed):
            //   - Front: 45% of 4.0 = 1.80 ClA
            //   - Rear:  55% of 4.0 = 2.20 ClA
            // In Straight mode (DRS open):
            //   - Front flap trims incidence slightly: 1.80 -> 1.35 ClA (-25%)
            //   - Rear Macarena wing inverts 180°: 2.20 -> 0.15 ClA (-93% downforce collapse!)
            float baseClAF = p.aeroCornerClA * p.aeroFrontFrac;
            float baseClAR = p.aeroCornerClA * (1f - p.aeroFrontFrac);

            // In Corner mode (DRS closed): ClAFront = 1.80, ClARear = 2.20 (balanced 45/55)
            // In Straight mode (DRS open): both front and rear downforce are trimmed for low drag (~0.40 front, ~0.45 rear)
            // maintaining aerodynamic balance so gentle straightline kinks are smooth and stable.
            s.ClAFront = baseClAF + (0.40f - baseClAF) * s.BlendFactor;
            s.ClARear  = baseClAR + (0.45f - baseClAR) * s.BlendFactor;
            s.ClA      = s.ClAFront + s.ClARear;

            float fwdSpeed = MathF.Max(vx, 0f);
            float q     = 0.5f * p.rho * fwdSpeed * fwdSpeed;
            float downF = q * s.ClAFront;
            float downR = q * s.ClARear;
            // Drag always opposes direction of motion (positive drag opposes +vx, negative drag opposes -vx)
            float drag  = 0.5f * p.rho * vx * MathF.Abs(vx) * s.CdA;
            return (downF, downR, drag);
        }
    }
}

