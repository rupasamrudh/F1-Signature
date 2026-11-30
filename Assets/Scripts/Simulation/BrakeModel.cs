// BrakeModel.cs — Pure C#, no UnityEngine. Per-wheel brake torque with bias and ABS limits.
using System;

namespace F1Sim.Simulation
{
    public static class BrakeModel
    {
        /// Compute per-wheel brake force (N, positive = retarding).
        /// fzFL/FR/RL/RR: vertical loads; muF/muR: friction coefficients per axle.
        /// Returns (fxFL, fxFR, fxRL, fxRR) as brake forces (positive retard values).
        public static (float fxFL, float fxFR, float fxRL, float fxRR) Compute(
            CarParams p,
            float brake,
            float cornerFactor,       // 1 - brakeCornerCut * |ayBody|/ayMax
            float fzFL, float fzFR, float fzRL, float fzRR,
            float muFL, float muFR, float muRL, float muRR)
        {
            float brakeTotal = brake * p.totalBrakeForceN * Math.Clamp(cornerFactor, 0f, 1f);

            float frontShare = brakeTotal * p.brakeBiasFront;
            float rearShare  = brakeTotal * (1f - p.brakeBiasFront);

            // Split front equally, rear equally
            float rawFL = frontShare * 0.5f;
            float rawFR = frontShare * 0.5f;
            float rawRL = rearShare  * 0.5f;
            float rawRR = rearShare  * 0.5f;

            // ABS limits per wheel (non-negative load clamp ensures unloaded wheel produces 0 brake force)
            float limFL = p.absFrac     * muFL * MathF.Max(0f, fzFL);
            float limFR = p.absFrac     * muFR * MathF.Max(0f, fzFR);
            float limRL = p.rearAbsFrac * muRL * MathF.Max(0f, fzRL);
            float limRR = p.rearAbsFrac * muRR * MathF.Max(0f, fzRR);

            float fxFL = Math.Clamp(rawFL, 0f, limFL);
            float fxFR = Math.Clamp(rawFR, 0f, limFR);
            float fxRL = Math.Clamp(rawRL, 0f, limRL);
            float fxRR = Math.Clamp(rawRR, 0f, limRR);

            return (fxFL, fxFR, fxRL, fxRR);
        }

        /// Compute per-wheel mechanical brake torque demand (N*m, positive retarding magnitude).
        /// Optional wheel longitudinal velocities enable direction-aware ABS slip detection in reverse.
        public static (float tbFL, float tbFR, float tbRL, float tbRR) ComputeBrakeTorques(
            CarParams p,
            float brake,
            float cornerFactor,
            float rTire,
            float[] kappa,
            float[] fz,
            float[] mu,
            float[] vWheels = null)
        {
            float brakeTotalN = brake * p.totalBrakeForceN * Math.Clamp(cornerFactor, 0f, 1f);
            float frontShareN = brakeTotalN * p.brakeBiasFront;
            float rearShareN  = brakeTotalN * (1f - p.brakeBiasFront);

            // Caliper torque demand per wheel
            float rawFL = frontShareN * 0.5f * rTire;
            float rawFR = frontShareN * 0.5f * rTire;
            float rawRL = rearShareN  * 0.5f * rTire;
            float rawRR = rearShareN  * 0.5f * rTire;

            if (!p.enableABS)
            {
                return (rawFL, rawFR, rawRL, rawRR);
            }

            // ABS active: modulate brake torque based on directional braking slip and peak grip capacity
            float ModulateABS(float rawTorque, float slip, float vW, float load, float friction, float absCapFrac)
            {
                if (load <= 0.001f) return 0f; // Unloaded wheel generates 0 brake reaction
                float maxGripTorque = absCapFrac * friction * load * rTire;
                float torque = MathF.Min(rawTorque, maxGripTorque);

                // Directional braking slip is negative when wheel decelerates faster than travel speed
                // (both in forward braking vW > 0, slip < 0 and reverse braking vW < 0, slip > 0)
                float dirSlip = MathF.Abs(vW) > 0.5f ? MathF.Sign(vW) * slip : slip;
                if (dirSlip < -0.14f)
                {
                    float excessSlip = -dirSlip - 0.14f;
                    float slipCut = Math.Clamp(1.0f - excessSlip * 4.0f, 0.20f, 1.0f);
                    torque *= slipCut;
                }
                return torque;
            }

            float vFL = vWheels != null ? vWheels[0] : 1f;
            float vFR = vWheels != null ? vWheels[1] : 1f;
            float vRL = vWheels != null ? vWheels[2] : 1f;
            float vRR = vWheels != null ? vWheels[3] : 1f;

            float tbFL = ModulateABS(rawFL, kappa[0], vFL, fz[0], mu[0], p.absFrac);
            float tbFR = ModulateABS(rawFR, kappa[1], vFR, fz[1], mu[1], p.absFrac);
            float tbRL = ModulateABS(rawRL, kappa[2], vRL, fz[2], mu[2], p.rearAbsFrac);
            float tbRR = ModulateABS(rawRR, kappa[3], vRR, fz[3], mu[3], p.rearAbsFrac);

            return (tbFL, tbFR, tbRL, tbRR);
        }
    }
}

