// TiltInputMath.cs — Pure C#, no UnityEngine.
// Shared 3-axis bank angle and input-filter math used by CarInput and unit tests.
using System;

namespace F1Sim.Simulation
{
    public static class TiltInputMath
    {
        public const float Rad2Deg = 180f / MathF.PI;

        /// <summary>
        /// Computes sideways bank angle in degrees using full 3-axis gravity magnitude:
        /// bank = asin(clamp(gx / |g|, -1, 1)) * Rad2Deg.
        /// Remains invariant to device pitch from upright to flat.
        /// </summary>
        public static bool TryComputeBankDeg(float gx, float gy, float gz, float minMagG, out float bankDeg)
        {
            float mag = MathF.Sqrt(gx * gx + gy * gy + gz * gz);
            if (mag < minMagG)
            {
                bankDeg = 0f;
                return false;
            }
            float ratio = Math.Clamp(gx / mag, -1f, 1f);
            bankDeg = MathF.Asin(ratio) * Rad2Deg;
            return true;
        }

        /// <summary>
        /// Legacy in-plane bank approximation atan2(gx, |gy|) kept strictly for regression comparison tests.
        /// </summary>
        public static float ComputeLegacyInPlaneBankDeg(float gx, float gy)
        {
            return MathF.Atan2(gx, MathF.Abs(gy)) * Rad2Deg;
        }

        /// <summary>
        /// Shortest signed difference between two angles in degrees (-180, 180].
        /// </summary>
        public static float DeltaAngleDeg(float current, float target)
        {
            float d = (target - current) % 360f;
            if (d > 180f) d -= 360f;
            if (d <= -180f) d += 360f;
            return d;
        }

        /// <summary>
        /// Maps relative bank angle through deadzone, maxTiltDeg span, and expo curve into [-1, 1].
        /// </summary>
        public static float MapBankToSteerTarget(float relDeg, float deadzoneDeg, float maxTiltDeg, float steerExpo, float speedMult = 1f)
        {
            float absRel = MathF.Abs(relDeg);
            if (absRel <= deadzoneDeg) return 0f;
            float span = MathF.Max(0.001f, maxTiltDeg - deadzoneDeg);
            float sLinear = Math.Clamp((absRel - deadzoneDeg) / span, 0f, 1f);
            float sNorm = steerExpo != 1f ? MathF.Pow(sLinear, steerExpo) : sLinear;
            return MathF.Sign(relDeg) * sNorm * speedMult;
        }
    }
}
