// TireModel.cs — Pure C#, no UnityEngine. Per-wheel Pacejka + slip relaxation + friction ellipse.
using System;

namespace F1Sim.Simulation
{
    /// Per-wheel tire state (slip relaxation, rotational dynamics, torques).
    public class WheelState
    {
        // Kinematic & Dynamic State
        public float omega;          // wheel angular velocity (rad/s)
        public float alphaLag;       // lagged lateral slip angle (rad)
        public float kappa;          // current longitudinal slip ratio
        public float kappaLag;       // lagged longitudinal slip ratio (for relaxation & telemetry)

        // Wheel Parameters & Loads
        public float inertia = 1.2f; // rotational inertia (kg*m^2)
        public float radius = 0.33f; // effective rolling radius (m)
        public float fz;             // current normal load (N)

        // Applied Torques & Reactions
        public float driveTorque;        // applied powertrain drive torque (N*m)
        public float brakeTorque;        // requested caliper brake capacity (N*m, non-negative magnitude)
        public float appliedBrakeTorque; // realized signed Coulomb caliper brake torque opposing rotation (N*m)
        public float reactionTorque;     // tyre contact reaction torque (-Fx * R) (N*m)
        public float netTorque;          // net torque accelerating the wheel (N*m)

        // Contact Forces (in wheel plane)
        public float fx;             // longitudinal tyre contact force (N, positive = driving forward)
        public float fy;             // lateral tyre contact force (N)

        public bool IsGrounded => fz > 0.001f;
        public bool IsLocked   => MathF.Abs(omega) < 0.1f && MathF.Abs(kappa) > 0.8f;
        public bool IsSpinning => kappa > 0.25f;

        public void Reset()
        {
            omega              = 0f;
            alphaLag           = 0f;
            kappa              = 0f;
            kappaLag           = 0f;
            driveTorque        = 0f;
            brakeTorque        = 0f;
            appliedBrakeTorque = 0f;
            reactionTorque     = 0f;
            netTorque          = 0f;
            fx                 = 0f;
            fy                 = 0f;
            fz                 = 0f;
        }
    }

    /// Pacejka magic-formula tire model, per wheel.
    public static class TireModel
    {
        /// Load-sensitive friction coefficient. Unloaded tire (fz <= 0) returns 0.
        public static float Mu(CarParams p, float fz)
            => fz <= 0f ? 0f : MathF.Max(0.6f, p.mu0 * (1f - p.loadSens * (fz - p.fz0) / p.fz0));

        /// Pacejka lateral force (N). Input alpha in rad, D = mu * Fz. Unloaded tire (d <= 0) produces 0 force.
        public static float Lateral(CarParams p, float alpha, float d)
        {
            if (d <= 0f) return 0f;
            float bx = p.pacB * alpha;
            return d * MathF.Sin(p.pacC * MathF.Atan(bx - p.pacE * (bx - MathF.Atan(bx))));
        }

        /// Pacejka longitudinal force (N). Input kappa (slip ratio), D = mu * Fz. Unloaded tire (d <= 0) produces 0 force.
        /// Uses separate longitudinal Pacejka shape params.
        public static float Longitudinal(CarParams p, float kappa, float d)
        {
            if (d <= 0f) return 0f;
            float bx = p.pacBx * kappa;
            return d * MathF.Sin(p.pacCx * MathF.Atan(bx - p.pacEx * (bx - MathF.Atan(bx))));
        }

        /// <summary>
        /// Exact analytical Pacejka longitudinal force slope with respect to slip ratio dFx0/dKappa (N).
        /// Evaluates the tangent stiffness of the longitudinal Pacejka magic formula.
        /// </summary>
        public static float LongitudinalSlope(CarParams p, float kappa, float d)
        {
            if (d <= 0f) return 0f;
            float bx = p.pacBx * kappa;
            float atanBx = MathF.Atan(bx);
            float u = bx - p.pacEx * (bx - atanBx);
            float duDk = p.pacBx * (1.0f - p.pacEx * (1.0f - 1.0f / (1.0f + bx * bx)));
            float atanU = MathF.Atan(u);
            return d * MathF.Cos(p.pacCx * atanU) * (p.pacCx / (1.0f + u * u)) * duDk;
        }

        /// Standard ISO/SAE longitudinal slip ratio:
        /// kappa = (R * omega - vx) / max(|vx|, |R * omega|, vEps)
        public static float CalcSlipRatio(float omega, float vxWheel, float radius, float vEps = 0.5f)
        {
            float vWheel = radius * omega;
            float denom = MathF.Max(MathF.Abs(vxWheel), MathF.Max(MathF.Abs(vWheel), vEps));
            return (vWheel - vxWheel) / denom;
        }

        /// Pacejka 1996 combined slip longitudinal weighting function Gxa:
        /// Models the smooth continuous reduction in longitudinal force due to lateral slip angle alpha.
        /// Evaluates algebraically: Gxa = 1 / sqrt(1 + (Bxa * alpha)^2)
        public static float Gxa(float alpha, float kappa, float rBx1 = 6.0f, float rBx2 = 6.0f)
        {
            float bXa = rBx1 / MathF.Sqrt(1.0f + (rBx2 * kappa) * (rBx2 * kappa));
            float z = bXa * MathF.Abs(alpha);
            return 1.0f / MathF.Sqrt(1.0f + z * z);
        }

        /// Pacejka 1996 combined slip lateral weighting function Gyk:
        /// Models the smooth continuous reduction in lateral force due to longitudinal slip ratio kappa.
        /// Evaluates algebraically: Gyk = 1 / sqrt(1 + (Byk * kappa)^2)
        public static float Gyk(float kappa, float alpha, float rBy1 = 8.0f, float rBy2 = 4.0f)
        {
            float bYk = rBy1 / MathF.Sqrt(1.0f + (rBy2 * alpha) * (rBy2 * alpha));
            float z = bYk * MathF.Abs(kappa);
            return 1.0f / MathF.Sqrt(1.0f + z * z);
        }

        /// Pacejka 1996 combined-slip force evaluator:
        /// Computes simultaneous longitudinal (Fx) and lateral (Fy) forces from pure Pacejka curves
        /// weighted by Gxa and Gyk, strictly bounded by the friction circle envelope without artificial floors.
        public static (float fx, float fy) CombinedForces(
            CarParams p,
            float kappa,
            float alpha,
            float fxMax,
            float fyMax,
            float fxDemandCap = 0f)
        {
            if (fxMax <= 0.001f || fyMax <= 0.001f)
                return (0f, 0f);

            // Pure force demands
            float fx0 = Longitudinal(p, kappa, fxMax);
            if (fxDemandCap > 0.001f)
            {
                fx0 = Math.Clamp(fx0, -fxDemandCap, fxDemandCap);
            }
            float fy0 = -Lateral(p, alpha, fyMax);

            // Pacejka '96 combined slip weighting
            float gxa = Gxa(alpha, kappa);
            float gyk = Gyk(kappa, alpha);

            float fx = fx0 * gxa;
            float fy = fy0 * gyk;

            // Strict envelope enforcement: guarantee (fx/fxMax)^2 + (fy/fyMax)^2 <= 1.0000
            float normSq = (fx / fxMax) * (fx / fxMax) + (fy / fyMax) * (fy / fyMax);
            if (normSq > 1.0f)
            {
                float invNorm = 1.0f / MathF.Sqrt(normSq);
                fx *= invNorm;
                fy *= invNorm;
            }

            return (fx, fy);
        }

        /// Friction ellipse: returns lateral scale factor given longitudinal use fraction.
        public static float EllipseScale(float fx, float fxMax, float floor)
        {
            float k = fx / MathF.Max(fxMax, 1f);
            float scale = MathF.Sqrt(MathF.Max(0f, 1f - k * k));
            return MathF.Max(scale, floor);
        }

        /// Update slip relaxation for one wheel. Returns lagged value.
        public static float RelaxAngle(ref float lag, float target, float speed, float dt, float relaxLength)
        {
            float factor = 1f - MathF.Exp(-speed * dt / MathF.Max(relaxLength, 0.001f));
            lag += (target - lag) * factor;
            return lag;
        }

        /// Update kappa (longitudinal slip) relaxation.
        public static float RelaxKappa(ref float lag, float target, float speed, float dt, float relaxLength)
        {
            float factor = 1f - MathF.Exp(-speed * dt / MathF.Max(relaxLength, 0.001f));
            lag += (target - lag) * factor;
            return lag;
        }
    }
}

