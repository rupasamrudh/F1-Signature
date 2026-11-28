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
        public float driveTorque;    // applied powertrain drive torque (N*m)
        public float brakeTorque;    // applied mechanical brake torque (N*m, positive magnitude)
        public float reactionTorque; // tyre contact reaction torque (-Fx * R) (N*m)
        public float netTorque;      // net torque accelerating the wheel (N*m)

        // Contact Forces (in wheel plane)
        public float fx;             // longitudinal tyre contact force (N, positive = driving forward)
        public float fy;             // lateral tyre contact force (N)

        public bool IsGrounded => fz > 0.001f;
        public bool IsLocked   => MathF.Abs(omega) < 0.1f && MathF.Abs(kappa) > 0.8f;
        public bool IsSpinning => kappa > 0.25f;

        public void Reset()
        {
            omega          = 0f;
            alphaLag       = 0f;
            kappa          = 0f;
            kappaLag       = 0f;
            driveTorque    = 0f;
            brakeTorque    = 0f;
            reactionTorque = 0f;
            netTorque      = 0f;
            fx             = 0f;
            fy             = 0f;
            fz             = 0f;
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

        /// Standard ISO/SAE longitudinal slip ratio:
        /// kappa = (R * omega - vx) / max(|vx|, |R * omega|, vEps)
        public static float CalcSlipRatio(float omega, float vxWheel, float radius, float vEps = 0.5f)
        {
            float vWheel = radius * omega;
            float denom = MathF.Max(MathF.Abs(vxWheel), MathF.Max(MathF.Abs(vWheel), vEps));
            return (vWheel - vxWheel) / denom;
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

