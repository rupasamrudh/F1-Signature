// Powertrain.cs — Pure C#, no UnityEngine. ICE torque curve, 8-speed auto gearbox, electric placeholder.
using System;

namespace F1Sim.Simulation
{
    public class PowertrainState
    {
        public int   Gear      = 1;        // -1 (Reverse), 1..8 (Forward)
        public float EngineRpm = 1000f;
        public float WheelOmegaRL;         // rear-left wheel angular velocity (rad/s)
        public float WheelOmegaRR;         // rear-right wheel angular velocity (rad/s)
        public bool  IsShifting;
        public float ShiftTimer;
        public int   TargetGear = 1;
        public bool  ManualMode; // When true, suppresses automatic upshift/downshift so driver controls gears directly
        public bool  ManualReverseEngaged; // True when Reverse (-1) was explicitly engaged via manual downshift (Accelerator reverses, Brake brakes)

        public void Reset()
        {
            Gear                 = 1;
            EngineRpm            = 1000f;
            WheelOmegaRL         = 0f;
            WheelOmegaRR         = 0f;
            IsShifting           = false;
            ShiftTimer           = 0f;
            TargetGear           = 1;
            ManualReverseEngaged = false;
        }
    }

    public static class Powertrain
    {
        // ICE torque curve: array of (RPM, torque Nm) pairs, monotone in RPM.
        // Hand-tuned so peak ICE power is ~400 kW around 11,500-12,000 RPM (332 Nm @ 11,500 RPM = 399.8 kW).
        // Torque in Nm, power = torque * RPM * 2π / 60.
        static readonly float[] TorqueRpmTable =
        {
            1000f, 2000f, 4000f, 6000f, 8000f, 10000f, 11500f, 13000f, 14000f, 15000f
        };
        static readonly float[] TorqueNmTable =
        {
            100f, 180f, 270f, 320f, 345f, 350f, 332f, 290f, 260f, 230f
        };

        // Gear ratios (G1..G8) and final drive.
        // finalDrive=8.5, tireRadius=0.330m → top speed in 8th at 15000 RPM ≈ 338 km/h.
        public static float GearRatio(CarParams p, int gear)
        {
            if (gear == -1) return 2.80f; // Reverse gear ratio
            int g = Math.Clamp(gear, 1, 8) - 1;
            return p.gearRatios[g];
        }

        static float LookupTorque(float rpm)
        {
            rpm = Math.Clamp(rpm, TorqueRpmTable[0], TorqueRpmTable[^1]);
            for (int i = 1; i < TorqueRpmTable.Length; i++)
            {
                if (rpm <= TorqueRpmTable[i])
                {
                    float t = (rpm - TorqueRpmTable[i - 1]) / (TorqueRpmTable[i] - TorqueRpmTable[i - 1]);
                    return TorqueNmTable[i - 1] + t * (TorqueNmTable[i] - TorqueNmTable[i - 1]);
                }
            }
            return TorqueNmTable[^1];
        }

        /// Returns (wheelTorque Nm delivered to rear wheels, engineRpm, gear).
        /// Updates PowertrainState in place.
        public static (float wheelTorque, float rpm, int gear) Step(
            CarParams p, PowertrainState s, float throttle, float vx, float dt,
            float fzRL, float fzRR, float omegaRL = -1f, float omegaRR = -1f)
        {
            float tireRadius = p.tireRadius;

            // --- Gearbox logic ---
            if (s.IsShifting)
            {
                s.ShiftTimer -= dt;
                if (s.ShiftTimer <= 0f)
                {
                    s.Gear      = s.TargetGear;
                    s.IsShifting = false;
                    if (s.Gear != -1) s.ManualReverseEngaged = false;
                }
                // During shift: torque cut
                s.EngineRpm = Math.Clamp(s.EngineRpm, p.idleRpm, p.redlineRpm);
                return (0f, s.EngineRpm, s.Gear);
            }

            // Neutral gear (0): engine free-revs without transmitting torque to rear wheels
            if (s.Gear == 0)
            {
                float neutralTargetRpm = Math.Clamp(p.idleRpm + throttle * 9800f, p.idleRpm, p.redlineRpm * 0.90f);
                s.EngineRpm = Math.Clamp(s.EngineRpm + (neutralTargetRpm - s.EngineRpm) * MathF.Min(1f, dt * 12f), p.idleRpm, p.redlineRpm);
                return (0f, s.EngineRpm, 0);
            }

            float gr = GearRatio(p, s.Gear) * p.finalDrive;
            // Estimate engine RPM from physical wheel speed when available, else road speed.
            // In Reverse (-1), use magnitude of backward road speed to avoid -1f sentinel ambiguity.
            float wheelOmegaAvg = s.Gear == -1
                ? MathF.Max(MathF.Abs(vx) / tireRadius, 0f)
                : ((omegaRL >= 0f && omegaRR >= 0f)
                    ? MathF.Max((omegaRL + omegaRR) * 0.5f, 0f)
                    : MathF.Max(vx / tireRadius, 0f));
            float engineOmegaEst = wheelOmegaAvg * gr;
            float rpmEst = engineOmegaEst * 60f / (2f * MathF.PI);

            // Standing / Launch clutch slip: when stationary or rolling at low speed, engine revs dynamically with throttle
            float standingRevTarget = Math.Clamp(p.idleRpm + throttle * 9800f, p.idleRpm, p.redlineRpm * 0.90f);
            float clutchLock = Math.Clamp(MathF.Abs(vx) / 5.0f, 0f, 1f); // 0 at standstill, fully locked above ~18 km/h
            float effectiveRpm = (1f - clutchLock) * standingRevTarget + clutchLock * rpmEst;
            s.EngineRpm = Math.Clamp(effectiveRpm, p.idleRpm, p.redlineRpm);

            // Automatic gearbox shifts only when ManualMode is disabled
            if (!s.ManualMode)
            {
                // Upshift: near 95% redline (forward gears only; never shift Reverse -> Neutral)
                float upshiftRpm = p.redlineRpm * 0.95f;
                if (s.Gear >= 1 && s.Gear < 8 && s.EngineRpm >= upshiftRpm)
                {
                    s.TargetGear = s.Gear + 1;
                    s.IsShifting  = true;
                    s.ShiftTimer  = p.shiftTime;
                    return (0f, s.EngineRpm, s.Gear);
                }

                // Downshift: when RPM drops below downshift threshold and not already in 1st
                float downshiftRpm = p.redlineRpm * p.downshiftFrac;
                // Hysteresis: only downshift if next gear RPM would still be above idle
                if (s.Gear > 1 && s.EngineRpm < downshiftRpm)
                {
                    float grLower  = GearRatio(p, s.Gear - 1) * p.finalDrive;
                    float rpmLower = wheelOmegaAvg * grLower * 60f / (2f * MathF.PI);
                    if (rpmLower < p.redlineRpm * 0.92f) // hysteresis: won't immediately upshift again
                    {
                        s.TargetGear = s.Gear - 1;
                        s.IsShifting  = true;
                        s.ShiftTimer  = p.shiftTime;
                        return (0f, s.EngineRpm, s.Gear);
                    }
                }
            }

            // Rev-limiter fuel cut at redline (protects manual mode over-rev)
            float revCut = s.EngineRpm >= p.redlineRpm * 0.995f ? 0f : 1f;

            // --- Torque computation ---
            float iceTorque = LookupTorque(s.EngineRpm) * throttle * revCut;

            // TODO M4: replace with energy system
            // Flat 350 kW at full throttle (2026 MGU-K limit), tapering linearly to 0 between 290 and 345 km/h
            float speedKmh = vx * 3.6f;
            float deployTaper = 1f;
            if (speedKmh > p.electricTaperStartKmh)
            {
                deployTaper = Math.Clamp(1f - (speedKmh - p.electricTaperStartKmh) / (p.electricTaperEndKmh - p.electricTaperStartKmh), 0f, 1f);
            }
            float electricPower = p.electricDeployW * throttle * deployTaper * revCut;
            float activeEngineOmega = MathF.Max(s.EngineRpm * (2f * MathF.PI / 60f), 1f);
            float electricTorque = electricPower / activeEngineOmega;

            float totalTorque = iceTorque + electricTorque;

            // Wheel torque → drive force (single shaft, open diff + lock fraction)
            float wheelTorque = totalTorque * gr * p.drivetrainEff;

            return (wheelTorque, s.EngineRpm, s.Gear);
        }

        /// <summary>
        /// Initiates a discrete manual upshift through PowertrainState shift timing.
        /// </summary>
        public static bool RequestUpshift(CarParams p, PowertrainState s)
        {
            if (p == null || s == null || s.IsShifting) return false;
            if (s.Gear == -1)
            {
                // From Reverse: allow explicit upshift back to 1st gear
                s.TargetGear = 1;
                s.ManualReverseEngaged = false;
                s.IsShifting = true;
                s.ShiftTimer = p.shiftTime;
                return true;
            }
            if (s.Gear == 0)
            {
                s.TargetGear = 1;
                s.ManualReverseEngaged = false;
                s.IsShifting = true;
                s.ShiftTimer = p.shiftTime;
                return true;
            }
            if (s.Gear >= 8) return false;

            s.TargetGear = s.Gear + 1;
            s.ManualReverseEngaged = false;
            s.IsShifting = true;
            s.ShiftTimer = p.shiftTime;
            return true;
        }

        /// <summary>
        /// Initiates a discrete manual downshift through PowertrainState shift timing.
        /// From 1st (or Neutral) at standstill / very low forward speed (&lt;= 0.5 m/s), selects Reverse (-1);
        /// blocks accidental Reverse entry at forward speed and prevents engine over-rev above redline.
        /// </summary>
        public static bool RequestDownshift(CarParams p, PowertrainState s, float wheelOmegaAvg = 0f, float forwardVx = 0f)
        {
            if (p == null || s == null || s.IsShifting) return false;
            if (s.Gear <= -1) return false; // Already in Reverse

            if (s.Gear <= 1)
            {
                // Allow manual Reverse selection only when stationary / near-stopped (&lt;= ~1.8 km/h forward)
                if (forwardVx > 0.5f || wheelOmegaAvg > 1.5f)
                    return false;

                s.TargetGear = -1;
                s.ManualReverseEngaged = true;
                s.IsShifting = true;
                s.ShiftTimer = p.shiftTime;
                return true;
            }

            int nextGear = s.Gear - 1;
            float grLower = GearRatio(p, nextGear) * p.finalDrive;
            float projectedRpm = MathF.Max(0f, wheelOmegaAvg) * grLower * 60f / (2f * MathF.PI);
            if (projectedRpm > p.redlineRpm * 0.98f)
                return false;

            s.TargetGear = nextGear;
            s.ManualReverseEngaged = false;
            s.IsShifting = true;
            s.ShiftTimer = p.shiftTime;
            return true;
        }
    }
}

