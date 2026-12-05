// TiltInputMath.cs — Pure C#, no UnityEngine.
// Shared 3-axis bank angle, sensitivity curve, versioned input settings, guided direction calibration, hold guard, and filter math.
using System;
using System.Globalization;

namespace F1Sim.Simulation
{
    public enum TiltDirectionCalibrationStage
    {
        Idle          = 0,
        HoldLevel     = 1,
        TiltRightDown = 2,
        Confirmed     = 3,
        TimedOut      = 4
    }

    public static class TiltInputMath
    {
        public const float Rad2Deg = 180f / MathF.PI;

        // Versioned mobile input defaults (bumped to v20 for guided direction calibration fields)
        public const int   CurrentInputSettingsVersion = 20;
        public const float DefaultSensitivitySlider    = 5.0f;  // Midpoint of [0, 10] -> 40.0 deg full lock
        public const float DefaultMaxTiltDeg           = 40.0f; // Physical bank angle (deg) for full lock
        public const float MinMaxTiltDeg               = 25.0f; // Slider = 10 (More steering / sharpest)
        public const float MaxMaxTiltDeg               = 55.0f; // Slider = 0  (Less steering / calmest)
        public const float DefaultDeadzoneDeg          = 2.5f;  // Intended resting bank deadzone (deg)
        public const float DefaultSteerExpo            = 1.5f;  // Intended response exponent
        public const float InvertHoldDurationSeconds   = 0.5f;  // Required press-and-hold time to toggle Invert Tilt

        /// <summary>
        /// Monotonic mapping from UI Sens slider [0, 10] to full-lock bank angle maxTiltDeg [55, 25]:
        ///   slider = 0  -> 55 deg (Less steering per degree of tilt)
        ///   slider = 5  -> 40 deg (Default)
        ///   slider = 10 -> 25 deg (More steering per degree of tilt)
        /// Formula: maxTiltDeg(s) = 55 - 3 * clamp(s, 0, 10).
        /// </summary>
        public static float SliderToMaxTiltDeg(float slider)
        {
            if (float.IsNaN(slider) || float.IsInfinity(slider)) return DefaultMaxTiltDeg;
            float s = Math.Clamp(slider, 0f, 10f);
            return MaxMaxTiltDeg - (MaxMaxTiltDeg - MinMaxTiltDeg) * (s / 10f);
        }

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

    public struct TiltInputSettings
    {
        public int   InputSettingsVersion;
        public int   ControlMode; // 0 = Tilt, 1 = Touch
        public float SensitivitySlider;
        public float MaxTiltDeg;
        public float DeadzoneDeg;
        public float SteerExpo;
        public bool  InvertTilt;
        public bool  ShowZones;
        public bool  DirectionCalibrated;
        public int   DirectionCalibSign;     // +1, -1, or 0
        public float DirectionCalibAngleDeg; // Signed bank delta (deg) recorded during calibration

        public static TiltInputSettings CreateDefaults()
        {
            return new TiltInputSettings
            {
                InputSettingsVersion   = TiltInputMath.CurrentInputSettingsVersion,
                ControlMode            = 0,
                SensitivitySlider      = TiltInputMath.DefaultSensitivitySlider,
                MaxTiltDeg             = TiltInputMath.SliderToMaxTiltDeg(TiltInputMath.DefaultSensitivitySlider),
                DeadzoneDeg            = TiltInputMath.DefaultDeadzoneDeg,
                SteerExpo              = TiltInputMath.DefaultSteerExpo,
                InvertTilt             = false,
                ShowZones              = true,
                DirectionCalibrated    = false,
                DirectionCalibSign     = 0,
                DirectionCalibAngleDeg = 0f
            };
        }

        public string ToBlob()
        {
            var inv = CultureInfo.InvariantCulture;
            return string.Concat(
                "ver=", InputSettingsVersion.ToString(inv),
                ";mode=", ControlMode.ToString(inv),
                ";sens=", SensitivitySlider.ToString("F2", inv),
                ";maxTilt=", MaxTiltDeg.ToString("F2", inv),
                ";dz=", DeadzoneDeg.ToString("F2", inv),
                ";expo=", SteerExpo.ToString("F3", inv),
                ";inv=", InvertTilt ? "1" : "0",
                ";zones=", ShowZones ? "1" : "0",
                ";dirCal=", DirectionCalibrated ? "1" : "0",
                ";dirSign=", DirectionCalibSign.ToString(inv),
                ";dirAng=", DirectionCalibAngleDeg.ToString("F2", inv));
        }

        /// <summary>
        /// Parses a persisted settings blob and verifies InputSettingsVersion == CurrentInputSettingsVersion.
        /// Any missing, malformed, out-of-range, or old-version blob resets cleanly to CreateDefaults().
        /// </summary>
        public static TiltInputSettings LoadFromBlob(string blob, out bool didResetToDefaults)
        {
            didResetToDefaults = false;
            if (string.IsNullOrWhiteSpace(blob))
            {
                didResetToDefaults = true;
                return CreateDefaults();
            }

            int parsedVer = 0;
            int mode = 0;
            float sens = TiltInputMath.DefaultSensitivitySlider;
            float dz = TiltInputMath.DefaultDeadzoneDeg;
            float expo = TiltInputMath.DefaultSteerExpo;
            bool invert = false;
            bool zones = true;
            bool dirCal = false;
            int dirSign = 0;
            float dirAng = 0f;

            bool hasVer = false, hasSens = false;
            var inv = CultureInfo.InvariantCulture;
            string[] parts = blob.Split(';');
            for (int i = 0; i < parts.Length; i++)
            {
                string part = parts[i].Trim();
                if (part.Length == 0) continue;
                int eq = part.IndexOf('=');
                if (eq <= 0 || eq >= part.Length - 1) continue;
                string k = part.Substring(0, eq).Trim();
                string v = part.Substring(eq + 1).Trim();

                if (k == "ver" && int.TryParse(v, NumberStyles.Integer, inv, out int vi))
                {
                    parsedVer = vi;
                    hasVer = true;
                }
                else if (k == "mode" && int.TryParse(v, NumberStyles.Integer, inv, out int mi))
                {
                    mode = mi == 1 ? 1 : 0;
                }
                else if (k == "sens" && float.TryParse(v, NumberStyles.Float, inv, out float si) && !float.IsNaN(si) && !float.IsInfinity(si))
                {
                    sens = Math.Clamp(si, 0f, 10f);
                    hasSens = true;
                }
                else if (k == "dz" && float.TryParse(v, NumberStyles.Float, inv, out float dzi) && !float.IsNaN(dzi) && !float.IsInfinity(dzi))
                {
                    dz = Math.Clamp(dzi, 0f, 15f);
                }
                else if (k == "expo" && float.TryParse(v, NumberStyles.Float, inv, out float exi) && !float.IsNaN(exi) && !float.IsInfinity(exi))
                {
                    expo = Math.Clamp(exi, 0.5f, 4.0f);
                }
                else if (k == "inv")
                {
                    invert = v == "1" || string.Equals(v, "true", StringComparison.OrdinalIgnoreCase);
                }
                else if (k == "zones")
                {
                    zones = !(v == "0" || string.Equals(v, "false", StringComparison.OrdinalIgnoreCase));
                }
                else if (k == "dirCal")
                {
                    dirCal = v == "1" || string.Equals(v, "true", StringComparison.OrdinalIgnoreCase);
                }
                else if (k == "dirSign" && int.TryParse(v, NumberStyles.Integer, inv, out int dsi))
                {
                    dirSign = Math.Clamp(dsi, -1, 1);
                }
                else if (k == "dirAng" && float.TryParse(v, NumberStyles.Float, inv, out float dai) && !float.IsNaN(dai) && !float.IsInfinity(dai))
                {
                    dirAng = Math.Clamp(dai, -180f, 180f);
                }
            }

            if (!hasVer || !hasSens || parsedVer != TiltInputMath.CurrentInputSettingsVersion)
            {
                didResetToDefaults = true;
                return CreateDefaults();
            }

            return new TiltInputSettings
            {
                InputSettingsVersion   = parsedVer,
                ControlMode            = mode,
                SensitivitySlider      = sens,
                MaxTiltDeg             = TiltInputMath.SliderToMaxTiltDeg(sens),
                DeadzoneDeg            = dz,
                SteerExpo              = expo,
                InvertTilt             = invert,
                ShowZones              = zones,
                DirectionCalibrated    = dirCal,
                DirectionCalibSign     = dirSign,
                DirectionCalibAngleDeg = dirAng
            };
        }
    }

    /// <summary>
    /// Two-step guided direction calibrator:
    ///   Step 1 (HoldLevel): captures neutral bank angle offset after holding valid level reading.
    ///   Step 2 (TiltRightDown): prompts player to tilt RIGHT side of screen DOWN;
    ///     when |filteredDelta| >= 15 deg, sets InvertTilt automatically so that tilt produces positive (right) steer.
    ///     On 8 s timeout without >= 15 deg tilt, preserves previous InvertTilt cleanly.
    /// </summary>
    public sealed class TiltDirectionCalibrator
    {
        public const float DefaultLevelHoldSeconds      = 1.0f;
        public const float DefaultDirectionThresholdDeg = 15.0f;
        public const float DefaultDirectionTimeoutSec   = 8.0f;

        public readonly float LevelHoldSeconds;
        public readonly float DirectionThresholdDeg;
        public readonly float DirectionTimeoutSeconds;

        public TiltDirectionCalibrationStage Stage { get; private set; } = TiltDirectionCalibrationStage.Idle;
        public float StageElapsedSeconds { get; private set; }
        public float NeutralOffsetDeg    { get; private set; }
        public float CurrentDeltaDeg     { get; private set; } // Un-inverted -DeltaAngle(neutral, roll)
        public bool  PreviousInvertTilt  { get; private set; }
        public bool  ResultInvertTilt    { get; private set; }
        public int   ResultSign          { get; private set; } // +1, -1, or 0
        public float ResultAngleDeg      { get; private set; }
        public string ResultCode         { get; private set; } = "NONE";

        public bool  IsActive             => Stage == TiltDirectionCalibrationStage.HoldLevel || Stage == TiltDirectionCalibrationStage.TiltRightDown;
        public float Step1Progress        => LevelHoldSeconds > 1e-4f ? Math.Clamp(StageElapsedSeconds / LevelHoldSeconds, 0f, 1f) : 1f;
        public float Step2TimeoutProgress => DirectionTimeoutSeconds > 1e-4f ? Math.Clamp(StageElapsedSeconds / DirectionTimeoutSeconds, 0f, 1f) : 1f;
        public float Step2TiltProgress    => DirectionThresholdDeg > 1e-4f ? Math.Clamp(MathF.Abs(CurrentDeltaDeg) / DirectionThresholdDeg, 0f, 1f) : 1f;

        public TiltDirectionCalibrator(
            float levelHoldSeconds = DefaultLevelHoldSeconds,
            float directionThresholdDeg = DefaultDirectionThresholdDeg,
            float directionTimeoutSeconds = DefaultDirectionTimeoutSec)
        {
            LevelHoldSeconds        = Math.Max(0.05f, levelHoldSeconds);
            DirectionThresholdDeg   = Math.Max(1.0f, directionThresholdDeg);
            DirectionTimeoutSeconds = Math.Max(0.5f, directionTimeoutSeconds);
        }

        public void Start(bool previousInvertTilt)
        {
            PreviousInvertTilt  = previousInvertTilt;
            ResultInvertTilt    = previousInvertTilt;
            Stage               = TiltDirectionCalibrationStage.HoldLevel;
            StageElapsedSeconds = 0f;
            NeutralOffsetDeg    = 0f;
            CurrentDeltaDeg     = 0f;
            ResultSign          = 0;
            ResultAngleDeg      = 0f;
            ResultCode          = "IN_PROGRESS";
        }

        public void BeginDirectionStep(float neutralOffsetDeg, bool previousInvertTilt)
        {
            PreviousInvertTilt  = previousInvertTilt;
            ResultInvertTilt    = previousInvertTilt;
            NeutralOffsetDeg    = neutralOffsetDeg;
            Stage               = TiltDirectionCalibrationStage.TiltRightDown;
            StageElapsedSeconds = 0f;
            CurrentDeltaDeg     = 0f;
            ResultSign          = 0;
            ResultAngleDeg      = 0f;
            ResultCode          = "IN_PROGRESS";
        }

        /// <summary>
        /// Advances calibration state by dt. Returns true ONLY on the frame Step 2 finishes (Confirmed or TimedOut).
        /// </summary>
        public bool Step(bool isTiltValid, float filteredRollDeg, float dt)
        {
            float safeDt = dt > 0f ? dt : 0f;

            if (Stage == TiltDirectionCalibrationStage.HoldLevel)
            {
                if (!isTiltValid)
                {
                    StageElapsedSeconds = 0f;
                    return false;
                }

                StageElapsedSeconds += safeDt;
                if (StageElapsedSeconds >= LevelHoldSeconds)
                {
                    NeutralOffsetDeg    = filteredRollDeg;
                    Stage               = TiltDirectionCalibrationStage.TiltRightDown;
                    StageElapsedSeconds = 0f;
                    CurrentDeltaDeg     = 0f;
                }
                return false;
            }

            if (Stage == TiltDirectionCalibrationStage.TiltRightDown)
            {
                StageElapsedSeconds += safeDt;
                float rawDelta = isTiltValid ? -TiltInputMath.DeltaAngleDeg(NeutralOffsetDeg, filteredRollDeg) : 0f;
                CurrentDeltaDeg = rawDelta;

                if (isTiltValid && MathF.Abs(rawDelta) >= DirectionThresholdDeg)
                {
                    ResultSign       = rawDelta >= 0f ? 1 : -1;
                    ResultAngleDeg   = rawDelta;
                    ResultInvertTilt = rawDelta < 0f; // Ensures right-down tilt maps to positive (right) steer
                    ResultCode       = ResultInvertTilt ? "AUTO_INVERTED" : "AUTO_NORMAL";
                    Stage            = TiltDirectionCalibrationStage.Confirmed;
                    return true;
                }

                if (StageElapsedSeconds >= DirectionTimeoutSeconds)
                {
                    ResultInvertTilt = PreviousInvertTilt;
                    ResultSign       = 0;
                    ResultAngleDeg   = 0f;
                    ResultCode       = "TIMEOUT_KEPT";
                    Stage            = TiltDirectionCalibrationStage.TimedOut;
                    return true;
                }
            }

            return false;
        }

        public void Cancel()
        {
            Stage = TiltDirectionCalibrationStage.Idle;
        }
    }

    /// <summary>
    /// Press-and-hold guard requiring continuous contact for RequiredDurationSeconds (default 0.5 s)
    /// before firing once; prevents accidental taps on sensitive controls like Invert Tilt.
    /// </summary>
    public sealed class HoldToToggleButton
    {
        public const int NoPointer = -1;

        public readonly float RequiredDurationSeconds;
        public int   ActivePointerId    { get; private set; } = NoPointer;
        public float HoldSeconds        { get; private set; }
        public bool  TriggeredThisHold  { get; private set; }
        public bool  IsHolding          => ActivePointerId != NoPointer;
        public float HoldProgress       => RequiredDurationSeconds > 1e-4f
            ? Math.Clamp(HoldSeconds / RequiredDurationSeconds, 0f, 1f)
            : 1f;

        public HoldToToggleButton(float requiredDurationSeconds = TiltInputMath.InvertHoldDurationSeconds)
        {
            RequiredDurationSeconds = Math.Max(0.05f, requiredDurationSeconds);
        }

        public bool UpdateHold(bool isDownOnTarget, int pointerId, float dt)
        {
            if (!isDownOnTarget)
            {
                if (ActivePointerId == NoPointer || ActivePointerId == pointerId || pointerId == NoPointer)
                    Reset();
                return false;
            }

            if (ActivePointerId == NoPointer)
            {
                ActivePointerId   = pointerId;
                HoldSeconds       = 0f;
                TriggeredThisHold = false;
                return false;
            }

            if (ActivePointerId != pointerId)
                return false;

            if (dt > 0f) HoldSeconds += dt;

            if (!TriggeredThisHold && HoldSeconds >= RequiredDurationSeconds)
            {
                TriggeredThisHold = true;
                return true;
            }
            return false;
        }

        public void Reset()
        {
            ActivePointerId   = NoPointer;
            HoldSeconds       = 0f;
            TriggeredThisHold = false;
        }
    }
}
